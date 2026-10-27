/**
 * @file nrf_cmd.c
 * @brief 命令行 `nrf` 的实现，接口说明见 nrf_cmd.h。
 */
#include "nrf_cmd.h"

#include <inttypes.h>
#include <string.h>

#include "cmsis_os.h"
#include "log.h"
#include "nrf24.h"
#include "params.h"
#include "safety_task.h"
#include "telemetry.h"
#include "time_us.h"

/** scan 每个信道最多采样次数：126 信道 × 500 次 × 约 0.3 ms ≈ 19 s，再多命令行就等太久了 */
#define NRF_SCAN_SWEEPS_MAX 500
/** listen 最长时间（ms） */
#define NRF_LISTEN_MS_MAX 60000
/** send 等待发送结果的超时（ms）：最长重发 15 次 × 4 ms 间隔 ≈ 60 ms，取 100 ms */
#define NRF_SEND_TIMEOUT_MS 100u
/** 一个寄存器读出的最大字节数（地址寄存器 5 字节，其余 1 字节，统一读 5 个让人自己看） */
#define NRF_REG_READ_LEN 5u
/** scan 结果每行打印多少个信道 */
#define NRF_SCAN_PER_LINE 16u
/** 1 ms = 1000 µs */
#define US_PER_MS 1000u

/** 十六进制字符串缓冲区：最长 32 字节负载 × 2 字符 + 结尾 '\0' */
#define NRF_HEX_STR_LEN (NRF24_MAX_PAYLOAD * 2u + 1u)

/**
 * @brief 把字节转成十六进制字符串（大写、无分隔），一次 log_printf 打出，避免逐字节加锁和被别的输出插队。
 * @param b   字节
 * @param n   个数，≤ NRF24_MAX_PAYLOAD
 * @param out 输出，至少 NRF_HEX_STR_LEN 字节
 * @return out
 *
 * 纯函数，可重入。
 */
static const char *hex_str(const uint8_t *b, size_t n, char *out)
{
    static const char digits[] = "0123456789ABCDEF";
    // 每字节两个字符：高 4 位在前
    for (size_t i = 0; i < n && i < NRF24_MAX_PAYLOAD; i++)
    {
        out[2u * i] = digits[b[i] >> 4];
        out[2u * i + 1u] = digits[b[i] & 0x0Fu];
    }
    out[2u * (n < NRF24_MAX_PAYLOAD ? n : NRF24_MAX_PAYLOAD)] = '\0';
    return out;
}

/**
 * @brief nrf cfg：解析参数并调用 nrf24_configure()。
 * @param argc 固定 8
 * @param argv argv[2..7] = ch rate crc flags plen addr
 * @return 成功 CLI_OK
 *
 * 调用方已持有射频所有权；只在命令行任务里调用，阻塞约 2 ms。
 */
static cli_result_t sub_cfg(int argc, char *argv[])
{
    nrf24_cfg_t c;
    int32_t ch;
    int32_t crc;
    int32_t plen;
    size_t addr_n = 0;
    memset(&c, 0, sizeof c);

    // 参数逐个校验，任何一个不合法就整条拒绝
    bool ok = argc == 8 && cli_parse_i32(argv[2], 0, NRF24_CH_MAX, &ch) &&
              cli_parse_i32(argv[4], 1, 2, &crc) &&
              cli_parse_i32(argv[6], 1, NRF24_MAX_PAYLOAD, &plen) &&
              cli_parse_hex(argv[7], c.addr, NRF24_ADDR_LEN, &addr_n) && addr_n == NRF24_ADDR_LEN;
    if (ok)
    {
        // 速率三选一
        if (strcmp(argv[3], "2m") == 0)
        {
            c.rate = NRF24_RATE_2M;
        }
        else if (strcmp(argv[3], "1m") == 0)
        {
            c.rate = NRF24_RATE_1M;
        }
        else if (strcmp(argv[3], "250k") == 0)
        {
            c.rate = NRF24_RATE_250K;
        }
        else
        {
            ok = false;
        }
        // flags：a = 自动应答，d = 动态包长，- = 都不要
        for (const char *p = argv[5]; ok && *p != '\0'; p++)
        {
            if (*p == 'a')
            {
                c.auto_ack = true;
            }
            else if (*p == 'd')
            {
                c.dyn_payload = true;
            }
            else if (*p != '-')
            {
                ok = false;
            }
        }
    }
    if (!ok)
    {
        log_printf("usage: nrf cfg <ch 0..125> <250k|1m|2m> <crc 1|2> <flags a/d/-> <plen 1..32> "
                   "<addr 10 hex>\r\n");
        return CLI_ERR_HANDLER;
    }
    c.channel = (uint8_t)ch;
    c.crc_bytes = (uint8_t)crc;
    c.payload_len = (uint8_t)plen;
    // 台架实验：发射功率用最低档（芯片 −18 dBm + GT-24 PA 约 20 dB ≈ 2 dBm），桌面距离足够
    c.pa_level = 0;
    // 重发 3 次、间隔 500 µs（ARD = 1）：实验时能看出对方是否回 ACK 即可
    c.retries = 3;
    c.retry_delay = 1;

    if (!nrf24_configure(&c))
    {
        log_printf("nrf cfg failed (invalid combination or SPI error)\r\n");
        return CLI_ERR_HANDLER;
    }
    char hs[NRF_HEX_STR_LEN];
    log_printf("nrf cfg ok ch=%" PRId32 " rate=%s crc=%" PRId32 " aa=%d dpl=%d plen=%" PRId32
               " addr=%s\r\n",
               ch, argv[3], crc, (int)c.auto_ack, (int)c.dyn_payload, plen,
               hex_str(c.addr, NRF24_ADDR_LEN, hs));
    return CLI_OK;
}

/**
 * @brief nrf scan <sweeps>：每个信道采 sweeps 次 RPD，打印命中次数。
 * @param argc 固定 3
 * @param argv argv[2] = sweeps
 * @return 成功 CLI_OK
 *
 * 先按默认值配置一次，确保芯片已上电（RPD 只在 RX 模式有效）；扫完芯片停在待机，频道已被改写，
 * 要再收发必须重新 nrf cfg。进入比赛模式时中途停止。调用方已持有射频所有权；只在命令行任务里调用，
 * 阻塞到扫完（sweeps × 约 38 ms）。
 */
static cli_result_t sub_scan(int argc, char *argv[])
{
    int32_t sweeps;
    if (argc != 3 || !cli_parse_i32(argv[2], 1, NRF_SCAN_SWEEPS_MAX, &sweeps))
    {
        log_printf("usage: nrf scan <sweeps 1..%d>\r\n", NRF_SCAN_SWEEPS_MAX);
        return CLI_ERR_HANDLER;
    }
    // 上电：任意合法配置即可（只收不发），地址无关紧要
    static const nrf24_cfg_t pwr = {.channel = 0, .rate = NRF24_RATE_2M, .crc_bytes = 2,
                                    .payload_len = NRF24_MAX_PAYLOAD,
                                    .addr = {0xE7, 0xE7, 0xE7, 0xE7, 0xE7}};
    if (!nrf24_configure(&pwr))
    {
        log_printf("nrf scan: power-up failed\r\n");
        return CLI_ERR_HANDLER;
    }

    // 每一轮把 0..125 扫一遍，多轮累计：同一时刻的信道之间可比，突发干扰也能被多轮平均
    static uint16_t hits[NRF24_CH_MAX + 1u];
    memset(hits, 0, sizeof hits);
    uint32_t t0 = time_us();
    for (int32_t s = 0; s < sweeps; s++)
    {
        // 台架实验不能延续到比赛中：进入比赛模式就停，交还射频给 telemetry
        if (safety_mode() == MODE_MATCH)
        {
            log_printf("nrf scan: aborted, match mode started\r\n");
            return CLI_ERR_HANDLER;
        }
        for (uint8_t ch = 0; ch <= NRF24_CH_MAX; ch++)
        {
            bool hit = false;
            if (!nrf24_rpd_sample(ch, &hit))
            {
                log_printf("nrf scan: SPI error\r\n");
                return CLI_ERR_HANDLER;
            }
            hits[ch] += hit ? 1u : 0u;
        }
    }
    uint32_t ms = (time_us() - t0) / US_PER_MS;

    // 一行一组，PC 脚本按 "scan ch=<起始信道> hits=a,b,c,..." 解析
    log_printf("nrf scan sweeps=%" PRId32 " ms=%" PRIu32 "\r\n", sweeps, ms);
    for (unsigned base = 0; base <= NRF24_CH_MAX; base += NRF_SCAN_PER_LINE)
    {
        log_printf("scan ch=%u hits=", base);
        for (unsigned ch = base; ch < base + NRF_SCAN_PER_LINE && ch <= NRF24_CH_MAX; ch++)
        {
            log_printf(ch == base ? "%u" : ",%u", (unsigned)hits[ch]);
        }
        log_printf("\r\n");
    }
    return CLI_OK;
}

/**
 * @brief nrf listen <ms>：按当前配置收包，每包一行，最后打印计数。
 * @param argc 固定 3
 * @param argv argv[2] = ms
 * @return 成功 CLI_OK（即使一包没收到）
 *
 * 进入比赛模式时中途停止。调用方已持有射频所有权；只在命令行任务里调用，阻塞 ms 毫秒。
 */
static cli_result_t sub_listen(int argc, char *argv[])
{
    int32_t ms;
    if (argc != 3 || !cli_parse_i32(argv[2], 1, NRF_LISTEN_MS_MAX, &ms))
    {
        log_printf("usage: nrf listen <ms 1..%d>\r\n", NRF_LISTEN_MS_MAX);
        return CLI_ERR_HANDLER;
    }
    // 进入 RX（IRQ 唤醒已随所有权交给本任务）
    if (!nrf24_rx_start())
    {
        log_printf("nrf listen: not configured, run 'nrf cfg' first\r\n");
        return CLI_ERR_HANDLER;
    }

    // 收到 IRQ 就把 FIFO 读空；超时也读一次，IRQ 线有问题时仍能收到（只是延迟）
    uint32_t got = 0;
    uint32_t t0 = osKernelGetTickCount();
    uint32_t start_us = time_us();
    for (;;)
    {
        uint32_t waited = osKernelGetTickCount() - t0;
        // 到时间，或进入了比赛模式（台架实验不能延续到比赛中），就停
        if (waited >= (uint32_t)ms || safety_mode() == MODE_MATCH)
        {
            break;
        }
        (void)nrf24_wait_irq((uint32_t)ms - waited);
        uint8_t buf[NRF24_MAX_PAYLOAD];
        uint8_t n = 0;
        bool rpd = false;
        while (nrf24_rx_read(buf, &n, &rpd))
        {
            got++;
            char hs[NRF_HEX_STR_LEN];
            log_printf("rx t_ms=%" PRIu32 " len=%u rpd=%d data=%s\r\n",
                       (time_us() - start_us) / US_PER_MS, (unsigned)n, (int)rpd,
                       hex_str(buf, n, hs));
        }
    }
    nrf24_rx_stop();
    log_printf("nrf listen done pkts=%" PRIu32 "\r\n", got);
    return CLI_OK;
}

/**
 * @brief nrf send <hex>：按当前配置发一包，打印结果。
 * @param argc 固定 3
 * @param argv argv[2] = 负载的十六进制
 * @return 发送成功 CLI_OK
 *
 * 调用方已持有射频所有权；只在命令行任务里调用，阻塞到发完（≤ NRF_SEND_TIMEOUT_MS）。
 */
static cli_result_t sub_send(int argc, char *argv[])
{
    uint8_t buf[NRF24_MAX_PAYLOAD];
    size_t n = 0;
    if (argc != 3 || !cli_parse_hex(argv[2], buf, sizeof buf, &n))
    {
        log_printf("usage: nrf send <hex, 1..32 bytes>\r\n");
        return CLI_ERR_HANDLER;
    }
    uint32_t t0 = time_us();
    nrf24_tx_result_t r = nrf24_tx(buf, (uint8_t)n, NRF_SEND_TIMEOUT_MS);
    uint32_t us = time_us() - t0;
    static const char *const names[] = {"ok", "max_rt", "timeout", "error"};
    log_printf("nrf send result=%s us=%" PRIu32 "\r\n", names[r], us);
    return (r == NRF24_TX_OK) ? CLI_OK : CLI_ERR_HANDLER;
}

/**
 * @brief nrf reg <addr> [hex]：读或写一个寄存器。
 * @param argc 3（读）或 4（写）
 * @param argv argv[2] = 两位十六进制地址；argv[3] = 要写的字节
 * @return 成功 CLI_OK
 *
 * 调用方已持有射频所有权；只在命令行任务里调用。
 */
static cli_result_t sub_reg(int argc, char *argv[])
{
    uint8_t addr;
    size_t an = 0;
    uint8_t data[NRF_REG_READ_LEN];
    size_t dn = 0;
    if ((argc != 3 && argc != 4) || !cli_parse_hex(argv[2], &addr, 1, &an) || addr > 0x1Fu ||
        (argc == 4 && !cli_parse_hex(argv[3], data, sizeof data, &dn)))
    {
        log_printf("usage: nrf reg <addr 00..1F> [hex 1..5 bytes]\r\n");
        return CLI_ERR_HANDLER;
    }
    // 写：直接写入；之后驱动记录的配置可能与芯片不一致，要正常收发请重新 nrf cfg
    if (argc == 4 && !nrf24_write_reg(addr, data, dn))
    {
        log_printf("nrf reg: SPI error\r\n");
        return CLI_ERR_HANDLER;
    }
    // 读：统一读 5 字节，单字节寄存器只看第一个
    if (!nrf24_read_reg(addr, data, NRF_REG_READ_LEN))
    {
        log_printf("nrf reg: SPI error\r\n");
        return CLI_ERR_HANDLER;
    }
    char hs[NRF_HEX_STR_LEN];
    log_printf("nrf reg %02X=%s\r\n", (unsigned)addr, hex_str(data, NRF_REG_READ_LEN, hs));
    return CLI_OK;
}

/** burst 之后多等多久再打印结果（ms）：任务在下一轮开始执行，执行完才有结果 */
#define NRF_BURST_EXTRA_WAIT_MS 300u

/**
 * @brief 不带参数的 nrf：打印链路统计和驱动层计数。
 * @return CLI_OK
 *
 * 只读，不碰射频；只在命令行任务里调用。
 */
static cli_result_t sub_stats(void)
{
    telemetry_stats_t s;
    telemetry_get_stats(&s);
    log_printf("nrf link enabled=%d radio_ok=%d rx_pkts=%" PRIu32 " bad_pkt=%" PRIu32
               " frames=%" PRIu32 " crc_err=%" PRIu32 " lost=%" PRIu32 " skipped=%" PRIu32 "\r\n",
               (int)s.enabled, (int)s.radio_ok, s.rx_pkts, s.rx_bad_pkt, s.frame.good_frames,
               s.frame.crc_errors, s.frame.lost_frames, s.frame.skipped_bytes);
    log_printf("nrf msgs denied=%" PRIu32 " unknown=%" PRIu32 " bad_len=%" PRIu32 " ping=%" PRIu32
               " param_get=%" PRIu32 " param_set=%" PRIu32 " cmd=%" PRIu32 " dup=%" PRIu32
               " cmd_exec=%" PRIu32 " retries=%u\r\n",
               s.rx_denied, s.rx_unknown, s.rx_bad_len, s.rx_ping, s.rx_param_get, s.rx_param_set,
               s.rx_cmd, s.rx_dup, s.cmd_exec, (unsigned)s.retries);
    log_printf("nrf tx frames=%" PRIu32 " fail=%" PRIu32 " burst_sent=%" PRIu32 " burst_ok=%" PRIu32
               " burst_ms=%" PRIu32 "\r\n",
               s.tx_frames, s.tx_fail, s.burst_sent, s.burst_ok, s.burst_ms);
    nrf24_counters_t c;
    nrf24_get_counters(&c);
    log_printf("nrf drv irqs=%" PRIu32 " rx=%" PRIu32 " rx_bad=%" PRIu32 " tx_ok=%" PRIu32
               " tx_max_rt=%" PRIu32 " tx_timeout=%" PRIu32 " tx_retries=%" PRIu32 "\r\n",
               c.irqs, c.rx_pkts, c.rx_bad, c.tx_ok, c.tx_max_rt, c.tx_timeout, c.tx_retries);
    return CLI_OK;
}

/**
 * @brief nrf burst <ms>：让 telemetry 任务连续发满长帧，测车→PC 吞吐量，结束后打印统计。
 * @param argc 固定 3
 * @param argv argv[2] = ms
 * @return 已执行 CLI_OK
 *
 * 只在命令行任务里调用，阻塞 ms + 0.3 s。
 */
static cli_result_t sub_burst(int argc, char *argv[])
{
    int32_t ms;
    if (argc != 3 || !cli_parse_i32(argv[2], 1, (int32_t)TELEMETRY_BURST_MS_MAX, &ms))
    {
        log_printf("usage: nrf burst <ms 1..%u>\r\n", (unsigned)TELEMETRY_BURST_MS_MAX);
        return CLI_ERR_HANDLER;
    }
    if (!telemetry_request_burst((uint32_t)ms))
    {
        log_printf("nrf burst: link is off ('nrf on' first)\r\n");
        return CLI_ERR_HANDLER;
    }
    // 先打印开始标记（PC 脚本据此开始计数），等测试做完再打印结果
    log_printf("nrf burst start\r\n");
    osDelay((uint32_t)ms + NRF_BURST_EXTRA_WAIT_MS);
    return sub_stats();
}

cli_result_t nrf_cmd(int argc, char *argv[])
{
    // 不带参数：只读统计（比赛模式也放行）
    if (argc == 1)
    {
        return sub_stats();
    }
    // 链路开关、清零、吞吐量测试（经 telemetry 任务）
    if (argc == 2 && strcmp(argv[1], "on") == 0)
    {
        (void)telemetry_enable(true);
        return sub_stats();
    }
    if (argc == 2 && strcmp(argv[1], "off") == 0)
    {
        if (!telemetry_enable(false))
        {
            log_printf("nrf off: refused (match mode) or link task did not release the radio\r\n");
            return CLI_ERR_HANDLER;
        }
        return sub_stats();
    }
    if (argc == 2 && strcmp(argv[1], "reset") == 0)
    {
        telemetry_reset_stats();
        osDelay(NRF_BURST_EXTRA_WAIT_MS);
        return sub_stats();
    }
    if (strcmp(argv[1], "burst") == 0)
    {
        return sub_burst(argc, argv);
    }
    // arc <0..15>：改车端自动重发次数（E 项实测用，复位后恢复默认）
    if (argc == 3 && strcmp(argv[1], "arc") == 0)
    {
        int32_t n;
        if (!cli_parse_i32(argv[2], 0, 15, &n) || params_set(PARAM_NRF_RETRIES, n) != PARAMS_OK)
        {
            log_printf("usage: nrf arc <0..15>  (debug mode only)\r\n");
            return CLI_ERR_HANDLER;
        }
        osDelay(NRF_BURST_EXTRA_WAIT_MS);
        return sub_stats();
    }
    // 实验子命令直接操作射频：先拿所有权，telemetry 任务持有（链路开着）时拿不到就拒绝
    cli_result_t (*sub)(int, char *[]) = NULL;
    if (strcmp(argv[1], "cfg") == 0)
    {
        sub = sub_cfg;
    }
    else if (strcmp(argv[1], "scan") == 0)
    {
        sub = sub_scan;
    }
    else if (strcmp(argv[1], "listen") == 0)
    {
        sub = sub_listen;
    }
    else if (strcmp(argv[1], "send") == 0)
    {
        sub = sub_send;
    }
    else if (strcmp(argv[1], "reg") == 0)
    {
        sub = sub_reg;
    }
    if (sub != NULL)
    {
        if (!nrf24_acquire(0))
        {
            log_printf("nrf %s: radio is in use by the link, 'nrf off' first\r\n", argv[1]);
            return CLI_ERR_HANDLER;
        }
        cli_result_t r = sub(argc, argv);
        nrf24_release();
        return r;
    }
    log_printf("usage: nrf [on|off|reset|burst|cfg|scan|listen|send|reg ...], see Code/Firmware/README.md\r\n");
    return CLI_ERR_HANDLER;
}
