/**
 * @file i2c_cmd.c
 * @brief 命令行 `i2c` 的实现，接口说明见 i2c_cmd.h。
 */
#include "i2c_cmd.h"

#include <inttypes.h>
#include <string.h>

#include "cmsis_os.h"
#include "i2c_bus.h"
#include "log.h"
#include "time_us.h"

/** 7 位地址里可用的范围：0x00–0x07 和 0x78–0x7F 是 I²C 规范保留地址（UM10204 Table 4） */
#define I2C_ADDR_FIRST 0x08u
#define I2C_ADDR_LAST 0x77u
/** xfer 写后等待的上限（ms） */
#define I2C_CMD_DELAY_MS_MAX 1000
/** xfer 单步收发超时（ms）：64 字节 400 kHz 约 1.6 ms，从机拉长时钟再留余量 */
#define I2C_CMD_XFER_TIMEOUT_MS 20u
/** 十六进制字符串缓冲：最多 64 字节 × 2 + '\0' */
#define I2C_CMD_HEX_LEN (I2C_BUS_XFER_MAX * 2u + 1u)

/**
 * @brief 字节转十六进制字符串（大写、无分隔）。
 * @param b   字节
 * @param n   个数，≤ I2C_BUS_XFER_MAX
 * @param out 输出，至少 I2C_CMD_HEX_LEN 字节
 * @return out
 *
 * 纯函数，可重入。
 */
static const char *hex_str(const uint8_t *b, size_t n, char *out)
{
    static const char digits[] = "0123456789ABCDEF";
    size_t m = n < I2C_BUS_XFER_MAX ? n : I2C_BUS_XFER_MAX;
    // 每字节两个字符，高 4 位在前
    for (size_t i = 0; i < m; i++)
    {
        out[2u * i] = digits[b[i] >> 4];
        out[2u * i + 1u] = digits[b[i] & 0x0Fu];
    }
    out[2u * m] = '\0';
    return out;
}

/**
 * @brief 解析总线号 "1" / "2"。
 * @param s   参数字符串
 * @param out 输出总线
 * @return 合法返回 true
 */
static bool parse_bus(const char *s, i2c_bus_t *out)
{
    int32_t v;
    if (!cli_parse_i32(s, 1, 2, &v))
    {
        return false;
    }
    *out = (v == 1) ? I2C_BUS_1 : I2C_BUS_2;
    return true;
}

/**
 * @brief 打印两条总线的累计统计。
 * @return CLI_OK
 */
static cli_result_t sub_stats(void)
{
    // 一条总线一行，名字按 bus1 / bus2
    for (int i = 0; i < (int)I2C_BUS_COUNT; i++)
    {
        i2c_bus_stats_t s;
        int scl = 0;
        int sda = 0;
        i2c_bus_get_stats((i2c_bus_t)i, &s);
        i2c_bus_lines((i2c_bus_t)i, &scl, &sda);
        log_printf("bus%d xfers=%" PRIu32 " nacks=%" PRIu32 " errors=%" PRIu32 " timeouts=%" PRIu32
                   " recovers=%" PRIu32 " last_err=0x%08" PRIX32 " scl=%d sda=%d\r\n",
                   i + 1, s.xfers, s.nacks, s.errors, s.timeouts, s.recovers, s.last_err, scl, sda);
    }
    return CLI_OK;
}

/**
 * @brief i2c scan：逐个地址探测，打印有应答的地址。
 * @param bus 总线
 * @return CLI_OK
 *
 * 112 个地址 × 约 0.1 ms，阻塞约十几 ms。
 */
static cli_result_t sub_scan(i2c_bus_t bus)
{
    char line[I2C_CMD_HEX_LEN];
    size_t pos = 0;
    unsigned found = 0;
    line[0] = '\0';
    // 有应答的地址拼成一行 "33 4A ..."，最多 21 个就够一行（实际总线上只有 1–4 个器件）
    for (uint32_t a = I2C_ADDR_FIRST; a <= I2C_ADDR_LAST; a++)
    {
        if (i2c_bus_probe(bus, (uint8_t)a))
        {
            found++;
            if (pos + 3u < sizeof line)
            {
                static const char digits[] = "0123456789ABCDEF";
                line[pos++] = digits[a >> 4];
                line[pos++] = digits[a & 0x0Fu];
                line[pos++] = ' ';
                line[pos] = '\0';
            }
        }
    }
    log_printf("scan bus%d found=%u addr=%s\r\n", bus == I2C_BUS_1 ? 1 : 2, found, line);
    return CLI_OK;
}

/**
 * @brief i2c xfer：写 → 等 → 读，打印每一步结果和耗时。
 * @param argv argv[2..6] = bus addr hex delay_ms rdlen
 * @return CLI_OK；参数错误 CLI_ERR_HANDLER
 */
static cli_result_t sub_xfer(char *argv[])
{
    i2c_bus_t bus;
    uint8_t addr[1];
    size_t addr_n = 0;
    uint8_t wr[I2C_BUS_XFER_MAX];
    size_t wr_n = 0;
    int32_t delay_ms;
    int32_t rd_n;
    uint8_t rd[I2C_BUS_XFER_MAX];
    char hex[I2C_CMD_HEX_LEN];

    // 参数逐个校验；写数据为 "-" 时不写
    bool ok = parse_bus(argv[2], &bus) && cli_parse_hex(argv[3], addr, 1, &addr_n) && addr_n == 1u &&
              addr[0] >= I2C_ADDR_FIRST && addr[0] <= I2C_ADDR_LAST &&
              (strcmp(argv[4], "-") == 0 || cli_parse_hex(argv[4], wr, sizeof wr, &wr_n)) &&
              cli_parse_i32(argv[5], 0, I2C_CMD_DELAY_MS_MAX, &delay_ms) &&
              cli_parse_i32(argv[6], 0, (int32_t)I2C_BUS_XFER_MAX, &rd_n);
    if (!ok)
    {
        log_printf("usage: i2c xfer <1|2> <addr hex> <hex|-> <delay_ms 0..1000> <rdlen 0..64>\r\n");
        return CLI_ERR_HANDLER;
    }

    // 写：记录结果和耗时
    if (wr_n > 0u)
    {
        uint32_t t0 = time_us();
        i2c_bus_result_t r = i2c_bus_write(bus, addr[0], wr, wr_n, I2C_CMD_XFER_TIMEOUT_MS);
        log_printf("wr=%s us=%" PRIu32 "\r\n", i2c_bus_result_str(r), time_us() - t0);
    }
    // 等待：模拟驱动里写寄存器地址后给从机 MCU 准备数据的时间
    if (delay_ms > 0)
    {
        osDelay((uint32_t)delay_ms);
    }
    // 读：成功时打印十六进制
    if (rd_n > 0)
    {
        uint32_t t0 = time_us();
        i2c_bus_result_t r = i2c_bus_read(bus, addr[0], rd, (size_t)rd_n, I2C_CMD_XFER_TIMEOUT_MS);
        uint32_t us = time_us() - t0;
        log_printf("rd=%s us=%" PRIu32 " data=%s\r\n", i2c_bus_result_str(r), us,
                   r == I2C_BUS_OK ? hex_str(rd, (size_t)rd_n, hex) : "");
    }
    return CLI_OK;
}

cli_result_t i2c_cmd(int argc, char *argv[])
{
    // 不带参数：统计
    if (argc == 1)
    {
        return sub_stats();
    }
    // scan <bus>
    if (strcmp(argv[1], "scan") == 0 && argc == 3)
    {
        i2c_bus_t bus;
        if (!parse_bus(argv[2], &bus))
        {
            log_printf("usage: i2c scan <1|2>\r\n");
            return CLI_ERR_HANDLER;
        }
        return sub_scan(bus);
    }
    // lines <bus>：接线诊断
    if (strcmp(argv[1], "lines") == 0 && argc == 3)
    {
        i2c_bus_t bus;
        int scl_low = 0;
        int sda_low = 0;
        if (!parse_bus(argv[2], &bus))
        {
            log_printf("usage: i2c lines <1|2>\r\n");
            return CLI_ERR_HANDLER;
        }
        i2c_bus_line_test(bus, &scl_low, &sda_low);
        log_printf("lines bus%s scl_pull_low=%s sda_pull_low=%s\r\n", argv[2], scl_low ? "ok" : "FAIL",
                   sda_low ? "ok" : "FAIL");
        return CLI_OK;
    }
    // xfer <bus> <addr> <hex|-> <delay_ms> <rdlen>
    if (strcmp(argv[1], "xfer") == 0 && argc == 7)
    {
        return sub_xfer(argv);
    }
    log_printf("usage: i2c [scan <1|2> | lines <1|2> | xfer <1|2> <addr> <hex|-> <delay_ms> <rdlen>]\r\n");
    return CLI_ERR_HANDLER;
}
