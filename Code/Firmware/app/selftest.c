/**
 * @file selftest.c
 * @brief 硬件上电自检的实现，接口说明见 selftest.h。
 *
 * 检查项（判定标准同 README §8）：
 *   1. TIM2：系统节拍和 TIM2 都来自同一颗 HSE 晶振，用 10 个节拍（10 ms，configTICK_RATE_HZ = 1000）
 *      去量 TIM2 走了多少，应当约 10000 µs。能发现预分频配错（Prescaler = 0 时会量出约 840000）
 *      或 TIM2 没启动（量出 0）；晶振频率本身不对时两者同比例偏，这项查不出来。
 *   2. W25Q16：读 JEDEC ID，判定规则见 w25q16_jedec_id_ok()。
 *   3. GT-24：CONFIG、STATUS 复位值，TX_ADDR 写入—读回和恢复，判定规则见 nrf24_selftest()。
 */
#include "selftest.h"

#include <inttypes.h>
#include <stdbool.h>

#include "cmsis_os.h"
#include "log.h"
#include "nrf24.h"
#include "time_us.h"
#include "w25q16.h"

/** TIM2 检查用的节拍数：10 个节拍 = 10 ms（FreeRTOSConfig.h configTICK_RATE_HZ = 1000） */
#define TIM2_CHECK_TICKS 10u
/** 10 ms 对应的期望微秒数 */
#define TIM2_CHECK_EXPECT_US 10000u
/** 允许的偏差（µs）：节拍中断响应和任务切换各有几 µs 抖动，±2% 足以区分「配对」和「配错」；
 *  实测 T9 量到 9999 µs */
#define TIM2_CHECK_TOL_US 200u

/** 最近一次自检结果，由命令行任务写、心跳任务读；int 大小的读写在 Cortex-M4 上是原子的 */
static volatile selftest_result_t last_result = SELFTEST_NOT_RUN;

/**
 * @brief 把判定结果转成打印用的字符串。
 * @param ok true 为通过
 * @return "PASS" 或 "FAIL"
 */
static const char *pass_str(bool ok)
{
    return ok ? "PASS" : "FAIL";
}

/**
 * @brief 打印「SPI 层就失败了」的一行，和「读到了但数值不对」区分开。
 * @param label 检查项名称
 * @return 总是 false，方便调用方直接 return
 */
static bool print_spi_error(const char *label)
{
    log_printf("  %-22s SPI error  FAIL\r\n", label);
    return false;
}

/**
 * @brief 打印 5 字节地址，格式 "A5 5A C3 3C 96"（低字节在前，与 SPI 传输顺序一致）。
 * @param label 行首说明
 * @param a     5 字节地址
 * @param ok    该项是否通过
 */
static void print_addr(const char *label, const uint8_t a[NRF24_ADDR_LEN], bool ok)
{
    log_printf("  %-22s %02X %02X %02X %02X %02X  %s\r\n", label, a[0], a[1], a[2], a[3], a[4],
               pass_str(ok));
}

/**
 * @brief 检查 TIM2 是否以 1 MHz 计数（原理见文件头第 1 项）。
 * @return 通过返回 true
 *
 * 只能在任务里调用，会阻塞约 11 ms。
 */
static bool check_tim2(void)
{
    // 先等 1 个节拍，让起点对齐到节拍边界，后面的 10 个节拍才是完整的 10 ms
    osDelay(1);
    uint32_t t0_us = time_us();
    osDelay(TIM2_CHECK_TICKS);
    // 无符号相减，计数器在测量期间回绕也能得到正确的差值
    uint32_t dt_us = time_us() - t0_us;

    bool ok = dt_us >= TIM2_CHECK_EXPECT_US - TIM2_CHECK_TOL_US &&
              dt_us <= TIM2_CHECK_EXPECT_US + TIM2_CHECK_TOL_US;
    log_printf("  %-22s %" PRIu32 " us (expect %u +/- %u)  %s\r\n", "TIM2 10 ms", dt_us,
               TIM2_CHECK_EXPECT_US, TIM2_CHECK_TOL_US, pass_str(ok));
    return ok;
}

/**
 * @brief 检查 W25Q16 的 JEDEC ID。
 * @return 通过返回 true
 */
static bool check_w25q16(void)
{
    uint8_t id[W25Q16_JEDEC_ID_LEN] = {0};

    if (!w25q16_read_jedec_id(id))
    {
        return print_spi_error("W25Q16 JEDEC ID");
    }
    bool ok = w25q16_jedec_id_ok(id);
    log_printf("  %-22s %02X %02X %02X (expect EF 40 15 or EF 30 15)  %s\r\n", "W25Q16 JEDEC ID",
               id[0], id[1], id[2], pass_str(ok));
    return ok;
}

/**
 * @brief 检查 GT-24 的寄存器读写。
 * @return 通过返回 true
 */
static bool check_nrf24(void)
{
    nrf24_selftest_t r;
    bool ok = nrf24_selftest(&r);

    if (!r.spi_ok)
    {
        return print_spi_error("nRF24 registers");
    }
    // 链路在用（telemetry 已配置射频）：只读检查，不打断链路（devices/nrf24.h nrf24_selftest）
    if (r.in_use)
    {
        log_printf("  %-22s 0x%02X (expect PWR_UP set)  %s\r\n", "nRF24 CONFIG (in use)", r.config,
                   pass_str(r.config_ok));
        log_printf("  %-22s 0x%02X (expect bit7 = 0)  %s\r\n", "nRF24 STATUS (in use)", r.status,
                   pass_str(r.status_ok));
        print_addr("nRF24 TX_ADDR = link", r.tx_addr_readback, r.tx_addr_ok);
        return ok;
    }
    log_printf("  %-22s 0x%02X (expect 0x%02X)  %s\r\n", "nRF24 CONFIG", r.config,
               NRF24_CONFIG_RESET, pass_str(r.config_ok));
    log_printf("  %-22s 0x%02X (expect 0x%02X)  %s\r\n", "nRF24 STATUS", r.status,
               NRF24_STATUS_RESET, pass_str(r.status_ok));
    print_addr("nRF24 TX_ADDR written", r.tx_addr_pattern, true);
    print_addr("nRF24 TX_ADDR readback", r.tx_addr_readback, r.tx_addr_ok);
    print_addr("nRF24 TX_ADDR restored", r.tx_addr_restored, r.restore_ok);
    return ok;
}

selftest_result_t selftest_run(void)
{
    int pass = 0;
    const int total = 3;

    log_printf("[selftest] begin\r\n");

    // 逐项执行，前一项失败不影响后一项，一次就能看到所有问题
    pass += check_tim2() ? 1 : 0;
    pass += check_w25q16() ? 1 : 0;
    pass += check_nrf24() ? 1 : 0;

    last_result = (pass == total) ? SELFTEST_PASS : SELFTEST_FAIL;
    log_printf("[selftest] result: %s (%d/%d)\r\n", pass_str(last_result == SELFTEST_PASS), pass,
               total);
    return last_result;
}

selftest_result_t selftest_last_result(void)
{
    return last_result;
}
