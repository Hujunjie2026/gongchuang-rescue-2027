/**
 * @file cli_task.c
 * @brief 命令行任务的实现，接口说明见 cli_task.h。
 *
 * 不回显输入的字符：配套的 Code/Tools/serial_term.py 按整行发送并在本地显示，
 * 回显会让每条命令出现两遍。用 PuTTY 等终端时请打开它的「本地回显」。
 */
#include "cli_task.h"

#include <inttypes.h>
#include <string.h>

#include "cli.h"
#include "cmsis_os.h"
#include "fw_version.h"
#include "heartbeat.h"
#include "line_asm.h"
#include "log.h"
#include "nrf24.h"
#include "selftest.h"
#include "time_us.h"
#include "uart_rx.h"

/** 上电后等多久再做自检（ms）：要大于 nRF24L01+ 上电复位时间 TPOR 最大 100 ms
 *  （数据手册 §5.7 Table 14），多留 50 ms 给 GT-24 的供电爬升 */
#define CLI_SELFTEST_DELAY_MS (NRF24_POR_MS + 50u)

/** 每次从接收流缓冲区最多取多少字节；命令都很短，32 字节够用，也不会占太多栈 */
#define CLI_READ_CHUNK 32u

/** 串口接收启动失败后，任务每隔多久醒一次（ms）：只是为了不空转，没有别的工作要做 */
#define CLI_IDLE_SLEEP_MS 1000u

/** 1 秒 = 1 000 000 µs，uptime 换算用 */
#define US_PER_S 1000000u
/** 1 分钟、1 小时、1 天的秒数，uptime 换算用 */
#define S_PER_MIN 60u
#define S_PER_HOUR 3600u
#define S_PER_DAY 86400u

static cli_result_t cmd_help(int argc, char *argv[]);
static cli_result_t cmd_ver(int argc, char *argv[]);
static cli_result_t cmd_uptime(int argc, char *argv[]);
static cli_result_t cmd_selftest(int argc, char *argv[]);
static cli_result_t cmd_led(int argc, char *argv[]);

/** 命令表（README §8）；min_args/max_args 不含命令名本身，参数个数由 cli_dispatch 先行检查 */
static const cli_cmd_t commands[] = {
    {"help", 0, 0, cmd_help, "list commands"},
    {"ver", 0, 0, cmd_ver, "firmware version and build time"},
    {"uptime", 0, 0, cmd_uptime, "time since power-up (from TIM2 us timestamp)"},
    {"selftest", 0, 0, cmd_selftest, "run hardware self-test; also returns LEDs to auto mode"},
    {"led", 2, 2, cmd_led, "led <0|1> <on|off>  (manual until next selftest or reset)"},
};
static const size_t command_count = sizeof commands / sizeof commands[0];

/**
 * @brief help：列出全部命令和说明。
 * @param argc 未用（cli_dispatch 已保证为 1）
 * @param argv 未用
 * @return CLI_OK
 */
static cli_result_t cmd_help(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    for (size_t i = 0; i < command_count; i++)
    {
        log_printf("  %-9s %s\r\n", commands[i].name, commands[i].help);
    }
    return CLI_OK;
}

/**
 * @brief ver：打印版本号和编译时间。
 * @param argc 未用
 * @param argv 未用
 * @return CLI_OK
 *
 * 编译时间来自 __DATE__/__TIME__，是本文件最后一次被编译的时间（只改了别的文件时不会更新）。
 */
static cli_result_t cmd_ver(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    log_printf("firmware %s, built %s %s\r\n", FW_VERSION, __DATE__, __TIME__);
    return CLI_OK;
}

/**
 * @brief uptime：打印上电以来的时间。
 * @param argc 未用
 * @param argv 未用
 * @return CLI_OK
 *
 * newlib-nano 的 printf 不支持 64 位整数，所以先拆成「秒 + 微秒」两个 32 位数再打印；
 * 32 位秒数要 136 年才溢出。
 */
static cli_result_t cmd_uptime(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    uint64_t t_us = time_us64();
    uint32_t s = (uint32_t)(t_us / US_PER_S);
    uint32_t us = (uint32_t)(t_us % US_PER_S);

    log_printf("uptime %" PRIu32 ".%06" PRIu32 " s (%" PRIu32 " d %02" PRIu32 ":%02" PRIu32
               ":%02" PRIu32 ")\r\n",
               s, us, s / S_PER_DAY, (s % S_PER_DAY) / S_PER_HOUR, (s % S_PER_HOUR) / S_PER_MIN,
               s % S_PER_MIN);
    return CLI_OK;
}

/**
 * @brief selftest：把 LED 交还自动控制，再重新执行一次硬件自检。
 * @param argc 未用
 * @param argv 未用
 * @return 自检全部通过返回 CLI_OK，否则 CLI_ERR_HANDLER
 *
 * 先释放手动控制，这样之前用 led 命令改过的 LED1 也会重新反映这次自检的结果（README §8）。
 */
static cli_result_t cmd_selftest(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    heartbeat_led_release_all();
    return (selftest_run() == SELFTEST_PASS) ? CLI_OK : CLI_ERR_HANDLER;
}

/**
 * @brief led <0|1> <on|off>：手动点亮或熄灭一个 LED。
 * @param argc 固定为 3（cli_dispatch 已检查）
 * @param argv argv[1] 是 LED 编号 "0" 或 "1"，argv[2] 是 "on" 或 "off"
 * @return 参数合法返回 CLI_OK，否则打印用法并返回 CLI_ERR_HANDLER
 */
static cli_result_t cmd_led(int argc, char *argv[])
{
    (void)argc;
    // 只接受这四种精确写法，避免 "01"、"ON" 之类的歧义输入被猜测执行
    bool idx_ok = strcmp(argv[1], "0") == 0 || strcmp(argv[1], "1") == 0;
    bool state_ok = strcmp(argv[2], "on") == 0 || strcmp(argv[2], "off") == 0;
    if (!idx_ok || !state_ok)
    {
        log_printf("usage: led <0|1> <on|off>\r\n");
        return CLI_ERR_HANDLER;
    }
    led_id_t led = (argv[1][0] == '0') ? LED_ID_0 : LED_ID_1;
    bool on = strcmp(argv[2], "on") == 0;

    heartbeat_led_override(led, on);
    log_printf("LED%d %s\r\n", (int)led, on ? "on" : "off");
    return CLI_OK;
}

/**
 * @brief 行组装器的回调：执行一行命令，并对解析错误给出提示。
 * @param line 一行命令（会被 cli_dispatch 原地修改）
 * @param ctx  未用（line_asm 的通用回调参数）
 *
 * 在命令行任务里执行（由 line_asm_feed 调用）。
 */
static void on_line(char *line, void *ctx)
{
    (void)ctx;
    cli_result_t res = cli_dispatch(commands, command_count, line);

    // 只有解析层面的错误在这里提示；处理函数自己失败时已经打印过原因
    switch (res)
    {
        case CLI_ERR_UNKNOWN:
            log_printf("unknown command, type 'help'\r\n");
            break;
        case CLI_ERR_ARGC:
            log_printf("wrong number of arguments, type 'help'\r\n");
            break;
        case CLI_ERR_TOO_MANY:
            log_printf("too many arguments (max %d words)\r\n", CLI_MAX_ARGS);
            break;
        default:
            break;
    }
    // 空行不打印提示符，避免终端里一直刷 "> "
    if (res != CLI_EMPTY)
    {
        log_printf("> ");
    }
}

void cli_task(void *argument)
{
    (void)argument;
    static line_asm_t line_asm; // 静态分配：130 多字节的行缓冲不占任务栈
    uint8_t chunk[CLI_READ_CHUNK];

    // 第 1 步：先启动接收，上电期间用户提前敲的命令不会丢
    line_asm_init(&line_asm);
    bool rx_ok = uart_rx_start();

    // 第 2 步：启动信息。能看到这一行，就说明主控、时钟、USART1 TX DMA 和 FreeRTOS 调度都在工作
    log_printf("\r\n=== gongchuang-rescue firmware %s (built %s %s) ===\r\n", FW_VERSION, __DATE__,
               __TIME__);

    // 第 3 步：等过 nRF24L01+ 的上电复位时间，再自动自检一次
    osDelay(CLI_SELFTEST_DELAY_MS);
    selftest_run();

    // 接收没启动成功（只可能是堆不够）：报告后就此休眠，不进入读命令的循环，避免空转占 CPU
    if (!rx_ok)
    {
        log_printf("[cli] UART RX start failed, commands disabled\r\n");
        for (;;)
        {
            osDelay(CLI_IDLE_SLEEP_MS);
        }
    }
    log_printf("type 'help' for commands\r\n> ");

    // 第 4 步：命令循环。没有数据时阻塞在流缓冲区上，不占 CPU
    for (;;)
    {
        size_t n = uart_rx_read(chunk, sizeof chunk, UINT32_MAX);
        line_asm_feed(&line_asm, chunk, n, on_line, NULL);
    }
}
