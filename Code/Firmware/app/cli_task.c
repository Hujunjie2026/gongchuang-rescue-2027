/**
 * @file cli_task.c
 * @brief 命令行任务的实现，接口说明见 cli_task.h。
 *
 * 不回显输入的字符：配套的 Code/Tools/serial_term.py 按整行发送并在本地显示，
 * 回显会让每条命令出现两遍。用 PuTTY 等终端时请打开它的「本地回显」。
 */
#include "cli_task.h"
#include "archive_clock.h"
#include "run_archive_cmd.h"

#include <inttypes.h>
#include <string.h>

#include "battery.h"
#include "dts_task.h"
#include "cli.h"
#include "cmsis_os.h"
#include "encoder.h"
#include "encoder_calc.h"
#include "fw_version.h"
#include "heartbeat.h"
#include "hwt101.h"
#include "i2c_cmd.h"
#include "line_asm.h"
#include "log.h"
#include "motor.h"
#include "nrf24.h"
#include "nrf_cmd.h"
#include "params_boot.h"
#include "safety_task.h"
#include "selftest.h"
#include "sensor_cmd.h"
#include "sys_cmd.h"
#include "sysboot.h"
#include "time_us.h"
#include "uart_loop.h"
#include "uart_rx.h"
#include "vision_link.h"
#include "wdg_monitor.h"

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

/** 本轮有线台架测试与驱动共用占空比边界，单位 ‰。 */
#define CLI_MOTOR_DUTY_MAX_PERMILLE MOTOR_TEST_MAX_PERMILLE
/** motor 命令单次最长运行时间，单位 ms（用户需求）；到时由 TIM6 时基中断停车，见 devices/motor.h */
#define CLI_MOTOR_MS_MAX 3000
/** enc 命令测转速的时间窗，单位 ms（用户需求「最近 100 ms 的转速」） */
#define CLI_ENC_WINDOW_MS 100
/** 1 V = 1000 mV，bat 换算用 */
#define MV_PER_V 1000u

/** 把宏的值变成字符串字面量，让 help 文字里的上限和上面的宏始终一致（两层展开才能拿到宏的值） */
#define CLI_STR_(x) #x
#define CLI_STR(x) CLI_STR_(x)

/** vlink reset 后等 vision_link 任务执行清零的时间（ms）：它每 2 ms 一轮，留足余量 */
#define CLI_VLINK_RESET_WAIT_MS 10u

/** uart loop 命令允许的串口号范围：2 = USART2（MaixCAM2 链路），3 = USART3（PD8↔PD9 自环） */
#define CLI_UART_LOOP_PORT_MIN 2
#define CLI_UART_LOOP_PORT_MAX 3

/** reboot 前等待串口把提示发完的时间，单位 ms：最长的提示（"rebooting into system bootloader" 加回车换行）
 *  34 字节，115200 bps（每字节 10 位）约 3 ms 发完；DMA 发送队列里可能还排着别的输出，留到 50 ms */
#define CLI_REBOOT_DRAIN_MS 50u

static cli_result_t cmd_help(int argc, char *argv[]);
static cli_result_t cmd_ver(int argc, char *argv[]);
static cli_result_t cmd_uptime(int argc, char *argv[]);
static cli_result_t cmd_selftest(int argc, char *argv[]);
static cli_result_t cmd_led(int argc, char *argv[]);
static cli_result_t cmd_motor(int argc, char *argv[]);
static cli_result_t cmd_stop(int argc, char *argv[]);
static cli_result_t cmd_enc(int argc, char *argv[]);
static cli_result_t cmd_bat(int argc, char *argv[]);
static cli_result_t cmd_uart(int argc, char *argv[]);
static cli_result_t cmd_vlink(int argc, char *argv[]);
static cli_result_t cmd_reboot(int argc, char *argv[]);
static cli_result_t cmd_mode(int argc, char *argv[]);

/** 命令表（README §8）；min_args/max_args 不含命令名本身，参数个数由 cli_dispatch 先行检查。
 *  motor / stop / enc / bat 只供台架调试（README §8、Docs/tests/measurement-guide.md T10） */
static const cli_cmd_t commands[] = {
    {"time", 1, 2, archive_clock_cmd, "time get | source | set <decimal Unix UTC microseconds>"},
    {"clock", 1, 2, archive_clock_cmd, "clock get | source | set <decimal Unix UTC microseconds>"},
    {"archive", 2, 7, run_archive_cmd, "archive STATUS tag | NEXT tag cursor | INFO tag id [medium] | EXPORT tag id offset64 count medium | COMMIT tag id size64 crc medium content | CLOCK tag utc_hi utc_lo (hex)"},
    {"help", 0, 0, cmd_help, "list commands"},
    {"ver", 0, 0, cmd_ver, "firmware version and build time"},
    {"uptime", 0, 0, cmd_uptime, "time since power-up (from TIM2 us timestamp)"},
    {"selftest", 0, 0, cmd_selftest, "run hardware self-test; also returns LEDs to auto mode"},
    {"led", 2, 2, cmd_led, "led <0|1> <on|off>  (manual until next selftest or reset)"},
    {"motor", 3, 3, cmd_motor,
     "motor <a|b> <duty> <ms>  duty -" CLI_STR(CLI_MOTOR_DUTY_MAX_PERMILLE)
     ".." CLI_STR(CLI_MOTOR_DUTY_MAX_PERMILLE) " permille, ms 1.." CLI_STR(CLI_MOTOR_MS_MAX)
     ", then auto stop"},
    {"stop", 0, 0, cmd_stop, "stop both motors now (coast)"},
    {"enc", 0, 0, cmd_enc,
     "encoder total counts since power-up and rpm over " CLI_STR(CLI_ENC_WINDOW_MS) " ms"},
    {"bat", 0, 0, cmd_bat, "battery voltage (D157B divider VIN/11 on PC0)"},
    {"uart", 4, 4, cmd_uart, "uart loop <2|3> <bytes> <rounds>  CRC packet stress test (see T12)"},
    {"vlink", 0, 1, cmd_vlink, "vlink [on|off|reset]  MaixCAM2 link stats (USART2, see T12-B)"},
    {"reboot", 0, 1, cmd_reboot, "reboot [boot]  software reset; 'boot' enters system bootloader"},
    {"nrf", 0, NRF_CMD_MAX_ARGS, nrf_cmd,
     "nrf [on|off|reset|burst|arc|cfg|scan|listen|send|reg ...]  nRF link stats and bench tools (see README)"},
    {"i2c", 0, I2C_CMD_MAX_ARGS, i2c_cmd,
     "i2c [scan|lines <1|2> | xfer <1|2> <addr> <hex|-> <delay_ms> <rdlen>]  I2C stats and bench tools"},
    {"imu", 0, SENSOR_CMD_MAX_ARGS, sensor_cmd_imu, "imu [noise <n>]  BMI323 status, latest sample, noise stats (T13)"},
    {"tof", 0, SENSOR_CMD_MAX_ARGS, sensor_cmd_tof, "tof [noise <n> | probe <n> <ms>]  SEN0628 status, latest 8x8 frame, noise / latency stats (T13)"},
    {"param", 0, 3, sys_cmd_param, "param [set <id> <value> | save | load | defaults]  tunable parameters (W25Q16)"},
    {"wdg", 0, 1, sys_cmd_wdg, "wdg [test]  watchdog: task check-in ages, reset cause; 'test' forces an IWDG reset"},
    {"top", 0, 1, sys_cmd_top, "top [ms]  per-task CPU %, min free stack, heap, reset cause (T15)"},
    {"hwt", 0, 2, sensor_cmd_hwt, "hwt [detect | read <ms> | rate200 | cal start|stop | zero | loopback]  HWT101 (untested, T5)"},
    {"mode", 0, 0, cmd_mode, "mode  show debug/match mode (start with KEY0)"},
    {"dts", 0, 0, dts_cmd, "dts  latest right/left/rear range, age and errors"},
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
 * @brief motor <a|b> <duty> <ms>：让一个电机按给定占空比转 ms 毫秒，到时自动滑行停车（台架调试用）。
 * @param argc 固定为 4（cli_dispatch 已检查）
 * @param argv argv[1] 电机 "a" 或 "b"；argv[2] 占空比，单位 ‰，±CLI_MOTOR_DUTY_MAX_PERMILLE 以内；
 *             argv[3] 时长，单位 ms，1..CLI_MOTOR_MS_MAX
 * @return 参数合法返回 CLI_OK（命令立即返回，电机在后台转），否则打印用法并返回 CLI_ERR_HANDLER
 *
 * 在命令行任务里由 cli_dispatch 调用，不能在中断里调用；耗时 < 1 ms（不等电机转完）。
 *
 * 到时停车由 TIM6 时基中断完成（devices/motor.h motor_set_timed），本任务卡死也照样停。
 * 超范围的数值直接拒绝、不钳位：敲错的数字不应该被猜测执行。
 */
static cli_result_t cmd_motor(int argc, char *argv[])
{
    (void)argc;
    motor_id_t id;
    int32_t duty;
    int32_t ms;

    // 电机编号只接受小写 a / b，与 led 命令一样不接受含糊的写法
    bool id_ok = true;
    if (strcmp(argv[1], "a") == 0)
    {
        id = MOTOR_A;
    }
    else if (strcmp(argv[1], "b") == 0)
    {
        id = MOTOR_B;
    }
    else
    {
        id_ok = false;
    }
    // 占空比和时长都要整串是十进制整数并落在台架上限以内（protocol/cli.h cli_parse_i32）
    if (!id_ok ||
        !cli_parse_i32(argv[2], -CLI_MOTOR_DUTY_MAX_PERMILLE, CLI_MOTOR_DUTY_MAX_PERMILLE, &duty) ||
        !cli_parse_i32(argv[3], 1, CLI_MOTOR_MS_MAX, &ms))
    {
        log_printf("usage: motor <a|b> <duty %d..%d permille> <ms 1..%d>\r\n",
                   -CLI_MOTOR_DUTY_MAX_PERMILLE, CLI_MOTOR_DUTY_MAX_PERMILLE, CLI_MOTOR_MS_MAX);
        return CLI_ERR_HANDLER;
    }

    // 比赛模式已经开始（把关之后才切换的竞争情况）时驱动层会拒绝
    if (!motor_set_timed(id, duty, (uint32_t)ms))
    {
        log_printf("motor: rejected, match mode\r\n");
        return CLI_ERR_HANDLER;
    }
    log_printf("motor %s duty %" PRId32 " permille for %" PRId32 " ms\r\n", argv[1], duty, ms);
    return CLI_OK;
}

/**
 * @brief stop：两路电机立即滑行，并取消 motor 命令的定时。
 * @param argc 未用
 * @param argv 未用
 * @return CLI_OK
 *
 * 在命令行任务里由 cli_dispatch 调用，不能在中断里调用；新占空比在下一个 PWM 周期（≤ 100 µs）生效。
 */
static cli_result_t cmd_stop(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    motor_stop_all();
    log_printf("motors stopped (coast)\r\n");
    return CLI_OK;
}

/**
 * @brief 打印一个 0.1 rpm 单位的有符号转速，例如 −605 打印成 "-60.5"。
 * @param rpm_x10 转速 × 10，单位 0.1 rpm
 * @return 无；只在命令行任务里调用
 *
 * 不能直接用 rpm_x10 / 10 和 % 10：−5 会打印成 "0.-5"，所以先取符号再按绝对值拆整数和小数位。
 */
static void print_rpm_x10(int32_t rpm_x10)
{
    // 用无符号取负，INT32_MIN 取绝对值也不会溢出
    uint32_t mag = (rpm_x10 < 0) ? 0u - (uint32_t)rpm_x10 : (uint32_t)rpm_x10;
    log_printf("%s%" PRIu32 ".%" PRIu32 " rpm", (rpm_x10 < 0) ? "-" : "", mag / 10u, mag % 10u);
}

/**
 * @brief enc：打印两路编码器上电以来的累计计数，以及最近 CLI_ENC_WINDOW_MS（100 ms）的输出轴转速。
 * @param argc 未用
 * @param argv 未用
 * @return CLI_OK
 *
 * 做法：先把两路增量读一次（清掉上次以来的积累），记下 TIM2 时间；等一个时间窗再读一次，
 * 第二次的增量除以实测时间窗就是转速（每输出轴转 500 线 × 4 倍频 × 32 = 64000 计数，devices/encoder_calc.h）。
 * 两次增量都累加进累计计数，所以累计值覆盖上电以来的全部转动。
 * 在命令行任务里由 cli_dispatch 调用，不能在中断里调用；阻塞本任务一个时间窗（约 100 ms）。
 */
static cli_result_t cmd_enc(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    // 累计计数只在本函数里更新；encoder_read_delta 每个电机只允许一个使用者，目前就是这里
    static int32_t total[MOTOR_COUNT];
    static const char *const names[MOTOR_COUNT] = {"A", "B"};
    int32_t first[MOTOR_COUNT];
    int32_t window[MOTOR_COUNT];

    // 第 1 次读：拿到上次 enc 以来（包括期间 motor 命令转过）的全部增量，同时作为时间窗起点
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
    {
        first[i] = encoder_read_delta((motor_id_t)i);
    }
    uint32_t t0_us = time_us();

    // 等一个时间窗；osDelay 的实际长度有 ±1 个节拍的误差，所以下面用 TIM2 实测的时间窗算转速
    osDelay(CLI_ENC_WINDOW_MS);

    // 第 2 次读：这个时间窗内的增量
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
    {
        window[i] = encoder_read_delta((motor_id_t)i);
    }
    uint32_t window_us = time_us() - t0_us; // 无符号相减，跨 TIM2 回绕也正确

    // 逐路累加并打印；累计值用无符号加法，长时间运行回绕也不触发有符号溢出
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
    {
        total[i] = (int32_t)((uint32_t)total[i] + (uint32_t)first[i] + (uint32_t)window[i]);
        log_printf("%s: total %" PRId32 " counts, ", names[i], total[i]);
        print_rpm_x10(encoder_calc_rpm_x10(window[i], window_us));
        log_printf(" (%" PRId32 " counts in %" PRIu32 " us)\r\n", window[i], window_us);
    }
    return CLI_OK;
}

/**
 * @brief bat：测一次电池电压并打印（同时打印 ADC 原始值，方便和万用表对照标定）。
 * @param argc 未用
 * @param argv 未用
 * @return 成功返回 CLI_OK；ADC 出错返回 CLI_ERR_HANDLER
 *
 * 在命令行任务里由 cli_dispatch 调用，不能在中断里调用；阻塞约 0.2 ms（devices/battery.h）。
 */
static cli_result_t cmd_bat(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    battery_reading_t r;
    if (!battery_read(&r))
    {
        log_printf("battery: ADC read failed\r\n");
        return CLI_ERR_HANDLER;
    }
    // mV 拆成「伏 + 两位小数」打印：newlib-nano 默认不支持 %f
    log_printf("battery %" PRIu32 ".%02" PRIu32 " V (adc %" PRIu32 ")\r\n", r.mv / MV_PER_V,
               (r.mv % MV_PER_V) / 10u, r.adc_raw);
    return CLI_OK;
}

/**
 * @brief uart loop <port> <bytes> <rounds>：串口收发压力测试，结果打印成一行 key=value（电脑端脚本解析）。
 * @param argc 固定为 5（cli_dispatch 已检查）
 * @param argv argv[1] 必须是 "loop"；argv[2] 串口号 "2" 或 "3"；argv[3] 每包负载 1..200 字节；
 *             argv[4] 包数 1..UART_LOOP_MAX_ROUNDS
 * @return 参数合法返回 CLI_OK（零丢包与否看打印的统计），否则打印用法并返回 CLI_ERR_HANDLER
 *
 * 在命令行任务里由 cli_dispatch 调用，不能在中断里调用；阻塞到测试结束（USART2 100 万字节约 12 s）。
 * 测试协议、判定标准见 app/uart_loop.h 与 Docs/tests/measurement-guide.md T12（A 链路层）。
 */
static cli_result_t cmd_uart(int argc, char *argv[])
{
    (void)argc;
    int32_t port_no;
    int32_t bytes;
    int32_t rounds;
    if (strcmp(argv[1], "loop") != 0 ||
        !cli_parse_i32(argv[2], CLI_UART_LOOP_PORT_MIN, CLI_UART_LOOP_PORT_MAX, &port_no) ||
        !cli_parse_i32(argv[3], 1, LOOP_PKT_MAX_PAYLOAD, &bytes) ||
        !cli_parse_i32(argv[4], 1, UART_LOOP_MAX_ROUNDS, &rounds))
    {
        log_printf("usage: uart loop <2|3> <bytes 1..%u> <rounds 1..%u>\r\n",
                   (unsigned)LOOP_PKT_MAX_PAYLOAD, (unsigned)UART_LOOP_MAX_ROUNDS);
        return CLI_ERR_HANDLER;
    }

    // 命令里的串口号就是 USARTx 的 x；只开放 2（MaixCAM2 链路）和 3（PD8↔PD9 自环）
    uart_port_t port = (port_no == CLI_UART_LOOP_PORT_MIN) ? UART_PORT_2 : UART_PORT_3;
    // USART2 的流缓冲区只能有一个读者：vision_link 开着时拒绝，避免两边互相抢数据
    if (port == UART_PORT_2 && vision_link_is_enabled())
    {
        log_printf("uart loop 2: vision link owns USART2, run 'vlink off' first\r\n");
        return CLI_ERR_HANDLER;
    }
    uart_loop_report_t r;
    // USART3 的台架环回需临时独占，避免常驻 HWT 任务和测试程序抢读一个 DMA 接收流。
    if (port == UART_PORT_3 && !hwt101_loopback_begin())
    {
        log_printf("uart loop 3: USART3 unavailable or active (disconnect device before loopback)\r\n");
        return CLI_ERR_HANDLER;
    }
    bool ran = uart_loop_run(port, (uint32_t)bytes, (uint32_t)rounds, &r);
    if (port == UART_PORT_3)
    {
        hwt101_exclusive_end();
    }
    if (!ran)
    {
        log_printf("uart loop: port %" PRId32 " RX start failed\r\n", port_no);
        return CLI_ERR_HANDLER;
    }
    // 一行 key=value，Code/Tools/uart_loop.py 按名字解析，改名要同步改脚本。
    // rx_good = CRC 正确收到的字节；drv_rx = 驱动层 DMA 收到的全部字节（含坏包和垃圾）
    log_printf("uart loop done port=%" PRId32 " tx_pkts=%" PRIu32 " tx_fail=%" PRIu32
               " tx_bytes=%" PRIu32 " rx_pkts=%" PRIu32 " rx_good=%" PRIu32 "\r\n",
               port_no, r.tx_pkts, r.tx_fail, r.tx_bytes, r.rx.good_pkts, r.rx.good_bytes);
    log_printf("uart loop errs crc_err=%" PRIu32 " lost=%" PRIu32 " skipped=%" PRIu32
               " drv_rx=%" PRIu32 " dropped=%" PRIu32 " ore=%" PRIu32 " fe=%" PRIu32
               " ne=%" PRIu32 " ms=%" PRIu32 "\r\n",
               r.rx.crc_errors, r.rx.lost_pkts, r.rx.skipped_bytes, r.uart_delta.rx_bytes,
               r.uart_delta.dropped_bytes, r.uart_delta.err_ore, r.uart_delta.err_fe,
               r.uart_delta.err_ne, r.elapsed_ms);
    if (r.aborted)
    {
        log_printf("uart loop aborted: match mode started\r\n");
    }
    // 自环时发、收是同一条线：直接给出丢字节数（发出 − CRC 正确收到）和错误总数
    if (port == UART_PORT_3)
    {
        uint32_t errors = r.rx.crc_errors + r.uart_delta.err_ore + r.uart_delta.err_fe +
                          r.uart_delta.err_ne + r.tx_fail;
        log_printf("uart loop self lost_bytes=%" PRIu32 " errors=%" PRIu32 "\r\n",
                   r.tx_bytes - r.rx.good_bytes, errors);
    }
    return CLI_OK;
}

/**
 * @brief vlink [on|off|reset]：MaixCAM2 链路的统计；带参数时打开、关闭链路或清零统计。
 * @param argc 1 或 2（cli_dispatch 已检查）
 * @param argv argv[1] 可选："on"、"off"、"reset"
 * @return 参数合法返回 CLI_OK，否则打印用法并返回 CLI_ERR_HANDLER
 *
 * 统计打印成几行 key=value（Code/Tools/maix_sim.py 按名字解析，改名要同步改脚本）。
 * 在命令行任务里由 cli_dispatch 调用，不能在中断里调用。
 */
static cli_result_t cmd_vlink(int argc, char *argv[])
{
    // 带参数：先执行动作，再照常打印统计
    if (argc == 2)
    {
        if (strcmp(argv[1], "on") == 0)
        {
            vision_link_enable(true);
        }
        else if (strcmp(argv[1], "off") == 0)
        {
            vision_link_enable(false);
        }
        else if (strcmp(argv[1], "reset") == 0)
        {
            vision_link_reset_stats();
            // 清零在 vision_link 任务的下一轮循环里执行（约 2 ms），等它一下再打印
            osDelay(CLI_VLINK_RESET_WAIT_MS);
        }
        else
        {
            log_printf("usage: vlink [on|off|reset]\r\n");
            return CLI_ERR_HANDLER;
        }
    }

    vision_link_stats_t s;
    vision_link_get_stats(&s);
    log_printf("vlink state enabled=%d online=%d offline_events=%" PRIu32 "\r\n", (int)s.enabled,
               (int)s.online, s.offline_events);
    log_printf("vlink frames good=%" PRIu32 " crc_err=%" PRIu32 " ver_err=%" PRIu32 " lost=%" PRIu32
               " skipped=%" PRIu32 " unknown=%" PRIu32 " len_mismatch=%" PRIu32 "\r\n",
               s.frame.good_frames, s.frame.crc_errors, s.frame.ver_errors, s.frame.lost_frames,
               s.frame.skipped_bytes, s.unknown_ids, s.len_mismatch);
    // rx_by_type 的下标 = msg_id − STATUS（vision_link.h）
    log_printf("vlink rx status=%" PRIu32 " resp=%" PRIu32 " targets=%" PRIu32 " opponent=%" PRIu32
               " landmarks=%" PRIu32 " claw=%" PRIu32 "\r\n",
               s.rx_by_type[MAIX_MSG_STATUS - MAIX_MSG_STATUS],
               s.rx_by_type[MAIX_MSG_TIME_SYNC_RESP - MAIX_MSG_STATUS],
               s.rx_by_type[MAIX_MSG_TARGETS - MAIX_MSG_STATUS],
               s.rx_by_type[MAIX_MSG_OPPONENT - MAIX_MSG_STATUS],
               s.rx_by_type[MAIX_MSG_LANDMARKS - MAIX_MSG_STATUS],
               s.rx_by_type[MAIX_MSG_CLAW_CHECK - MAIX_MSG_STATUS]);
    log_printf("vlink tx frames=%" PRIu32 " fail=%" PRIu32 "\r\n", s.tx_frames, s.tx_fail);
    log_printf("vlink sync accepted=%" PRIu32 " rejected=%" PRIu32 " rtt_last=%" PRIu32
               " rtt_min=%" PRIu32 " rtt_avg=%" PRIu32 " rtt_max=%" PRIu32 " offset_valid=%d"
               " offset_us=%" PRId32 "\r\n",
               s.sync_accepted, s.sync_rejected, s.rtt_last_us, s.rtt_min_us, s.rtt_avg_us,
               s.rtt_max_us, (int)s.offset_valid, s.offset_us);
    return CLI_OK;
}

/**
 * @brief reboot [boot]：软件复位；带 boot 参数时进入系统存储器 Bootloader，供 Code/Tools/flash.py 免接 BOOT0 烧录。
 * @param argc 1 或 2（cli_dispatch 已检查）
 * @param argv argv[1] 可选，只接受 "boot"
 * @return 参数非法时返回 CLI_ERR_HANDLER；合法时不返回（芯片复位）
 *
 * 复位前先停电机（复位期间 TIM1 输出浮空，AT8236 下拉也会让电机滑行，这里显式停一次更明确），
 * 再等串口把提示发完。在命令行任务里由 cli_dispatch 调用，不能在中断里调用。
 */
static cli_result_t cmd_reboot(int argc, char *argv[])
{
    bool to_boot = false;
    if (argc == 2)
    {
        if (strcmp(argv[1], "boot") != 0)
        {
            log_printf("usage: reboot [boot]\r\n");
            return CLI_ERR_HANDLER;
        }
        to_boot = true;
    }

    motor_stop_all();
    // 提示里的 "bootloader" 是 flash.py 判断命令已被执行的依据，改文字时要同步改脚本
    log_printf(to_boot ? "rebooting into system bootloader\r\n" : "rebooting\r\n");
    osDelay(CLI_REBOOT_DRAIN_MS);
    if (to_boot)
    {
        sysboot_enter_bootloader();
    }
    sysboot_reset();
}

/**
 * @brief mode：只查询当前模式及比赛用时，不改变模式。
 * @param argc 固定为 1（cli_dispatch 已检查）
 * @param argv 命令名，无参数
 * @return CLI_OK
 *
 * 比赛模式下只放行不带参数的 mode（safety/match_lock.c 白名单），比赛模式本身只能由复位退出。
 * 在命令行任务里由 cli_dispatch 调用，不能在中断里调用。
 */
static cli_result_t cmd_mode(int argc, char *argv[])
{
    (void)argc;
    (void)argv;

    uint32_t elapsed_ms;
    if (safety_match_elapsed_ms(&elapsed_ms))
    {
        log_printf("mode=match elapsed_ms=%" PRIu32 "\r\n", elapsed_ms);
    }
    else
    {
        log_printf("mode=debug\r\n");
    }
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
    // 安全红线（AGENTS.md）：比赛模式（一键启动后）拒绝一切人工控制指令，只允许遥测和只读查询——赛题禁止遥控。
    // 把关在处理函数之前（safety_cli_gate → match_gate_cli 白名单，默认拒绝，电脑端测试 test_match_lock）
    cli_result_t res = cli_dispatch_gated(commands, command_count, line, safety_cli_gate, NULL);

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
        case CLI_ERR_DENIED:
            log_printf("denied: match mode accepts read-only commands only (reset to leave)\r\n");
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
    bool rx_ok = uart_rx_start(UART_PORT_1);

    // 第 2 步：启动信息。能看到这一行，就说明主控、时钟、USART1 TX DMA 和 FreeRTOS 调度都在工作
    log_printf("\r\n=== gongchuang-rescue firmware %s (built %s %s) ===\r\n", FW_VERSION, __DATE__,
               __TIME__);
    // 复位原因与看门狗复位次数（sysboot.h）：看门狗咬过一眼就能看出来
    int stalled = sysboot_wdg_note();
    log_printf("reset=%s iwdg_resets=%lu stalled=%s\r\n", sysboot_reset_cause(),
               (unsigned long)sysboot_iwdg_resets(), stalled >= 0 ? wdg_task_name(stalled) : "none");

    // 第 3 步：等过 nRF24L01+ 的上电复位时间，再自动自检一次
    osDelay(CLI_SELFTEST_DELAY_MS);
    // 参数从 W25Q16 读回（telemetry 任务等自检做完才配置射频，所以重发次数等参数在那之前就绪）
    log_printf("[params] %s\r\n", params_boot_load_once() ? "loaded from flash" : "no record in flash, using defaults");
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
        size_t n = uart_rx_read(UART_PORT_1, chunk, sizeof chunk, UINT32_MAX);
        line_asm_feed(&line_asm, chunk, n, on_line, NULL);
    }
}
