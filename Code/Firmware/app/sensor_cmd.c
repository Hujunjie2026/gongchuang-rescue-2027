/**
 * @file sensor_cmd.c
 * @brief 命令行 `imu`、`tof` 的实现，接口说明见 sensor_cmd.h。
 *
 * noise 的做法：命令行任务每 1 ms 看一次最新数据的序号，序号变了就把这个样本喂给 Welford 累加器
 * （estimation/run_stats.h）。命令行优先级最低，偶尔漏掉一个样本不影响统计，只是多等一会儿。
 */
#include "sensor_cmd.h"
#include "sample_log.h"

#include <inttypes.h>
#include <string.h>

#include "cmsis_os.h"
#include "log.h"
#include "run_stats.h"
#include "hwt101.h"
#include "sen0628.h"
#include "sensors.h"
#include "time_us.h"

/** imu noise 样本数范围：10 个太少算不出像样的标准差，10000 个 = 100 s 已经够长 */
#define IMU_NOISE_MIN 10
#define IMU_NOISE_MAX 10000
/** tof noise 帧数范围：1000 帧 ≈ 66 s */
#define TOF_NOISE_MIN 5
#define TOF_NOISE_MAX 1000
/** 等新样本的轮询间隔（ms） */
#define NOISE_POLL_MS 1u
/** 多久等不到新样本就放弃（ms）：传感器掉线时不让命令行一直卡住 */
#define NOISE_STALL_MS 1000u
/** 8×8 表的边长 */
#define TOF_SIDE 8u

/**
 * @brief 打印统计行。
 * @param name 传感器名
 * @param s    统计
 */
static void print_stats(const char *name, const sensor_stats_t *s)
{
    log_printf("%s state=%s samples=%" PRIu32 " errors=%" PRIu32 " dups=%" PRIu32 " init_tries=%" PRIu32
               " onlines=%" PRIu32 " read_us=%" PRIu32 " read_us_max=%" PRIu32 "\r\n",
               name, sensor_state_str(s->state), s->samples, s->errors, s->dups, s->init_tries, s->onlines,
               s->read_us, s->read_us_max);
}

/**
 * @brief imu noise：取 n 个新样本，打印 6 个轴的均值 / 标准差 / 范围。
 * @param n 样本数
 * @return CLI_OK；等不到样本 CLI_ERR_HANDLER
 */
static cli_result_t imu_noise(uint32_t n)
{
    static const char *const axis[6] = {"ax_mg", "ay_mg", "az_mg", "gx_mdps", "gy_mdps", "gz_mdps"};
    run_stats_t st[6];
    imu_sample_t s;
    for (int i = 0; i < 6; i++)
    {
        run_stats_init(&st[i]);
    }
    (void)imu_get(&s);
    uint32_t last_seq = s.seq;
    uint32_t got = 0;
    uint32_t missed = 0;
    uint32_t stall = 0;
    // 每个新序号收一次；序号跳了说明漏了几个，记下来
    while (got < n)
    {
        osDelay(NOISE_POLL_MS);
        (void)imu_get(&s);
        if (s.seq == last_seq)
        {
            stall += NOISE_POLL_MS;
            if (stall >= NOISE_STALL_MS)
            {
                log_printf("imu noise: no new sample for %u ms (offline?)\r\n", (unsigned)NOISE_STALL_MS);
                return CLI_ERR_HANDLER;
            }
            continue;
        }
        missed += s.seq - last_seq - 1u;
        last_seq = s.seq;
        stall = 0;
        for (int i = 0; i < 3; i++)
        {
            run_stats_add(&st[i], (float)s.acc_mg[i]);
            run_stats_add(&st[3 + i], (float)s.gyr_mdps[i]);
        }
        got++;
    }
    // 一个轴一行；均值取整，标准差保留 1 位小数（printf 不开浮点，按 ×10 整数打印）
    log_printf("imu noise n=%" PRIu32 " missed=%" PRIu32 "\r\n", got, missed);
    for (int i = 0; i < 6; i++)
    {
        float m = st[i].mean;
        int32_t mean = (int32_t)(m >= 0.0f ? m + 0.5f : m - 0.5f);
        int32_t std10 = (int32_t)(run_stats_std(&st[i]) * 10.0f + 0.5f);
        log_printf("%-8s mean=%" PRId32 " std=%" PRId32 ".%" PRId32 " min=%" PRId32 " max=%" PRId32 "\r\n", axis[i],
                   mean, std10 / 10, std10 % 10, (int32_t)st[i].min, (int32_t)st[i].max);
    }
    return CLI_OK;
}

cli_result_t sensor_cmd_imu(int argc, char *argv[])
{
    // 不带参数：状态 + 最新样本
    if (argc == 1)
    {
        sensor_stats_t st;
        imu_sample_t s;
        imu_get_stats(&st);
        print_stats("imu", &st);
        if (imu_get(&s))
        {
            log_printf("imu seq=%" PRIu32 " acc_mg=%" PRId32 ",%" PRId32 ",%" PRId32 " gyr_mdps=%" PRId32
                       ",%" PRId32 ",%" PRId32 "\r\n",
                       s.seq, s.acc_mg[0], s.acc_mg[1], s.acc_mg[2], s.gyr_mdps[0], s.gyr_mdps[1],
                       s.gyr_mdps[2]);
        }
        return CLI_OK;
    }
    // noise <n>
    int32_t n;
    if (argc == 3 && strcmp(argv[1], "noise") == 0 && cli_parse_i32(argv[2], IMU_NOISE_MIN, IMU_NOISE_MAX, &n))
    {
        return imu_noise((uint32_t)n);
    }
    log_printf("usage: imu [noise <%d..%d>]\r\n", IMU_NOISE_MIN, IMU_NOISE_MAX);
    return CLI_ERR_HANDLER;
}

/**
 * @brief 打印一个 8×8 表（每格一个整数）。
 * @param title 表名
 * @param v     64 个值，行优先
 */
static void print_grid(const char *title, const int32_t v[SEN0628_ZONES_8X8])
{
    log_printf("%s\r\n", title);
    // 一行 8 个，一次 log_printf 打出，避免被别的输出插在中间
    for (uint32_t r = 0; r < TOF_SIDE; r++)
    {
        const int32_t *p = &v[r * TOF_SIDE];
        log_printf("  %5" PRId32 " %5" PRId32 " %5" PRId32 " %5" PRId32 " %5" PRId32 " %5" PRId32 " %5" PRId32
                   " %5" PRId32 "\r\n",
                   p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]);
    }
}

/**
 * @brief 对 64 个数就地插入排序后取中位数（偶数个取中间两个的平均）。
 * @param v 64 个值，会被打乱
 * @return 中位数
 */
static int32_t median64(int32_t v[SEN0628_ZONES_8X8])
{
    // 64 个数插入排序约 2000 次比较，命令行里可以接受
    for (uint32_t i = 1; i < SEN0628_ZONES_8X8; i++)
    {
        int32_t x = v[i];
        uint32_t j = i;
        while (j > 0u && v[j - 1u] > x)
        {
            v[j] = v[j - 1u];
            j--;
        }
        v[j] = x;
    }
    return (v[SEN0628_ZONES_8X8 / 2u - 1u] + v[SEN0628_ZONES_8X8 / 2u]) / 2;
}

/**
 * @brief tof noise：取 n 个新帧，打印每个测点的标准差和均值。
 * @param n 帧数
 * @return CLI_OK；等不到帧 CLI_ERR_HANDLER
 */
static cli_result_t tof_noise(uint32_t n)
{
    // 64 个累加器约 1.3 KB，加上帧缓冲，放静态区省命令行任务的栈（只有命令行任务调用，不需要重入）
    static run_stats_t st[SEN0628_ZONES_8X8];
    static tof_frame_t f;
    static int32_t grid[SEN0628_ZONES_8X8];
    for (uint32_t i = 0; i < SEN0628_ZONES_8X8; i++)
    {
        run_stats_init(&st[i]);
    }
    (void)tof_get(&f);
    uint32_t last_seq = f.seq;
    uint32_t got = 0;
    uint32_t missed = 0;
    uint32_t stall = 0;
    // 每个新帧收一次
    while (got < n)
    {
        osDelay(NOISE_POLL_MS);
        (void)tof_get(&f);
        if (f.seq == last_seq)
        {
            stall += NOISE_POLL_MS;
            if (stall >= NOISE_STALL_MS)
            {
                log_printf("tof noise: no new frame for %u ms (offline?)\r\n", (unsigned)NOISE_STALL_MS);
                return CLI_ERR_HANDLER;
            }
            continue;
        }
        missed += f.seq - last_seq - 1u;
        last_seq = f.seq;
        stall = 0;
        for (uint32_t i = 0; i < SEN0628_ZONES_8X8; i++)
        {
            run_stats_add(&st[i], (float)f.mm[i]);
        }
        got++;
    }
    log_printf("tof noise n=%" PRIu32 " missed=%" PRIu32 "\r\n", got, missed);
    // 标准差表（0.1 mm），再算中位数和最大值
    int32_t std_max = 0;
    for (uint32_t i = 0; i < SEN0628_ZONES_8X8; i++)
    {
        grid[i] = (int32_t)(run_stats_std(&st[i]) * 10.0f + 0.5f);
        if (grid[i] > std_max)
        {
            std_max = grid[i];
        }
    }
    print_grid("std (0.1 mm):", grid);
    int32_t std_med = median64(grid);
    // 均值表（mm）
    for (uint32_t i = 0; i < SEN0628_ZONES_8X8; i++)
    {
        grid[i] = (int32_t)(st[i].mean + 0.5f);
    }
    print_grid("mean (mm):", grid);
    log_printf("tof std_median=%" PRId32 ".%" PRId32 " mm std_max=%" PRId32 ".%" PRId32 " mm\r\n", std_med / 10,
               std_med % 10, std_max / 10, std_max % 10);
    return CLI_OK;
}

/** probe 的参数范围 */
#define TOF_PROBE_N_MAX 2000
#define TOF_PROBE_PERIOD_MAX 1000
/** SEN0628 无测距结果时报的值（mm）：实测超出量程的测点读到 4000（T13-C） */
#define TOF_INVALID_MM 4000u
/** 延迟分档上限（ms）：<5、<20、<70、<150、<300、<600、≥600 */
static const uint32_t probe_edges_ms[] = {5, 20, 70, 150, 300, 600};
#define PROBE_BINS (sizeof probe_edges_ms / sizeof probe_edges_ms[0] + 1u)

/**
 * @brief tof probe：独占 I²C2 连续读，统计延迟、内容变化和无效点。
 * @param n         次数
 * @param period_ms 两次请求开始之间的间隔（ms），0 = 一读完就读下一次
 * @return CLI_OK；暂停失败返回 CLI_ERR_HANDLER
 */
static cli_result_t tof_probe(uint32_t n, uint32_t period_ms)
{
    static uint16_t mm[SEN0628_ZONES_8X8];
    static uint16_t prev[SEN0628_ZONES_8X8];
    uint32_t bins[PROBE_BINS] = {0};
    uint32_t fails = 0;
    uint32_t changed = 0;
    uint32_t invalid = 0;
    uint32_t ok = 0;
    uint32_t max_us = 0;
    if (!tof_pause(true))
    {
        (void)tof_pause(false);
        log_printf("tof probe: tof task did not pause\r\n");
        return CLI_ERR_HANDLER;
    }
    uint32_t t_start = time_us();
    uint32_t next = osKernelGetTickCount();
    // 逐次请求：记延迟分档；内容和上一帧不同才算新帧；无效点按 4000 / 0 计
    for (uint32_t i = 0; i < n; i++)
    {
        uint32_t t0 = time_us();
        i2c_bus_result_t r = sen0628_read_8x8(mm);
        uint32_t us = time_us() - t0;
        if (r != I2C_BUS_OK)
        {
            fails++;
        }
        else
        {
            // 独占探测期间常驻任务暂停，这里是本帧唯一的成功采集点。
            sample_log_capture(SAMPLE_TOF, t0 + us, mm, sizeof mm);
            ok++;
            max_us = us > max_us ? us : max_us;
            uint32_t b = 0;
            while (b < PROBE_BINS - 1u && us >= probe_edges_ms[b] * 1000u)
            {
                b++;
            }
            bins[b]++;
            bool diff = (ok == 1u);
            for (uint32_t z = 0; z < SEN0628_ZONES_8X8; z++)
            {
                diff = diff || mm[z] != prev[z];
                invalid += (mm[z] == TOF_INVALID_MM || mm[z] == 0u) ? 1u : 0u;
                prev[z] = mm[z];
            }
            changed += diff ? 1u : 0u;
        }
        next += period_ms;
        int32_t wait = (int32_t)(next - osKernelGetTickCount());
        if (wait > 0)
        {
            osDelay((uint32_t)wait);
        }
        else
        {
            next = osKernelGetTickCount();
        }
    }
    uint32_t elapsed_ms = (time_us() - t_start) / 1000u;
    (void)tof_pause(false);
    log_printf("tof probe n=%" PRIu32 " period_ms=%" PRIu32 " ok=%" PRIu32 " fail=%" PRIu32 " elapsed_ms=%" PRIu32
               " max_ms=%" PRIu32 "\r\n",
               n, period_ms, ok, fails, elapsed_ms, max_us / 1000u);
    log_printf("tof latency_ms <5:%" PRIu32 " <20:%" PRIu32 " <70:%" PRIu32 " <150:%" PRIu32 " <300:%" PRIu32
               " <600:%" PRIu32 " >=600:%" PRIu32 "\r\n",
               bins[0], bins[1], bins[2], bins[3], bins[4], bins[5], bins[6]);
    // 新帧率 = 内容变化的帧 / 用时；无效点比例按千分比打印
    uint32_t inv_pm = ok ? (uint32_t)((uint64_t)invalid * 1000u / ((uint64_t)ok * SEN0628_ZONES_8X8)) : 0u;
    log_printf("tof changed_frames=%" PRIu32 " new_fps_x10=%" PRIu32 " invalid_permille=%" PRIu32 "\r\n", changed,
               elapsed_ms ? changed * 10000u / elapsed_ms : 0u, inv_pm);
    return CLI_OK;
}

cli_result_t sensor_cmd_tof(int argc, char *argv[])
{
    // 不带参数：状态 + 最新一帧
    if (argc == 1)
    {
        static tof_frame_t f; // 136 字节，放静态区；只有命令行任务调用
        static int32_t grid[SEN0628_ZONES_8X8];
        sensor_stats_t st;
        tof_get_stats(&st);
        print_stats("tof", &st);
        if (tof_get(&f))
        {
            for (uint32_t i = 0; i < SEN0628_ZONES_8X8; i++)
            {
                grid[i] = f.mm[i];
            }
            log_printf("tof seq=%" PRIu32 "\r\n", f.seq);
            print_grid("mm:", grid);
        }
        return CLI_OK;
    }
    // noise <n>
    int32_t n;
    if (argc == 3 && strcmp(argv[1], "noise") == 0 && cli_parse_i32(argv[2], TOF_NOISE_MIN, TOF_NOISE_MAX, &n))
    {
        return tof_noise((uint32_t)n);
    }
    // probe <n> <period_ms>
    int32_t period = 0;
    if (argc == 4 && strcmp(argv[1], "probe") == 0 && cli_parse_i32(argv[2], 1, TOF_PROBE_N_MAX, &n) &&
        cli_parse_i32(argv[3], 0, TOF_PROBE_PERIOD_MAX, &period))
    {
        return tof_probe((uint32_t)n, (uint32_t)period);
    }
    log_printf("usage: tof [noise <%d..%d> | probe <n 1..%d> <period_ms 0..%d>]\r\n", TOF_NOISE_MIN, TOF_NOISE_MAX,
               TOF_PROBE_N_MAX, TOF_PROBE_PERIOD_MAX);
    return CLI_ERR_HANDLER;
}

/** hwt read 的时长上限（ms） */
#define HWT_READ_MS_MAX 10000

/** @brief 执行一条已取得所需 USART3 权限的命令；argc、argv 来自 CLI；仅 CLI 任务调用。 */
static cli_result_t hwt_command(int argc, char *argv[])
{
    // 不带参数：解析统计
    if (argc == 1)
    {
        hwt101_stats_t s = hwt101_stats();
        log_printf("hwt frames=%" PRIu32 " bad_sum=%" PRIu32 " skipped=%" PRIu32 "\r\n", s.frames, s.bad_sum, s.skipped);
        return CLI_OK;
    }
    // detect：两个波特率都试
    if (argc == 2 && strcmp(argv[1], "detect") == 0)
    {
        uint32_t baud = 0;
        bool ok = hwt101_detect_baud(&baud);
        log_printf("hwt detect %s baud=%" PRIu32 "\r\n", ok ? "ok" : "no frames at 115200 or 9600", baud);
        return ok ? CLI_OK : CLI_ERR_HANDLER;
    }
    // read <ms>：收一段时间，打印帧率和最新值
    int32_t ms = 0;
    if (argc == 3 && strcmp(argv[1], "read") == 0 && cli_parse_i32(argv[2], 1, HWT_READ_MS_MAX, &ms))
    {
        hwt101_gyro_t g = {0};
        hwt101_angle_t a = {0};
        bool gyro_seen, angle_seen;
        uint32_t n = hwt101_poll((uint32_t)ms, &g, &a, &gyro_seen, &angle_seen);
        // 缺任一种样本时明确报出哪类实际收到，避免用零冒充未收到的物理测量值。
        if (!gyro_seen || !angle_seen)
        {
            log_printf("hwt read frames=%" PRIu32 " fps_x10=%" PRIu32 " gyro_seen=%u angle_seen=%u (incomplete)\r\n",
                       n, n * 10000u / (uint32_t)ms, (unsigned)gyro_seen, (unsigned)angle_seen);
            return CLI_OK;
        }
        int32_t wz = hwt101_gyro_mdps(g.wz);
        int32_t yaw = hwt101_angle_cdeg(a.yaw);
        log_printf("hwt read frames=%" PRIu32 " fps_x10=%" PRIu32 " wz_mdps=%" PRId32 " raw_wz_mdps=%" PRId32
                   " yaw_cdeg=%" PRId32 " version=0x%04X\r\n",
                   n, n * 10000u / (uint32_t)ms, wz, hwt101_gyro_mdps(g.raw_wz), yaw, a.version);
        return CLI_OK;
    }
    // 配置类：都要求调试模式（命令行白名单已拦截比赛模式）
    if (argc == 2 && strcmp(argv[1], "rate200") == 0)
    {
        bool ok = hwt101_config_200hz();
        log_printf("hwt rate200 %s (run 'hwt detect' and 'hwt read 1000' to verify)\r\n", ok ? "sent" : "FAILED");
        return ok ? CLI_OK : CLI_ERR_HANDLER;
    }
    if (argc == 3 && strcmp(argv[1], "cal") == 0 && (strcmp(argv[2], "start") == 0 || strcmp(argv[2], "stop") == 0))
    {
        bool start = strcmp(argv[2], "start") == 0;
        bool ok = hwt101_gyro_cal(start);
        log_printf("hwt cal %s %s\r\n", argv[2], ok ? "sent" : "FAILED");
        return ok ? CLI_OK : CLI_ERR_HANDLER;
    }
    if (argc == 2 && strcmp(argv[1], "zero") == 0)
    {
        bool ok = hwt101_zero_yaw();
        log_printf("hwt zero %s\r\n", ok ? "sent" : "FAILED");
        return ok ? CLI_OK : CLI_ERR_HANDLER;
    }
    if (argc == 2 && strcmp(argv[1], "loopback") == 0)
    {
        uint32_t a = 0;
        uint32_t b = 0;
        bool ok = hwt101_loopback_test(&a, &b);
        log_printf("hwt loopback %s: 115200 %" PRIu32 "/6, 9600 %" PRIu32 "/6 (needs PD8-PD9 jumper)\r\n",
                   ok ? "PASS" : "FAIL", a, b);
        return ok ? CLI_OK : CLI_ERR_HANDLER;
    }
    log_printf("usage: hwt [detect | read <ms> | rate200 | cal start|stop | zero | loopback]\r\n");
    return CLI_ERR_HANDLER;
}

cli_result_t sensor_cmd_hwt(int argc, char *argv[])
{
    // 读取和统计通过共享采集快照完成；即使 CLI 读 10 秒，无线仍持续更新。
    if (argc == 1 || (argc >= 2 && strcmp(argv[1], "read") == 0))
    {
        return hwt_command(argc, argv);
    }
    // 探测会改主控波特率、自检会注入合成帧，直至操作结束都禁止当作无线测量值。
    bool loop = argc == 2 && strcmp(argv[1], "loopback") == 0;
    if (!(loop ? hwt101_loopback_begin() : hwt101_exclusive_begin()))
    {
        log_printf("hwt: USART3 unavailable or active (disconnect device before loopback)\r\n");
        return CLI_ERR_HANDLER;
    }
    cli_result_t result = hwt_command(argc, argv);
    hwt101_exclusive_end();
    return result;
}
