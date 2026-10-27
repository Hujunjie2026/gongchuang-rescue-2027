/**
 * @file sensor_cmd.c
 * @brief 命令行 `imu`、`tof` 的实现，接口说明见 sensor_cmd.h。
 *
 * noise 的做法：命令行任务每 1 ms 看一次最新数据的序号，序号变了就把这个样本喂给 Welford 累加器
 * （estimation/run_stats.h）。命令行优先级最低，偶尔漏掉一个样本不影响统计，只是多等一会儿。
 */
#include "sensor_cmd.h"

#include <inttypes.h>
#include <string.h>

#include "cmsis_os.h"
#include "log.h"
#include "run_stats.h"
#include "sensors.h"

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
    log_printf("usage: tof [noise <%d..%d>]\r\n", TOF_NOISE_MIN, TOF_NOISE_MAX);
    return CLI_ERR_HANDLER;
}
