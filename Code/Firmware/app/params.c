/**
 * @file params.c
 * @brief 可调参数表的实现，接口说明见 params.h。
 *
 * Flash 布局：W25Q16 最后两个 4 KB 扇区，A = 0x1FE000、B = 0x1FF000（其余空间留给以后的标定数据和日志）。
 */
#include "params.h"

#include "cmsis_os.h"
#include "main.h"
#include "param_blob.h"
#include "telemetry.h"
#include "w25q16.h"

/** 两个参数扇区的地址：Flash 最后 8 KB */
#define PARAMS_SECTOR_A (W25Q16_SIZE - 2u * W25Q16_SECTOR)
#define PARAMS_SECTOR_B (W25Q16_SIZE - W25Q16_SECTOR)

/**
 * 参数定义（nrf-link.md §4）。只读项是链路常量，放进表里供 PARAM_GET 读取；
 * 速度环三项先保存，速度环接入固件（ctrl 任务）后由它读取；默认值见速度环仿真 tests/test_speed_sim.c。
 */
static const param_def_t defs[] = {
    {PARAM_TLM_PERIOD_MS, "tlm_period_ms", TELEMETRY_PERIOD_MS, TELEMETRY_PERIOD_MS, TELEMETRY_PERIOD_MS, false},
    {PARAM_NRF_CHANNEL, "nrf_channel", TELEMETRY_CHANNEL, TELEMETRY_CHANNEL, TELEMETRY_CHANNEL, false},
    {PARAM_NRF_PA_LEVEL, "nrf_pa_level", TELEMETRY_PA_LEVEL, TELEMETRY_PA_LEVEL, TELEMETRY_PA_LEVEL, false},
    {PARAM_NRF_RETRIES, "nrf_retries", TELEMETRY_DEFAULT_RETRIES, 0, 15, true},
    {PARAM_DIAG_VERSION, "diag_version", 4, 4, 4, false}, // nrf-link.md §3.1：v0.4 的能力编号
    {PARAM_WHEELS_VERSION, "wheels_version", 1, 1, 1, false}, // 只有实现双轮及匹配心跳的固件才宣告版本 1。
    // 速度环默认增益来自仿真（tests/test_speed_sim.c）：kp 10 ‰/rpm、ki 160 ‰/(rpm·s)、kff 1/0.355 ‰/rpm
    {PARAM_SPD_KP, "spd_kp_x1000", 10000, 0, 1000000, true},
    {PARAM_SPD_KI, "spd_ki_x1000", 160000, 0, 1000000, true},
    {PARAM_SPD_KFF, "spd_kff_x1000", 2817, 0, 1000000, true},
};
#define PARAMS_N (sizeof defs / sizeof defs[0])

/** 当前值（与 defs 一一对应）；32 位读写原子，读不加锁 */
static volatile int32_t values[PARAMS_N];
/** 改值、读写 Flash 的互斥锁 */
static osMutexId_t lock;
static const osMutexAttr_t lock_attr = {.name = "params", .attr_bits = osMutexPrioInherit};
/** 最近一次读到 / 写入的记录序号和扇区（-1 = 没有） */
static uint32_t store_seq;
static int store_sector = -1;

/**
 * @brief 按编号找下标。
 * @param id 编号
 * @return 下标；没有返回 -1
 */
static int index_of(uint16_t id)
{
    for (int i = 0; i < (int)PARAMS_N; i++)
    {
        if (defs[i].id == id)
        {
            return i;
        }
    }
    return -1;
}

/**
 * @brief 全部填默认值（不加锁，调用方负责互斥）。
 */
static void fill_defaults(void)
{
    for (uint32_t i = 0; i < PARAMS_N; i++)
    {
        values[i] = defs[i].def;
    }
}

/**
 * @brief 让「立即生效」的参数按当前值生效（load / defaults 整表改值之后调用）。
 *
 * 目前只有重发次数：交给 telemetry 任务重配射频（比赛模式下它会拒绝，比赛中本来也不改参数）。
 */
static void apply_live(void)
{
    int32_t v = 0;
    if (params_get(PARAM_NRF_RETRIES, &v))
    {
        (void)telemetry_set_retries((uint8_t)v);
    }
}

void params_init(void)
{
    lock = osMutexNew(&lock_attr);
    if (lock == NULL)
    {
        Error_Handler();
    }
    // 调度器还没启动，不拿锁；射频也还没配置，不用 apply_live（telemetry 配置时直接读参数）
    fill_defaults();
}

void params_reset_defaults(void)
{
    osMutexAcquire(lock, osWaitForever);
    fill_defaults();
    osMutexRelease(lock);
    apply_live();
}

/**
 * @brief 读一个扇区里的记录。
 * @param addr 扇区地址
 * @param e    输出参数
 * @param n    输出个数
 * @param seq  输出序号
 * @return 合法返回 true
 */
static bool read_sector(uint32_t addr, param_entry_t *e, size_t *n, uint32_t *seq)
{
    static uint8_t buf[PARAM_BLOB_MAX_LEN]; // 静态：只在持锁时用
    return w25q16_read(addr, buf, sizeof buf) && param_blob_decode(buf, sizeof buf, e, n, seq);
}

bool params_load(void)
{
    static param_entry_t ea[PARAM_BLOB_MAX];
    static param_entry_t eb[PARAM_BLOB_MAX];
    size_t na = 0;
    size_t nb = 0;
    uint32_t sa = 0;
    uint32_t sb = 0;

    osMutexAcquire(lock, osWaitForever);
    // 两个扇区都读，选合法且序号新的
    bool a_ok = read_sector(PARAMS_SECTOR_A, ea, &na, &sa);
    bool b_ok = read_sector(PARAMS_SECTOR_B, eb, &nb, &sb);
    int pick = param_blob_pick(a_ok, sa, b_ok, sb);
    if (pick >= 0)
    {
        const param_entry_t *e = (pick == 0) ? ea : eb;
        size_t n = (pick == 0) ? na : nb;
        // 只接受表里有、可写、在范围内的值（固件升级删了参数或改了范围时，旧值不会越界）
        for (size_t k = 0; k < n; k++)
        {
            int i = index_of(e[k].id);
            if (i >= 0 && defs[i].writable && e[k].value >= defs[i].min && e[k].value <= defs[i].max)
            {
                values[i] = e[k].value;
            }
        }
        store_seq = (pick == 0) ? sa : sb;
        store_sector = pick;
    }
    osMutexRelease(lock);
    apply_live();
    return pick >= 0;
}

bool params_save(void)
{
    static param_entry_t e[PARAM_BLOB_MAX];
    static uint8_t buf[PARAM_BLOB_MAX_LEN];
    static uint8_t back[PARAM_BLOB_MAX_LEN];

    osMutexAcquire(lock, osWaitForever);
    // 只存可写参数（只读的是固件常量，存了也不会用）
    size_t n = 0;
    for (uint32_t i = 0; i < PARAMS_N && n < PARAM_BLOB_MAX; i++)
    {
        if (defs[i].writable)
        {
            e[n].id = defs[i].id;
            e[n].value = values[i];
            n++;
        }
    }
    // 写到不是当前最新记录的那个扇区，序号 +1；擦 → 写 → 读回逐字节比较
    uint32_t seq = store_seq + 1u;
    int target = (store_sector == 0) ? 1 : 0;
    uint32_t addr = (target == 0) ? PARAMS_SECTOR_A : PARAMS_SECTOR_B;
    size_t len = param_blob_encode(e, n, seq, buf, sizeof buf);
    bool ok = len > 0u && w25q16_erase_sector(addr) && w25q16_program(addr, buf, len) &&
              w25q16_read(addr, back, len);
    for (size_t i = 0; ok && i < len; i++)
    {
        ok = back[i] == buf[i];
    }
    if (ok)
    {
        store_seq = seq;
        store_sector = target;
    }
    osMutexRelease(lock);
    return ok;
}

bool params_get(uint16_t id, int32_t *value)
{
    int i = index_of(id);
    if (i < 0)
    {
        return false;
    }
    *value = values[i];
    return true;
}

params_result_t params_set(uint16_t id, int32_t value)
{
    int i = index_of(id);
    if (i < 0)
    {
        return PARAMS_UNKNOWN;
    }
    if (!defs[i].writable)
    {
        return PARAMS_READ_ONLY;
    }
    if (value < defs[i].min || value > defs[i].max)
    {
        return PARAMS_OUT_OF_RANGE;
    }
    osMutexAcquire(lock, osWaitForever);
    values[i] = value;
    osMutexRelease(lock);
    // 立即生效的参数：重发次数交给 telemetry 任务重配射频
    if (id == PARAM_NRF_RETRIES)
    {
        (void)telemetry_set_retries((uint8_t)value);
    }
    return PARAMS_OK;
}

const param_def_t *params_table(uint32_t *n)
{
    *n = PARAMS_N;
    return defs;
}

void params_store_info(uint32_t *seq, int *sector)
{
    *seq = store_seq;
    *sector = store_sector;
}
