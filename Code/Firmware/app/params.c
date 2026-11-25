/**
 * @file params.c
 * @brief 可调参数表的实现，接口说明见 params.h。
 *
 * Flash 布局：W25Q16 最后两个 4 KB 扇区，A = 0x1FE000、B = 0x1FF000（其余空间留给以后的标定数据和日志）。
 */
#include "params.h"
#include "motor.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "main.h"
#include "param_blob.h"
#include "params_boot.h"
#include "safety_task.h"
#include "task.h"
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
/** 仅上电初始化置位；内部恢复第一次拿到参数锁时消费（包括读失败）。 */
static bool boot_load_pending;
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

void params_init(void)
{
    lock = osMutexNew(&lock_attr);
    if (lock == NULL)
    {
        Error_Handler();
    }
    // 调度器还没启动，不拿锁；telemetry 配置时直接读参数。
    boot_load_pending = true;
    fill_defaults();
}

bool params_reset_defaults(void)
{
    osMutexAcquire(lock, osWaitForever);
    // 持互斥锁不能阻止 safety 抢占；将判定和整表 RAM 提交放在同一短临界区。
    taskENTER_CRITICAL();
    bool allowed = safety_mode() == MODE_DEBUG;
    if (allowed)
    {
        fill_defaults();
    }
    taskEXIT_CRITICAL();
    osMutexRelease(lock);
    return allowed;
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

/** @brief 从双扇区恢复参数，启动任务和手动命令共用解码，但只有一次上电恢复可跨比赛锁。
 * @param boot true 为内部上电恢复，false 为手动加载。
 * @return 已应用合法记录返回 true。仅任务上下文可调用；参数互斥锁串行化整个事务。
 */
static bool load_record(bool boot)
{
    static param_entry_t ea[PARAM_BLOB_MAX];
    static param_entry_t eb[PARAM_BLOB_MAX];
    size_t na = 0;
    size_t nb = 0;
    uint32_t sa = 0;
    uint32_t sb = 0;

    osMutexAcquire(lock, osWaitForever);
    // 手动调用既不能消费上电机会，也不能借尚未恢复之机绕过比赛锁。
    if (boot ? !boot_load_pending : safety_mode() != MODE_DEBUG)
    {
        osMutexRelease(lock);
        return false;
    }
    if (boot)
    {
        boot_load_pending = false;
    }
    // 两个扇区都读，选合法且序号新的
    bool a_ok = read_sector(PARAMS_SECTOR_A, ea, &na, &sa);
    bool b_ok = read_sector(PARAMS_SECTOR_B, eb, &nb, &sb);
    int pick = param_blob_pick(a_ok, sa, b_ok, sb);
    // SPI 读可能跨过启动点；只在 RAM 合并期间暂停任务切换，不屏蔽中断、不执行 I/O。
    vTaskSuspendAll();
    bool apply = pick >= 0 && (boot || safety_mode() == MODE_DEBUG);
    if (apply)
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
    (void)xTaskResumeAll();
    osMutexRelease(lock);
    return apply;
}

bool params_load(void)
{
    return load_record(false);
}

bool params_boot_load_once(void)
{
    return load_record(true);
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
    // 写前再查比赛锁；已受理的双扇区事务正常收尾，不为擦写 Flash 延迟 KEY0。
    bool ok = len > 0u && safety_mode() == MODE_DEBUG && !motor_route_owned() && w25q16_erase_sector(addr) &&
              w25q16_program(addr, buf, len) && w25q16_read(addr, back, len);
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

void params_wait_store_idle(void)
{
    // save 自受理至擦写及读回结束持同一把锁；之后的 save 会看到已领取的路线电机。
    osMutexAcquire(lock, osWaitForever);
    osMutexRelease(lock);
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
    // 等锁期间可能按下并松开 KEY0；最终判定与写 RAM 不能被 safety 任务分隔。
    taskENTER_CRITICAL();
    bool allowed = safety_mode() == MODE_DEBUG;
    if (allowed)
    {
        values[i] = value;
    }
    taskEXIT_CRITICAL();
    osMutexRelease(lock);
    return allowed ? PARAMS_OK : PARAMS_MATCH_LOCKED;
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
