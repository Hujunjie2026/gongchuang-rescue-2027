/**
 * @file params.h
 * @brief 可调参数表：内存里的当前值、范围检查、保存到 W25Q16 / 上电读回。模块前缀 params_。
 *
 * 依据：Docs/protocols/nrf-link.md §4（参数编号表）；存储格式 protocol/param_blob.h（两个 4 KB 扇区轮流写，
 * 掉电最多丢最后一次保存）；驱动 devices/w25q16.h。
 *
 * 用法：
 *   - 上电恢复独立于手动 load：即使 KEY0 已启动，也会在自检前尝试一次；
 *   - params_get() 任意任务随时读；params_set() 改内存里的值（范围检查，只读参数拒绝），立即生效；
 *   - params_save() 才写 Flash（擦除 45–400 ms），由命令行 `param save` 触发。
 * 比赛模式下：PARAM_SET 在 nRF 把关处就被丢弃，命令行 `param` 只放行不带参数的查看。
 */
#ifndef PARAMS_H
#define PARAMS_H

#include <stdbool.h>
#include <stdint.h>

/** 参数编号（nrf-link.md §4） */
#define PARAM_TLM_PERIOD_MS 0x0001u /**< 遥测周期 ms（只读） */
#define PARAM_NRF_CHANNEL 0x0002u   /**< nRF 频道（只读） */
#define PARAM_NRF_PA_LEVEL 0x0003u  /**< GT-24 芯片功率档（只读） */
#define PARAM_NRF_RETRIES 0x0004u   /**< 车端自动重发次数 0..15（可写，立即生效） */
#define PARAM_DIAG_VERSION 0x00F0u  /**< 无线诊断版本（只读；旧固件对该编号应答 UNKNOWN） */
#define PARAM_WHEELS_VERSION 0x00F1u /**< 双轮台架接口版本，1 = 独立双轮、总期限和心跳停车。 */
#define PARAM_SPD_KP 0x0101u        /**< 速度环比例增益 ×1000（可写；速度环接入前只保存） */
#define PARAM_SPD_KI 0x0102u        /**< 速度环积分增益 ×1000（可写） */
#define PARAM_SPD_KFF 0x0103u       /**< 速度环前馈增益 ×1000（可写） */

/** params_set 的结果；除本地比赛锁标记外，数值与 PARAM_VALUE.status 一致。 */
typedef enum
{
    PARAMS_OK = 0,           /**< 已生效 */
    PARAMS_UNKNOWN = 1,      /**< 没有这个编号 */
    PARAMS_READ_ONLY = 2,    /**< 只读 */
    PARAMS_OUT_OF_RANGE = 4, /**< 超出范围，没改 */
    PARAMS_MATCH_LOCKED,     /**< 仅内部表示比赛锁拒绝；无线静默丢弃，不编码到应答。 */
} params_result_t;

/** 一个参数的定义（打印用） */
typedef struct
{
    uint16_t id;      /**< 编号 */
    const char *name; /**< 名字 */
    int32_t def;      /**< 默认值 */
    int32_t min;      /**< 最小值 */
    int32_t max;      /**< 最大值 */
    bool writable;    /**< 可写 */
} param_def_t;

/**
 * @brief 创建锁、填默认值。在 app_start() 里（osKernelStart 之前）调用一次；失败进 Error_Handler。
 */
void params_init(void);

/**
 * @brief 从 Flash 读回参数（两个扇区里合法且最新的那份；Flash 里没有的编号保持默认值，范围外的值丢弃）。
 * @return 合法记录已应用返回 true；没有记录、读失败或进入比赛模式返回 false，保留原值。
 *
 * 读约 400 字节 SPI，几 ms。只能在任务里调用。
 */
bool params_load(void);

/**
 * @brief 把当前值写进 Flash（写到不是最新记录的那个扇区：擦除 → 编程 → 读回比较）。
 * @return 成功返回 true
 *
 * 阻塞 45–400 ms（扇区擦除）；只能在任务里调用，调用方若被看门狗监视，时限要 > 400 ms（命令行任务不受监视）。
 */
bool params_save(void);

/** @brief 路线取得电机占用后、首次驱动前等待先前受理的参数擦写结束。只允许任务调用。 */
void params_wait_store_idle(void);

/**
 * @brief 恢复全部默认值（只改内存，要永久生效再 params_save）；重发次数等立即生效的参数随之生效。
 * @return 已恢复返回 true；进入比赛模式后保留原值，返回 false。
 *
 * 只能在任务里调用（拿锁）。
 */
bool params_reset_defaults(void);

/**
 * @brief 读一个参数。
 * @param id    编号
 * @param value 输出
 * @return 有这个编号返回 true
 *
 * 任意任务可调（32 位读是原子的）。
 */
bool params_get(uint16_t id, int32_t *value);

/**
 * @brief 改一个参数（只改内存，立即生效；永久保存要 params_save）。
 * @param id    编号
 * @param value 新值
 * @return 见 params_result_t
 *
 * 遥测任务按已提交的重发次数配置射频。任意任务可调，不能在中断里调用。
 */
params_result_t params_set(uint16_t id, int32_t value);

/**
 * @brief 参数定义表。
 * @param n 输出个数
 * @return 表首地址（静态）
 */
const param_def_t *params_table(uint32_t *n);

/**
 * @brief 上次 params_load / params_save 的记录序号与扇区（命令行打印用）。
 * @param seq    输出序号（没有记录为 0）
 * @param sector 输出 0 = A、1 = B、-1 = 没有记录
 */
void params_store_info(uint32_t *seq, int *sector);

#endif /* PARAMS_H */
