/** @file tf_archive.h @brief T7 FAT32 多轮档案。调用者串行交接介质，所有接口仅限任务上下文。
 * 普通读卡器打开 GCARCH1：八位十六进制目录即轮号（0000002A 为第 42 轮）。
 * 每轮 RUN.MF 是独立清单，00000000.SEG 起按段号顺序存放带所有权头和校验的原始块。
 * 根 STATE.BIN 记录当前事务和已用轮号水位。旧版 GCARCH01 只有根记录，时间未知。
 * PC 读新格式时，清单魔数 GCRUN002，根槽魔数 GCARCH02。分别读两个 512 B 槽：
 * 校验偏移 40、100 处的 LE CRC32（各自覆盖此前 40、100 B），序号偏移 8；
 * 槽号须等于序号最低位，用模 2^32 的新旧序选择最新有效槽。所有数值均为小端。
 * 偏移 12/16/20/24/28 是 u32 阶段、轮号、段数、逻辑流 CRC32、RUN_END_*；
 * 偏移 32 是 u64 逻辑字节数。阶段 1/2/3/4 对应 EMPTY/OPEN/READY/DELETE。
 * 偏移 64 是 u32 有效位，68/76/84/92 是 u64 开始单调、结束单调、开始 UTC、结束 UTC 微秒。
 * 根槽对同轮优先；OPEN 仅是同步检查点，须验证剩余帧才能确定掉电前缀。DELETE 已提交回收。
 */
#ifndef TF_ARCHIVE_H
#define TF_ARCHIVE_H
#include "run_store.h"

enum {
    TF_START_MONO = 1u, TF_END_MONO = 2u, TF_START_UTC = 4u, TF_END_UTC = 8u
};

/** 单轮采集描述。monotonic 为开机后微秒；UTC 为 Unix 微秒。time_flags 分别标记有效端点。
 * 掉电恢复时不会用重启时刻补写结束时间；旧档案保留原始长度和流 CRC。 */
typedef run_store_desc_t tf_archive_desc_t;

/** @brief 按非零轮号读取已挂载卡的描述；空闲任务调用，不改变选中轮次。 */
bool tf_archive_describe(uint32_t id, tf_archive_desc_t *out);
/** @brief 从 cursor=0 顺序枚举。返回 RUN_LIST_*；SKIP 表示已识别的清单损坏，
 * out->info.id 和 next_cursor 有效，读盘失败返回 ERROR。目录变更后从头枚举。 */
int tf_archive_next(uint32_t cursor, uint32_t *next_cursor, tf_archive_desc_t *out);
/** @brief 当前挂载卡曾分配的最大轮号，删除任意旧轮都不会降低这个水位。 */
uint32_t tf_archive_watermark(void);

/** @brief 重新挂载 0: 并恢复目录；调用前必须停止写者。不认领未知格式，不格式化。 */
bool tf_archive_init(void);
/** @brief 以高于本卡水位的非零轮号开轮；先确保之前的档案可独立读取。 */
bool tf_archive_begin(uint32_t id);
/** @brief 写入一个 248 B 原始块；失败后保留可核验前缀，不能继续追加。 */
bool tf_archive_append(const uint8_t block[RUN_STORE_BLOCK_SIZE]);
/** @brief 持久记录 RUN_END_* 截断原因，仅由写任务调用。 */
bool tf_archive_mark_cut(uint8_t flag);
/** @brief 同步数据并封存有效前缀；flags 为 RUN_END_* 组合。 */
bool tf_archive_finish(uint8_t flags);
/** @brief 用本次上电停止接收样本的单调微秒数封轮；写者独占，排队写入的耗时不计入时长。 */
bool tf_archive_finish_at(uint8_t flags, uint64_t end_mono_us);
/** @brief 读取 READY 轮任意字节区间；offset 单位 B，n 为 0..255 B。 */
bool tf_archive_read(uint32_t id, uint64_t offset, uint8_t *out, uint8_t n);
/** @brief 按完整三元组提交删除意图、回收所属分段；断电可续做。 */
bool tf_archive_delete(uint32_t id, uint64_t size, uint32_t crc);
/** @brief 只读核对根目录持久化的最近一次删除回执，不打开或删除数据文件。 */
bool tf_archive_was_deleted(uint32_t id, uint64_t size, uint32_t crc);
/** @brief 返回当前状态和 64 位逻辑字节数。 */
run_store_info_t tf_archive_info(void);
/** @brief 返回本轮已知 RUN_END_* 标志。 */
uint8_t tf_archive_cut_flags(void);
/** @brief 返回最近介质结果，编码见 sample_log.h 的 sample_media_state_t。 */
uint8_t tf_archive_media_state(void);
#endif
