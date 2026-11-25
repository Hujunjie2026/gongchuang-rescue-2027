/** @file tf_archive.h @brief T7 FAT32 单轮档案。调用者串行交接介质，所有接口仅限任务上下文。 */
#ifndef TF_ARCHIVE_H
#define TF_ARCHIVE_H
#include "run_store.h"

enum {
    TF_START_MONO = 1u, TF_END_MONO = 2u, TF_START_UTC = 4u, TF_END_UTC = 8u
};

/** 单轮采集描述。monotonic 为开机后微秒；UTC 为 Unix 微秒。time_flags 分别标记有效端点。
 * 掉电恢复时不会用重启时刻补写结束时间；旧档案保留原始长度和流 CRC。 */
typedef struct {
    run_store_info_t info;
    uint64_t start_us, end_us, start_utc_us, end_utc_us;
    uint8_t time_flags;
} tf_archive_desc_t;

/** @brief 按非零轮号读取已挂载卡的描述；空闲任务调用，不改变选中轮次。 */
bool tf_archive_describe(uint32_t id, tf_archive_desc_t *out);

/** @brief 重新挂载 0: 并恢复目录；调用前必须停止写者。不认领未知格式，不格式化。 */
bool tf_archive_init(void);
/** @brief 在空槽上开始非零递增轮号；已有归档或不可写时失败。 */
bool tf_archive_begin(uint32_t id);
/** @brief 写入一个 248 B 原始块；失败后保留可核验前缀，不能继续追加。 */
bool tf_archive_append(const uint8_t block[RUN_STORE_BLOCK_SIZE]);
/** @brief 持久记录 RUN_END_* 截断原因，仅由写任务调用。 */
bool tf_archive_mark_cut(uint8_t flag);
/** @brief 同步数据并封存有效前缀；flags 为 RUN_END_* 组合。 */
bool tf_archive_finish(uint8_t flags);
/** @brief 读取 READY 轮任意字节区间；offset 单位 B，n 为 0..255 B。 */
bool tf_archive_read(uint32_t id, uint64_t offset, uint8_t *out, uint8_t n);
/** @brief 按完整三元组提交删除意图、回收所属分段；断电可续做。 */
bool tf_archive_delete(uint32_t id, uint64_t size, uint32_t crc);
/** @brief 只读核对最近一次挂载的 EMPTY 回执，不打开或删除数据文件。 */
bool tf_archive_was_deleted(uint32_t id, uint64_t size, uint32_t crc);
/** @brief 返回当前状态和 64 位逻辑字节数。 */
run_store_info_t tf_archive_info(void);
/** @brief 返回本轮已知 RUN_END_* 标志。 */
uint8_t tf_archive_cut_flags(void);
/** @brief 返回最近介质结果，编码见 sample_log.h 的 sample_media_state_t。 */
uint8_t tf_archive_media_state(void);
#endif
