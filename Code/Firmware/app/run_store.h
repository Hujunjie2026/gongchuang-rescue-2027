/** @file run_store.h
 * @brief 单轮原始样本存储，旧 W25Q16 低 512 KiB 只供恢复与已验证删除。新轮写可移动 TF。
 * 全部接口仅由一个服务任务同步调用，不可重入，不能在 ISR 内调用。
 */
#ifndef RUN_STORE_H
#define RUN_STORE_H

#include <stdbool.h>
#include <stdint.h>

#define RUN_STORE_RECORD_SIZE 64u
#define RUN_STORE_BLOCK_SIZE 248u /* 原始事件档案，每页一块；见 sample_log.h。 */

typedef enum {
    RUN_STORE_EMPTY = 0, RUN_STORE_WRITING = 1, RUN_STORE_READY = 2, RUN_STORE_FAULT = 3
} run_store_state_t;

/** END/STATUS 截断原因位。介质彻底掉电且无标记时，仅能确定未封轮。 */
enum {
    RUN_END_EARLY = 1u, RUN_END_FULL = 2u, RUN_END_BACKPRESSURE = 4u,
    RUN_END_RECOVERED = 8u, RUN_END_STOP = 16u, RUN_END_IO = 32u
};
enum { RUN_MEDIA_NONE = 0, RUN_MEDIA_NOR = 1, RUN_MEDIA_TF = 2 };
typedef struct {
    run_store_state_t state;
    uint32_t id;
    uint64_t size;
    uint32_t crc; /* size 为有效载荷字节数，crc 为原始字节流的 zlib CRC32。 */
    bool partial;          /* 主动中止或重启后从已提交前缀恢复。 */
    uint8_t flags;         /* RUN_END_*；0 表示完整。 */
    uint8_t medium;        /* RUN_MEDIA_*，删除凭据明确绑定介质。 */
} run_store_info_t;

/** 档案详情：time_flags 位0..3分别表示四个时间有效，UTC 为 Unix 微秒。 */
typedef struct {
    run_store_info_t info;
    uint64_t start_us, end_us, start_utc_us, end_utc_us;
    uint8_t time_flags;
} run_store_desc_t;

enum { RUN_LIST_ERROR = -1, RUN_LIST_END = 0, RUN_LIST_ITEM = 1, RUN_LIST_SKIP = 2 };
/** @brief 枚举下一项；cursor=0 起步。ITEM/SKIP 均须回传 next_cursor 继续；
 * SKIP 仅报告坏项轮号，不提供可读档案详情。ERROR 时不能推进游标。 */
int run_store_next(uint32_t cursor, uint32_t *next_cursor, run_store_desc_t *out);
/** @brief 查询指定轮的封存元数据；medium=0 自动匹配。返回 1 命中、0 未找到、-1 同号歧义。 */
int run_store_describe(uint8_t medium, uint32_t id, run_store_desc_t *out);
/** @brief 从指定介质指定 READY 轮读 n(0..255) 字节；停车服务任务串行调用。 */
bool run_store_read_from(uint8_t medium, uint32_t id, uint64_t offset, uint8_t *out, uint8_t n);

/** @brief 上电、任务启动后调用；恢复待取轮或继续已确认的物理删除。未知分区返回 false。 */
bool run_store_init(void);
/** @brief 空闲时重新发现 TF 档案，保留旧 NOR 的优先归档次序。 */
bool run_store_refresh(void);
/** @brief TF 写任务结束全部 I/O 后，路线任务刷新只读档案快照。 */
void run_store_tf_closed(void);
/** @brief 返回介质与备份域的最高已用轮号。路线任务读取。 */
uint32_t run_store_watermark(void);
/** @brief 同步记住已受理或已取消的轮号（uint32，0 只恢复水位）。任务或任务临界区调用，无介质 I/O、无等待。 */
void run_store_note_id(uint32_t id);
/** @brief 已在本轮静止阶段选定的 TF 开轮；绝不回落到 NOR。 */
bool run_store_begin_samples(uint32_t id);
#ifdef RUN_STORE_LEGACY_FIXTURE
/* 仅主机测试用于生成历史固件数据；量产镜像不编译 NOR 开轮/写样本/封轮。 */
bool run_store_begin(uint32_t id);
bool run_store_append(const uint8_t *data, uint16_t n);
bool run_store_finish(bool partial);
#endif
/** @brief 从 READY 轮 id 的字节偏移 offset 读出 n=0..255 B，可跨记录，越界返回 false。 */
bool run_store_read(uint32_t id, uint64_t offset, uint8_t *out, uint8_t n);
/** @brief 上层持久保存后用完整三元组确认；先落删除意图，再擦除并检查，可能耗时数秒。 */
bool run_store_delete(uint32_t id, uint64_t size, uint32_t crc);
/** @brief 指定原件介质后按完整回执提交；允许丢回包后的同介质幂等重试。 */
bool run_store_delete_from(uint8_t medium, uint32_t id, uint64_t size, uint32_t crc);
/** @brief 只读核对指定介质的删除回执；另一个 READY 轮可以同时存在，不执行删除。 */
bool run_store_was_deleted_from(uint8_t medium, uint32_t id, uint64_t size, uint32_t crc);
/** @brief 返回当前轮快照；未初始化、介质或 I/O 异常为 FAULT，重新 init 可重试恢复。 */
run_store_info_t run_store_info(void);

#endif
