/** @file run_archive_cmd.h @brief USART1 多轮归档命令，介质及删除事务见 run_store.h。 */
#ifndef RUN_ARCHIVE_CMD_H
#define RUN_ARCHIVE_CMD_H

#include "cli.h"
#include "run_store.h"

/* 每块按十六进制打印：96 B 加上标识、偏移后仍可在一次 log_printf 中发送。 */
#define ARCHIVE_CHUNK 96u
typedef enum { ARCHIVE_STATUS, ARCHIVE_EXPORT, ARCHIVE_COMMIT, ARCHIVE_NEXT, ARCHIVE_INFO } archive_op_t;

typedef struct archive_request {
    archive_op_t op;
    uint32_t id, crc, medium, count; /* count 为每笔 EXPORT 的 1..ARCHIVE_CHUNK 字节数。 */
    uint64_t offset, size; /* FAT32 分段拼接后的全轮逻辑字节数。 */
    uint32_t content_check; /* 已落盘原件首、中、尾三窗的 FNV-1a；STATUS 不披露。 */
    uint32_t cursor;
    int list_result; /* NEXT 的 RUN_LIST_* 返回值。 */
    run_store_desc_t desc;
    run_store_info_t info;
    uint8_t tf_state; /* STATUS 时的 TF 探测结果，见 sample_log.h。 */
    uint8_t data[ARCHIVE_CHUNK];
    const char *error; /* 静态字符串；NULL 表示成功。 */
} archive_request_t;

/** @brief 唯一路线任务执行一次邮箱事务。req 在返回前有效；COMMIT 可耗时数十秒。 */
void run_archive_service(archive_request_t *req);
/* 有线查询文本；数值后缀为十六进制字符数，游标0从头开始。
 * archive NEXT tag8 cursor8 -> ARC tag8 NEXT next_cursor8 fields 或 ARC tag8 END
 * 损坏的 TF 清单返回 ARC tag8 SKIP next_cursor8 id8；I/O 故障仍返回 ARC tag8 ERR LIST。
 * archive INFO tag8 id8 [medium8] -> ARC tag8 INFO fields；同号不指定介质回 ERR AMBIGUOUS。
 * fields = id8 medium2 size16 crc8 flags2 time_flags2 start_us16 end_us16 start_utc_us16 end_utc_us16
 * 四个微秒字段按顺序由 time_flags 位0..3标记有效。UTC 为 Unix 时间；无效时数值为0。
 * STATUS/NEXT/INFO/EXPORT/COMMIT 在运行时回 ERR BUSY；仅显式 COMMIT 接受删除凭据。
 * 独立校时命令 archive CLOCK tag8 utc_high8 utc_low8 运行时可用，详见 archive_clock.h。
 */
/** @brief 有线 CLI 处理 STATUS/EXPORT/COMMIT，argc 含命令名。偏移和总长度为 16 位十六进制，
 * 其余请求字段为 8 位。COMMIT 复算内容窗口；整文件刷盘、复读及格式验收由可信 PC 客户端负责。
 */
cli_result_t run_archive_cmd(int argc, char *argv[]);
#endif
