/** @file run_archive_cmd.h @brief USART1 单轮归档命令，介质及删除事务见 run_store.h。 */
#ifndef RUN_ARCHIVE_CMD_H
#define RUN_ARCHIVE_CMD_H

#include "cli.h"
#include "run_store.h"

/* 每块按十六进制打印：96 B 加上标识、偏移后仍可在一次 log_printf 中发送。 */
#define ARCHIVE_CHUNK 96u
typedef enum { ARCHIVE_STATUS, ARCHIVE_EXPORT, ARCHIVE_COMMIT } archive_op_t;

typedef struct archive_request {
    archive_op_t op;
    uint32_t id, crc, medium, count; /* count 为每笔 EXPORT 的 1..ARCHIVE_CHUNK 字节数。 */
    uint64_t offset, size; /* FAT32 分段拼接后的全轮逻辑字节数。 */
    uint32_t content_check; /* 已落盘原件首、中、尾三窗的 FNV-1a；STATUS 不披露。 */
    run_store_info_t info;
    uint8_t tf_state; /* STATUS 时的 TF 探测结果，见 sample_log.h。 */
    uint8_t data[ARCHIVE_CHUNK];
    const char *error; /* 静态字符串；NULL 表示成功。 */
} archive_request_t;

/** @brief 唯一路线任务执行一次邮箱事务。req 在返回前有效；COMMIT 可耗时数十秒。 */
void run_archive_service(archive_request_t *req);
/** @brief 有线 CLI 处理 STATUS/EXPORT/COMMIT，argc 含命令名。偏移和总长度为 16 位十六进制，
 * 其余请求字段为 8 位。COMMIT 复算内容窗口；整文件刷盘、复读及格式验收由可信 PC 客户端负责。
 */
cli_result_t run_archive_cmd(int argc, char *argv[]);
#endif
