/** @file run_archive_cmd.c @brief 有线维护单轮原始字节流。持久事务语义见 app/run_store.h。 */
#include "run_archive_cmd.h"
#include "tf_archive.h"
#include "route_test.h"
#include "route_runner.h"
#include "log.h"
#include <inttypes.h>
#include <string.h>

_Static_assert(2u * ARCHIVE_CHUNK + 48u <= LOG_LINE_MAX, "EXPORT reply must fit one log line");

/** @brief 从介质复算三窗 FNV-1a/32；首、中、尾各最多 96 B。仅作为人工误删防护，不作鉴权。 */
static bool check_content(archive_request_t *req)
{
    uint8_t n = req->size < ARCHIVE_CHUNK ? (uint8_t)req->size : ARCHIVE_CHUNK;
    uint64_t span = req->size - n;
    uint64_t offsets[] = {0, span / 2, span};
    uint32_t hash = UINT32_C(2166136261); /* FNV-1a 标准 offset basis 和 32 位素数。 */
    for (unsigned i = 0; i < 3; ++i)
    {
        if (!run_store_read(req->id, offsets[i], req->data, n))
            return false;
        for (unsigned j = 0; j < n; ++j)
            hash = (hash ^ req->data[j]) * UINT32_C(16777619);
    }
    return hash == req->content_check;
}

void run_archive_service(archive_request_t *req)
{
    // KEY0 锁存后停车也可归档；在介质所有者处检查，防止排队期间路线已启动。
    if (route_runner_active())
    {
        req->error = "BUSY";
        return;
    }
    req->error = NULL;
    req->info = run_store_info();
    switch (req->op)
    {
    case ARCHIVE_STATUS:
        (void)run_store_refresh(); /* 可能换卡，仅在 STATUS/COMMIT 探测，不在每个读块时重挂载。 */
        req->info = run_store_info();
        req->tf_state = tf_archive_media_state();
        return;
    case ARCHIVE_EXPORT:
        // 长度转换前检查范围；轮号、READY 和跨物理槽边界由存储层检查。
        if (req->medium != req->info.medium || !req->count || req->count > ARCHIVE_CHUNK ||
            !run_store_read(req->id, req->offset, req->data, (uint8_t)req->count))
            req->error = "READ";
        return;
    case ARCHIVE_COMMIT:
        (void)run_store_refresh();
        req->info = run_store_info();
        // 已删除的回包可以丢失，重放只读旧回执，不对被另一介质遮挡的轮调用删除。
        if (run_store_was_deleted_from((uint8_t)req->medium, req->id, req->size, req->crc))
            return;
        if (req->info.state != RUN_STORE_READY || req->info.medium != req->medium ||
            req->info.id != req->id || req->info.size != req->size || req->info.crc != req->crc ||
            !check_content(req))
            req->error = "VERIFY";
        else if (!run_store_delete_from((uint8_t)req->medium, req->id, req->size, req->crc))
            req->error = "COMMIT";
        else
        {
            // 删除完成后使路线状态机从新 EMPTY 头恢复，以便受理下一轮。
            route_runner_init();
            run_store_info_t saved = run_store_info();
            if (saved.state != RUN_STORE_EMPTY && saved.state != RUN_STORE_READY)
                req->error = "RECOVERY";
        }
        return;
    default:
        req->error = "OP";
    }
}

/** @brief 解析严格八位十六进制无符号字段，覆盖完整 uint32；纯计算，失败返回 false。 */
static bool read_word(const char *s, uint32_t *out)
{
    uint8_t bytes[4];
    size_t n;
    if (!cli_parse_hex(s, bytes, sizeof bytes, &n) || n != sizeof bytes)
        return false;
    // 命令行按高位在前显示，独立于 MCU 的内存字节序。
    *out = ((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) |
           ((uint32_t)bytes[2] << 8) | bytes[3];
    return true;
}

/** @brief 将 16 个十六进制字符读为 uint64，避免 newlib-nano 的长整型格式化限制。 */
static bool read_wide(const char *s, uint64_t *out)
{
    uint8_t b[8];
    size_t n;
    if (!cli_parse_hex(s, b, sizeof b, &n) || n != sizeof b)
        return false;
    *out = 0;
    for (size_t i = 0; i < n; ++i)
        *out = (*out << 8) | b[i];
    return true;
}

cli_result_t run_archive_cmd(int argc, char *argv[])
{
    archive_request_t req = {0};
    uint32_t tag;
    if (argc < 3 || !read_word(argv[2], &tag))
    {
        log_printf("archive: expected an eight-digit hex tag\r\n");
        return CLI_ERR_HANDLER;
    }
    // tag 隔离重连及重复请求；COMMIT 没有省略轮号或使用当前槽的简写。
    if (argc == 3 && strcmp(argv[1], "STATUS") == 0)
        req.op = ARCHIVE_STATUS;
    else if (argc == 7 && strcmp(argv[1], "EXPORT") == 0 && read_word(argv[3], &req.id) &&
             read_wide(argv[4], &req.offset) && read_word(argv[5], &req.count) &&
             read_word(argv[6], &req.medium) && (req.medium == RUN_MEDIA_NOR || req.medium == RUN_MEDIA_TF))
        req.op = ARCHIVE_EXPORT;
    else if (argc == 8 && strcmp(argv[1], "COMMIT") == 0 && read_word(argv[3], &req.id) &&
             read_wide(argv[4], &req.size) && read_word(argv[5], &req.crc) &&
             read_word(argv[6], &req.medium) && (req.medium == RUN_MEDIA_NOR || req.medium == RUN_MEDIA_TF) &&
             read_word(argv[7], &req.content_check))
        req.op = ARCHIVE_COMMIT;
    else
        req.error = "ARGS";

    if (!req.error && !route_test_maintenance(&req))
        req.error = "BUSY";
    if (req.error)
    {
        log_printf("ARC %08" PRIx32 " ERR %s\r\n", tag, req.error);
        return CLI_ERR_HANDLER;
    }
    if (req.op == ARCHIVE_STATUS)
        log_printf("ARC %08" PRIx32 " STATUS %u %08" PRIx32 " %08" PRIx32 "%08" PRIx32 " %08" PRIx32 " %u %02x %02x %02x\r\n",
                   tag, (unsigned)req.info.state, req.info.id, (uint32_t)(req.info.size >> 32),
                   (uint32_t)req.info.size, req.info.crc, (unsigned)req.info.partial,
                   (unsigned)req.info.flags, (unsigned)req.info.medium, (unsigned)req.tf_state);
    else if (req.op == ARCHIVE_EXPORT)
    {
        static const char digits[] = "0123456789abcdef";
        char hex[2u * ARCHIVE_CHUNK + 1u];
        // 单次发布整行，防止其他日志插在一块有效载荷内。
        for (uint32_t i = 0; i < req.count; ++i)
        {
            hex[2u*i] = digits[req.data[i] >> 4];
            hex[2u*i+1u] = digits[req.data[i] & 15u];
        }
        hex[2u*req.count] = '\0';
        log_printf("ARC %08" PRIx32 " EXPORT %08" PRIx32 " %08" PRIx32 "%08" PRIx32 " %s\r\n",
                   tag, req.id, (uint32_t)(req.offset >> 32), (uint32_t)req.offset, hex);
    }
    else
        log_printf("ARC %08" PRIx32 " COMMIT %08" PRIx32 " %08" PRIx32 "%08" PRIx32 " %08" PRIx32 " %08" PRIx32 "\r\n",
                   tag, req.id, (uint32_t)(req.size >> 32), (uint32_t)req.size, req.crc, req.medium);
    return CLI_OK;
}
