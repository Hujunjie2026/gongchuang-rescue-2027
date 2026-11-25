/** @file run_archive_cmd.c @brief 有线查询多轮目录，按介质和轮号导出或显式删除。持久事务语义见 app/run_store.h。 */
#include "run_archive_cmd.h"
#include "archive_clock.h"
#include "tf_archive.h"
#include "route_test.h"
#include "route_runner.h"
#include "log.h"
#include <inttypes.h>
#include <stdio.h>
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
        if (!run_store_read_from((uint8_t)req->medium, req->id, offsets[i], req->data, n))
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
    switch (req->op)
    {
    case ARCHIVE_STATUS:
        (void)run_store_refresh(); /* 可能换卡，停车头查询重探，连续读块不重挂载。 */
        req->info = run_store_info();
        req->tf_state = tf_archive_media_state();
        return;
    case ARCHIVE_NEXT:
        // 只在新枚举时重探卡，后续页沿用同一目录游标。
        if (!req->cursor)
            (void)run_store_refresh();
        req->list_result = run_store_next(req->cursor, &req->cursor, &req->desc);
        if (req->list_result == RUN_LIST_ERROR)
            req->error = "LIST";
        return;
    case ARCHIVE_INFO:
        {
            (void)run_store_refresh();
            int found = run_store_describe((uint8_t)req->medium, req->id, &req->desc);
            if (found != 1)
                req->error = found < 0 ? "AMBIGUOUS" : "NOT_FOUND";
        }
        return;
    case ARCHIVE_EXPORT:
        // 不依赖 STATUS 的默认选择；后端须验证该介质内指定轮的逻辑边界。
        if (!req->count || req->count > ARCHIVE_CHUNK ||
            !run_store_read_from((uint8_t)req->medium, req->id, req->offset, req->data, (uint8_t)req->count))
            req->error = "READ";
        return;
    case ARCHIVE_COMMIT:
        (void)run_store_refresh();
        // 先查当前指定原件。只有它不存在时才接受同介质的持久删除回执。
        if (run_store_describe((uint8_t)req->medium, req->id, &req->desc) != 1)
        {
            if (!run_store_was_deleted_from((uint8_t)req->medium, req->id, req->size, req->crc))
                req->error = "VERIFY";
            return;
        }
        if (req->desc.info.state != RUN_STORE_READY || req->desc.info.size != req->size ||
            req->desc.info.crc != req->crc || !check_content(req))
            req->error = "VERIFY";
        else if (!run_store_delete_from((uint8_t)req->medium, req->id, req->size, req->crc))
            req->error = "COMMIT";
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

/** @brief 校验显式介质字段；0 留给 INFO 未提供介质的自动查找。 */
static bool read_medium(const char *s, uint32_t *out)
{
    return read_word(s, out) && (*out == RUN_MEDIA_NOR || *out == RUN_MEDIA_TF);
}

/* newlib-nano 支持 32 位整型格式化；高低字各输出 8 位。 */
#define WIDE_HEX "%08" PRIx32 "%08" PRIx32
#define WIDE_WORDS(x) (uint32_t)((x) >> 32), (uint32_t)(x)

/** @brief 用一次日志提交完整详情，避免其他任务日志混入时间字段。 */
static void print_desc(uint32_t tag, const archive_request_t *req)
{
    const run_store_desc_t *d = &req->desc;
    char prefix[14] = "INFO";
    if (req->op == ARCHIVE_NEXT)
        snprintf(prefix, sizeof prefix, "NEXT %08" PRIx32, req->cursor);
    log_printf("ARC %08" PRIx32 " %s %08" PRIx32 " %02x " WIDE_HEX " %08" PRIx32
               " %02x %02x " WIDE_HEX " " WIDE_HEX " " WIDE_HEX " " WIDE_HEX "\r\n",
               tag, prefix, d->info.id, (unsigned)d->info.medium, WIDE_WORDS(d->info.size),
               d->info.crc, (unsigned)d->info.flags, (unsigned)d->time_flags,
               WIDE_WORDS(d->start_us), WIDE_WORDS(d->end_us), WIDE_WORDS(d->start_utc_us),
               WIDE_WORDS(d->end_utc_us));
}

cli_result_t run_archive_cmd(int argc, char *argv[])
{
    // 校时由独立的时钟模块处理；任务运行时也可同步。
    if (argc >= 2 && strcmp(argv[1], "CLOCK") == 0)
        return archive_clock_cmd(argc, argv);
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
    else if (argc == 4 && (strcmp(argv[1], "NEXT") == 0 || strcmp(argv[1], "next") == 0) &&
             read_word(argv[3], &req.cursor))
        req.op = ARCHIVE_NEXT;
    else if ((argc == 4 || argc == 5) && (strcmp(argv[1], "INFO") == 0 || strcmp(argv[1], "info") == 0) &&
             read_word(argv[3], &req.id) && req.id && (argc == 4 || read_medium(argv[4], &req.medium)))
        req.op = ARCHIVE_INFO;
    else if (argc == 7 && strcmp(argv[1], "EXPORT") == 0 && read_word(argv[3], &req.id) &&
             read_wide(argv[4], &req.offset) && read_word(argv[5], &req.count) &&
             read_medium(argv[6], &req.medium))
        req.op = ARCHIVE_EXPORT;
    else if (argc == 8 && strcmp(argv[1], "COMMIT") == 0 && read_word(argv[3], &req.id) &&
             read_wide(argv[4], &req.size) && read_word(argv[5], &req.crc) &&
             read_medium(argv[6], &req.medium) &&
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
    else if (req.op == ARCHIVE_NEXT && req.list_result == RUN_LIST_SKIP)
        log_printf("ARC %08" PRIx32 " SKIP %08" PRIx32 " %08" PRIx32 "\r\n",
                   tag, req.cursor, req.desc.info.id);
    else if (req.op == ARCHIVE_NEXT && req.list_result == RUN_LIST_END)
        log_printf("ARC %08" PRIx32 " END\r\n", tag);
    else if (req.op == ARCHIVE_NEXT || req.op == ARCHIVE_INFO)
        print_desc(tag, &req);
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
