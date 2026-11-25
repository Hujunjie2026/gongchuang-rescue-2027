/** @file run_store.c
 * @brief W25Q16 单轮存储。物理边界见 devices/w25q16.h、参数区见 app/params.c。
 * 低 512 KiB 由两个 4 KiB 元数据扇区和 126 个数据扇区组成。初次认领须全区为 FF。
 * EMPTY 头保留上次删除的 id；另一扇区写 BEGIN 后才可追加。删除意图与 BEGIN 同扇区，
 * 先擦数据、再在另一扇区提交同 id 的 EMPTY，最后擦 BEGIN；同 id 的 EMPTY 始终胜出。
 * 元数据和样本均先写正文并读回，再单独提交一个 00 字节。所有整数显式小端。
 */
#include "run_store.h"
#include "tf_archive.h"
#include "sample_log.h"
#ifdef STM32F407xx
#include "stm32f4xx.h"
#include "archive_clock.h"
#endif
#include "w25q16.h"
#include <string.h>

/* 旧格式只拥有低 512 KiB，按原有提交标志和 CRC 恢复。 */
#define STORE_END (512u * 1024u)
#define DATA_BASE (2u * W25Q16_SECTOR)
#define SLOT_BYTES 128u
#define SLOT_COUNT ((STORE_END - DATA_BASE) / SLOT_BYTES)
#define DATA_CHECK RUN_STORE_RECORD_SIZE
#define DATA_COMMIT (DATA_CHECK + 4u)
#define META_CHECK 20u /* tag、id、size、流 CRC、附加值，均为小端 u32。 */
#define META_COMMIT (META_CHECK + 4u)
#define END_OFFSET W25Q16_PAGE
#define DELETE_OFFSET (2u * W25Q16_PAGE)
/* EMPTY 扇区的两个独立页标志：旧头已清理、已授权在全空备用扇区开始写下一轮。 */
#define SPARE_CLEAN END_OFFSET
#define OPENING DELETE_OFFSET
#define TAG_EMPTY 0x31455352u /* RSE1 */
#define TAG_BEGIN 0x31425352u /* RSB1 */
#define TAG_END   0x31465352u /* RSF1 */
#define TAG_DEL   0x31445352u /* RSD1 */
#define TAG_BAD   UINT32_MAX /* 提交字节完整，但正文未通过 CRC。 */

_Static_assert(STORE_END <= W25Q16_SIZE - 2u * W25Q16_SECTOR, "parameter sectors must be isolated");
typedef struct { uint32_t tag, id, size, crc, extra; } meta_t;
static run_store_info_t info = {.state = RUN_STORE_FAULT};
static run_store_info_t card;
static uint32_t card_watermark; /* 停车刷新，写任务持有卡时也可无 I/O 读取。 */
static bool tf_busy, tf_available;
static volatile uint32_t ram_watermark;
#ifdef STM32F407xx
/** @brief RM0090 RTC_BKPxR：16..19 两对轮号/反码，只记录启动凭据，不含测试数据。 */
static uint32_t backup_value(uint32_t value, uint32_t check)
{
    return value == ~check ? value : 0u;
}
#endif
static uint32_t header_addr;
static uint32_t touched; /* 包含断电留下的一条未提交记录；授权删除时一起清除。 */
static uint32_t deleted_size, deleted_crc; /* 最新 EMPTY 回执，供上次确认回包丢失后幂等重试。 */

/** @brief 计算可连续追加的 CRC-32/ISO-HDLC，prev=0 为新流，与 zlib.crc32 相同。 */
static uint32_t crc32_update(uint32_t prev, const uint8_t *p, size_t n)
{
    uint32_t crc = ~prev;
    while (n-- != 0u)
    {
        crc ^= *p++;
        for (unsigned bit = 0; bit < 8u; ++bit)
            crc = (crc >> 1u) ^ ((0u - (crc & 1u)) & 0xEDB88320u); /* 反射多项式。 */
    }
    return ~crc;
}

/** @brief 在四字节字段中编码小端无符号整数，避免依赖 ABI。 */
static void put32(uint8_t *p, uint32_t x)
{
    for (unsigned i = 0; i < 4u; ++i)
        p[i] = (uint8_t)(x >> (8u * i));
}

/** @brief 解码四字节小端整数，不要求自然对齐。 */
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8u) | ((uint32_t)p[2] << 16u) | ((uint32_t)p[3] << 24u);
}

/** @brief 锁住当前服务状态；I/O 结果不确定时须从介质重新恢复后才可写入。 */
static bool fault(void)
{
    info.state = RUN_STORE_FAULT;
    return false;
}

/** @brief 逐字节确认擦除态，只对传入缓冲区操作。 */
static bool erased(const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; ++i)
        if (p[i] != 0xFFu)
            return false;
    return true;
}

/** @brief 检查 [addr,end) 是否为空，返回 1 空、0 有数据、-1 读失败。 */
static int blank_range(uint32_t addr, uint32_t end)
{
    uint8_t buf[240]; /* 驱动每次读最多 60 B，整倍数减少额外片选。 */
    while (addr < end)
    {
        uint32_t n = end - addr;
        if (n > sizeof buf)
            n = sizeof buf;
        if (!w25q16_read(addr, buf, n))
            return -1;
        if (!erased(buf, n))
            return 0;
        addr += n;
    }
    return 1;
}

/** @brief 对已证明归本轮所有的对齐扇区进行物理清除；已全 FF 可跳过，擦后整区验证。 */
static bool clear_sector(uint32_t addr)
{
    if (addr >= STORE_END || addr % W25Q16_SECTOR != 0u)
        return false;
    int blank = blank_range(addr, addr + W25Q16_SECTOR);
    if (blank != 0)
        return blank == 1;
    return w25q16_erase_sector(addr) && blank_range(addr, addr + W25Q16_SECTOR) == 1;
}

/** @brief 写入最多 DATA_COMMIT 字节并读回核对，禁止把 SPI 成功误当作编程成功。 */
static bool write_checked(uint32_t addr, const uint8_t *p, size_t n)
{
    uint8_t back[DATA_COMMIT];
    return n <= sizeof back && w25q16_program(addr, p, n) && w25q16_read(addr, back, n) &&
           memcmp(back, p, n) == 0;
}

/** @brief 正文和 CRC 均已读回才写提交字节；断电后只承认完整的 00。 */
static bool commit(uint32_t addr, const uint8_t *p, size_t n)
{
    const uint8_t mark = 0;
    return write_checked(addr, p, n) && write_checked(addr + (uint32_t)n, &mark, 1u);
}

/** @brief 读取一个元数据槽，未提交或损坏时 tag=0，SPI 读错独立返回 false。 */
static bool read_meta(uint32_t addr, meta_t *m)
{
    uint8_t b[META_COMMIT + 1u];
    *m = (meta_t){0};
    if (!w25q16_read(addr, b, sizeof b))
        return false;
    if (b[META_COMMIT] == 0u)
    {
        if (get32(b + META_CHECK) != crc32_update(0, b, META_CHECK))
            m->tag = TAG_BAD;
        else
            *m = (meta_t){get32(b), get32(b + 4), get32(b + 8), get32(b + 12), get32(b + 16)};
    }
    return true;
}

/** @brief 发布不可变元数据；页起始地址由布局给定，extra 在 END 表示 partial，在 DEL 表示槽数。 */
static bool write_meta(uint32_t addr, meta_t m)
{
    uint8_t b[META_COMMIT];
    put32(b, m.tag);
    put32(b + 4, m.id);
    put32(b + 8, m.size);
    put32(b + 12, m.crc);
    put32(b + 16, m.extra);
    put32(b + META_CHECK, crc32_update(0, b, META_CHECK));
    return commit(addr, b, sizeof b);
}

/** @brief 计算包含轮号和槽序号的单条校验，防止旧记录或错址被接入前缀。 */
static uint32_t slot_crc(uint32_t index, const uint8_t *payload)
{
    uint8_t key[8];
    put32(key, info.id);
    put32(key + 4, index);
    return crc32_update(crc32_update(0, key, sizeof key), payload, DATA_CHECK);
}

/** @brief 凭已持久提交的删除意图清除已触及的数据，再切换 EMPTY 所在扇区。可中途重启。 */
static bool complete_delete(const meta_t *del)
{
    uint32_t records = del->size / DATA_CHECK;
    if (del->id != info.id || del->size % DATA_CHECK != 0u || del->extra > SLOT_COUNT ||
        del->extra < records || del->extra - records > 1u)
        return fault();
    // 最多多擦最后一条未提交记录所在扇区。未用的数据扇区从未取得擦除授权。
    for (uint32_t addr = DATA_BASE; addr < DATA_BASE + del->extra * SLOT_BYTES; addr += W25Q16_SECTOR)
        if (!clear_sector(addr))
            return fault();
    const uint32_t next = header_addr ^ W25Q16_SECTOR;
    if (!clear_sector(next) || !write_meta(next, (meta_t){TAG_EMPTY, del->id, del->size, del->crc, 0}))
        return fault();
    // 新水位已提交，掉电后选 EMPTY，旧删除命令不能再作用到下一轮。
    const uint8_t mark = 0u;
    if (!clear_sector(header_addr) || !write_checked(next + SPARE_CLEAN, &mark, 1u))
        return fault();
    header_addr = next;
    info = (run_store_info_t){.state = RUN_STORE_EMPTY, .id = del->id};
    deleted_size = del->size;
    deleted_crc = del->crc;
    touched = 0;
    return true;
}

/** @brief EMPTY 恢复时只清除由已提交的删除或开轮意图授权的备用扇区；未知资料一律保留。 */
static bool recover_empty(void)
{
    const uint32_t spare = header_addr ^ W25Q16_SECTOR;
    uint8_t clean, opening;
    if (blank_range(DATA_BASE, STORE_END) != 1 ||
        !w25q16_read(header_addr + SPARE_CLEAN, &clean, 1u) ||
        !w25q16_read(header_addr + OPENING, &opening, 1u))
        return fault();
    int blank = blank_range(spare, spare + W25Q16_SECTOR);
    if (blank < 0)
        return fault();
    if (!blank)
    {
        if (clean != 0u)
        {
            // 只有非零 EMPTY 水位能证明上次删除已提交，旧 BEGIN 扇区当时尚待擦净。
            if (!info.id || opening != 0xFFu)
                return fault();
        }
        else
        {
            uint8_t marker;
            if (opening != 0u || !w25q16_read(spare + META_COMMIT, &marker, 1u) || marker == 0u ||
                blank_range(spare + META_COMMIT + 1u, spare + W25Q16_SECTOR) != 1)
                return fault(); /* 撕裂 BEGIN 只可能占用第一个槽；已提交但损坏的头应保留。 */
        }
        if (!clear_sector(spare))
            return fault();
    }
    const uint8_t mark = 0u;
    if (clean != 0u && !write_checked(header_addr + SPARE_CLEAN, &mark, 1u))
        return fault();
    info.state = RUN_STORE_EMPTY;
    return true;
}

/** @brief 重扫有效前缀，区别未提交尾巴、已提交记录损坏和读错误。 */
static bool recover_data(void)
{
    uint32_t next = DATA_BASE;
    for (uint32_t i = 0; i < SLOT_COUNT; ++i)
    {
        uint8_t slot[SLOT_BYTES];
        if (!w25q16_read(next, slot, SLOT_BYTES))
            return fault();
        next += SLOT_BYTES;
        if (slot[DATA_COMMIT] != 0u)
        {
            if (!erased(slot + DATA_COMMIT + 1u, SLOT_BYTES - DATA_COMMIT - 1u))
                return fault(); /* 本格式从不写槽尾保留区。 */
            if (!erased(slot, SLOT_BYTES))
                ++touched;
            break;
        }
        if (get32(slot + DATA_CHECK) != slot_crc(i, slot) ||
            !erased(slot + DATA_COMMIT + 1u, SLOT_BYTES - DATA_COMMIT - 1u))
            return fault();
        info.crc = crc32_update(info.crc, slot, DATA_CHECK);
        info.size += DATA_CHECK;
        ++touched;
    }
    // 不接受有洞的序列，不把未知后缀当作可擦的断电尾巴。
    if (blank_range(next, STORE_END) != 1)
        return fault();
    meta_t end;
    if (!read_meta(header_addr + END_OFFSET, &end))
        return fault();
    if (end.tag && (end.tag != TAG_END || end.id != info.id || end.size != info.size ||
                    end.crc != info.crc || end.extra > 1u || touched != info.size / DATA_CHECK))
        return fault();
    info.state = RUN_STORE_READY;
    info.flags = end.tag ? (uint8_t)end.extra : RUN_END_RECOVERED;
    info.partial = info.flags != 0u;
    return true;
}

static bool legacy_init(void)
{
    info = (run_store_info_t){.state = RUN_STORE_FAULT};
    touched = 0;
    deleted_size = deleted_crc = 0;
    uint8_t id[W25Q16_JEDEC_ID_LEN];
    if (!w25q16_read_jedec_id(id) || !w25q16_jedec_id_ok(id))
        return false;
    meta_t heads[2];
    int pick = -1;
    for (int i = 0; i < 2; ++i)
    {
        if (!read_meta((uint32_t)i * W25Q16_SECTOR, &heads[i]))
            return false;
        const meta_t *m = &heads[i];
        if (!m->tag || m->tag == TAG_BAD) /* 旧扇区擦除中断可能破坏其校验；清理由有效新头决定。 */
            continue;
        if ((m->tag != TAG_EMPTY && m->tag != TAG_BEGIN) || m->extra != 0u ||
            (m->tag == TAG_BEGIN && (!m->id || m->size || m->crc)) ||
            m->size % DATA_CHECK != 0u || m->size > SLOT_COUNT * DATA_CHECK)
            return false;
        if (pick < 0 || m->id > heads[pick].id || (m->id == heads[pick].id && m->tag == TAG_EMPTY))
            pick = i;
    }
    if (pick < 0)
    {
        // 没有可信的所有权头：只可认领全空分区，绝不靠擦除来“格式化”未知资料。
        if (blank_range(0, STORE_END) != 1)
            return false;
        // 新固件不认领空白 NOR；无卡运行也不会在 NOR 留下 EMPTY 头。
        header_addr = 0;
#ifdef RUN_STORE_LEGACY_FIXTURE
        // 历史固件夹具在显式请求时才生成 EMPTY。生产镜像不存在这条写入路径。
        extern bool host_seed_old_firmware;
        if (host_seed_old_firmware)
        {
            const uint8_t mark = 0u;
            if (!write_meta(0, (meta_t){.tag = TAG_EMPTY}) || !write_checked(SPARE_CLEAN, &mark, 1u))
                return false;
        }
#endif
        info.state = RUN_STORE_EMPTY;
        return true;
    }
    header_addr = (uint32_t)pick * W25Q16_SECTOR;
    info.id = heads[pick].id;
    if (heads[pick].tag == TAG_EMPTY)
    {
        deleted_size = heads[pick].size;
        deleted_crc = heads[pick].crc;
        return recover_empty();
    }
    meta_t del;
    if (!read_meta(header_addr + DELETE_OFFSET, &del))
        return false;
    if (del.tag)
        return del.tag == TAG_DEL && complete_delete(&del);
    return recover_data();
}

#ifdef RUN_STORE_LEGACY_FIXTURE
/** @brief 仅主机历史固件夹具，生成带旧所有权头的 NOR 映像。 */
bool run_store_begin(uint32_t id)
{
    if (info.state != RUN_STORE_EMPTY || id <= info.id)
        return false;
    const uint32_t next = header_addr ^ W25Q16_SECTOR;
    const uint8_t mark = 0u;
    if (blank_range(next, next + W25Q16_SECTOR) != 1 ||
        !write_checked(header_addr + OPENING, &mark, 1u) ||
        !write_meta(next, (meta_t){.tag = TAG_BEGIN, .id = id}))
        return fault();
    header_addr = next;
    info = (run_store_info_t){.state = RUN_STORE_WRITING, .id = id};
    touched = 0;
    return true;
}

/** @brief 仅主机历史夹具提交一份原版 64 B 快照。 */
bool run_store_append(const uint8_t *data, uint16_t n)
{
    if (info.state != RUN_STORE_WRITING || !data || n != DATA_CHECK || touched >= SLOT_COUNT)
        return false;
    uint8_t b[DATA_COMMIT];
    memcpy(b, data, n);
    put32(b + DATA_CHECK, slot_crc(touched, data));
    if (!commit(DATA_BASE + touched * SLOT_BYTES, b, sizeof b))
        return fault();
    ++touched;
    info.size += n;
    info.crc = crc32_update(info.crc, data, n);
    return true;
}

/** @brief 仅主机历史夹具生成旧版 END。 */
bool run_store_finish(bool partial)
{
    if (info.state != RUN_STORE_WRITING)
        return false;
    if (!write_meta(header_addr + END_OFFSET, (meta_t){TAG_END, info.id, info.size, info.crc, partial}))
        return fault();
    info.state = RUN_STORE_READY;
    info.partial = partial;
    info.flags = partial ? RUN_END_EARLY : 0;
    return true;
}
#endif

static bool legacy_read(uint32_t id, uint32_t offset, uint8_t *out, uint8_t n)
{
    if (info.state != RUN_STORE_READY || id != info.id || offset > info.size ||
        n > info.size - offset || (n && !out))
        return false;
    while (n)
    {
        uint32_t index = offset / DATA_CHECK;
        uint32_t within = offset % DATA_CHECK;
        uint32_t count = DATA_CHECK - within;
        if (count > n)
            count = n;
        uint8_t slot[DATA_COMMIT + 1u];
        if (!w25q16_read(DATA_BASE + index * SLOT_BYTES, slot, DATA_COMMIT + 1u) ||
            slot[DATA_COMMIT] != 0u || get32(slot + DATA_CHECK) != slot_crc(index, slot))
            return fault();
        memcpy(out, slot + within, count);
        offset += count;
        out += count;
        n -= (uint8_t)count;
    }
    return true;
}

static bool legacy_delete(uint32_t id, uint32_t size, uint32_t crc)
{
    if (info.state == RUN_STORE_EMPTY)
        return id != 0u && id == info.id && size == deleted_size && crc == deleted_crc;
    if (info.state != RUN_STORE_READY || id != info.id || size != info.size || crc != info.crc)
        return false;
    const meta_t del = {TAG_DEL, id, size, crc, touched};
    // 删除前重新检查未使用的后缀；同一擦除扇区中夹有未知资料时也不能破坏它。
    if (blank_range(DATA_BASE + touched * SLOT_BYTES, STORE_END) != 1)
        return fault();
    if (!write_meta(header_addr + DELETE_OFFSET, del))
        return fault();
    return complete_delete(&del);
}

/** @brief 缓存 TF 状态；仅路线任务在文件写任务未运行时调用。 */
void run_store_tf_closed(void)
{
    card = tf_archive_info();
    card.medium = RUN_MEDIA_TF;
    card_watermark = tf_available ? tf_archive_watermark() : 0;
    tf_busy = false;
}

bool run_store_refresh(void)
{
    if (tf_busy)
        return false;
    bool ok = tf_archive_init();
    tf_available = ok;
    run_store_tf_closed();
    sample_log_idle_media(tf_archive_media_state());
    return ok;
}

bool run_store_init(void)
{
#ifdef STM32F407xx
    // 全新备份域先让时钟模块选源；已记录的停车凭据和时钟源由该模块保留。
    archive_clock_prepare();
#endif
    run_store_note_id(0u); // 合并软复位保留的凭据；轮号 0 不占用新轮号。
    bool legacy_ok = legacy_init();
    (void)run_store_refresh();
    return legacy_ok || card.state == RUN_STORE_READY;
}

uint32_t run_store_watermark(void)
{
    uint32_t disk = info.id > card_watermark ? info.id : card_watermark;
    return disk > ram_watermark ? disk : ram_watermark;
}

void run_store_note_id(uint32_t id)
{
#ifdef STM32F407xx
    // 可能从停车邮箱临界区调用。只屏蔽固定次数的寄存器访问，保留调用方原屏蔽状态。
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    RCC->APB1ENR |= RCC_APB1ENR_PWREN; // 允许访问 PWR，亦覆盖首次探卡完成前到达的停车。
    (void)RCC->APB1ENR;
    bool writable = (PWR->CR & PWR_CR_DBP) != 0u;
    PWR->CR |= PWR_CR_DBP; // RM0090 备份域写保护；读回后再访问备份域。
    (void)PWR->CR;
    if (!(RCC->BDCR & RCC_BDCR_RTCEN))
    {
        // 板级初始化已启动 LSI；只在尚未选择时钟时选择 LSI，保留已有日历和时钟源。
        if (!(RCC->BDCR & RCC_BDCR_RTCSEL))
            RCC->BDCR |= RCC_BDCR_RTCSEL_1;
        RCC->BDCR |= RCC_BDCR_RTCEN;
        (void)RCC->BDCR;
    }
    uint32_t a = backup_value(RTC->BKP16R, RTC->BKP17R);
    uint32_t b = backup_value(RTC->BKP18R, RTC->BKP19R);
    uint32_t saved = a > b ? a : b;
    if (id > saved)
    {
        // 保留较新凭据，先写另一槽的轮号，再写反码提交。停车回执产生前完成总线写入。
        if (a <= b)
        {
            RTC->BKP16R = id;
            RTC->BKP17R = ~id;
        }
        else
        {
            RTC->BKP18R = id;
            RTC->BKP19R = ~id;
        }
        __DSB();
    }
    if (saved > id) id = saved;
    if (!writable)
        PWR->CR &= ~PWR_CR_DBP;
#endif
    if (id > ram_watermark) ram_watermark = id;
#ifdef STM32F407xx
    __set_PRIMASK(mask);
#endif
}

bool run_store_begin_samples(uint32_t id)
{
    // 开轮时只探一次卡；无卡轮全程保持无卡，后续插卡仅供下一轮使用。
    if (!tf_available || tf_busy || !id || id <= card_watermark || id <= info.id || !tf_archive_begin(id))
        return false;
    // 写者持卡期间仍发布此前的可提取档案；写入状态由 sample_log 独立广播。
    if (card.state != RUN_STORE_READY)
        card = (run_store_info_t){.state = RUN_STORE_WRITING, .id = id, .medium = RUN_MEDIA_TF};
    card_watermark = id;
    tf_busy = true;
    return true;
}

run_store_info_t run_store_info(void)
{
    // 旧 NOR 先导出；介质身份与轮号绑定，旧档处理后自动展示同机 TF 档案。
    if (info.state == RUN_STORE_READY || info.state == RUN_STORE_WRITING)
    {
        run_store_info_t result = info;
        result.medium = RUN_MEDIA_NOR;
        return result;
    }
    if (card.state == RUN_STORE_WRITING || card.state == RUN_STORE_READY ||
        (card.state == RUN_STORE_EMPTY && card.id > info.id))
        return card;
    run_store_info_t result = info;
    result.medium = info.id ? RUN_MEDIA_NOR : RUN_MEDIA_NONE;
    return result;
}

/** @brief 历史 NOR 没有四个时间字段，按协议置无效并保留封存原因。 */
static run_store_desc_t legacy_desc(void)
{
    run_store_desc_t desc = {.info = info};
    desc.info.medium = RUN_MEDIA_NOR;
    return desc;
}

int run_store_next(uint32_t cursor, uint32_t *next_cursor, run_store_desc_t *out)
{
    if (tf_busy || !next_cursor || !out)
        return -1;
    // 只占一个游标用于从 NOR 切换至 TF；其余游标由卡目录维护。
    if (cursor == 0 && info.state == RUN_STORE_READY)
    {
        *out = legacy_desc();
        *next_cursor = UINT32_MAX;
        return 1;
    }
    if (!tf_available)
    {
        // 从未开始 TF 遍历时，无卡是正常结尾；已发出 TF 游标后换卡/失联必须报告错误。
        bool starting_tf = cursor == 0 || cursor == UINT32_MAX;
        return starting_tf && tf_archive_media_state() == SAMPLE_MEDIA_ABSENT ? RUN_LIST_END : RUN_LIST_ERROR;
    }
    int result = tf_archive_next(cursor == UINT32_MAX ? 0 : cursor, next_cursor, out);
    if (result == RUN_LIST_ITEM || result == RUN_LIST_SKIP)
        out->info.medium = RUN_MEDIA_TF;
    return result;
}

int run_store_describe(uint8_t medium, uint32_t id, run_store_desc_t *out)
{
    if (tf_busy || !id || !out)
        return 0;
    bool legacy = medium != RUN_MEDIA_TF && info.state == RUN_STORE_READY && id == info.id;
    if ((medium == RUN_MEDIA_NONE || medium == RUN_MEDIA_TF) && tf_available &&
        tf_archive_describe(id, out))
    {
        out->info.medium = RUN_MEDIA_TF;
        return legacy ? -1 : 1;
    }
    if (legacy && (medium == RUN_MEDIA_NONE || medium == RUN_MEDIA_NOR))
    {
        *out = legacy_desc();
        return 1;
    }
    return 0;
}

bool run_store_read_from(uint8_t medium, uint32_t id, uint64_t offset, uint8_t *out, uint8_t n)
{
    if (tf_busy || !id || (n && !out))
        return false;
    if (medium == RUN_MEDIA_NOR)
        return offset <= UINT32_MAX && legacy_read(id, (uint32_t)offset, out, n);
    return medium == RUN_MEDIA_TF && tf_available && tf_archive_read(id, offset, out, n);
}

bool run_store_read(uint32_t id, uint64_t offset, uint8_t *out, uint8_t n)
{
    run_store_info_t selected = run_store_info();
    if (selected.state != RUN_STORE_READY || id != selected.id)
        return false;
    return run_store_read_from(selected.medium, id, offset, out, n);
}

bool run_store_delete_from(uint8_t medium, uint32_t id, uint64_t size, uint32_t crc)
{
    if (tf_busy)
        return false;
    if (medium == RUN_MEDIA_NOR)
        return size <= UINT32_MAX && legacy_delete(id, (uint32_t)size, crc);
    if (medium != RUN_MEDIA_TF || !tf_archive_delete(id, size, crc))
        return false;
    run_store_tf_closed();
    return true;
}

bool run_store_was_deleted_from(uint8_t medium, uint32_t id, uint64_t size, uint32_t crc)
{
    if (medium == RUN_MEDIA_NOR)
        return info.state == RUN_STORE_EMPTY && id && id == info.id &&
               size == deleted_size && crc == deleted_crc;
    return medium == RUN_MEDIA_TF && !tf_busy && tf_archive_was_deleted(id, size, crc);
}

bool run_store_delete(uint32_t id, uint64_t size, uint32_t crc)
{
    // 旧无线协议只能确认旧 NOR；TF 只能用明确介质身份的有线回执。
    return run_store_delete_from(RUN_MEDIA_NOR, id, size, crc);
}
