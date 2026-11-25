/** @file archive_clock.c @brief COM3 档案校时与 RTC 保持。板厂 F4ZG Pro 1712M 原理图第 1 页
 * Y1 32.768 kHz、CR1220/VBAT；RM0090 中文第 4 版 §5.1.2、§6.3.27、§23.3.5–6。
 * BKP0..2 为本模块的校时凭据，BKP16..19 归轮号水位。常规采样只读取 64 位 TIM2。
 */
#include "archive_clock.h"
#include "time_us.h"
#include "log.h"
#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include <string.h>

enum { US_PER_SEC = 1000000, SEC_PER_DAY = 86400, LSE_WAIT_MS = 1500,
       RTC_INIT_WAIT_US = 1000, PREDIV_S = 255, PREDIV_A = 127 };
#define CLOCK_TAG UINT32_C(0x55544331) /* UTC1，写完日历及亚秒余数后最后提交。 */
#define UNIX_2000 UINT64_C(946684800)
#define UNIX_2100 UINT64_C(4102444800)
static archive_clock_snapshot_t anchor; /* 普通 BSS，任意复位都先丢弃旧 TIM2 映射。 */

/** @brief 同一上电周期内以无符号差值转换，正反向都先检查 UTC 边界。 */
bool archive_clock_to_utc(const archive_clock_snapshot_t *point, uint64_t mono, uint64_t *utc)
{
    if (!point || !utc || !point->utc_valid)
        return false;
    if (mono >= point->mono_us)
    {
        uint64_t delta = mono - point->mono_us;
        if (delta > UINT64_MAX - point->utc_us)
            return false;
        *utc = point->utc_us + delta;
    }
    else
    {
        uint64_t delta = point->mono_us - mono;
        if (delta > point->utc_us)
            return false;
        *utc = point->utc_us - delta;
    }
    return true;
}

/** @brief 开启备份写访问，返回原 DBP 状态；修改方按原状态退出，绝不写 BDRST。 */
static bool backup_open(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    bool open = (PWR->CR & PWR_CR_DBP) != 0;
    PWR->CR |= PWR_CR_DBP;
    (void)PWR->CR;
    return open;
}

/** @brief 还原调用前的备份域写保护状态。 */
static void backup_close(bool was_open)
{
    if (!was_open)
        PWR->CR &= ~PWR_CR_DBP;
}

/** @brief 仅接受已起振、选为 RTC 源、非旁路的板载 LSE 晶振。 */
static bool lse_calendar(void)
{
    const uint32_t mask = RCC_BDCR_RTCSEL | RCC_BDCR_RTCEN | RCC_BDCR_LSERDY | RCC_BDCR_LSEBYP;
    return (RCC->BDCR & mask) == (RCC_BDCR_RTCSEL_0 | RCC_BDCR_RTCEN | RCC_BDCR_LSERDY);
}

void archive_clock_prepare(void)
{
    taskENTER_CRITICAL();
    bool available = !(RCC->BDCR & (RCC_BDCR_RTCSEL | RCC_BDCR_LSEBYP));
    if (available)
    {
        bool open = backup_open();
        RCC->BDCR |= RCC_BDCR_LSEON; // 起振期间保留其他任务为轮号选择 LSI 的权利。
        backup_close(open);
    }
    taskEXIT_CRITICAL();
    if (!available)
        return;
    uint32_t begin = osKernelGetTickCount();
    while (!(RCC->BDCR & (RCC_BDCR_RTCSEL | RCC_BDCR_LSERDY)) &&
           osKernelGetTickCount() - begin < LSE_WAIT_MS)
        osDelay(1);
    taskENTER_CRITICAL();
    if (!(RCC->BDCR & RCC_BDCR_RTCSEL) && (RCC->BDCR & RCC_BDCR_LSERDY))
    {
        bool open = backup_open();
        RCC->BDCR |= RCC_BDCR_RTCSEL_0 | RCC_BDCR_RTCEN; // 只给全新域选源，旧域不切换。
        backup_close(open);
    }
    taskEXIT_CRITICAL();
}

/** @brief RTC 两位十进制日历数的 BCD 编码，仅用于 0..99。 */
static unsigned bcd(unsigned v) { return (v / 10u) * 16u + v % 10u; }

/** @brief 将低字节 BCD 解码；任一半字节非法返回 100 以便范围检查拒绝。 */
static unsigned decimal(unsigned reg)
{
    unsigned hi = (reg >> 4) & 15u, lo = reg & 15u;
    return hi > 9 || lo > 9 ? 100u : hi * 10u + lo;
}

/** @brief 2000..2099 年中指定月份天数；调用方已检查月 1..12。 */
static unsigned month_days(unsigned year, unsigned month)
{
    static const uint8_t days[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    return days[month - 1u] + (month == 2u && year % 4u == 0u);
}

/** @brief 分解 Unix 秒为 24 小时 BCD 时间和日期，星期按周一=1 编码。 */
static void calendar_words(uint64_t seconds, uint32_t *tr, uint32_t *dr)
{
    unsigned days = (unsigned)((seconds - UNIX_2000) / SEC_PER_DAY);
    unsigned weekday = (days + 5u) % 7u + 1u; // 2000-01-01 是星期六。
    unsigned year = 0, month = 1;
    while (days >= 365u + (year % 4u == 0u))
    {
        days -= 365u + (year % 4u == 0u);
        ++year;
    }
    while (days >= month_days(year, month))
    {
        days -= month_days(year, month);
        ++month;
    }
    unsigned tod = (unsigned)(seconds % SEC_PER_DAY);
    *tr = bcd(tod / 3600u) << 16 | bcd(tod / 60u % 60u) << 8 | bcd(tod % 60u);
    *dr = bcd(year) << 16 | weekday << 13 | bcd(month) << 8 | bcd(days + 1u);
}

/** @brief 仅在本模块校时凭据完整且影子日历已同步时读取 RTC UTC。调用方持任务临界区。 */
static bool read_calendar(uint64_t *utc)
{
    if (!lse_calendar() || RTC->BKP0R != CLOCK_TAG || RTC->BKP1R != ~RTC->BKP2R ||
        RTC->BKP1R >= US_PER_SEC || !(RTC->ISR & RTC_ISR_RSF) || (RTC->ISR & RTC_ISR_INIT) ||
        (RTC->CR & (RTC_CR_FMT | RTC_CR_BYPSHAD)) ||
        RTC->PRER != ((PREDIV_A << 16) | PREDIV_S))
        return false;
    uint32_t ss, tr, dr, confirm;
    unsigned attempts = 2; // 跨 1/256 秒的更新边界时，重取一组以保住第一次开轮快照。
    do {
        ss = RTC->SSR;
        tr = RTC->TR;
        dr = RTC->DR; // 先亚秒，最后 DR 解锁影子寄存器。
        confirm = RTC->SSR;
        (void)RTC->DR; // 二次读取 SSR 后也必须解锁。
    } while (ss != confirm && --attempts);
    if (ss != confirm || ss > PREDIV_S)
        return false;
    unsigned y = decimal(dr >> 16), m = decimal((dr >> 8) & 31u), d = decimal(dr & 63u);
    unsigned h = decimal(tr >> 16), min = decimal(tr >> 8), sec = decimal(tr);
    if (!y || y > 99 || !m || m > 12 || !d || d > month_days(y, m) ||
        h > 23 || min > 59 || sec > 59)
        return false;
    unsigned days = y * 365u + (y + 3u) / 4u + d - 1u;
    for (unsigned month = 1; month < m; ++month)
        days += month_days(y, month);
    uint64_t seconds = UNIX_2000 + (uint64_t)days * SEC_PER_DAY + h * 3600u + min * 60u + sec;
    *utc = seconds * US_PER_SEC + RTC->BKP1R +
           (PREDIV_S - ss) * US_PER_SEC / (PREDIV_S + 1u);
    return true;
}

/** @brief 单一 COM3 写者设置日历，超时保留本上电周期的 RAM 映射；不在临界区等待硬件。 */
static void save_calendar(archive_clock_snapshot_t point)
{
    if (!lse_calendar())
        return;
    bool open = backup_open();
    RTC->BKP0R = 0; // 先撤旧凭据，设置过程被复位时不得接受混合日历。
    uint64_t seconds = point.utc_us / US_PER_SEC;
    if (seconds < UNIX_2000 + (uint64_t)366 * SEC_PER_DAY || seconds >= UNIX_2100)
    {
        backup_close(open); // RTC 两位年份；00 是未初始化值，仅保持 2001..2099。
        return;
    }
    RTC->WPR = 0xcau;
    RTC->WPR = 0x53u;
    RTC->ISR |= RTC_ISR_INIT;
    uint32_t begin = time_us();
    while (!(RTC->ISR & RTC_ISR_INITF) && time_us() - begin < RTC_INIT_WAIT_US) {}
    if (RTC->ISR & RTC_ISR_INITF)
    {
        uint32_t tr, dr;
        uint64_t utc;
        taskENTER_CRITICAL();
        if (archive_clock_to_utc(&point, time_us64(), &utc) && utc / US_PER_SEC < UNIX_2100)
        {
            calendar_words(utc / US_PER_SEC, &tr, &dr);
            RTC->PRER = PREDIV_S; // RM0090 §23.3.5 要求同步、异步预分频分两次写入。
            RTC->PRER = (PREDIV_A << 16) | PREDIV_S;
            RTC->CR &= ~(RTC_CR_FMT | RTC_CR_BYPSHAD);
            RTC->TR = tr;
            RTC->DR = dr;
            RTC->ISR &= ~(RTC_ISR_INIT | RTC_ISR_RSF);
            RTC->BKP1R = (uint32_t)(utc % US_PER_SEC); // 保留设置时不足一秒的部分。
            RTC->BKP2R = ~RTC->BKP1R;
            RTC->BKP0R = CLOCK_TAG;
        }
        taskEXIT_CRITICAL();
    }
    RTC->ISR &= ~RTC_ISR_INIT;
    RTC->WPR = 0xffu;
    backup_close(open);
}

void archive_clock_set_utc_us(uint64_t utc)
{
    taskENTER_CRITICAL();
    archive_clock_snapshot_t point = {.mono_us = time_us64(), .utc_us = utc, .utc_valid = true};
    anchor = point; // 成对发布两个 64 位字段，避免 M4 上的半字撕裂。
    taskEXIT_CRITICAL();
    if (!(RCC->BDCR & RCC_BDCR_RTCSEL))
        archive_clock_prepare(); // COM3 可能在首轮 LSE 起振期间校时，按接收时刻建锚后再等选源。
    save_calendar(point);
}

archive_clock_snapshot_t archive_clock_snapshot(void)
{
    taskENTER_CRITICAL();
    archive_clock_snapshot_t now = {.mono_us = time_us64()};
    if (!anchor.utc_valid && read_calendar(&now.utc_us))
    {
        now.utc_valid = true;
        anchor = now; // 本次启动只在取得可信 RTC 时建立锚点，其后由 TIM2 单调推进。
    }
    else
        now.utc_valid = archive_clock_to_utc(&anchor, now.mono_us, &now.utc_us);
    taskEXIT_CRITICAL();
    return now;
}

/** @brief 解码恰好 8 个十六进制字符，高字节在前；纯计算。 */
static bool hex_word(const char *text, uint32_t *word)
{
    uint8_t b[4];
    size_t n;
    if (!cli_parse_hex(text, b, sizeof b, &n) || n != sizeof b)
        return false;
    *word = (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3];
    return true;
}

/** @brief 解析十进制 Unix 微秒，拒绝符号、空串和 64 位溢出。 */
static bool parse_us(const char *s, uint64_t *out)
{
    uint64_t v = 0;
    if (!*s)
        return false;
    for (; *s; ++s)
    {
        if (*s < '0' || *s > '9' || v > (UINT64_MAX - (unsigned)(*s - '0')) / 10u)
            return false;
        v = v * 10u + (unsigned)(*s - '0');
    }
    *out = v;
    return true;
}

/** @brief newlib-nano 无 64 位 printf；21 字节可容纳 uint64 最大值的十进制及终止符。 */
static const char *format_us(uint64_t v, char buf[21])
{
    char *p = buf + 20;
    *p = '\0';
    do {
        *--p = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    return p;
}

cli_result_t archive_clock_cmd(int argc, char *argv[])
{
    if (argc && strcmp(argv[0], "archive") == 0)
    {
        uint32_t tag, hi, lo;
        if (argc < 3 || !hex_word(argv[2], &tag))
        {
            log_printf("archive: expected an eight-digit hex tag\r\n");
            return CLI_ERR_HANDLER;
        }
        if (argc != 5 || strcmp(argv[1], "CLOCK") || !hex_word(argv[3], &hi) || !hex_word(argv[4], &lo))
        {
            log_printf("ARC %s ERR ARG\r\n", argv[2]);
            return CLI_ERR_HANDLER;
        }
        archive_clock_set_utc_us(((uint64_t)hi << 32) | lo);
        log_printf("ARC %s CLOCK %s %s\r\n", argv[2], argv[3], argv[4]);
        return CLI_OK;
    }
    if (argc == 2 && strcmp(argv[1], "source") == 0)
    {
        /* 帮助现场区分当前上电映射与具备备电保持条件的日历；电池电量需要实测。 */
        static const char *const source[] = {"none", "LSE", "LSI", "HSE"};
        uint32_t selected = (RCC->BDCR & RCC_BDCR_RTCSEL) >> RCC_BDCR_RTCSEL_Pos;
        uint64_t unused;
        taskENTER_CRITICAL();
        bool retained = read_calendar(&unused);
        taskEXIT_CRITICAL();
        log_printf("RTC source=%s calibrated=%u\r\n", source[selected], (unsigned)retained);
        return CLI_OK;
    }
    uint64_t utc;
    if (argc == 3 && strcmp(argv[1], "set") == 0 && parse_us(argv[2], &utc))
        archive_clock_set_utc_us(utc);
    else if (argc != 2 || strcmp(argv[1], "get"))
    {
        log_printf("usage: time get | time source | time set <decimal Unix UTC microseconds>\r\n");
        return CLI_ERR_HANDLER;
    }
    archive_clock_snapshot_t now = archive_clock_snapshot();
    char mono_text[21], utc_text[21];
    log_printf("TIME valid=%u mono_us=%s utc_us=%s\r\n", (unsigned)now.utc_valid,
               format_us(now.mono_us, mono_text), format_us(now.utc_us, utc_text));
    return CLI_OK;
}
