/**
 * @file w25q16.c
 * @brief 板载 SPI Flash W25Q16 驱动的实现，接口说明和资料出处见 w25q16.h。
 */
#include "w25q16.h"

#include "cmsis_os.h"
#include "spi1.h"

/** Read JEDEC ID 指令（实测 T9：本板对 0x9F 回出合法 ID；手册章节待核实，见 w25q16.h） */
#define W25Q16_CMD_JEDEC_ID 0x9Fu

/** Winbond 的 JEDEC 厂商 ID（实测 T9） */
#define W25Q16_MFR_WINBOND 0xEFu
/** 存储器类型：W25Q 系列（实测 T9） */
#define W25Q16_TYPE_W25Q 0x40u
/** 存储器类型：W25X 系列（出处：Linux 内核 spi-nor/winbond.c 的 w25x16 条目，见 w25q16.h） */
#define W25Q16_TYPE_W25X 0x30u
/** 容量代码 0x15 = 2^21 字节 = 16 Mbit（实测 T9） */
#define W25Q16_CAP_16MBIT 0x15u

/** 读写擦指令（W25Q16JV Rev H §9.1 Instruction Set Table 1，p.20） */
#define W25Q16_CMD_WRITE_ENABLE 0x06u
#define W25Q16_CMD_READ_SR1 0x05u
#define W25Q16_CMD_READ 0x03u
#define W25Q16_CMD_PAGE_PROGRAM 0x02u
#define W25Q16_CMD_SECTOR_ERASE 0x20u
/** 状态寄存器 1 的 BUSY 位（S0）、WEL 位（S1），§7.1 */
#define W25Q16_SR1_BUSY 0x01u
#define W25Q16_SR1_WEL 0x02u
/** 一次 SPI 事务里的数据字节上限：spi1_xfer 最多 64 字节，减去 1 字节指令 + 3 字节地址 = 60 */
#define W25Q16_XFER_DATA 60u
/** 页编程每段的字节数：取 56（≤ 60，且 256 能被 8 整除的段长让分段整齐） */
#define W25Q16_PROG_CHUNK 56u
/** 擦除等待上限（ms）：tSE 最大 400 ms，留 25% 余量 */
#define W25Q16_ERASE_TIMEOUT_MS 500u
/** 页编程等待上限（ms）：tPP 最大 3 ms，留余量 */
#define W25Q16_PROG_TIMEOUT_MS 10u
/** 擦除时查 BUSY 的间隔（ms）：45 ms 典型，5 ms 一查足够细 */
#define W25Q16_ERASE_POLL_MS 5u

/** W25Q16 的片选：F_CS = PB14，低电平选中（main.h 中由 CubeMX 生成的引脚宏） */
static const spi1_dev_t w25q16_dev = {F_CS_GPIO_Port, F_CS_Pin};
static osMutexId_t flash_lock;
static const osMutexAttr_t flash_lock_attr = {.name = "w25q16", .attr_bits = osMutexPrioInherit};

void w25q16_create_lock(void)
{
    flash_lock = osMutexNew(&flash_lock_attr);
    if (flash_lock == NULL)
        Error_Handler();
}

/** @brief 在持有芯片锁时读 JEDEC ID；id 接收三个字节，失败返回 false。 */
static bool read_id_locked(uint8_t id[W25Q16_JEDEC_ID_LEN])
{
    // 一次事务 4 字节：发 0x9F 后再送 3 个空字节，芯片在这 3 个字节期间依次移出 ID
    uint8_t tx[1 + W25Q16_JEDEC_ID_LEN] = {W25Q16_CMD_JEDEC_ID, 0x00, 0x00, 0x00};
    uint8_t rx[1 + W25Q16_JEDEC_ID_LEN];

    if (!spi1_xfer(&w25q16_dev, tx, rx, sizeof tx))
    {
        return false;
    }
    // rx[0] 是发送指令字节时 MISO 上的内容（芯片还没开始输出），丢弃
    id[0] = rx[1]; // 厂商 ID
    id[1] = rx[2]; // 存储器类型
    id[2] = rx[3]; // 容量
    return true;
}

bool w25q16_jedec_id_ok(const uint8_t id[W25Q16_JEDEC_ID_LEN])
{
    // 原理图丝印 W25Q16/W25X16：两种类型码都接受，厂商和容量必须对上
    return id[0] == W25Q16_MFR_WINBOND && (id[1] == W25Q16_TYPE_W25Q || id[1] == W25Q16_TYPE_W25X) &&
           id[2] == W25Q16_CAP_16MBIT;
}

/**
 * @brief 写使能（06h）：每次编程 / 擦除前都要发，芯片做完一次后自动清 WEL（Write Enable (06h)，p.22）。
 * @return SPI 成功返回 true
 */
static bool write_enable(void)
{
    const uint8_t tx[1] = {W25Q16_CMD_WRITE_ENABLE};
    return spi1_xfer(&w25q16_dev, tx, NULL, sizeof tx);
}

/**
 * @brief 读状态寄存器 1（05h）。
 * @param sr 输出
 * @return SPI 成功返回 true
 */
static bool read_sr1(uint8_t *sr)
{
    const uint8_t tx[2] = {W25Q16_CMD_READ_SR1, 0x00};
    uint8_t rx[2];
    if (!spi1_xfer(&w25q16_dev, tx, rx, sizeof tx))
    {
        return false;
    }
    *sr = rx[1]; // rx[0] 是发指令时的 MISO，无意义
    return true;
}

/**
 * @brief 等 BUSY 清零。
 * @param timeout_ms 上限（ms）
 * @param poll_ms    查询间隔（ms）；0 = 不让出 CPU 连续查（页编程只要零点几 ms）
 * @return 清零返回 true；超时或 SPI 失败返回 false
 */
static bool wait_ready(uint32_t timeout_ms, uint32_t poll_ms)
{
    uint32_t t0 = osKernelGetTickCount();
    for (;;)
    {
        uint8_t sr = 0;
        if (!read_sr1(&sr))
        {
            return false;
        }
        if ((sr & W25Q16_SR1_BUSY) == 0u)
        {
            return true;
        }
        if (osKernelGetTickCount() - t0 > timeout_ms)
        {
            return false;
        }
        if (poll_ms > 0u)
        {
            osDelay(poll_ms);
        }
    }
}

/**
 * @brief 组「指令 + 24 位地址」的 4 字节头（地址高字节先发，Read Data (03h) p.26）。
 * @param cmd  指令
 * @param addr 地址
 * @param out  输出 4 字节
 */
static void cmd_addr(uint8_t cmd, uint32_t addr, uint8_t out[4])
{
    out[0] = cmd;
    out[1] = (uint8_t)(addr >> 16); // A23..A16
    out[2] = (uint8_t)(addr >> 8);  // A15..A8
    out[3] = (uint8_t)addr;         // A7..A0
}

/** @brief 持有设备锁后分段读 n 字节；地址与长度范围同 w25q16_read。 */
static bool read_locked(uint32_t addr, uint8_t *buf, size_t n)
{
    if (addr >= W25Q16_SIZE || n > W25Q16_SIZE - addr)
    {
        return false;
    }
    // 分段：每段一次事务，4 字节头之后的字节就是数据
    while (n > 0u)
    {
        size_t k = n < W25Q16_XFER_DATA ? n : W25Q16_XFER_DATA;
        uint8_t tx[4 + W25Q16_XFER_DATA] = {0};
        uint8_t rx[4 + W25Q16_XFER_DATA];
        cmd_addr(W25Q16_CMD_READ, addr, tx);
        if (!spi1_xfer(&w25q16_dev, tx, rx, 4u + k))
        {
            return false;
        }
        for (size_t i = 0; i < k; i++)
        {
            buf[i] = rx[4u + i];
        }
        addr += (uint32_t)k;
        buf += k;
        n -= k;
    }
    return true;
}

/** @brief 持有设备锁后擦除 addr 所在 4 KiB 扇区，等待期间 SPI1 仍可用于 nRF。 */
static bool erase_locked(uint32_t addr)
{
    if (addr >= W25Q16_SIZE)
    {
        return false;
    }
    // 写使能 → 20h + 扇区地址 → 等 BUSY 清零（期间让出 CPU）
    uint8_t tx[4];
    cmd_addr(W25Q16_CMD_SECTOR_ERASE, addr & ~(W25Q16_SECTOR - 1u), tx);
    return write_enable() && spi1_xfer(&w25q16_dev, tx, NULL, sizeof tx) &&
           wait_ready(W25Q16_ERASE_TIMEOUT_MS, W25Q16_ERASE_POLL_MS);
}

/** @brief 持有芯片锁后从 addr 分段写 n 字节，覆盖每一段的写使能、编程和等待。 */
static bool program_locked(uint32_t addr, const uint8_t *data, size_t n)
{
    if (addr >= W25Q16_SIZE || n > W25Q16_SIZE - addr)
    {
        return false;
    }
    // 分段：每段不超过 56 字节，也不跨页（跨页时地址会在页内回卷，写坏本页开头，Page Program (02h) p.33）
    while (n > 0u)
    {
        size_t page_left = W25Q16_PAGE - (addr % W25Q16_PAGE);
        size_t k = n < W25Q16_PROG_CHUNK ? n : W25Q16_PROG_CHUNK;
        if (k > page_left)
        {
            k = page_left;
        }
        uint8_t tx[4 + W25Q16_PROG_CHUNK];
        cmd_addr(W25Q16_CMD_PAGE_PROGRAM, addr, tx);
        for (size_t i = 0; i < k; i++)
        {
            tx[4u + i] = data[i];
        }
        if (!write_enable() || !spi1_xfer(&w25q16_dev, tx, NULL, 4u + k) ||
            !wait_ready(W25Q16_PROG_TIMEOUT_MS, 1u)) /* 忙时让出一个 1 ms tick。 */
        {
            return false;
        }
        addr += (uint32_t)k;
        data += k;
        n -= k;
    }
    return true;
}

/** @brief 任务独占 Flash 芯片并等其空闲；覆盖 MCU 单独复位、上次操作未结束的情形。
 * @return true 时调用者须释放设备锁。此处及 BUSY 等待期间不持有 SPI1 总线锁。
 */
static bool acquire_ready(void)
{
    if (osMutexAcquire(flash_lock, osWaitForever) != osOK)
        return false;
    if (wait_ready(W25Q16_ERASE_TIMEOUT_MS, W25Q16_ERASE_POLL_MS))
        return true;
    osMutexRelease(flash_lock);
    return false;
}

bool w25q16_read_jedec_id(uint8_t id[W25Q16_JEDEC_ID_LEN])
{
    if (!acquire_ready())
        return false;
    bool ok = read_id_locked(id);
    osMutexRelease(flash_lock);
    return ok;
}

bool w25q16_read(uint32_t addr, uint8_t *buf, size_t n)
{
    if (!acquire_ready())
        return false;
    bool ok = read_locked(addr, buf, n);
    osMutexRelease(flash_lock);
    return ok;
}

bool w25q16_program(uint32_t addr, const uint8_t *data, size_t n)
{
    if (!acquire_ready())
        return false;
    bool ok = program_locked(addr, data, n);
    osMutexRelease(flash_lock);
    return ok;
}

bool w25q16_erase_sector(uint32_t addr)
{
    if (!acquire_ready())
        return false;
    bool ok = erase_locked(addr);
    osMutexRelease(flash_lock);
    return ok;
}
