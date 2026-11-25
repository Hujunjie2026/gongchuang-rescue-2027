/** @file tf_disk.c
 * @brief FatFs 卷 0 的 SDIO 块设备。参见核心板原理图 TF 卡槽、STM32CubeF4 1.28.3 HAL SD DMA。
 * 仅文件系统所有者任务调用 Disk I/O。卡响应初始化后才发布就绪，I/O 失败使本次挂载失效。
 */
#include "diskio.h"
#include "cmsis_os.h"
#include "sdio.h"
#include <stdbool.h>
#include <string.h>

enum { SECTOR_BYTES = 512, BATCH_SECTORS = 8, IO_TIMEOUT_MS = 1500 };
/* F407 的 DMA 不能访问 CCM；此静态对齐缓存放在普通 SRAM，调用者内存可以未对齐。 */
/* DMA2 配为 INC4/WORD：16 B 对齐使一次突发不会跨越 AHB 的 1 KiB 边界（RM0090 §10）。 */
static _Alignas(16) uint32_t dma_buf[BATCH_SECTORS * SECTOR_BYTES / sizeof(uint32_t)];
static DSTATUS state = STA_NOINIT;
static volatile int completion;

/** @brief SDIO/DMA 中断发布完成标志，参数由 HAL 提供，无阻塞。 */
void HAL_SD_RxCpltCallback(SD_HandleTypeDef *card)
{
    if (card == &hsd) completion = 1;
}

/** @brief 写完成指主机已发出数据；卡忙由任务再检查。仅 HAL 中断调用。 */
void HAL_SD_TxCpltCallback(SD_HandleTypeDef *card)
{
    if (card == &hsd) completion = 1;
}

/** @brief HAL 检出 CRC、超时或 DMA 故障后唤醒同一笔事务的等待者。 */
void HAL_SD_ErrorCallback(SD_HandleTypeDef *card)
{
    if (card == &hsd) completion = -1;
}

/** @brief 等待卡返回可接受块命令的 TRAN 状态，最长 IO_TIMEOUT_MS，只能在任务中调用。 */
static bool ready(void)
{
    uint32_t start = osKernelGetTickCount();
    do
    {
        HAL_SD_CardStateTypeDef card = HAL_SD_GetCardState(&hsd);
        if (card == HAL_SD_CARD_TRANSFER) return true;
        if (card != HAL_SD_CARD_PROGRAMMING && card != HAL_SD_CARD_RECEIVING &&
            card != HAL_SD_CARD_SENDING) return false;
        osDelay(1u); /* 卡内部编程期间让出 CPU 给车载控制和采集。 */
    } while (osKernelGetTickCount() - start < IO_TIMEOUT_MS);
    return false;
}

/** @brief 返回卷 0 的最近介质状态，非法盘号返回 STA_NOINIT；不主动改写卡。 */
DSTATUS disk_status(BYTE drive)
{
    return drive == 0u ? state : STA_NOINIT;
}

/** @brief 探测卡并协商宽总线；任务可在下一轮重新挂载时探测新插入的卡。 */
DSTATUS disk_initialize(BYTE drive)
{
    if (drive != 0u) return STA_NOINIT;
    state = STA_NOINIT;
    if (hsd.State != HAL_SD_STATE_RESET) (void)HAL_SD_DeInit(&hsd);
    /* 识别阶段由 HAL 使用低速 1 线。协商完成后 48 MHz/(2+2)=12 MHz、4 位。 */
    hsd.Instance = SDIO;
    hsd.Init.ClockEdge = SDIO_CLOCK_EDGE_RISING;
    hsd.Init.ClockBypass = SDIO_CLOCK_BYPASS_DISABLE;
    hsd.Init.ClockPowerSave = SDIO_CLOCK_POWER_SAVE_DISABLE;
    hsd.Init.BusWide = SDIO_BUS_WIDE_1B;
    hsd.Init.HardwareFlowControl = SDIO_HARDWARE_FLOW_CONTROL_DISABLE;
    hsd.Init.ClockDiv = 2u;
    hsd.SdCard.CardVersion = UINT32_MAX; /* 区分本次 CMD8 探测与上次成功识卡的版本。 */
    if (HAL_SD_Init(&hsd) != HAL_OK)
    {
        // ST 的 SD_PowerON 将 ACMD41 前的 CMD55 失败归为 UNSUPPORTED_FEATURE。
        // CMD8 没有应答时，再问一次 CMD55；仅无应答才归类为空槽/无响应卡。
        if (hsd.SdCard.CardVersion == CARD_V1_X &&
            (hsd.ErrorCode == HAL_SD_ERROR_UNSUPPORTED_FEATURE || hsd.ErrorCode == HAL_SD_ERROR_CMD_RSP_TIMEOUT) &&
            SDMMC_CmdAppCommand(hsd.Instance, 0u) == HAL_SD_ERROR_CMD_RSP_TIMEOUT)
            state |= STA_NODISK;
        return state;
    }
    if (HAL_SD_ConfigWideBusOperation(&hsd, SDIO_BUS_WIDE_4B) != HAL_OK || !ready())
        return STA_NOINIT;
    HAL_SD_CardCSDTypeDef csd = {0};
    if (HAL_SD_GetCardCSD(&hsd, &csd) != HAL_OK) return STA_NOINIT;
    state = (csd.PermWrProtect || csd.TempWrProtect) ? STA_PROTECT : 0u;
    return state;
}

/** @brief 从 sector 起传输 1..BATCH_SECTORS 个 512 B 扇区，等待 IRQ 并校验卡状态。 */
static bool transfer(bool writing, DWORD sector, UINT count)
{
    completion = 0;
    HAL_StatusTypeDef rc = writing ?
        HAL_SD_WriteBlocks_DMA(&hsd, (uint8_t *)dma_buf, sector, count) :
        HAL_SD_ReadBlocks_DMA(&hsd, (uint8_t *)dma_buf, sector, count);
    uint32_t start = osKernelGetTickCount();
    while (rc == HAL_OK && completion == 0 && osKernelGetTickCount() - start < IO_TIMEOUT_MS)
        osDelay(1u);
    if (rc == HAL_OK && completion == 1 && !hsd.ErrorCode && ready()) return true;
    /* 停 DMA 后才允许复用缓存。失败事务不上报成功，由上层封存可恢复前缀。 */
    (void)HAL_SD_Abort(&hsd);
    // HAL 在 CMD17/18 失败路径可能先清 Context，导致上面的 Abort 跳过已启动的 RX DMA。
    DMA_HandleTypeDef *stream = writing ? hsd.hdmatx : hsd.hdmarx;
    if (stream && HAL_DMA_GetState(stream) == HAL_DMA_STATE_BUSY) (void)HAL_DMA_Abort(stream);
    state = STA_NOINIT;
    return false;
}

/** @brief 校验盘号、非空缓冲与整段 LBA 边界，避免区间相加回绕。 */
static DRESULT validate(BYTE drive, const void *buf, DWORD first, UINT count)
{
    if (drive || !buf || !count) return RES_PARERR;
    if (state & STA_NOINIT) return RES_NOTRDY;
    if (first >= hsd.SdCard.LogBlockNbr || count > hsd.SdCard.LogBlockNbr - first) return RES_PARERR;
    return RES_OK;
}

/** @brief 读取从 sector 起的 count 个 512 B 扇区到 buf；唯一文件系统任务串行调用。 */
DRESULT disk_read(BYTE drive, BYTE *buf, DWORD sector, UINT count)
{
    DRESULT rc = validate(drive, buf, sector, count);
    if (rc != RES_OK) return rc;
    while (count)
    {
        UINT n = count > BATCH_SECTORS ? BATCH_SECTORS : count;
        if (!transfer(false, sector, n)) return RES_ERROR;
        memcpy(buf, dma_buf, n * SECTOR_BYTES);
        buf += n * SECTOR_BYTES;
        sector += n;
        count -= n;
    }
    return RES_OK;
}

/** @brief 将 buf 的 count 个 512 B 扇区写入卡，从 sector 起；只读介质返回 RES_WRPRT。 */
DRESULT disk_write(BYTE drive, const BYTE *buf, DWORD sector, UINT count)
{
    DRESULT rc = validate(drive, buf, sector, count);
    if (rc != RES_OK) return rc;
    if (state & STA_PROTECT) return RES_WRPRT;
    while (count)
    {
        UINT n = count > BATCH_SECTORS ? BATCH_SECTORS : count;
        memcpy(dma_buf, buf, n * SECTOR_BYTES);
        if (!transfer(true, sector, n)) return RES_ERROR;
        buf += n * SECTOR_BYTES;
        sector += n;
        count -= n;
    }
    return RES_OK;
}

/** @brief 同步写入或查询卷 0 的扇区数和扇区大小；不提供格式化及擦除操作。 */
DRESULT disk_ioctl(BYTE drive, BYTE cmd, void *buf)
{
    if (drive) return RES_PARERR;
    if (state & STA_NOINIT) return RES_NOTRDY;
    if (cmd == CTRL_SYNC)
    {
        if (ready()) return RES_OK;
        state = STA_NOINIT;
        return RES_ERROR;
    }
    if (!buf) return RES_PARERR;
    if (cmd == GET_SECTOR_COUNT) *(DWORD *)buf = hsd.SdCard.LogBlockNbr;
    else if (cmd == GET_SECTOR_SIZE) *(WORD *)buf = SECTOR_BYTES;
    else return RES_PARERR;
    return RES_OK;
}
