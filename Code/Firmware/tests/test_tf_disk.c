/** @file test_tf_disk.c @brief 无卡、短写/拔卡、只读卡和无对齐约束的块 I/O；不访问串口。 */
#include "diskio.h"
#include "sdio.h"
#include "unity.h"
#include "tf_archive.h"
#include "archive_clock.h"
#include "sample_log.h"
#include <stdbool.h>
#include <string.h>

SD_HandleTypeDef hsd;
/** @brief 本目标只测介质，不校时。 */
archive_clock_snapshot_t archive_clock_snapshot(void) { return (archive_clock_snapshot_t){0}; }
static bool present, protected_card, suppress_irq;
static uint32_t tick, aborts;
static DMA_HandleTypeDef rx, tx;
static uint8_t media[10 * 512];

uint32_t osKernelGetTickCount(void) { return tick; }
void osDelay(uint32_t ticks) { tick += ticks; }
HAL_StatusTypeDef HAL_SD_Init(SD_HandleTypeDef *card)
{
    card->SdCard.LogBlockNbr = sizeof media / 512;
    card->State = HAL_SD_STATE_READY;
    card->SdCard.CardVersion = present ? CARD_V2_X : CARD_V1_X;
    card->ErrorCode = present ? 0u : HAL_SD_ERROR_UNSUPPORTED_FEATURE;
    card->hdmarx = &rx; card->hdmatx = &tx;
    return present ? HAL_OK : HAL_ERROR;
}
unsigned SDMMC_CmdAppCommand(unsigned instance, unsigned rca)
{
    (void)instance; (void)rca; return present ? 0u : HAL_SD_ERROR_CMD_RSP_TIMEOUT;
}
unsigned HAL_DMA_GetState(DMA_HandleTypeDef *stream) { return stream->state; }
HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *stream) { stream->state = HAL_DMA_STATE_READY; return HAL_OK; }
HAL_StatusTypeDef HAL_SD_DeInit(SD_HandleTypeDef *card) { card->State = HAL_SD_STATE_RESET; return HAL_OK; }
HAL_StatusTypeDef HAL_SD_Abort(SD_HandleTypeDef *card) { (void)card; ++aborts; return HAL_OK; }
HAL_StatusTypeDef HAL_SD_ConfigWideBusOperation(SD_HandleTypeDef *card, unsigned width)
{
    (void)card; return width == SDIO_BUS_WIDE_4B ? HAL_OK : HAL_ERROR;
}
HAL_StatusTypeDef HAL_SD_GetCardCSD(SD_HandleTypeDef *card, HAL_SD_CardCSDTypeDef *csd)
{
    (void)card; csd->TempWrProtect = protected_card; return HAL_OK;
}
HAL_SD_CardStateTypeDef HAL_SD_GetCardState(SD_HandleTypeDef *card)
{
    (void)card; return present ? HAL_SD_CARD_TRANSFER : HAL_SD_CARD_ERROR;
}
HAL_StatusTypeDef HAL_SD_ReadBlocks_DMA(SD_HandleTypeDef *card, uint8_t *buf, uint32_t first, uint32_t n)
{
    memcpy(buf, media + first * 512u, n * 512u);
    rx.state = suppress_irq ? HAL_DMA_STATE_BUSY : HAL_DMA_STATE_READY;
    if (!suppress_irq) HAL_SD_RxCpltCallback(card);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SD_WriteBlocks_DMA(SD_HandleTypeDef *card, uint8_t *buf, uint32_t first, uint32_t n)
{
    memcpy(media + first * 512u, buf, n * 512u);
    if (!suppress_irq) HAL_SD_TxCpltCallback(card);
    return HAL_OK;
}
void setUp(void) { present = true; protected_card = suppress_irq = false; tick = aborts = 0; }
void tearDown(void) {}

/** @brief 在没有卡、插卡及写保护时分别确认公开状态；读卡失败不会冒充可用。 */
static void test_probe_and_protect(void)
{
    present = false;
    TEST_ASSERT_BITS_HIGH(STA_NOINIT | STA_NODISK, disk_initialize(0));
    TEST_ASSERT_BITS_HIGH(STA_NODISK, disk_status(0));
    TEST_ASSERT_FALSE(tf_archive_init()); /* 真实 FatFs 挂载沿用真实块层返回的无应答位。 */
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_ABSENT, tf_archive_media_state());
    TEST_ASSERT_EQUAL_INT(RES_NOTRDY, disk_read(0, media, 0, 1));
    present = protected_card = true;
    TEST_ASSERT_EQUAL_INT(STA_PROTECT, disk_initialize(0));
    TEST_ASSERT_EQUAL_INT(RES_WRPRT, disk_write(0, media, 0, 1));
}

/** @brief 有应答但没有 FAT32 的卷是介质错误，不得按无卡放行开轮。 */
static void test_bad_volume_is_not_empty_slot(void)
{
    memset(media, 0, sizeof media);
    TEST_ASSERT_FALSE(tf_archive_init());
    TEST_ASSERT_EQUAL_UINT8(SAMPLE_MEDIA_IO, tf_archive_media_state());
}

/** @brief 十块跨八块 DMA 缓冲区边界，用户缓冲非字对齐，仍要逐字节往返一致。 */
static void test_multisector_and_bounds(void)
{
    static uint8_t io[sizeof media + 1];
    TEST_ASSERT_EQUAL_INT(0, disk_initialize(0));
    for (size_t i = 1; i < sizeof io; ++i) io[i] = (uint8_t)(i * 17u);
    TEST_ASSERT_EQUAL_INT(RES_OK, disk_write(0, io + 1, 0, 10));
    memset(io, 0, sizeof io);
    TEST_ASSERT_EQUAL_INT(RES_OK, disk_read(0, io + 1, 0, 10));
    for (size_t i = 1; i < sizeof io; ++i) TEST_ASSERT_EQUAL_UINT8((uint8_t)(i * 17u), io[i]);
    TEST_ASSERT_EQUAL_INT(RES_PARERR, disk_write(0, io, 9, 2));
}

/** @brief 等不到 DMA 完成或在同步时拔卡，限时退出，本次卷失效。 */
static void test_timeout_and_removal(void)
{
    TEST_ASSERT_EQUAL_INT(0, disk_initialize(0));
    suppress_irq = true;
    TEST_ASSERT_EQUAL_INT(RES_ERROR, disk_read(0, media, 0, 1));
    TEST_ASSERT_EQUAL_UINT32(1, aborts);
    TEST_ASSERT_EQUAL_UINT32(HAL_DMA_STATE_READY, rx.state);
    TEST_ASSERT_BITS_HIGH(STA_NOINIT, disk_status(0));
    TEST_ASSERT_EQUAL_INT(0, disk_initialize(0));
    present = false;
    TEST_ASSERT_EQUAL_INT(RES_ERROR, disk_ioctl(0, CTRL_SYNC, NULL));
    TEST_ASSERT_BITS_HIGH(STA_NOINIT, disk_status(0));
}
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_probe_and_protect);
    RUN_TEST(test_bad_volume_is_not_empty_slot);
    RUN_TEST(test_multisector_and_bounds);
    RUN_TEST(test_timeout_and_removal);
    return UNITY_END();
}
