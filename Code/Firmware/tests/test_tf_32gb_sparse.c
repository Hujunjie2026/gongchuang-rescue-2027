/** @file test_tf_32gb_sparse.c @brief 稀疏块设备上的真实 FatFs R0.12c 回归。
 * 卷几何依据 FAT32 BPB、短目录项及簇链格式（参见同目录 tf_volume_host.c）。
 */
#include "diskio.h"
#include "ff.h"
#include "sdio.h"
#include "cmsis_os.h"
#include "unity.h"
#include <stdint.h>
#include <string.h>

_Static_assert(sizeof(DWORD) == 4 && sizeof(LONG) == 4 && sizeof(FSIZE_t) == 4,
               "FAT32 requires 32-bit DWORD, LONG and file offsets on the host and MCU");

/* 32 GB 按卡厂十进制容量。72 个保留扇区使数据区正好结束于最后一个扇区。 */
enum {
    SECTOR_BYTES = 512, CARD_SECTORS = 62500000, CLUSTER_SECTORS = 64,
    RESERVED = 72, FAT_SECTORS = 7628, DATA_LBA = RESERVED + 2 * FAT_SECTORS,
    CLUSTER_BYTES = CLUSTER_SECTORS * SECTOR_BYTES,
    LAST_CLUSTER = 1 + (CARD_SECTORS - DATA_LBA) / CLUSTER_SECTORS,
    LAST_CLUSTER_LBA = CARD_SECTORS - CLUSTER_SECTORS,
    /* 每个占位文件最多 4,096,000,000 B，能放进 FAT32 短目录项的尺寸字段。 */
    FILLER_CLUSTERS = 125000
};
_Static_assert((uint64_t)CARD_SECTORS * SECTOR_BYTES == UINT64_C(32000000000), "32 GB");
_Static_assert((CARD_SECTORS - DATA_LBA) % CLUSTER_SECTORS == 0, "full final cluster");
_Static_assert(FAT_SECTORS * SECTOR_BYTES >= (LAST_CLUSTER + 1) * 4, "FAT capacity");

/* 只为保留区、两份 FAT、根目录和末簇提供 RAM，已占用文件的数据扇区按需读零。 */
static BYTE prefix[DATA_LBA + CLUSTER_SECTORS][SECTOR_BYTES];
static BYTE tail[CLUSTER_SECTORS][SECTOR_BYTES];
static DWORD highest_read, highest_written;

/** @brief 写 FAT32 小端字段，n 取 2 或 4 字节。仅主机测试初始化调用。 */
static void put_le(BYTE *out, unsigned n, uint32_t value)
{
    for (unsigned i = 0; i < n; ++i)
        out[i] = (BYTE)(value >> (8u * i));
}

/** @brief 构造近满 FAT32 卷，八个短名文件占用第 3 簇至倒数第二簇，最后一簇空闲。 */
void setUp(void)
{
    memset(prefix, 0, sizeof prefix);
    memset(tail, 0, sizeof tail);
    highest_read = highest_written = 0;
    /* BPB 描述单卷、双 FAT、根目录簇 2，备份引导扇区在 LBA 6。 */
    BYTE *boot = prefix[0];
    memcpy(boot, "\xEB\x58\x90" "MSDOS5.0", 11);
    put_le(boot + 11, 2, SECTOR_BYTES);
    boot[13] = CLUSTER_SECTORS;
    put_le(boot + 14, 2, RESERVED);
    boot[16] = 2;
    boot[21] = 0xf8;
    put_le(boot + 32, 4, CARD_SECTORS);
    put_le(boot + 36, 4, FAT_SECTORS);
    put_le(boot + 44, 4, 2);
    put_le(boot + 48, 2, 1);
    put_le(boot + 50, 2, 6);
    boot[66] = 0x29;
    memcpy(boot + 71, "SPARSE TESTFAT32   ", 19);
    put_le(boot + 510, 2, 0xaa55);
    memcpy(prefix[6], boot, SECTOR_BYTES);
    /* 空闲数标记为未知，首次 f_getfree 必须遍历 FAT；最后分配簇提示指向卡尾。 */
    BYTE *fsi = prefix[1];
    put_le(fsi, 4, 0x41615252);
    put_le(fsi + 484, 4, 0x61417272);
    put_le(fsi + 488, 4, UINT32_MAX);
    put_le(fsi + 492, 4, LAST_CLUSTER - 1);
    put_le(fsi + 508, 4, 0xaa550000);
    memcpy(prefix[7], fsi, SECTOR_BYTES);

    /* 前三项是介质标记、保留项和根目录。各占位文件有独立的、长度相符的簇链。 */
    put_le(prefix[RESERVED], 4, 0x0ffffff8);
    put_le(prefix[RESERVED] + 4, 4, 0x0fffffff);
    put_le(prefix[RESERVED] + 8, 4, 0x0fffffff);
    unsigned slot = 0;
    for (uint32_t first = 3; first < LAST_CLUSTER; first += FILLER_CLUSTERS) {
        uint32_t count = LAST_CLUSTER - first;
        if (count > FILLER_CLUSTERS) count = FILLER_CLUSTERS;
        BYTE *entry = prefix[DATA_LBA] + 32 * slot;
        memcpy(entry, "FILL0000BIN", 11);
        entry[7] = (BYTE)('0' + slot++);
        entry[11] = AM_ARC;
        put_le(entry + 20, 2, first >> 16);
        put_le(entry + 26, 2, first);
        put_le(entry + 28, 4, count * (uint32_t)CLUSTER_BYTES);
        for (uint32_t cl = first; cl < first + count; ++cl) {
            BYTE *sector = prefix[RESERVED + cl / (SECTOR_BYTES / 4)];
            uint32_t next = cl + 1 == first + count ? 0x0fffffffu : cl + 1;
            put_le(sector + 4 * (cl % (SECTOR_BYTES / 4)), 4, next);
        }
    }
    memcpy(&prefix[RESERVED + FAT_SECTORS], &prefix[RESERVED], FAT_SECTORS * SECTOR_BYTES);
}

/** @brief 清理 FatFs 卷注册。块数据独立于挂载对象。 */
void tearDown(void) { (void)f_mount(NULL, "0:", 0); }

SD_HandleTypeDef hsd;
static uint32_t tick;

/** @brief 返回模拟任务时钟（ms）。 */
uint32_t osKernelGetTickCount(void) { return tick; }
/** @brief 模拟任务让出 ticks 毫秒。 */
void osDelay(uint32_t ticks) { tick += ticks; }
/** @brief 提供 SDHC 的扇区数；卡中内容跨重新初始化保留。 */
HAL_StatusTypeDef HAL_SD_Init(SD_HandleTypeDef *card)
{
    card->SdCard.LogBlockNbr = CARD_SECTORS;
    card->SdCard.CardVersion = CARD_V2_X;
    card->State = HAL_SD_STATE_READY;
    return HAL_OK;
}
/** @brief 模拟重新识卡前的反初始化。 */
HAL_StatusTypeDef HAL_SD_DeInit(SD_HandleTypeDef *card)
{
    card->State = HAL_SD_STATE_RESET;
    return HAL_OK;
}
/** @brief 接受四线总线配置。 */
HAL_StatusTypeDef HAL_SD_ConfigWideBusOperation(SD_HandleTypeDef *card, unsigned width)
{
    return card == &hsd && width == SDIO_BUS_WIDE_4B ? HAL_OK : HAL_ERROR;
}
/** @brief 该测试卡的 CSD 为可写。 */
HAL_StatusTypeDef HAL_SD_GetCardCSD(SD_HandleTypeDef *card, HAL_SD_CardCSDTypeDef *csd)
{
    (void)card;
    *csd = (HAL_SD_CardCSDTypeDef){0};
    return HAL_OK;
}
/** @brief 稀疏卡同步完成传输并立即就绪。 */
HAL_SD_CardStateTypeDef HAL_SD_GetCardState(SD_HandleTypeDef *card)
{
    (void)card;
    return HAL_SD_CARD_TRANSFER;
}
/** @brief 正常识别的卡可响应 CMD55。 */
unsigned SDMMC_CmdAppCommand(unsigned instance, unsigned rca) { (void)instance; (void)rca; return 0; }
/** @brief 查询模拟 DMA 状态。 */
unsigned HAL_DMA_GetState(DMA_HandleTypeDef *stream) { return stream->state; }
/** @brief 结束模拟 DMA 传输。 */
HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *stream) { stream->state = HAL_DMA_STATE_READY; return HAL_OK; }
/** @brief 模拟撤销失败的卡请求。 */
HAL_StatusTypeDef HAL_SD_Abort(SD_HandleTypeDef *card) { (void)card; return HAL_OK; }

/** @brief 输入已校验的 512 B 扇区号；返回物化扇区地址，稀疏空洞返回 NULL。 */
static BYTE *backing(DWORD lba)
{
    if (lba < DATA_LBA + CLUSTER_SECTORS) return prefix[lba];
    if (lba >= LAST_CLUSTER_LBA) return tail[lba - LAST_CLUSTER_LBA];
    return NULL;
}

/** @brief 按 HAL 收到的 lba 读 count 个扇区；拒绝越界，不分配稀疏区域。 */
HAL_StatusTypeDef HAL_SD_ReadBlocks_DMA(SD_HandleTypeDef *card, uint8_t *buf, uint32_t lba, uint32_t count)
{
    if (!buf || !count || lba >= CARD_SECTORS || count > CARD_SECTORS - lba)
        return HAL_ERROR;
    for (UINT i = 0; i < count; ++i, buf += SECTOR_BYTES) {
        BYTE *data = backing(lba + i);
        if (data) memcpy(buf, data, SECTOR_BYTES);
        else memset(buf, 0, SECTOR_BYTES);
    }
    if (lba + count - 1 > highest_read) highest_read = lba + count - 1;
    HAL_SD_RxCpltCallback(card);
    return HAL_OK;
}

/** @brief 仅接受写到已物化区域的有效请求；误写占位文件或卡外将使测试失败。 */
HAL_StatusTypeDef HAL_SD_WriteBlocks_DMA(SD_HandleTypeDef *card, uint8_t *buf, uint32_t lba, uint32_t count)
{
    if (!buf || !count || lba >= CARD_SECTORS || count > CARD_SECTORS - lba)
        return HAL_ERROR;
    for (UINT i = 0; i < count; ++i, buf += SECTOR_BYTES) {
        BYTE *dest = backing(lba + i);
        if (!dest) return HAL_ERROR;
        memcpy(dest, buf, SECTOR_BYTES);
    }
    if (lba + count - 1 > highest_written) highest_written = lba + count - 1;
    HAL_SD_TxCpltCallback(card);
    return HAL_OK;
}

/** @brief 真实 FatFs 在卡尾写满一簇，追加出现短写；换挂载对象后仍可逐字节读回。 */
static void test_last_cluster_survives_full_and_remount(void)
{
    static FATFS first, remounted;
    static BYTE expected[CLUSTER_BYTES], actual[CLUSTER_BYTES];
    FATFS *volume;
    DWORD free_clusters;
    FIL file;
    UINT bytes;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_mount(&first, "0:", 1));
    TEST_ASSERT_EQUAL_INT(FS_FAT32, first.fs_type);
    DWORD sectors = 0;
    TEST_ASSERT_EQUAL_INT(RES_OK, disk_ioctl(0, GET_SECTOR_COUNT, &sectors));
    TEST_ASSERT_EQUAL_UINT32(62500000u, sectors);
    /* 跨卡末边界的两扇区请求须整笔拒绝，不能部分写入。 */
    TEST_ASSERT_EQUAL_INT(RES_PARERR, disk_write(0, expected, sectors - 1u, 2));
    TEST_ASSERT_EQUAL_INT(RES_PARERR, disk_read(0, actual, sectors, 1));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_getfree("0:", &free_clusters, &volume));
    TEST_ASSERT_EQUAL_UINT32(1, free_clusters);
    for (unsigned i = 0; i < sizeof expected; ++i)
        expected[i] = (BYTE)(i + 17 * (i / SECTOR_BYTES));

    /* 只有卡尾还有空间。直接检查块驱动观察到的末扇区，防止低位地址别名也能自读自写。 */
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&file, "0:/TAIL.BIN", FA_CREATE_NEW | FA_WRITE));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_write(&file, expected, sizeof expected, &bytes));
    TEST_ASSERT_EQUAL_UINT32(CLUSTER_BYTES, bytes);
    TEST_ASSERT_EQUAL_UINT32(62499999u, highest_written);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_write(&file, expected, 1, &bytes));
    TEST_ASSERT_EQUAL_UINT32(0, bytes);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&file));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_mount(NULL, "0:", 0));

    /* 重新读目录、FAT 和文件。满卷追加不能增加文件长度或破坏原件。 */
    TEST_ASSERT_EQUAL_INT(FR_OK, f_mount(&remounted, "0:", 1));
    TEST_ASSERT_EQUAL_INT(FR_OK, f_getfree("0:", &free_clusters, &volume));
    TEST_ASSERT_EQUAL_UINT32(0, free_clusters);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_open(&file, "0:/TAIL.BIN", FA_READ));
    TEST_ASSERT_EQUAL_UINT32(CLUSTER_BYTES, f_size(&file));
    highest_read = 0;
    TEST_ASSERT_EQUAL_INT(FR_OK, f_read(&file, actual, sizeof actual, &bytes));
    TEST_ASSERT_EQUAL_UINT32(CLUSTER_BYTES, bytes);
    TEST_ASSERT_EQUAL_UINT32(62499999u, highest_read);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, CLUSTER_BYTES);
    TEST_ASSERT_EQUAL_INT(FR_OK, f_close(&file));
}

/** @brief 独立主机回归入口。返回非零表示 FatFs 行为或块地址与预期不符。 */
int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_last_cluster_survives_full_and_remount);
    return UNITY_END();
}
