/** @file tf_volume_host.c @brief 仅供离线测试用的 FAT32 逻辑卷。启动扇区字段依据 Microsoft FAT32 BPB。 */
#include "tf_volume_host.h"
#include "diskio.h"
#include <string.h>

enum { SECTOR = 512, RESERVED = 32, CLUSTERS = 65536, FAT_SECTORS = 513,
       SECTORS = RESERVED + 2 * FAT_SECTORS + CLUSTERS };
static BYTE media[SECTORS][SECTOR];
static bool online;
static int remaining;

/** @brief 在逻辑引导扇区写一个小端字段，n 为 2 或 4 字节；无对齐要求。 */
static void field(BYTE *dest, unsigned n, unsigned value)
{
    for (unsigned i = 0; i < n; ++i) dest[i] = (BYTE)(value >> (8u * i));
}

void tf_volume_reset(void)
{
    memset(media, 0, sizeof media);
    BYTE *boot = media[0];
    /* 每簇 1 扇区，两个 FAT 副本，根目录在簇 2。 */
    memcpy(boot, "\xEB\x58\x90" "MSDOS5.0", 11);
    field(boot + 11, 2, SECTOR);
    boot[13] = 1;
    field(boot + 14, 2, RESERVED);
    boot[16] = 2;
    boot[21] = 0xF8;
    field(boot + 32, 4, SECTORS);
    field(boot + 36, 4, FAT_SECTORS);
    field(boot + 44, 4, 2);
    field(boot + 48, 2, 1);
    boot[66] = 0x29;
    memcpy(boot + 71, "HOST TEST  FAT32   ", 19);
    boot[510] = 0x55; boot[511] = 0xAA;
    for (int copy = 0; copy < 2; ++copy)
    {
        BYTE *fat = media[RESERVED + copy * FAT_SECTORS];
        field(fat, 4, 0x0ffffff8);
        field(fat + 4, 4, 0x0fffffff);
        field(fat + 8, 4, 0x0fffffff);
    }
    online = true;
    remaining = -1;
}

void tf_volume_present(bool present) { online = present; }
void tf_volume_fail_after(int writes) { remaining = writes; }
DSTATUS disk_status(BYTE drive) { return !drive && online ? 0 : STA_NOINIT; }
DSTATUS disk_initialize(BYTE drive) { return disk_status(drive); }
DRESULT disk_read(BYTE drive, BYTE *buf, DWORD first, UINT count)
{
    if (disk_status(drive)) return RES_NOTRDY;
    if (!buf || first >= SECTORS || !count || count > SECTORS - first) return RES_PARERR;
    memcpy(buf, media[first], (size_t)count * SECTOR);
    return RES_OK;
}
DRESULT disk_write(BYTE drive, const BYTE *buf, DWORD first, UINT count)
{
    if (disk_status(drive)) return RES_NOTRDY;
    if (!buf || first >= SECTORS || !count || count > SECTORS - first) return RES_PARERR;
    if (remaining == 0) return RES_ERROR;
    if (remaining > 0) --remaining;
    memcpy(media[first], buf, (size_t)count * SECTOR);
    return RES_OK;
}
DRESULT disk_ioctl(BYTE drive, BYTE command, void *value)
{
    if (disk_status(drive)) return RES_NOTRDY;
    if (command == CTRL_SYNC) return RES_OK;
    if (!value) return RES_PARERR;
    if (command == GET_SECTOR_COUNT) *(DWORD *)value = SECTORS;
    else if (command == GET_SECTOR_SIZE) *(WORD *)value = SECTOR;
    else return RES_PARERR;
    return RES_OK;
}
