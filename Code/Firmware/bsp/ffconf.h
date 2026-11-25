/** @file ffconf.h @brief 核心板 TF 卡文件系统配置。依据 STM32CubeF4 V1.28.3 FatFs R0.12c。 */
#ifndef _FFCONF
#define _FFCONF 68300

/* 单卷 FAT12/16/32，归档使用独占的 8.3 文件名。不创建文件系统或分区。 */
#define _FS_READONLY 0
#define _FS_MINIMIZE 0
#define _USE_STRFUNC 0
#define _USE_FIND 0
#define _USE_MKFS 0
#define _USE_FASTSEEK 0
#define _USE_EXPAND 0
#define _USE_CHMOD 0
#define _USE_LABEL 0
#define _USE_FORWARD 0
#define _CODE_PAGE 437
#define _USE_LFN 0
#define _MAX_LFN 255
#define _LFN_UNICODE 0
#define _STRF_ENCODE 0
#define _FS_RPATH 0
#define _VOLUMES 1
#define _STR_VOLUME_ID 0
#define _MULTI_PARTITION 0
#define _MIN_SS 512
#define _MAX_SS 512
#define _USE_TRIM 0
#define _FS_NOFSINFO 0
#define _FS_TINY 0
#define _FS_EXFAT 0
/* 板上没有已校时的 RTC。目录时间用固定日期，真实采集时间使用记录中的 TIM2 时标。 */
#define _FS_NORTC 1
#define _NORTC_MON 1
#define _NORTC_MDAY 1
#define _NORTC_YEAR 2026
/* 上层在记录、导出和删除之间移交所有权。短名以外的卡上文件由应用保留。 */
#define _FS_LOCK 8
#define _FS_REENTRANT 0
#endif
