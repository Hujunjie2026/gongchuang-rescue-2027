/**
 * @file fw_version.h
 * @brief 固件版本号，ver 命令打印。每次给板子发布新功能时手动递增。
 *
 * 0.1.0：硬件上电自检固件 v0（主控、串口、FreeRTOS、SPI1、W25Q16、GT-24）。
 */
#ifndef FW_VERSION_H
#define FW_VERSION_H

/** 版本号，语义化版本格式「主.次.修订」 */
#define FW_VERSION "0.1.0"

#endif /* FW_VERSION_H */
