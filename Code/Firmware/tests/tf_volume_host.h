/** @file tf_volume_host.h @brief 主机内存 FAT32 测试盘；不枚举或打开任何真实磁盘。 */
#ifndef TF_VOLUME_HOST_H
#define TF_VOLUME_HOST_H
#include <stdbool.h>
/** @brief 初始化 65536 簇的内存卷，初始仅保留 FAT32 根目录。主机单线程调用。 */
void tf_volume_reset(void);
/** @brief 模拟插入／拔出；内容保留。 */
void tf_volume_present(bool present);
/** @brief 从指定次数之后的写事务起模拟 I/O 故障，-1 取消故障。 */
void tf_volume_fail_after(int writes);
#endif
