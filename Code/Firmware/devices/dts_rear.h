/** @file dts_rear.h
 * @brief 后侧 DTS6012M，PF3/SCL、PF4/SDA 独占软件 I²C；见用户手册 V1.6 §8–11。
 */
#ifndef DTS_REAR_H
#define DTS_REAR_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 用只读测试值识别默认地址的模块，然后启动连续测距。
 * @return 已收到启动应答并完成 STOP 返回 true；失败后可再次调用。
 * @note 单任务独占，非中断、不可重入；在 time_init() 和 RTOS 启动后调用。
 *       CubeMX 应配置普通开漏输出、无上下拉，初始输出高（释放）。模块提供上拉。
 *       SCL 可释放而 SDA 卡低时最多补 9 拍并尝试 STOP；总线恢复后重新读身份。
 */
bool dts_rear_begin(void);

/** @brief 取得一次总线连读的原始距离，无目标也算完成一次读取。
 * @param mm 非空，成功时写入原始 0–65535 mm；仅 200–20000 mm 在本车使用量程内。
 * @return 完整读完并成功 STOP 返回 true；尚未就绪或通信失败返回 false，保留输出。
 * @note 与 begin 同任务。成功 begin 或上次成功 read 结束至少 20 ms 后再读；
 *       无缓存。未接模组的帧完成脉冲，仅靠两个引脚无法识别内部测量冻结。
 */
bool dts_rear_read(uint16_t *mm);

#endif
