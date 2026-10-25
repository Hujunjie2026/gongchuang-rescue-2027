/**
 * @file time_sync.h
 * @brief MaixCAM2 ⇄ STM32 时钟偏移估计：由 TIME_SYNC 请求/应答的时间戳算往返时间和偏移，滑动中位数平滑。模块前缀 time_sync_。
 *
 * 纯 C，不依赖 HAL，可在电脑上测试（tests/test_time_sync.c）。
 * 依据：Docs/protocols/maixcam-stm32.md v0.2 §4。
 *
 * 原理速读：
 *   STM32 在 t_req 发请求（帧里带上 t_req），相机在收到时记下自己的时钟 cam_us 并立即回复，
 *   STM32 在 t_resp 收到应答。若来回两段路程耗时相同，相机收到请求的时刻在 STM32 时钟上约为
 *   t_mid = t_req + RTT/2（RTT = t_resp − t_req），于是两个时钟之差
 *     offset = cam_us − t_mid     （「相机时钟 − STM32 时钟」）
 *   之后任何相机时刻都能换算到 STM32 时钟：t_mcu = cam_us − offset。
 *   误差主要来自两段路程不对称，最多 RTT/2；所以 RTT 异常大（排队、重发）的样本直接丢弃，
 *   再对最近若干个样本取中位数，个别离群值不会把估计拉偏。
 *   两边都是 u32 µs、约 71.6 分钟回绕一次：所有差值都按 32 位无符号相减再解释为有符号数，跨回绕也对。
 *
 * 参考资料：
 *   - F. Cristian, Probabilistic clock synchronization, Distributed Computing 3(3):146–158, 1989
 *     —— 「往返时间的一半估计单程延迟」这一方法的原始论文
 *   - RFC 5905（NTPv4）§8 https://www.rfc-editor.org/rfc/rfc5905#section-8 —— 偏移 θ、往返 δ 的公式，
 *     以及「往返时间越短的样本越可信」的取舍（本模块用 RTT 上限 + 中位数做了简化）
 */
#ifndef TIME_SYNC_H
#define TIME_SYNC_H

#include <stdbool.h>
#include <stdint.h>

/** 滑动中位数的窗口长度（个样本），取奇数让中位数唯一；1 Hz 请求时约覆盖最近 9 s */
#define TIME_SYNC_WINDOW 9u
/** 接受样本的最大往返时间（µs）：921600 bps 下请求 13 字节 + 应答 17 字节的线上传输约 0.33 ms，
 *  加上两边处理延迟，正常应在几 ms 内；超过 20 ms 说明排队或调度异常，误差上限（RTT/2）太大，丢弃 */
#define TIME_SYNC_MAX_RTT_US 20000u

/** 估计器状态；调用方分配。last_rtt_us、accepted、rejected 可以直接读取（只读）；其余字段只通过下面的函数访问 */
typedef struct
{
    int32_t offsets[TIME_SYNC_WINDOW]; /**< 最近若干个有效样本的偏移（µs，环形存放） */
    uint32_t count;                    /**< 窗口里的有效样本数，0..TIME_SYNC_WINDOW */
    uint32_t next;                     /**< 下一个样本写入的位置 */
    uint32_t last_rtt_us;              /**< 最近一个样本（不论是否被接受）的往返时间，µs */
    uint32_t accepted;                 /**< 累计接受的样本数 */
    uint32_t rejected;                 /**< 累计因 RTT 过大丢弃的样本数 */
} time_sync_t;

/**
 * @brief 初始化（或清空）估计器。
 * @param ts 估计器
 */
void time_sync_init(time_sync_t *ts);

/**
 * @brief 加入一组请求/应答时间戳。
 * @param ts     估计器
 * @param t_req  STM32 发请求的时刻（应答里原样返回的 mcu_us），µs
 * @param cam_us 相机收到请求时刻的本地时钟，µs
 * @param t_resp STM32 收到应答的时刻，µs
 * @return 样本被接受返回 true；RTT 超过 TIME_SYNC_MAX_RTT_US 被丢弃返回 false
 *
 * 纯计算，不可重入（同一个 ts 只能有一个调用者），不能在中断里调用。
 */
bool time_sync_add(time_sync_t *ts, uint32_t t_req, uint32_t cam_us, uint32_t t_resp);

/**
 * @brief 当前偏移估计：窗口内有效样本的中位数。
 * @param ts         估计器
 * @param offset_us  输出：「相机时钟 − STM32 时钟」，µs（按 32 位补码解释，跨回绕也对）
 * @return 至少有 1 个有效样本返回 true；还没有样本返回 false（offset_us 不变）
 */
bool time_sync_offset(const time_sync_t *ts, int32_t *offset_us);

/**
 * @brief 把相机时刻换算成 STM32 时刻：t_mcu = cam_us − offset。
 * @param offset_us 偏移（time_sync_offset 的结果）
 * @param cam_us    相机时钟，µs
 * @return 对应的 STM32 时钟，µs（32 位回绕）
 *
 * 纯函数。
 */
uint32_t time_sync_cam_to_mcu(int32_t offset_us, uint32_t cam_us);

#endif /* TIME_SYNC_H */
