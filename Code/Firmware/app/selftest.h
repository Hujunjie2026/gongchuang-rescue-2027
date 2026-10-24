/**
 * @file selftest.h
 * @brief 硬件上电自检：逐项检查 TIM2 时间戳、W25Q16、GT-24，并把每一项的 PASS/FAIL 和读数打印到串口。
 *
 * 需求与判定标准：Code/Firmware/README.md §8；实测记录：Docs/tests/measurement-guide.md T9。
 * 串口能打出结果本身就证明主控、USART1 和 FreeRTOS 在工作；其余各项见 selftest.c。
 */
#ifndef SELFTEST_H
#define SELFTEST_H

/** selftest_last_result() 的取值 */
typedef enum
{
    SELFTEST_NOT_RUN = -1, /**< 上电后还没跑过 */
    SELFTEST_FAIL = 0,     /**< 最近一次至少有一项失败 */
    SELFTEST_PASS = 1,     /**< 最近一次全部通过 */
} selftest_result_t;

/**
 * @brief 执行一次完整自检，并把结果逐项打印。
 * @return 全部通过返回 SELFTEST_PASS，否则返回 SELFTEST_FAIL
 *
 * 耗时约 15 ms（其中 TIM2 检查要等 11 个系统节拍）。只能在任务里调用，不能在中断里调用；
 * 要求调用前已过 nRF24L01+ 的上电复位时间（NRF24_POR_MS）。不可重入：同一时刻只允许一个任务调用。
 */
selftest_result_t selftest_run(void);

/**
 * @brief 最近一次自检的结果，心跳任务据此决定 LED1 是否常亮。
 * @return 见 selftest_result_t
 *
 * 只读一个 int 大小的枚举变量，可在任意任务里调用。
 */
selftest_result_t selftest_last_result(void);

#endif /* SELFTEST_H */
