/**
 * @file motor.h
 * @brief 底盘两路直流电机（MG370）的驱动：WHEELTEC D157B 模块上的两片 AT8236，TIM1 四路 PWM。模块前缀 motor_。
 *
 * 依据：
 *   - 接线：Docs/hardware/pinmap.md §2：AIN1/AIN2/BIN1/BIN2 = TIM1 CH1–CH4 = PE9/PE11/PE13/PE14；
 *     D157B 原理图：AIN1/AIN2 → U2（电机 A）的 IN1/IN2，BIN1/BIN2 → U3（电机 B）的 IN1/IN2。
 *   - PWM：10 kHz（168 MHz / 16800，Code/Firmware/README.md §1.6）。
 *   - 输入逻辑与衰减模式（慢衰减）：见 motor_calc.h。
 *
 * 安全：上电默认两路滑行（IN1 = IN2 = 0）。motor_set_timed() 的到时停车由 TIM6 的 1 ms 时基中断
 * （motor_tick_1ms）保证，不依赖任何任务，所以命令行任务卡死时电机也会按时停下；
 * Error_Handler 和 HardFault 里也会调用 motor_stop_all()。
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

/** 电机编号：电机 A = D157B「电机A接口」（编码器 E1），电机 B =「电机B接口」（编码器 E2） */
typedef enum
{
    MOTOR_A = 0,
    MOTOR_B = 1,
    MOTOR_COUNT, /**< 电机个数，不是一个有效编号 */
} motor_id_t;

/**
 * @brief 启动 TIM1 四路 PWM 输出，两路电机都处于滑行。
 *
 * 必须在 MX_TIM1_Init() 之后调用一次（app_start()）。在此之前（复位期间、MX_TIM1_Init 之后、本函数之前）
 * TIM1 的通道输出都没有使能（CCxE = 0、MOE = 0、OSSI = 0 → 输出不受定时器驱动，引脚浮空，
 * 参考手册中文版 §14.4.18 TIMx_BDTR、表 73 OCx/OCxN 输出控制位，p.382），IN1/IN2 由 AT8236 内部
 * 100 kΩ 下拉保持为 0（芯片手册 p.2「内置下拉电阻」、p.4 Rpd），所以同样是滑行。
 * 启动失败（只可能是 HAL 状态不对，属于配置错误）时进入 Error_Handler()。不能在中断里调用。
 */
void motor_init(void);

/**
 * @brief 设置一个电机的占空比，持续生效，直到下一次设置。
 * @param id            MOTOR_A 或 MOTOR_B；其他值忽略
 * @param duty_permille 占空比，单位 ‰，−1000..1000，超出部分钳位；0 = 滑行。
 *                      正值的物理转向由 motor.c 的 MOTOR_x_SIGN 决定（装车后实测再定，目标是正值 = 车向前）
 *
 * 会取消这个电机上未到时的 motor_set_timed()。两路比较值在屏蔽中断、并暂停 TIM1 更新事件的情况下写入，
 * 不会出现「一路是新值、一路是旧值」的 PWM 周期。耗时约 1 µs，可在任务、中断、故障处理里调用，可重入。
 */
void motor_set(motor_id_t id, int32_t duty_permille);

/**
 * @brief 设置一个电机的占空比，duration_ms 毫秒后自动滑行停车（台架命令 motor 用，属于人工控制）。
 * @param id            MOTOR_A 或 MOTOR_B；其他值忽略
 * @param duty_permille 同 motor_set()
 * @param duration_ms   持续时间，单位 ms，1..UINT32_MAX；传 0 等同于立即停车
 * @return 已执行返回 true；motor_lock_manual() 之后一律拒绝、不动电机，返回 false
 *
 * 到时停车在 motor_tick_1ms()（TIM6 中断）里完成，误差 ≤ 1 ms，与调用者是否还在运行无关。
 * 再次调用会重新计时。可在任务里调用，不能在中断里调用（没有必要，也避免与时基中断重入）。
 */
bool motor_set_timed(motor_id_t id, int32_t duty_permille, uint32_t duration_ms);

/**
 * @brief 调试模式下独立控制两条履带，到时或心跳超时后同时滑行。无线协议见 nrf-link.md。
 * @param motion_seq 本次动作的命令序号，0..65535；调用前由协议层处理重复动作。
 * @param left_permille 左履带占空比，−300..300‰，正为向前、0 为滑行。
 * @param right_permille 右履带占空比，与左侧采用同一物理方向约定。
 * @param duration_ms 本次动作的总时长，1..65535 ms。两侧占空比和时长全为 0 时立即停车。
 * @return true 表示已设置两路输出；参数越界或比赛锁闭合时返回 false，保持现有输出。
 * 仅在任务里调用，临界区内同时设置双轮 PWM、总时限及首个 500 ms 心跳期限。
 */
bool motor_test_wheels(uint16_t motion_seq, int16_t left_permille, int16_t right_permille, uint16_t duration_ms);

/**
 * @brief 用首个或向前推进的心跳序号续 500 ms。仅无线任务调用，总时限不变。
 * @param motion_seq 要续期的动作命令序号，0..65535。
 * @param keep_seq 本心跳的协议命令序号，0..65535。可回绕，最新序号的重传只确认、不续期。
 * @return true 表示确认新心跳或最近一个心跳，false 表示已停车、动作失配或心跳过旧。
 */
bool motor_test_keep(uint16_t motion_seq, uint16_t keep_seq);

/**
 * @brief 进入比赛模式时调用：两路电机滑行，并从此拒绝人工定时控制及无线点动，直到复位。
 *
 * 和 motor_set_timed() 的检查在同一个关中断临界区里，所以命令行任务即使已经通过了比赛模式把关、
 * 又被抢占，恢复后也启动不了电机（命令把关的「先查后做」竞争在这一层兜底）。
 * motor_set() 不受影响，它留给比赛中的控制任务。可在任务里调用，可重入。
 */
void motor_lock_manual(void);

/**
 * @brief 两路电机立即滑行，并取消所有定时。
 *
 * 只写寄存器、不依赖 HAL 状态和 RTOS，可在任务、中断、Error_Handler、HardFault 里调用。
 * 新的比较值在下一个 PWM 周期开始时生效（≤ 100 µs，CCR 预装载）。
 */
void motor_stop_all(void);

/**
 * @brief 1 ms 节拍：给 motor_set_timed() 倒计时，到时把电机设为滑行。
 *
 * 只能由 TIM6 时基中断调用（Core/Src/main.c HAL_TIM_PeriodElapsedCallback 的 USER CODE 区），
 * 每 1 ms 一次，耗时约 1 µs。motor_init() 之前被调用时什么也不做。
 */
void motor_tick_1ms(void);

#endif /* MOTOR_H */
