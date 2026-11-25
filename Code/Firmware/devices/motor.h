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

/** 本轮固件有线、无线和预装台架测试的占空比上限（‰）。 */
#define MOTOR_TEST_MAX_PERMILLE 800
/** 本地控制刷新最多保持 100 ms（本轮台架策略，独立于无线保活）。 */
#define MOTOR_ROUTE_REFRESH_MAX_MS 100u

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
 *                      原始电机通道，当前实车 A 正向为右履带前进，B 正向为左履带后退。
 *
 * 人工锁存、KEY1 禁启或路线独占期间忽略；其余时候会取消这个电机上未到时的 motor_set_timed()。两路比较值在屏蔽中断、并暂停 TIM1 更新事件的情况下写入，
 * 不会出现「一路是新值、一路是旧值」的 PWM 周期。耗时约 1 µs，可在任务、中断、故障处理里调用，可重入。
 */
void motor_set(motor_id_t id, int32_t duty_permille);

/**
 * @brief 设置一个电机的占空比，duration_ms 毫秒后自动滑行停车（台架命令 motor 用，属于人工控制）。
 * @param id            MOTOR_A 或 MOTOR_B；其他值忽略
 * @param duty_permille 有符号占空比，−800..800‰；超出范围拒绝。
 * @param duration_ms   持续时间，单位 ms，1..UINT32_MAX；传 0 等同于立即停车
 * @return 已执行返回 true；超出测试范围、路线独占或 motor_lock_manual() 之后返回 false。
 *
 * 到时停车在 motor_tick_1ms()（TIM6 中断）里完成，误差 ≤ 1 ms，与调用者是否还在运行无关。
 * 再次调用会重新计时。可在任务里调用，不能在中断里调用（没有必要，也避免与时基中断重入）。
 */
bool motor_set_timed(motor_id_t id, int32_t duty_permille, uint32_t duration_ms);

/**
 * @brief 调试模式下独立控制两条履带，到时或心跳超时后同时滑行。无线协议见 nrf-link.md。
 * @param motion_seq 本次动作的命令序号，0..65535；调用前由协议层处理重复动作。
 * @param left_permille 左履带占空比，−800..800‰，正为向前、0 为滑行。
 * @param right_permille 右履带占空比，与左侧采用同一物理方向约定。
 * @param duration_ms 本次动作的总时长，1..65535 ms。两侧占空比和时长全为 0 时立即停车。
 * @return true 表示已设置两路输出；参数越界、比赛锁闭合或路线独占时请求运动返回 false。
 *         调试态全零停车也撤销当前路线。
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

/** @brief 显式 START 仅可领取已命令双轮滑行的空闲驱动。
 * @param generation 请求入队时的全局停车序号；过期请求无权领取。
 * @return 已取得自主独占权为 true；代数过期、KEY1 禁启、输出或定时非空闲时返回 false。
 * @note 领取保持原 PWM 和计时。首次换段或输出前可持续滑行预检，全局停车可撤销。
 *       每个 START 只领取一次；预检或刷新中失去所有权即结束本趟。
 */
bool motor_route_claim(uint32_t generation);

/** @brief 读取路线当前所有权，供 runner 检查本拍能否继续，末拍以 release 返回值为准。
 * @return 拥有本地控制权为 true；仅为瞬时快照，不续期。可从任务或中断调用。
 */
bool motor_route_owned(void);

/** @brief 在已领取的路线内显式换段，两轮先滑行；从本次调用开始计段的绝对时限。
 * @param duration_ms 1..65535 ms；0 为无效输入，撤销本次路线。
 * @return 成功为 true；失去所有权后不能通过本函数续段。仅由路线任务在段边界调用。
 * @note 正常段末 TIM6 先滑行，剩余本地租期内允许显式换段；租期耗尽即释放。
 *       上层 10 ms 节拍宜传 80 ms 刷新租期，段时长独立传给本函数。
 */
bool motor_route_begin_segment(uint16_t duration_ms);

/** @brief 设置物理左右履带的本段输出，同时续本地控制时限；不依赖无线心跳。
 * @param left 左履带，单位 ‰，正为前进，超出 ±800 钳位。
 * @param right 右履带，同左侧。
 * @param valid_ms 本次输出有效期 1..65535 ms，最多保持 MOTOR_ROUTE_REFRESH_MAX_MS；
 *        未显式 begin_segment 时，claim 后的第一次 apply 同时以此值锁定段时长。
 *        后续刷新不能推迟段截止时间；0 表示错误，立即撤销。
 * @return 已装载输出为 true；所有权已失效或参数无效为 false。仅由唯一路线任务调用；
 *         false 即结束本趟，迟到的刷新不能恢复输出。
 */
bool motor_route_apply(int16_t left, int16_t right, uint16_t valid_ms);

/** 路线首次失去驱动权的方式；成功领取下一轮才重新开始判定。 */
typedef enum {
    MOTOR_ROUTE_LOST,      /**< TIM6 租期耗尽或段参数无效。 */
    MOTOR_ROUTE_RELEASED,  /**< 路线任务已主动释放。 */
    MOTOR_ROUTE_STOPPED    /**< 全局停车（含 KEY1）先撤销了本轮所有权。 */
} motor_route_end_t;

/** @brief 原子释放并返回本轮首个撤销结果；路线任务调用，无参数。
 * 若仍持有则立即滑行；若已撤销，返回锁存原因并保留后继输出。
 * STOP 和自然释放使用同一中断临界区，迟到的 STOP 不改变已经释放的结果。
 */
motor_route_end_t motor_route_release(void);

/**
 * @brief 锁住所有人工输出到复位，撤销旧人工动作，已在运行的自主路线保留原期限。
 *
 * 和 motor_set_timed() 的检查在同一个关中断临界区里，所以命令行任务即使已经通过了比赛模式把关、
 * 又被抢占，恢复后也启动不了电机（命令把关的「先查后做」竞争在这一层兜底）。
 * 锁后仅自主路线可领取驱动。可在任务里调用，可重入。
 */
void motor_lock_manual(void);

/** @brief 设置 KEY1 电平联锁，两个边沿均撤销旧代数和输出；重复同电平无副作用。
 * @param held 按下或消抖松开前为 true。无返回值，由 safety 任务调用。 */
void motor_route_stop_hold(bool held);

/**
 * @brief 两路电机立即滑行，并取消所有定时。
 *
 * 只写寄存器、不依赖 HAL 状态和 RTOS，可在任务、中断、Error_Handler、HardFault 里调用。
 * 新的比较值在下一个 PWM 周期开始时生效（≤ 100 µs，CCR 预装载）。
 */
void motor_stop_all(void);

/** @brief 读取显式全局停车代数。无参数，任务及中断均可调用，保留调用前的中断状态。
 * @return uint32_t 快照，按模 2^32 递增。全局 stop、成功的无线全零、有线零命令撤销无线双轮、
 *         KEY0 锁均递增；单轮滑行、普通路线释放和 TIM6 自然到期保持原值。
 * @note START 入队时保存快照；处理时在同一短临界区内比较相等并领取，拒绝跨停车的旧请求。
 */
uint32_t motor_stop_generation(void);

/**
 * @brief 1 ms 节拍：给 motor_set_timed() 倒计时，到时把电机设为滑行。
 *
 * 只能由 TIM6 时基中断调用（Core/Src/main.c HAL_TIM_PeriodElapsedCallback 的 USER CODE 区），
 * 每 1 ms 一次，耗时约 1 µs。motor_init() 之前被调用时什么也不做。
 */
void motor_tick_1ms(void);

#endif /* MOTOR_H */
