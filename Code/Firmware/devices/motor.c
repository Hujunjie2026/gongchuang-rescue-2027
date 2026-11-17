/**
 * @file motor.c
 * @brief 底盘电机驱动的实现（HAL 适配层），接口说明见 motor.h；占空比 → CCR 的映射在 motor_calc.c。
 *
 * 定时停车为什么放在 TIM6 中断而不是 FreeRTOS 软件定时器：软件定时器的回调运行在定时器服务任务里，
 * 它的优先级 configTIMER_TASK_PRIORITY = 2（FreeRTOSConfig.h）低于命令行任务（osPriorityLow = 8），
 * 命令行任务一旦死循环，定时器任务就得不到运行，电机停不下来。TIM6 是 HAL 时基，中断每 1 ms 一次，
 * 能打断所有任务，只要中断没被全局关闭就一定会执行；全局关中断的 Error_Handler 自己会先停车。
 */
#include "motor.h"

#include "main.h"
#include "motor_calc.h"
#include "tim.h"

/** 电机 A 的转向符号：+1 表示 motor_set() 正值 = AT8236「正向」（IN1 驱动，OUT1 → OUT2，芯片手册 p.2、p.5）。
 *  待核实：装车后按 T10 实测，改成让正值 = 车向前（左右电机镜像安装，通常有一侧要取 −1） */
#define MOTOR_A_SIGN (+1)
/** 电机 B 的转向符号，含义同 MOTOR_A_SIGN。待核实：装车后实测 */
#define MOTOR_B_SIGN (+1)

/** 每个电机的转向符号，按 motor_id_t 索引 */
static const int32_t motor_sign[MOTOR_COUNT] = {MOTOR_A_SIGN, MOTOR_B_SIGN};

/** 每个电机 IN1、IN2 对应的 TIM1 比较寄存器（pinmap.md §2：A = CH1/CH2 = PE9/PE11，B = CH3/CH4 = PE13/PE14）。
 *  直接用寄存器地址而不是 htim1 句柄，这样故障处理里也能安全使用 */
static volatile uint32_t *const motor_ccr_in1[MOTOR_COUNT] = {&TIM1->CCR1, &TIM1->CCR3};
static volatile uint32_t *const motor_ccr_in2[MOTOR_COUNT] = {&TIM1->CCR2, &TIM1->CCR4};

/** motor_set_timed() 的剩余时间，单位 ms；0 表示没有定时。任务里写、TIM6 中断里减，都在关中断状态下访问 */
static uint32_t motor_remaining_ms[MOTOR_COUNT];

/** true = 已进入比赛模式，拒绝单轮定时控制和无线点动；只在关中断状态下读写，只会从 false 变 true */
static bool manual_locked;

/** 无线测试占空比与台架 T10 的上限一致；心跳期限来自 nrf-link.md 调试动作约定。 */
#define MOTOR_TEST_MAX_PERMILLE 300
#define MOTOR_TEST_HEARTBEAT_MS 500u

/** 心跳倒计时为零表示当前没有无线动作；对应动作序号只在倒计时非零时有效。 */
static uint16_t test_heartbeat_ms;
static uint16_t test_motion_seq;
/** 当前动作最近一次已处理的心跳命令序号；首次心跳前 valid 为 false。 */
static uint16_t test_last_keep_seq;
static bool test_keep_valid;

/**
 * @brief 把一个电机的占空比写进 TIM1 预装载寄存器，不改动定时状态。
 * @param id            MOTOR_A 或 MOTOR_B（调用方已检查）
 * @param duty_permille 占空比，单位 ‰，任意 int32 值（钳位在 motor_calc_ccr 里做）
 *
 * 调用方应屏蔽中断且置 UDIS，待相关通道都装载后才允许定时器更新。无返回值。
 */
static void motor_preload(motor_id_t id, int32_t duty_permille)
{
    // PWM 周期 = ARR + 1 = 16800 tick；从寄存器读而不写死，以后改频率只需改 .ioc
    uint32_t period_ticks = TIM1->ARR + 1u;
    motor_ccr_t ccr = motor_calc_ccr(duty_permille, period_ticks);
    // 转向符号为 −1 时交换 IN1、IN2：慢衰减映射关于方向对称，calc(−d) 正好是 calc(d) 两路互换
    // （test_motor_calc.c 正反转用例），这样不用对 duty 取负，也就不会有 −INT32_MIN 溢出
    if (motor_sign[id] < 0)
    {
        uint32_t tmp = ccr.in1;
        ccr.in1 = ccr.in2;
        ccr.in2 = tmp;
    }

    *motor_ccr_in1[id] = ccr.in1; // UDIS 期间先预装 IN1，此时引脚仍按旧值输出。
    *motor_ccr_in2[id] = ccr.in2; // 配套的 IN2 由同一次更新事件搬入影子寄存器。
}

/**
 * @brief 在同一个 PWM 周期应用单轮的两路比较值。调用方必须已经屏蔽中断；无返回值。
 * @param id MOTOR_A 或 MOTOR_B。
 * @param duty_permille 有符号占空比，单位 ‰，任意 int32 值（钳位见 motor_calc_ccr）。
 */
static void motor_apply(motor_id_t id, int32_t duty_permille)
{
    TIM1->CR1 |= TIM_CR1_UDIS;  // 暂停更新，避免换向期间只更新半个 H 桥（参考手册 §14.4.1）。
    motor_preload(id, duty_permille);
    TIM1->CR1 &= ~TIM_CR1_UDIS; // 允许下一次更新事件同时应用该电机两路比较值。
}

/**
 * @brief 同时滑行、清除双侧定时及无线心跳。调用方已屏蔽中断；无参数、无返回值。
 */
static void motor_cancel_all(void)
{
    test_heartbeat_ms = 0u; // 先撤销无线控制权，之后心跳无法恢复动作。
    TIM1->CR1 |= TIM_CR1_UDIS; // 暂停更新，四路 CCR 一起切换到滑行。
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
    {
        motor_remaining_ms[i] = 0u;      // 取消原定停车期限，使旧计时对后续控制无效。
        motor_preload((motor_id_t)i, 0); // IN1 = IN2 = 0，双侧滑行。
    }
    TIM1->CR1 &= ~TIM_CR1_UDIS; // 允许下一 PWM 周期同时应用所有停车值。
}

void motor_init(void)
{
    // 先把四路比较值清零（滑行），再打开输出；CubeMX 已配 Pulse = 0，这里再写一次，不依赖生成代码的细节
    motor_stop_all();

    // HAL_TIM_PWM_Start 对 TIM1 这种高级定时器还会置位 BDTR.MOE（主输出使能），没有 MOE 引脚不会输出
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }
}

void motor_set(motor_id_t id, int32_t duty_permille)
{
    if ((unsigned)id >= MOTOR_COUNT)
    {
        return;
    }
    // 保存并恢复 PRIMASK，而不是无条件开中断：这样在中断里、已关中断的故障处理里调用也安全
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (test_heartbeat_ms != 0u)
    {
        motor_cancel_all(); // 单轮自主控制接管，旧无线动作的另一侧也应先停下。
    }
    motor_remaining_ms[id] = 0u;
    motor_apply(id, duty_permille);
    __set_PRIMASK(primask);
}

bool motor_set_timed(motor_id_t id, int32_t duty_permille, uint32_t duration_ms)
{
    if ((unsigned)id >= MOTOR_COUNT)
    {
        return false;
    }
    // 定时为 0 没有意义，按「立即停」处理，避免电机以非零占空比持续转下去
    if (duration_ms == 0u)
    {
        duty_permille = 0;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    // 比赛模式锁的最后一道关：和 motor_lock_manual() 在同一种临界区里读写，二者不可能交错
    if (manual_locked)
    {
        __set_PRIMASK(primask);
        return false;
    }
    if (test_heartbeat_ms != 0u)
    {
        motor_cancel_all(); // 有线控制接管后不再接受旧无线心跳。
    }
    // 占空比和剩余时间在同一个临界区里设置，时基中断看不到「已经在转、但还没开始计时」的中间状态
    motor_apply(id, duty_permille);
    motor_remaining_ms[id] = duration_ms;
    __set_PRIMASK(primask);
    return true;
}

bool motor_test_wheels(uint16_t motion_seq, int16_t left_permille, int16_t right_permille, uint16_t duration_ms)
{
    // 全零只用于显式停车。允许单轮滑行；非零轮组必须给出正时长。
    bool stop = left_permille == 0 && right_permille == 0;
    if (left_permille < -MOTOR_TEST_MAX_PERMILLE || left_permille > MOTOR_TEST_MAX_PERMILLE ||
        right_permille < -MOTOR_TEST_MAX_PERMILLE || right_permille > MOTOR_TEST_MAX_PERMILLE ||
        stop != (duration_ms == 0u))
    {
        return false;
    }
    uint32_t primask = __get_PRIMASK(); // 保存调用前的中断状态。
    __disable_irq();                     // 从检查比赛锁到同时装好两路倒计时之间不能切换任务。
    if (manual_locked)
    {
        __set_PRIMASK(primask); // 比赛中的自主驱动也不能被无线停车命令覆盖。
        return false;
    }
    // T7 手拨向后时右 A 计数减、左 B 计数增，故向前取反；T10 台架验证正 PWM 对应正计数。
    TIM1->CR1 |= TIM_CR1_UDIS;              // 暂停影子寄存器更新，确保四个通道同一周期生效。
    motor_preload(MOTOR_A, right_permille); // 右履带向前采用电机 A 原始正方向。
    motor_preload(MOTOR_B, -left_permille); // 左履带镜像安装，向前采用电机 B 原始负方向。
    motor_remaining_ms[MOTOR_A] = duration_ms; // 右侧到期由 TIM6 清零，占空比为零时取消计时。
    motor_remaining_ms[MOTOR_B] = duration_ms; // 左侧在同一节拍到期，不依赖电脑发送停车。
    test_motion_seq = motion_seq;               // 心跳只能为这次动作续期。
    test_keep_valid = false;                    // 下一动作可以从任意心跳命令序号开始。
    test_heartbeat_ms = stop ? 0u : MOTOR_TEST_HEARTBEAT_MS; // 新动作从第一拍便受失联保护。
    TIM1->CR1 &= ~TIM_CR1_UDIS;                // 下一次 PWM 更新同时应用四个比较值。
    __set_PRIMASK(primask);                    // 所有输出和期限均已设置，再恢复调用前的状态。
    return true;
}

bool motor_test_keep(uint16_t motion_seq, uint16_t keep_seq)
{
    uint32_t primask = __get_PRIMASK(); // 保留调用前的中断状态。
    __disable_irq(); // 心跳与 TIM6 停车、比赛锁切换通过同一临界区串行处理。
    // 先判断动作所有权，已停车或被替换时任何新旧心跳都不得生效。
    bool accepted = test_heartbeat_ms != 0u && test_motion_seq == motion_seq;
    if (accepted)
    {
        // 16 位序号按模 65536 作差；正向距离小于半圈才足以判定为新心跳。
        uint16_t advance = (uint16_t)(keep_seq - test_last_keep_seq);
        if (!test_keep_valid || (advance != 0u && advance <= INT16_MAX))
        {
            test_last_keep_seq = keep_seq;               // 记下已续期的包，防止重放再次延长。
            test_keep_valid = true;                      // 当前动作已收到首个心跳。
            test_heartbeat_ms = MOTOR_TEST_HEARTBEAT_MS; // 续失联期限，不碰输出和动作总时限。
        }
        else
        {
            accepted = advance == 0u; // 最新包重传只回成功，过旧或恰好半圈返回失败。
        }
    }
    __set_PRIMASK(primask);
    return accepted;
}

void motor_lock_manual(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    // 先上锁再停车，都在同一个临界区里：之后任何 motor_set_timed 都会被拒绝
    manual_locked = true;
    motor_cancel_all(); // 同时停车并撤销旧动作心跳。
    __set_PRIMASK(primask);
}

void motor_stop_all(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    motor_cancel_all(); // 故障、显式停车和启动初始化共用相同的双轮撤销操作。
    __set_PRIMASK(primask);
}

void motor_tick_1ms(void)
{
    // 本中断优先级 15（最低），可能被更高优先级的中断打断；那些中断里只有故障处理会碰电机（motor_stop_all），
    // 这里同样关中断，满足 motor_apply 的前提，也不会和它交错。任务侧访问时本来就关着中断
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (test_heartbeat_ms != 0u)
    {
        test_heartbeat_ms--; // 只有实际需要心跳的无线动作才递减失联期限。
        if (test_heartbeat_ms == 0u || motor_remaining_ms[MOTOR_A] == 1u)
        {
            // 无线动作始终为两侧装载同一总时限，任一截止条件都一起撤去两侧驱动。
            motor_cancel_all();
        }
    }
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
    {
        // 只处理正在定时的电机；减到 0 的那一拍停车，之后保持 0 不再动作
        if (motor_remaining_ms[i] != 0u)
        {
            motor_remaining_ms[i]--;
            if (motor_remaining_ms[i] == 0u)
            {
                motor_apply((motor_id_t)i, 0);
            }
        }
    }
    __set_PRIMASK(primask);
}
