/**
 * @file speed_pi.c
 * @brief 速度环增量式 PI + 前馈的实现，原理见 speed_pi.h。
 */
#include "speed_pi.h"

void speed_pi_init(speed_pi_t *s, const speed_pi_cfg_t *cfg)
{
    s->cfg = *cfg;
    speed_pi_reset(s);
}

void speed_pi_reset(speed_pi_t *s)
{
    s->u_fb = 0.0f;
    s->e_prev = 0.0f;
}

/**
 * @brief 把 x 限制在 [lo, hi]。
 * @param x  值
 * @param lo 下限
 * @param hi 上限，≥ lo
 * @return 限幅后的值
 */
static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

float speed_pi_step(speed_pi_t *s, float ref, float y)
{
    const speed_pi_cfg_t *c = &s->cfg;
    // 前馈：起步量按目标方向加（目标为 0 时不加，避免停车时还在推）+ 斜率 × 目标
    float u_ff = c->kff * ref;
    if (ref > 0.0f)
    {
        u_ff += c->u0;
    }
    else if (ref < 0.0f)
    {
        u_ff -= c->u0;
    }
    // 增量式 PI：Δu = kp·(e_k − e_{k−1}) + ki·T·e_k
    float e = ref - y;
    s->u_fb += c->kp * (e - s->e_prev) + c->ki * c->dt * e;
    s->e_prev = e;
    // 抗积分饱和：反馈量截到「加上前馈后不超过 ±u_max」的范围，输出顶住时不再累加
    s->u_fb = clampf(s->u_fb, -c->u_max - u_ff, c->u_max - u_ff);
    return clampf(u_ff + s->u_fb, -c->u_max, c->u_max);
}
