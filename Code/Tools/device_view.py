"""PC 无线只读器件视图：字段见 Docs/protocols/nrf-link.md §3，测速依据 encoder_calc.h。"""

from __future__ import annotations

import nrf_msg as nm
from nrf_diag import Diagnostics, U32_HALF, U32_MASK, WDG_TASKS

COUNTS_PER_REV = 64000  # MG370 输出轴标称 500 PPR × 四倍频 × 32，实车一圈仍待标定
US_PER_MINUTE = 60_000_000
MAX_SPEED_WINDOW_US = 1_000_000  # 正常诊断为 100–200 ms，跨长时间断流不报瞬时转速
# 单位秒：按发送周期留出无线抖动余量；慢档点阵和健康流约 1 Hz。
TTL_S = {nm.TLM_STATE: 0.5, nm.TLM_HWT101: 0.5, nm.TLM_IMU: 1.0,
         nm.TLM_ENCODER: 1.0, nm.TLM_TOF_ROW: 2.5, nm.TLM_HEALTH: 2.5, nm.TLM_WDG: 2.5}


def _rpm(a: int, b: int, dt_us: int) -> float:
    """用前后两个有符号 32 位累计计数、正的采样间隔（µs）计算输出轴平均 rpm。"""
    # 选择跨越 int32 边界后的最短有符号增量；有效短时间窗内车轮不可能转出半圈计数空间。
    delta = ((b - a + U32_HALF) & U32_MASK) - U32_HALF
    return delta * US_PER_MINUTE / (COUNTS_PER_REV * dt_us)


def render_devices(d: Diagnostics, now_s: float) -> list[str]:
    """按 PC 单调时钟秒数展示当前数据；调用方持接收锁，无 I/O。"""
    def current(mid: int) -> tuple[int, ...] | None:
        """只有该流最近仍交付过新样本时才返回其原始字段。"""
        if mid in d.received and now_s - d.received[mid] < TTL_S[mid]:
            return d.latest.get(mid)
        return None

    def missing(mid: int) -> str:
        """区分从未收到、曾经收到但已经过期；无线不能单凭缺报证明物理断线。"""
        return "stale" if mid in d.received else "unavailable"

    lines = []
    state = current(nm.TLM_STATE)
    if state is not None:
        ms, mode, match_ms, flags, rx, denied, fail, mv, _, executed = state
        vbat = f"{mv / 1000:.2f}V" if mv else "unavailable"
        vision = "online" if flags & nm.FLAG_VISION_ONLINE else "offline"
        selftest = "failed" if flags & nm.FLAG_SELFTEST_FAIL else "no_failure_flag"
        mode_name = f"started({match_ms}ms)" if mode else "waiting_for_key"
        lines.append(f"STM32 {mode_name} uptime_ms={ms} vbat={vbat} selftest={selftest} "
                     f"GT24 rx={rx} denied={denied} tx_fail={fail} cmd_exec={executed} | MaixCAM2 link={vision}")
    else:
        lines.append(f"STM32 / GT24 / MaixCAM2 link {missing(nm.TLM_STATE)}")

    enc = current(nm.TLM_ENCODER)
    if enc is not None:
        # 使用车端相邻样本的微秒时标；无线丢包和 PC 定时刷新不应改变换算单位。
        prev = d.previous_encoder
        dt = (enc[0] - prev[0]) & U32_MASK if prev is not None else 0
        speed = "unavailable"
        if prev is not None and 0 < dt <= MAX_SPEED_WINDOW_US:
            speed = f"({_rpm(prev[1], enc[1], dt):.1f},{_rpm(prev[2], enc[2], dt):.1f})"
        lines.append(f"MG370 counts(A,B)=({enc[1]},{enc[2]}) rpm(A,B)={speed}")
    else:
        lines.append("MG370 " + missing(nm.TLM_ENCODER))

    # 只有新健康帧的在线位可以用于判断离线；无健康上报时保留无法确认的状态。
    health = current(nm.TLM_HEALTH)
    imu = current(nm.TLM_IMU)
    if health is not None and not (health[1] & 1):
        lines.append("BMI323 offline")
    elif imu is not None:
        lines.append(f"BMI323 acc_mg={imu[1:4]} gyro_mdps={imu[4:7]}")
    else:
        lines.append("BMI323 " + missing(nm.TLM_IMU))
    hwt = current(nm.TLM_HWT101)
    if hwt is not None:
        lines.append(f"HWT101 yaw={hwt[1] / 100:.2f}deg wz={hwt[2] / 1000:.3f}deg/s sample_ms={hwt[0]}")
    else:
        lines.append("HWT101 " + missing(nm.TLM_HWT101))

    # 使用最近收齐的同帧八行和其原始帧号，决不以新帧的部分行覆盖旧帧。
    tof = current(nm.TLM_TOF_ROW)
    if health is not None and not (health[1] & 2):
        lines.append("SEN0628 offline")
    elif tof is not None and d.grid is not None:
        lines.append(f"SEN0628 8x8 mm seq={tof[0]}:")
        lines.extend(" ".join(f"{mm:4d}" for mm in row) for row in d.grid)
    else:
        lines.append("SEN0628 " + missing(nm.TLM_TOF_ROW))
    if health is not None:
        # 固件用 0xFFFF 表示尚无可用的样本年龄。
        age = ",".join("unknown" if v == 0xffff else str(v) for v in health[4:6])
        lines.append(f"health errors(imu,tof)={health[2:4]} sample_age_ms=({age})")
    else:
        lines.append("health " + missing(nm.TLM_HEALTH))
    wdg = current(nm.TLM_WDG)
    if wdg is not None:
        lines.append("watchdog age_ms " + " ".join(
            f"{n}={v if v != 0xffff else 'off'}" for n, v in zip(WDG_TASKS, wdg[1:])))
    else:
        lines.append("watchdog " + missing(nm.TLM_WDG))
    lines.append("No feedback channel: DTS x3, servo angle, motor current, 5V rail, "
                 "MIXHUB/UVC status or video. RPM is an encoder estimate, not drive output.")
    return lines
