"""Bộ phân bổ lực (T, Mx, My, Mz) → F1..F4 → PWM1..4 cho Quad‑X của x500.

Hệ thân FLU (x tiến, y trái, z lên), thứ tự động cơ theo ArduPilot:

    M1 ch0 rotor_0  (+l, −l)  CCW   trước‑phải
    M2 ch1 rotor_1  (−l, +l)  CCW   sau‑trái
    M3 ch2 rotor_2  (+l, +l)  CW    trước‑trái
    M4 ch3 rotor_3  (−l, −l)  CW    sau‑phải

    T  =  F1 + F2 + F3 + F4
    Mx =  Σ y_i·F_i          = l(−F1 + F2 + F3 − F4)
    My = −Σ x_i·F_i          = l(−F1 + F2 − F3 + F4)
    Mz =  c(−F1 − F2 + F3 + F4)   (động cơ CCW tạo phản mô-men −z lên thân)

Xử lý bão hòa theo cách của ArduPilot (AP_MotorsMatrix::output_armed_stabilizing),
nhưng làm bằng đơn vị vật lý. Thứ tự ưu tiên: roll/pitch → yaw → lực đẩy.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .params import X500Params

# Vị trí (x, y) và chiều quay (+1 = CCW nhìn từ trên) của M1..M4
ROTOR_XY = np.array([[+1.0, -1.0], [-1.0, +1.0], [+1.0, +1.0], [-1.0, -1.0]])
ROTOR_CCW = np.array([+1.0, +1.0, -1.0, -1.0])


def allocation_matrix(arm: float, c_tau: float) -> np.ndarray:
    x = ROTOR_XY[:, 0] * arm
    y = ROTOR_XY[:, 1] * arm
    return np.vstack([
        np.ones(4),
        y,
        -x,
        -c_tau * ROTOR_CCW,
    ])


@dataclass
class MixerLimits:
    """Cờ bão hòa, giống AP_Motors::limit. Đưa ngược về PID để dừng tích phân."""
    roll: bool = False
    pitch: bool = False
    yaw: bool = False
    thrust_upper: bool = False
    thrust_lower: bool = False

    @property
    def rpy(self) -> np.ndarray:
        return np.array([self.roll, self.pitch, self.yaw])

    @property
    def thrust(self) -> bool:
        return self.thrust_upper or self.thrust_lower

    @property
    def any(self) -> bool:
        return bool(self.rpy.any() or self.thrust)


@dataclass
class MixerOutput:
    forces: np.ndarray        # N, sau xử lý bão hòa
    pwm: np.ndarray           # µs, số nguyên
    wrench: np.ndarray        # (T, Mx, My, Mz) thực sự đạt được
    yaw_scale: float          # tỉ lệ Mz giữ được (1 = đủ)
    rpy_scale: float          # tỉ lệ (Mx, My, Mz) giữ được khi phải thu nhỏ chung
    limits: MixerLimits = field(default_factory=MixerLimits)

    @property
    def saturated(self) -> bool:
        return self.limits.any


class Mixer:
    def __init__(self, params: X500Params, yaw_headroom: float = 0.2):
        """yaw_headroom: giống MOT_YAW_HEADROOM/1000 của ArduPilot (mặc định 200 → 0.2).
        Khi bão hòa vẫn giữ tối thiểu chừng ấy (theo tỉ lệ dải lực một động cơ,
        nhân hệ số yaw 0.5 như ArduPilot) cho kênh yaw."""
        self.p = params
        self.yaw_headroom = float(yaw_headroom)
        self.A = allocation_matrix(params.arm, params.c_tau)
        self.A_inv = np.linalg.inv(self.A)

    def mix(self, thrust: float, moment) -> MixerOutput:
        M = np.asarray(moment, dtype=float)
        lo, hi = self.p.f_min, self.p.f_max
        span = hi - lo
        Ainv = self.A_inv
        lim = MixerLimits()

        f_rp = Ainv[:, 1] * M[0] + Ainv[:, 2] * M[1]
        f_y = Ainv[:, 3] * M[2]
        f_t = thrust / 4.0                 # Ainv[:, 0] = 1/4 cho mọi động cơ

        # Bước 1: lượng yaw đưa được vào, tính tại mức lực đẩy "đẹp nhất"
        # (canh giữa phần roll/pitch trong [lo, hi]), giống throttle_thrust_best_rpy.
        best = 0.5 * (lo + hi) - 0.5 * (f_rp.max() + f_rp.min())
        k = 1.0
        for i in range(4):
            if abs(f_y[i]) < 1e-12:
                continue
            base = best + f_rp[i]
            room = (hi - base) if f_y[i] > 0 else (base - lo)
            k = min(k, max(room, 0.0) / abs(f_y[i]))
        # Bước 2: luôn chừa tối thiểu yaw_headroom cho yaw (MOT_YAW_HEADROOM)
        fy_max = float(np.abs(f_y).max())
        if fy_max > 1e-12:
            k = max(k, min(1.0, self.yaw_headroom * 0.5 * span / fy_max))
        if k < 1.0:
            lim.yaw = True

        # Bước 3: nếu (roll, pitch, yaw) rộng hơn dải lực thì thu nhỏ chung
        rpy = f_rp + k * f_y
        spread = rpy.max() - rpy.min()
        s = 1.0
        if spread > span:
            s = span / spread
            lim.roll = lim.pitch = lim.yaw = True
        rpy = rpy * s

        # Bước 4: lực đẩy là phần bị hy sinh cuối cùng
        t_lo, t_hi = lo - rpy.min(), hi - rpy.max()
        if f_t > t_hi:
            f_t = t_hi
            lim.thrust_upper = True
        elif f_t < t_lo:
            f_t = t_lo
            lim.thrust_lower = True
        f = np.clip(f_t + rpy, lo, hi)

        pwm = np.array([self.p.force_to_pwm(fi) for fi in f])
        pwm = np.clip(np.rint(pwm), self.p.pwm_min, self.p.pwm_max).astype(int)
        return MixerOutput(forces=f, pwm=pwm, wrench=self.A @ f,
                           yaw_scale=k * s, rpy_scale=s, limits=lim)
