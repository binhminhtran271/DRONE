"""Thông số vật lý của x500, lấy từ mô hình Gazebo (xem SOLUTION.md, mục 4).

Hai mô hình lực đẩy một động cơ (``thrust_model``):

- ``'quadratic'`` (mặc định, khớp Gazebo): F = kT·ω², ω tuyến tính theo PWM
  (ArduPilotPlugin: ω = ω_max·(PWM − PWM_min)/(PWM_max − PWM_min)).
- ``'expo'`` (giống ArduPilot, dùng cho ESC thật): lực đẩy chuẩn hóa t = F/F_max,
  actuator a qua đường cong MOT_THST_EXPO và [MOT_SPIN_MIN, MOT_SPIN_MAX]:
      t = (1−e)·r + e·r²,   a = spin_min + (spin_max − spin_min)·r,
      PWM = PWM_min + (PWM_max − PWM_min)·a
  (AP_Motors_Thrust_Linearization.cpp). Với e = 1, spin = [0, 1] thì trùng 'quadratic'.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class X500Params:
    # ── Khối lượng và quán tính: src/ardupilot_gazebo/models/x500_base/model.sdf ──
    m: float = 2.0 + 4 * 0.016076923076923075   # base_link + 4 rotor ≈ 2.064 kg
    g: float = 9.81
    Ixx: float = 0.02166666666666667
    Iyy: float = 0.02166666666666667
    Izz: float = 0.04000000000000001

    # ── Hình học: pose của rotor_i (±0.174, ±0.174) ──
    arm: float = 0.174          # cánh tay đòn theo trục x và trục y (m)

    # ── Động cơ: ArduPilotPlugin trong x500_with_ardupilot/model.sdf ──
    omega_max: float = 838.0    # <multiplier>, rad/s tại PWM_max
    pwm_min: int = 1100         # <servo_min>  (= MOT_PWM_MIN)
    pwm_max: int = 1900         # <servo_max>  (= MOT_PWM_MAX)
    pwm_idle: int = 1150        # PWM tối thiểu khi đang bay (mô hình 'quadratic')

    # ── Mô hình lực đẩy ──
    thrust_model: str = 'quadratic'     # 'quadratic' | 'expo'
    # 'quadratic': F = kT·ω². Mô hình Gazebo dùng LiftDrag nên không có motorConstant.
    # Đo trong SITL + Gazebo (pid_hover_mission_calib, 2026-12-02): PWM hover = 1493 µs
    #   → ω_h = 838·(1493 − 1100)/800 ≈ 412 rad/s → kT = m·g / (4·ω_h²) ≈ 2.98e-5
    #   → F_max = kT·838² ≈ 20.9 N, F_max / (mg/4) ≈ 4.1
    # (Ước lượng cũ 1.68e-5 dựa trên MOT_THST_HOVER = 0.48 → PWM 1624 là sai.)
    kT: float = 2.98e-5
    # 'expo': tham số giống ArduPilot
    thst_expo: float = 0.65             # MOT_THST_EXPO
    spin_min: float = 0.15              # MOT_SPIN_MIN
    spin_max: float = 0.95              # MOT_SPIN_MAX
    f_motor_max: float = 0.0            # lực đẩy tối đa một động cơ (N); 0 → lấy kT·ω_max²

    # c = kM / kT (m): mô-men cản quanh z sinh ra trên mỗi N lực đẩy.
    # Lấy momentConstant của model x500 gốc (PX4), chỉ ảnh hưởng tới hệ số kênh yaw.
    c_tau: float = 0.016

    # Hiệu chỉnh hợp lệ nếu F_max / (m·g/4) nằm trong khoảng này
    twr_valid_range: tuple = field(default=(1.2, 10.0))

    def __post_init__(self):
        if self.thrust_model not in ('quadratic', 'expo'):
            raise ValueError("thrust_model phải là 'quadratic' hoặc 'expo'")
        if self.f_motor_max <= 0.0:
            self.f_motor_max = self.kT * self.omega_max ** 2

    @property
    def J(self) -> np.ndarray:
        return np.diag([self.Ixx, self.Iyy, self.Izz])

    @property
    def weight(self) -> float:
        return self.m * self.g

    # ── PWM ↔ ω (chỉ ý nghĩa với Gazebo) ──
    def pwm_to_omega(self, pwm: float) -> float:
        return self.omega_max * (pwm - self.pwm_min) / (self.pwm_max - self.pwm_min)

    def omega_to_pwm(self, omega: float) -> float:
        return self.pwm_min + (self.pwm_max - self.pwm_min) * omega / self.omega_max

    # ── Đường cong expo của ArduPilot ──
    def _thrust_to_ratio(self, t: float) -> float:
        e = max(-1.0, min(1.0, self.thst_expo))
        t = max(0.0, min(1.0, t))
        if abs(e) < 1e-9:
            return t
        return ((e - 1.0) + math.sqrt((1.0 - e) ** 2 + 4.0 * e * t)) / (2.0 * e)

    def _ratio_to_thrust(self, r: float) -> float:
        e = max(-1.0, min(1.0, self.thst_expo))
        r = max(0.0, min(1.0, r))
        if abs(e) < 1e-9:
            return r
        return (((r * 2.0 * e) - (e - 1.0)) ** 2 - (1.0 - e) ** 2) / (4.0 * e)

    # ── Lực ↔ PWM ──
    def force_to_pwm(self, force: float) -> float:
        if self.thrust_model == 'quadratic':
            omega = math.sqrt(max(force, 0.0) / self.kT)
            return self.omega_to_pwm(omega)
        r = self._thrust_to_ratio(force / self.f_motor_max)
        a = self.spin_min + (self.spin_max - self.spin_min) * r
        return self.pwm_min + (self.pwm_max - self.pwm_min) * a

    def pwm_to_force(self, pwm: float) -> float:
        if self.thrust_model == 'quadratic':
            return self.kT * max(self.pwm_to_omega(pwm), 0.0) ** 2
        a = (pwm - self.pwm_min) / (self.pwm_max - self.pwm_min)
        r = (a - self.spin_min) / (self.spin_max - self.spin_min)
        return self._ratio_to_thrust(r) * self.f_motor_max

    @property
    def f_min(self) -> float:
        """Lực tối thiểu khi bay. 'expo': 0 (PWM tương ứng spin_min, giống ArduPilot)."""
        if self.thrust_model == 'quadratic':
            return self.pwm_to_force(self.pwm_idle)
        return 0.0

    @property
    def f_max(self) -> float:
        if self.thrust_model == 'quadratic':
            return self.kT * self.omega_max ** 2
        return self.f_motor_max

    # ── Hiệu chỉnh từ PWM hover ──
    def calibrate_from_hover_pwm(self, pwm_hover: float) -> float:
        """Khi hover mỗi động cơ phải sinh m·g/4. Lực tỉ lệ với hệ số tỉ lệ
        (kT hoặc F_max), nên nhân hệ số đó với  (m·g/4) / F(PWM_h).
        Trả về tỉ số đã nhân (nan nếu PWM_h không hợp lệ). Không sửa nếu nan."""
        f_h = self.pwm_to_force(pwm_hover)
        if not f_h > 1e-6:
            return float('nan')
        ratio = (self.weight / 4.0) / f_h
        self.kT *= ratio
        self.f_motor_max *= ratio
        return ratio

    def calibration_valid(self) -> bool:
        lo, hi = self.twr_valid_range
        return lo <= self.f_max / (self.weight / 4.0) <= hi

    def kT_from_hover_pwm(self, pwm_hover: float) -> float:
        """kT = m·g / (4·ω_h²) (mô hình 'quadratic')."""
        omega_h = self.pwm_to_omega(pwm_hover)
        if omega_h <= 1.0:
            return float('nan')
        return self.weight / (4.0 * omega_h ** 2)
