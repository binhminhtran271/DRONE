"""Bộ điều khiển ADRC tuyến tính (LADRC, tham số hóa theo băng thông — Gao 2003).

Cùng giao diện với pid_control.controllers để dùng chung node nhiệm vụ:
    PositionController : (p, v, p_d, v_d, a_d, ψ_d) → T, φ_d, θ_d
    AttitudeController : (η, ω, η_d)                 → Mx, My, Mz

Ý tưởng: mỗi trục được xem là "khâu tích phân + nhiễu tổng f" (gồm sai số mô hình,
sai kT, gió, ghép kênh...). Bộ quan sát trạng thái mở rộng (ESO) ước lượng f̂ rồi
trừ đi, nên không cần khâu tích phân như PID.

Tầng vị trí (mỗi trục x, y, z):     v̇ = u + f          (u = gia tốc lệnh)
    ESO bậc rút gọn trên vận tốc đo:  v̂̇ = u + f̂ + β1(v − v̂),   f̂̇ = β2(v − v̂)
    β1 = 2ωo, β2 = ωo²
    Luật điều khiển:  u = a_d + kp(p_d − p) + kd(v_d − v) − f̂,  kp = ωc², kd = 2ωc

Tầng tư thế:
    Góc → tốc độ góc mong muốn: P (giống PID) để so sánh công bằng.
    Tốc độ góc (mỗi trục p, q, r):  ω̇ = α + f   (α = J⁻¹·(M − ω×Jω))
    ESO:  ω̂̇ = α + f̂ + β1(ω − ω̂),  f̂̇ = β2(ω − ω̂)
    Luật điều khiển:  α = kc(ω_d − ω) − f̂
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..pid_control.controllers import (AttitudeOutput, PositionOutput,
                                       accel_to_thrust_attitude, euler_rates_to_body, wrap_pi)
from ..pid_control.params import X500Params


# ───────────────────────── ESO bậc 2 (trạng thái + nhiễu tổng) ─────────────────────────

class ESO2:
    """ESO cho hệ bậc 1 có nhiễu: ẋ = u + f, đo được x. Vector n trục độc lập.

    Rời rạc hóa Euler. Với dt = 0.01 s cần β1·dt < 1 (ωo < 50 rad/s) để ổn định.
    freeze[i] = True → không cập nhật f̂ trục i (khi mixer bão hòa, tránh f̂ trôi).
    """

    def __init__(self, omega_o, n: int = 3, f_max=None):
        self.wo = np.broadcast_to(np.asarray(omega_o, dtype=float), (n,)).copy()
        self.b1 = 2.0 * self.wo
        self.b2 = self.wo ** 2
        self.n = n
        self.f_max = None if f_max is None else np.broadcast_to(
            np.asarray(f_max, dtype=float), (n,)).copy()
        self.reset()

    def reset(self, x0=None) -> None:
        self.x_hat = np.zeros(self.n) if x0 is None else np.asarray(x0, dtype=float).copy()
        self.f_hat = np.zeros(self.n)
        self.initialised = x0 is not None

    def update(self, x_meas, u, dt: float, freeze=None) -> np.ndarray:
        x_meas = np.asarray(x_meas, dtype=float)
        if not self.initialised:
            self.x_hat = x_meas.copy()
            self.initialised = True
        e = x_meas - self.x_hat
        self.x_hat = self.x_hat + dt * (np.asarray(u, dtype=float) + self.f_hat + self.b1 * e)
        df = dt * self.b2 * e
        if freeze is not None:
            df = np.where(np.asarray(freeze, dtype=bool), 0.0, df)
        self.f_hat = self.f_hat + df
        if self.f_max is not None:
            self.f_hat = np.clip(self.f_hat, -self.f_max, self.f_max)
        return self.f_hat


# ───────────────────────── hệ số ─────────────────────────

@dataclass
class ADRCPositionGains:
    # Băng thông bộ điều khiển ωc (rad/s): kp = ωc², kd = 2ωc.
    # ωc_xy = 1.5 → kp = 2.25, kd = 3.0 (gần PID: kp 2.25, kd 2.7)
    omega_c: np.ndarray = field(default_factory=lambda: np.array([1.5, 1.5, 2.0]))
    # Băng thông ESO ωo (rad/s). Lý thuyết thường chọn 3–10 lần ωc, nhưng vòng tư thế bên trong
    # chỉ nhanh vừa phải (do trễ) nên ωo = 2ωc cho kết quả tốt nhất trong mô phỏng có trễ
    # (ωo = 6/8 còn lệch 0.12 m khi kT sai 25 %; ωo = 3/4 chỉ còn < 0.01 m).
    omega_o: np.ndarray = field(default_factory=lambda: np.array([3.0, 3.0, 4.0]))
    f_max: np.ndarray = field(default_factory=lambda: np.array([3.0, 3.0, 5.0]))   # m/s²
    a_max: np.ndarray = field(default_factory=lambda: np.array([5.0, 5.0, 4.0]))   # m/s²
    tilt_max_deg: float = 25.0
    az_min_ratio: float = 0.5


@dataclass
class ADRCAttitudeGains:
    k_att: np.ndarray = field(default_factory=lambda: np.array([6.0, 6.0, 3.0]))     # 1/s
    rate_max: np.ndarray = field(default_factory=lambda: np.array([3.0, 3.0, 1.5]))  # rad/s
    # Băng thông vòng tốc độ góc ωc (rad/s): α = ωc·(ω_d − ω) − f̂.
    # Chọn thấp vì vòng có trễ ~20–30 ms (IMU → MAVROS → node → RC override → Lua):
    # ωc = 20, ωo = 40 dao động 4.9 Hz trong SITL; ωc = 10, ωo = 15 ổn định tới trễ 40 ms.
    omega_c: np.ndarray = field(default_factory=lambda: np.array([10.0, 10.0, 8.0]))
    omega_o: np.ndarray = field(default_factory=lambda: np.array([15.0, 15.0, 15.0]))
    f_max: np.ndarray = field(default_factory=lambda: np.array([30.0, 30.0, 10.0]))  # rad/s²
    alpha_max: np.ndarray = field(default_factory=lambda: np.array([60.0, 60.0, 15.0]))


# ───────────────────────── tầng vị trí ─────────────────────────

class PositionController:
    def __init__(self, params: X500Params, gains: ADRCPositionGains | None = None):
        self.p = params
        self.g = gains or ADRCPositionGains()
        self.kp = self.g.omega_c ** 2
        self.kd = 2.0 * self.g.omega_c
        self.eso = ESO2(self.g.omega_o, 3, f_max=self.g.f_max)
        self.reset()

    def reset(self) -> None:
        self.eso.reset()
        self._u_prev = np.zeros(3)      # gia tốc thực sự áp dụng ở chu kỳ trước (sau giới hạn)
        self._tilt_limited = False

    @property
    def f_hat(self) -> np.ndarray:
        return self.eso.f_hat

    def update(self, p, v, p_d, v_d, a_d, psi_d: float, R: np.ndarray,
               dt: float, thrust_limited: bool = False) -> PositionOutput:
        p, v = np.asarray(p, dtype=float), np.asarray(v, dtype=float)
        # ESO dùng gia tốc ĐÃ ÁP DỤNG ở chu kỳ trước (sau giới hạn nghiêng / lực đẩy)
        # → f̂ không hấp thụ phần bị cắt (chống "windup" của ESO)
        freeze = np.array([False, False, bool(thrust_limited)])
        f_hat = self.eso.update(v, self._u_prev, dt, freeze=freeze)

        u = (np.asarray(a_d, dtype=float) + self.kp * (np.asarray(p_d) - p)
             + self.kd * (np.asarray(v_d) - v) - f_hat)
        u = np.clip(u, -self.g.a_max, self.g.a_max)

        thrust, phi_d, theta_d, a_lim, self._tilt_limited = accel_to_thrust_attitude(
            u, psi_d, R, self.p, self.g.tilt_max_deg, self.g.az_min_ratio)
        self._u_prev = a_lim
        return PositionOutput(thrust, phi_d, theta_d, a_lim, self._tilt_limited)


# ───────────────────────── tầng góc + tốc độ góc ─────────────────────────

class AttitudeController:
    def __init__(self, params: X500Params, gains: ADRCAttitudeGains | None = None):
        self.p = params
        self.g = gains or ADRCAttitudeGains()
        self.eso = ESO2(self.g.omega_o, 3, f_max=self.g.f_max)
        self.reset()

    def reset(self) -> None:
        self.eso.reset()
        self._alpha_prev = np.zeros(3)

    @property
    def f_hat(self) -> np.ndarray:
        return self.eso.f_hat

    def update(self, eta, omega, eta_d, dt: float, limit=None) -> AttitudeOutput:
        """limit: cờ bão hòa (roll, pitch, yaw) của mixer ở chu kỳ trước → đóng băng f̂."""
        eta = np.asarray(eta, dtype=float)
        omega = np.asarray(omega, dtype=float)
        e_eta = np.asarray(eta_d, dtype=float) - eta
        e_eta[2] = wrap_pi(e_eta[2])

        rate_d = euler_rates_to_body(eta, self.g.k_att * e_eta)
        rate_d = np.clip(rate_d, -self.g.rate_max, self.g.rate_max)

        f_hat = self.eso.update(omega, self._alpha_prev, dt, freeze=limit)
        alpha = self.g.omega_c * (rate_d - omega) - f_hat
        alpha = np.clip(alpha, -self.g.alpha_max, self.g.alpha_max)
        self._alpha_prev = alpha

        J = self.p.J
        moment = J @ alpha + np.cross(omega, J @ omega)
        return AttitudeOutput(moment, rate_d)
