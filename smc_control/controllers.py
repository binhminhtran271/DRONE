"""Bộ điều khiển trượt (SMC) có lớp biên (boundary layer) chống rung.

Cùng giao diện với pid_control.controllers để dùng chung node nhiệm vụ:
    PositionController : (p, v, p_d, v_d, a_d, ψ_d) → T, φ_d, θ_d
    AttitudeController : (η, ω, η_d)                 → Mx, My, Mz

Tầng vị trí (mỗi trục x, y, z), mô hình ẍ = u + d:
    e = p_d − p,   s = ė + λ·e                          (mặt trượt)
    u = a_d + λ·ė + k·s + η·sat(s / Φ)
    → ṡ = −k·s − η·sat(s/Φ) − d : s → 0 khi η > |d| (ngoài lớp biên),
      trong lớp biên |s| ≤ Φ thì hệ như PD bậc cao, sai số xác lập ≈ Φ·d / (η·λ).

Tầng tư thế (mỗi trục φ, θ, ψ), mô hình η̈ ≈ α + d  (α = J⁻¹·(M − ω×Jω), góc nhỏ):
    e = η_d − η,   ė = −η̇,   η̇ = W⁻¹(η)·ω,   s = ė + λ·e   (λ·e giới hạn bởi rate_max)
    α_η = λ·ė + k·s + η_s·sat(s / Φ)              (gia tốc trong không gian góc Euler)
    α   = W(η)·α_η                                  (đổi sang trục thân)
    Không dùng η̇_d, η̈_d (đạo hàm của góc đặt do tầng vị trí tính): thử trong mô phỏng
    có trễ, bù trước này làm mất ổn định từ trễ 30 ms; bỏ đi thì ổn định tới 50 ms.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from ..pid_control.controllers import (AttitudeOutput, PositionOutput,
                                       accel_to_thrust_attitude, euler_rates_to_body, wrap_pi)
from ..pid_control.params import X500Params


def sat(x):
    return np.clip(x, -1.0, 1.0)


def body_to_euler_rates(eta: np.ndarray, omega: np.ndarray) -> np.ndarray:
    """(p, q, r) → (φ̇, θ̇, ψ̇) theo thứ tự ZYX (nghịch đảo của euler_rates_to_body)."""
    phi, theta, _ = eta
    sp, cp = math.sin(phi), math.cos(phi)
    ct = max(math.cos(theta), 1e-3)
    tt = math.tan(theta)
    Winv = np.array([
        [1.0, sp * tt, cp * tt],
        [0.0, cp, -sp],
        [0.0, sp / ct, cp / ct],
    ])
    return Winv @ omega


# ───────────────────────── hệ số ─────────────────────────

@dataclass
class SMCPositionGains:
    lam: np.ndarray = field(default_factory=lambda: np.array([1.2, 1.2, 2.0]))    # 1/s
    k: np.ndarray = field(default_factory=lambda: np.array([1.8, 1.8, 2.0]))      # 1/s
    eta: np.ndarray = field(default_factory=lambda: np.array([1.0, 1.0, 2.0]))    # m/s²
    phi: np.ndarray = field(default_factory=lambda: np.array([0.3, 0.3, 0.3]))    # m/s (lớp biên)
    a_max: np.ndarray = field(default_factory=lambda: np.array([5.0, 5.0, 4.0]))  # m/s²
    tilt_max_deg: float = 25.0
    az_min_ratio: float = 0.5


@dataclass
class SMCAttitudeGains:
    # Độ lợi hiệu dụng trên sai số tốc độ góc ≈ λ + k + η/Φ (= 15 cho roll/pitch, PID: 20).
    # λ=6, k=14, η=8, Φ=0.5 (≈ 36) mất ổn định trong mô phỏng với trễ 30 ms.
    lam: np.ndarray = field(default_factory=lambda: np.array([5.0, 5.0, 3.0]))    # 1/s
    k: np.ndarray = field(default_factory=lambda: np.array([8.0, 8.0, 6.0]))      # 1/s
    eta: np.ndarray = field(default_factory=lambda: np.array([2.0, 2.0, 2.0]))    # rad/s²
    phi: np.ndarray = field(default_factory=lambda: np.array([1.0, 1.0, 0.5]))    # rad/s
    rate_max: np.ndarray = field(default_factory=lambda: np.array([3.0, 3.0, 1.5]))   # rad/s
    alpha_max: np.ndarray = field(default_factory=lambda: np.array([60.0, 60.0, 15.0]))


# ───────────────────────── tầng vị trí ─────────────────────────

class PositionController:
    def __init__(self, params: X500Params, gains: SMCPositionGains | None = None):
        self.p = params
        self.g = gains or SMCPositionGains()
        self.reset()

    def reset(self) -> None:
        self._tilt_limited = False
        self.s = np.zeros(3)

    def update(self, p, v, p_d, v_d, a_d, psi_d: float, R: np.ndarray,
               dt: float, thrust_limited: bool = False) -> PositionOutput:
        g = self.g
        e = np.asarray(p_d, dtype=float) - np.asarray(p, dtype=float)
        e_dot = np.asarray(v_d, dtype=float) - np.asarray(v, dtype=float)
        self.s = e_dot + g.lam * e
        u = (np.asarray(a_d, dtype=float) + g.lam * e_dot + g.k * self.s
             + g.eta * sat(self.s / g.phi))
        u = np.clip(u, -g.a_max, g.a_max)
        thrust, phi_d, theta_d, a_lim, self._tilt_limited = accel_to_thrust_attitude(
            u, psi_d, R, self.p, g.tilt_max_deg, g.az_min_ratio)
        return PositionOutput(thrust, phi_d, theta_d, a_lim, self._tilt_limited)


# ───────────────────────── tầng tư thế ─────────────────────────

class AttitudeController:
    def __init__(self, params: X500Params, gains: SMCAttitudeGains | None = None):
        self.p = params
        self.g = gains or SMCAttitudeGains()
        self.reset()

    def reset(self) -> None:
        self.s = np.zeros(3)

    def update(self, eta, omega, eta_d, dt: float, limit=None) -> AttitudeOutput:
        g = self.g
        eta = np.asarray(eta, dtype=float)
        omega = np.asarray(omega, dtype=float)
        e = np.asarray(eta_d, dtype=float) - eta
        e[2] = wrap_pi(e[2])
        eta_dot = body_to_euler_rates(eta, omega)
        # λ·e là tốc độ góc Euler mong muốn, giới hạn như rate_max của PID
        eta_dot_ref = np.clip(g.lam * e, -g.rate_max, g.rate_max)
        e_dot = -eta_dot
        self.s = eta_dot_ref + e_dot                     # = ė + λ·e (sau giới hạn)

        alpha_eta = g.lam * e_dot + g.k * self.s + g.eta * sat(self.s / g.phi)
        alpha = euler_rates_to_body(eta, alpha_eta)     # W(η)·η̈ ≈ ω̇ (bỏ Ẇ·η̇, góc nhỏ)
        alpha = np.clip(alpha, -g.alpha_max, g.alpha_max)

        J = self.p.J
        moment = J @ alpha + np.cross(omega, J @ omega)
        rate_d = euler_rates_to_body(eta, eta_dot_ref)
        return AttitudeOutput(moment, rate_d)
