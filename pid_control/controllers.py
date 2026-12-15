"""Bộ điều khiển PID chia tầng (ENU thế giới / FLU thân, giống MAVROS).

    PositionController : (p, v, p_d, v_d, a_d, ψ_d) → T, φ_d, θ_d
    AttitudeController : (η, ω, η_d)                 → Mx, My, Mz
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .params import X500Params
from .pid import PID


# ───────────────────────── tiện ích góc ─────────────────────────

def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_rot(w: float, x: float, y: float, z: float) -> np.ndarray:
    """Quaternion (thân → thế giới) → ma trận quay R."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_euler(R: np.ndarray) -> np.ndarray:
    """R = Rz(ψ)·Ry(θ)·Rx(φ) → (φ, θ, ψ)."""
    phi = math.atan2(R[2, 1], R[2, 2])
    theta = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    psi = math.atan2(R[1, 0], R[0, 0])
    return np.array([phi, theta, psi])


def euler_rates_to_body(eta: np.ndarray, eta_dot: np.ndarray) -> np.ndarray:
    """(φ̇, θ̇, ψ̇) → (p, q, r) theo thứ tự ZYX."""
    phi, theta, _ = eta
    sp, cp = math.sin(phi), math.cos(phi)
    st, ct = math.sin(theta), math.cos(theta)
    W = np.array([
        [1.0, 0.0, -st],
        [0.0, cp, sp * ct],
        [0.0, -sp, cp * ct],
    ])
    return W @ eta_dot


def euler_to_rot(eta: np.ndarray) -> np.ndarray:
    """(φ, θ, ψ) thứ tự ZYX → ma trận quay R = Rz(ψ)·Ry(θ)·Rx(φ)."""
    phi, theta, psi = float(eta[0]), float(eta[1]), float(eta[2])
    cp, sp = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)
    cs, ss = math.cos(psi), math.sin(psi)
    return np.array([
        [cs * ct, cs * st * sp - ss * cp, cs * st * cp + ss * sp],
        [ss * ct, ss * st * sp + cs * cp, ss * st * cp - cs * sp],
        [-st,     ct * sp,                ct * cp],
    ])


def rot_to_quat(R: np.ndarray) -> np.ndarray:
    """Ma trận quay R ∈ SO(3) → quaternion đơn vị [w, x, y, z] (w ≥ 0)."""
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        q = np.array([
            0.25 * s,
            (R[2, 1] - R[1, 2]) / s,
            (R[0, 2] - R[2, 0]) / s,
            (R[1, 0] - R[0, 1]) / s,
        ])
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        q = np.array([
            (R[2, 1] - R[1, 2]) / s,
            0.25 * s,
            (R[0, 1] + R[1, 0]) / s,
            (R[0, 2] + R[2, 0]) / s,
        ])
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        q = np.array([
            (R[0, 2] - R[2, 0]) / s,
            (R[0, 1] + R[1, 0]) / s,
            0.25 * s,
            (R[1, 2] + R[2, 1]) / s,
        ])
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        q = np.array([
            (R[1, 0] - R[0, 1]) / s,
            (R[0, 2] + R[2, 0]) / s,
            (R[1, 2] + R[2, 1]) / s,
            0.25 * s,
        ])
    q /= max(float(np.linalg.norm(q)), 1e-12)
    if q[0] < 0.0:
        q = -q
    return q


def quat_error_vec(eta: np.ndarray, eta_d: np.ndarray) -> np.ndarray:
    """Vector sai số góc 2·q_{e,1:3} trong hệ thân từ q_e = q⁻¹ ⊗ q_d (q_{e,0} ≥ 0)."""
    q_e = rot_to_quat(euler_to_rot(eta).T @ euler_to_rot(eta_d))
    return 2.0 * q_e[1:4]


# ───────────────────────── hệ số ─────────────────────────

@dataclass
class PositionGains:
    # đơn vị gia tốc: a_cmd = Kp·e_p + Ki·∫e_p + Kd·e_v
    kp: np.ndarray = field(default_factory=lambda: np.array([2.25, 2.25, 4.0]))
    # Ki_z = 1.5: bù nhanh sai lệch lực đẩy khi kT ước lượng sai (bản không hiệu chỉnh)
    ki: np.ndarray = field(default_factory=lambda: np.array([0.1, 0.1, 1.5]))
    kd: np.ndarray = field(default_factory=lambda: np.array([2.7, 2.7, 3.6]))
    i_max: np.ndarray = field(default_factory=lambda: np.array([1.0, 1.0, 3.0]))     # m/s²
    a_max: np.ndarray = field(default_factory=lambda: np.array([5.0, 5.0, 4.0]))     # m/s²
    tilt_max_deg: float = 25.0
    az_min_ratio: float = 0.5        # a_z ≥ 0.5 g (không cho rơi tự do)


@dataclass
class AttitudeGains:
    k_att: np.ndarray = field(default_factory=lambda: np.array([6.0, 6.0, 3.0]))      # 1/s
    rate_max: np.ndarray = field(default_factory=lambda: np.array([3.0, 3.0, 1.5]))   # rad/s
    # Tầng tốc độ góc, đơn vị rad/s² (sau đó nhân J)
    kp_rate: np.ndarray = field(default_factory=lambda: np.array([20.0, 20.0, 8.0]))
    ki_rate: np.ndarray = field(default_factory=lambda: np.array([5.0, 5.0, 1.0]))
    kd_rate: np.ndarray = field(default_factory=lambda: np.array([0.3, 0.3, 0.0]))
    i_max_rate: np.ndarray = field(default_factory=lambda: np.array([10.0, 10.0, 3.0]))
    alpha_max: np.ndarray = field(default_factory=lambda: np.array([60.0, 60.0, 15.0]))
    d_cutoff_hz: float = 20.0


# ───────────────────────── tầng vị trí ─────────────────────────

def accel_to_thrust_attitude(a_cmd, psi_d: float, R: np.ndarray, params: X500Params,
                             tilt_max_deg: float, az_min_ratio: float):
    """Gia tốc mong muốn (ENU, chưa cộng g) → (T, φ_d, θ_d, a đã giới hạn, tilt_limited).

    Dùng chung cho PID, ADRC, SMC để cùng cách giới hạn nghiêng và lực đẩy tối thiểu.
    """
    g = params.g
    a = np.asarray(a_cmd, dtype=float) + np.array([0.0, 0.0, g])
    a[2] = max(a[2], az_min_ratio * g)

    # Giới hạn nghiêng: |a_xy| ≤ a_z·tan(tilt_max)
    a_xy_max = a[2] * math.tan(math.radians(tilt_max_deg))
    a_xy = math.hypot(a[0], a[1])
    tilt_limited = a_xy > a_xy_max
    if tilt_limited:
        a[0:2] *= a_xy_max / a_xy

    c, s = math.cos(psi_d), math.sin(psi_d)
    x_b = a[0] * c + a[1] * s
    y_b = a[0] * s - a[1] * c
    theta_d = math.atan2(x_b, a[2])
    phi_d = math.atan2(y_b, math.hypot(x_b, a[2]))

    # Lực đẩy chiếu lên trục z thân hiện tại (tránh vọt lố khi đang nghiêng)
    b3 = R[:, 2]
    thrust = params.m * max(float(a @ b3), 0.0)
    return thrust, phi_d, theta_d, a - np.array([0.0, 0.0, g]), tilt_limited


@dataclass
class PositionOutput:
    thrust: float
    phi_d: float
    theta_d: float
    a_cmd: np.ndarray
    tilt_limited: bool = False


class PositionController:
    def __init__(self, params: X500Params, gains: PositionGains | None = None):
        self.p = params
        self.g = gains or PositionGains()
        self.pid = PID(self.g.kp, self.g.ki, self.g.kd, n=3,
                       i_max=self.g.i_max, out_max=self.g.a_max)
        self._tilt_limited = False

    def reset(self) -> None:
        self.pid.reset()
        self._tilt_limited = False

    def update(self, p, v, p_d, v_d, a_d, psi_d: float, R: np.ndarray,
               dt: float, thrust_limited: bool = False) -> PositionOutput:
        """thrust_limited: mixer đã phải cắt lực đẩy ở chu kỳ trước → dừng tích phân z.
        Trục x, y dừng tích phân khi góc nghiêng bị kẹp ở chu kỳ trước."""
        e_p = np.asarray(p_d) - np.asarray(p)
        e_v = np.asarray(v_d) - np.asarray(v)
        limit = np.array([self._tilt_limited, self._tilt_limited, bool(thrust_limited)])
        a_cmd = np.asarray(a_d, dtype=float) + self.pid.update(e_p, dt, d_error=e_v, limit=limit)
        thrust, phi_d, theta_d, a_lim, self._tilt_limited = accel_to_thrust_attitude(
            a_cmd, psi_d, R, self.p, self.g.tilt_max_deg, self.g.az_min_ratio)
        return PositionOutput(thrust, phi_d, theta_d, a_lim, self._tilt_limited)


# ───────────────────────── tầng góc + tốc độ góc ─────────────────────────

@dataclass
class AttitudeOutput:
    moment: np.ndarray
    rate_d: np.ndarray


class AttitudeController:
    def __init__(self, params: X500Params, gains: AttitudeGains | None = None):
        self.p = params
        self.g = gains or AttitudeGains()
        self.rate_pid = PID(self.g.kp_rate, self.g.ki_rate, self.g.kd_rate, n=3,
                            i_max=self.g.i_max_rate, out_max=self.g.alpha_max,
                            d_cutoff_hz=self.g.d_cutoff_hz)

    def reset(self) -> None:
        self.rate_pid.reset()

    def update(self, eta, omega, eta_d, dt: float, limit=None) -> AttitudeOutput:
        """limit: cờ bão hòa (roll, pitch, yaw) của mixer ở chu kỳ trước, giống
        _motors.limit.roll/pitch/yaw đưa vào AC_PID::update_all trong ArduPilot."""
        eta = np.asarray(eta, dtype=float)
        omega = np.asarray(omega, dtype=float)
        e_eta = np.asarray(eta_d, dtype=float) - eta
        e_eta[2] = wrap_pi(e_eta[2])

        # Tầng góc (P) → tốc độ Euler mong muốn → tốc độ góc thân mong muốn
        eta_dot_d = self.g.k_att * e_eta
        rate_d = euler_rates_to_body(eta, eta_dot_d)
        rate_d = np.clip(rate_d, -self.g.rate_max, self.g.rate_max)

        # Tầng tốc độ góc (PID) → gia tốc góc → mô-men
        alpha = self.rate_pid.update(rate_d - omega, dt, limit=limit)
        J = self.p.J
        moment = J @ alpha + np.cross(omega, J @ omega)
        return AttitudeOutput(moment, rate_d)
