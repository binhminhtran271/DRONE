"""Bộ điều khiển INDI (Incremental Nonlinear Dynamic Inversion) 2 tầng cho x500.

Cùng giao diện với pid_control.controllers để dùng chung node nhiệm vụ (PidCircleMission):
    PositionController : (p, v, p_d, v_d, a_d, ψ_d) → T, φ_d, θ_d
    AttitudeController : (η, ω, η_d)                 → Mx, My, Mz

Cài đặt theo mô hình INDI 2 tầng (hệ ENU thế giới / FLU thân):
1. Vòng ngoài (vị trí):
   - Gia tốc mong muốn:  ν_p = p̈_d + Kv·(ṗ_d − ṗ) + Kp·(p_d − p)
   - Luật INDI vị trí:   u_p = u_{p0,f} + m·(ν_p − p̈_{0,f})
   - Ràng buộc nghiêng & lực đẩy tối thiểu → tạo R_d ∈ SO(3), quaternion q_d và tổng lực đẩy U1.
2. Vòng trong (tư thế):
   - Vòng góc quaternion: từ q và q_d → sai số q_e = q⁻¹ ⊗ q_d → ω_d = 2·Kq·sign(q_{e,0})·q_{e,1:3}
   - Gia tốc góc mong muốn: ν_ω = K_ω·(ω_d − ω)
   - Luật INDI tư thế:      u = u_{0,f} + J·(ν_ω − ω̇_{0,f})

Cả tín hiệu đo (v, ω) để lấy đạo hàm lẫn tín hiệu điều khiển chu kỳ trước (u_p0, u_0)
đều đi qua cùng một bộ lọc thông thấp bậc 1 để đồng bộ pha và ổn định khi vòng điều khiển
qua MAVROS + RC override + Lua có trễ (~20–40 ms).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from ..pid_control.controllers import (AttitudeOutput, PositionOutput,
                                       euler_to_rot, quat_error_vec,
                                       rot_to_euler, rot_to_quat)
from ..pid_control.params import X500Params


# ───────────────────────── bộ lọc đồng bộ cho INDI ─────────────────────────

class SyncFilter1:
    """Bộ lọc thông thấp bậc 1 đồng bộ cho (x, ẋ) và tín hiệu điều khiển u₀.

    Tại bước k:
        α      = (ω_f · dt) / (1 + ω_f · dt)
        x_f,k  = x_f,k-1 + α · (x_k − x_f,k-1)
        ẋ_f,k  = (x_f,k − x_f,k-1) / dt
        u_f,k  = u_f,k-1 + α · (u_prev − u_f,k-1)   (nếu trục không bị đóng băng)
    """

    def __init__(self, omega_f, n: int = 3):
        self.omega_f = np.broadcast_to(np.asarray(omega_f, dtype=float), (n,)).copy()
        self.n = n
        self.reset()

    def reset(self, u0=None) -> None:
        self.x_f = np.zeros(self.n)
        self.dx_f = np.zeros(self.n)
        self.u_f = np.zeros(self.n) if u0 is None else np.asarray(u0, dtype=float).copy()
        self.initialised = False

    def step(self, x_meas, u_prev, dt: float, freeze=None):
        x = np.asarray(x_meas, dtype=float)
        u_prev = np.asarray(u_prev, dtype=float)
        dt = max(float(dt), 1e-4)

        if not self.initialised:
            self.x_f = x.copy()
            self.dx_f = np.zeros(self.n)
            self.initialised = True
            return self.x_f.copy(), self.dx_f.copy(), self.u_f.copy()

        alpha = (self.omega_f * dt) / (1.0 + self.omega_f * dt)
        x_prev = self.x_f
        self.x_f = x_prev + alpha * (x - x_prev)
        self.dx_f = (self.x_f - x_prev) / dt

        du = alpha * (u_prev - self.u_f)
        if freeze is not None:
            du = np.where(np.asarray(freeze, dtype=bool), 0.0, du)
        self.u_f = self.u_f + du
        return self.x_f.copy(), self.dx_f.copy(), self.u_f.copy()


# ───────────────────────── hệ số ─────────────────────────

@dataclass
class INDIPositionGains:
    # Luật bám vị trí: ν_p = p̈_d + Kv·(ṗ_d − ṗ) + Kp·(p_d − p)
    kp: np.ndarray = field(default_factory=lambda: np.array([2.25, 2.25, 4.0]))
    kv: np.ndarray = field(default_factory=lambda: np.array([2.8, 2.8, 4.0]))
    # Tần số cắt bộ lọc đồng bộ vòng vị trí (rad/s)
    omega_f: np.ndarray = field(default_factory=lambda: np.array([3.5, 3.5, 4.5]))
    nu_max: np.ndarray = field(default_factory=lambda: np.array([5.0, 5.0, 4.0]))   # m/s²
    tilt_max_deg: float = 25.0
    az_min_ratio: float = 0.5


@dataclass
class INDIAttitudeGains:
    # Vòng góc quaternion → tốc độ góc mong muốn ω_d
    kq: np.ndarray = field(default_factory=lambda: np.array([6.0, 6.0, 3.0]))        # 1/s
    rate_max: np.ndarray = field(default_factory=lambda: np.array([3.0, 3.0, 1.5]))  # rad/s
    # Vòng tốc độ góc: ν_ω = K_ω·(ω_d − ω_f)
    kw: np.ndarray = field(default_factory=lambda: np.array([10.0, 10.0, 8.0]))      # 1/s
    # Tần số cắt bộ lọc đồng bộ vòng tư thế (rad/s); chọn thận trọng cho trễ 20–40 ms
    omega_f: np.ndarray = field(default_factory=lambda: np.array([10.0, 10.0, 10.0]))
    alpha_max: np.ndarray = field(default_factory=lambda: np.array([60.0, 60.0, 15.0]))


# ───────────────────────── khối tạo quaternion mong muốn ─────────────────────────

def force_to_thrust_attitude_so3(u_p, psi_d: float, R: np.ndarray, params: X500Params,
                                 tilt_max_deg: float, az_min_ratio: float):
    """Từ vector lực ảo u_p = [Ux, Uy, Uz]^T (N) và ψ_d:
    áp ràng buộc nghiêng / lực đẩy tối thiểu rồi dựng R_d ∈ SO(3) (công thức 3.15–3.18).

    Trả về: (thrust, phi_d, theta_d, R_d, q_d, u_p_limited, tilt_limited).
    """
    u = np.asarray(u_p, dtype=float).copy()
    mg = params.weight
    u[2] = max(u[2], az_min_ratio * mg)

    # Giới hạn góc nghiêng so với phương thẳng đứng
    u_xy_max = u[2] * math.tan(math.radians(tilt_max_deg))
    u_xy = math.hypot(u[0], u[1])
    tilt_limited = u_xy > u_xy_max
    if tilt_limited:
        u[0:2] *= u_xy_max / u_xy

    U1 = float(np.linalg.norm(u))
    z_bd = u / max(U1, 1e-9)

    # Vector ngang phụ trợ x_{C,d} = [cos ψ_d, sin ψ_d, 0]^T
    x_cd = np.array([math.cos(psi_d), math.sin(psi_d), 0.0])
    y_bd = np.cross(z_bd, x_cd)
    y_norm = float(np.linalg.norm(y_bd))
    if y_norm < 1e-6:
        x_cd = np.array([-math.sin(psi_d), math.cos(psi_d), 0.0])
        y_bd = np.cross(z_bd, x_cd)
        y_norm = float(np.linalg.norm(y_bd))
    y_bd /= y_norm
    x_bd = np.cross(y_bd, z_bd)
    x_bd /= max(float(np.linalg.norm(x_bd)), 1e-9)

    R_d = np.column_stack([x_bd, y_bd, z_bd])
    q_d = rot_to_quat(R_d)
    phi_d, theta_d, _ = rot_to_euler(R_d)

    # Chiếu lực đẩy lên trục z thân hiện tại để tránh vọt lố độ cao khi đang nghiêng
    b3 = R[:, 2]
    thrust = max(float(u @ b3), 0.0)
    return thrust, phi_d, theta_d, R_d, q_d, u, tilt_limited


# ───────────────────────── tầng vị trí (vòng ngoài) ─────────────────────────

class PositionController:
    def __init__(self, params: X500Params, gains: INDIPositionGains | None = None):
        self.p = params
        self.g = gains or INDIPositionGains()
        self.filt = SyncFilter1(self.g.omega_f, n=3)
        self.reset()

    def reset(self) -> None:
        u_hover = np.array([0.0, 0.0, self.p.weight])
        self.filt.reset(u0=u_hover)
        self._u_prev = u_hover.copy()
        self._tilt_limited = False
        self.a_meas_f = np.zeros(3)
        self.q_d = np.array([1.0, 0.0, 0.0, 0.0])

    def update(self, p, v, p_d, v_d, a_d, psi_d: float, R: np.ndarray,
               dt: float, thrust_limited: bool = False) -> PositionOutput:
        p = np.asarray(p, dtype=float)
        v = np.asarray(v, dtype=float)

        freeze = np.array([False, False, bool(thrust_limited)])
        _, p_ddot_0, u_p0 = self.filt.step(v, self._u_prev, dt, freeze=freeze)
        self.a_meas_f = p_ddot_0

        # Công thức (3.13): ν_p = p̈_d + Kv·(ṗ_d − ṗ) + Kp·(p_d − p)
        nu_p = (np.asarray(a_d, dtype=float)
                + self.g.kv * (np.asarray(v_d, dtype=float) - v)
                + self.g.kp * (np.asarray(p_d, dtype=float) - p))
        nu_p = np.clip(nu_p, -self.g.nu_max, self.g.nu_max)

        # Công thức (3.14): u_p = u_p0 + G_p⁻¹·(ν_p − p̈_0), với G_p⁻¹ = m·I₃
        u_p = u_p0 + self.p.m * (nu_p - p_ddot_0)

        thrust, phi_d, theta_d, _, q_d, u_lim, self._tilt_limited = force_to_thrust_attitude_so3(
            u_p, psi_d, R, self.p, self.g.tilt_max_deg, self.g.az_min_ratio)

        self._u_prev = u_lim
        self.q_d = q_d
        a_cmd_lim = u_lim / self.p.m - np.array([0.0, 0.0, self.p.g])
        return PositionOutput(thrust, phi_d, theta_d, a_cmd_lim, self._tilt_limited)


# ───────────────────────── tầng tư thế (vòng trong) ─────────────────────────

class AttitudeController:
    def __init__(self, params: X500Params, gains: INDIAttitudeGains | None = None):
        self.p = params
        self.g = gains or INDIAttitudeGains()
        self.filt = SyncFilter1(self.g.omega_f, n=3)
        self.reset()

    def reset(self) -> None:
        self.filt.reset(u0=np.zeros(3))
        self._u_prev = np.zeros(3)
        self.wdot_f = np.zeros(3)

    def update(self, eta, omega, eta_d, dt: float, limit=None) -> AttitudeOutput:
        eta = np.asarray(eta, dtype=float)
        omega = np.asarray(omega, dtype=float)
        eta_d = np.asarray(eta_d, dtype=float)

        # Vòng góc quaternion: từ q và q_d → sai số q_e = q⁻¹ ⊗ q_d → ω_d
        rate_d = self.g.kq * quat_error_vec(eta, eta_d)
        rate_d = np.clip(rate_d, -self.g.rate_max, self.g.rate_max)

        # Lọc đồng bộ ω để lấy ω̇_0 và mô-men u₀ chu kỳ trước
        _, wdot_0, u_0 = self.filt.step(omega, self._u_prev, dt, freeze=limit)
        self.wdot_f = wdot_0

        # Công thức (3.2): ν_ω = K_ω·(ω_d − ω) (dùng ω đo trực tiếp tránh trễ pha ở khâu tỷ lệ)
        nu_w = self.g.kw * (rate_d - omega)

        # Công thức (3.7): u = u_0 + G⁻¹·(ν_ω − ω̇_0), với G⁻¹ = J
        J = self.p.J
        m_max = J @ self.g.alpha_max
        moment = u_0 + J @ (nu_w - wdot_0)
        moment = np.clip(moment, -m_max, m_max)

        self._u_prev = moment.copy()
        return AttitudeOutput(moment, rate_d)
