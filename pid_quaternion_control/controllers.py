"""Bộ điều khiển PID chia tầng vòng trong dùng Quaternion (ENU thế giới / FLU thân).

Giống cấu trúc pid_control.controllers:
    PositionController : (p, v, p_d, v_d, a_d, ψ_d) → T, φ_d, θ_d   (giữ nguyên như pid_control)
    AttitudeController : (η, ω, η_d)                 → Mx, My, Mz    (vòng góc Quaternion + PID tốc độ góc)
"""

from __future__ import annotations

import numpy as np

from ..pid_control.controllers import (AttitudeGains, AttitudeOutput,
                                       PositionController, PositionGains,
                                       PositionOutput, quat_error_vec)
from ..pid_control.params import X500Params
from ..pid_control.pid import PID

__all__ = [
    'PositionGains',
    'AttitudeGains',
    'PositionOutput',
    'AttitudeOutput',
    'PositionController',
    'AttitudeController',
]


class AttitudeController:
    """Tầng góc Quaternion + tầng tốc độ góc PID.

    Khác với pid_control (tính e_η = η_d − η rồi nhân W(η)), bộ này tính
    trực tiếp quaternion sai số q_e = q⁻¹ ⊗ q_d trong hệ thân (với q_{e,0} ≥ 0)
    để suy ra tốc độ góc đặt ω_d = k_att · (2·q_{e,1:3}), sau đó giữ nguyên
    vòng PID tốc độ góc và bù ω × Jω như pid_control.
    """

    def __init__(self, params: X500Params, gains: AttitudeGains | None = None):
        self.p = params
        self.g = gains or AttitudeGains()
        self.rate_pid = PID(
            self.g.kp_rate,
            self.g.ki_rate,
            self.g.kd_rate,
            n=3,
            i_max=self.g.i_max_rate,
            out_max=self.g.alpha_max,
            d_cutoff_hz=self.g.d_cutoff_hz,
        )

    def reset(self) -> None:
        self.rate_pid.reset()

    def update(self, eta, omega, eta_d, dt: float, limit=None) -> AttitudeOutput:
        eta = np.asarray(eta, dtype=float)
        omega = np.asarray(omega, dtype=float)
        eta_d = np.asarray(eta_d, dtype=float)

        # Vòng góc Quaternion: q_e = q⁻¹ ⊗ q_d (đường quay ngắn nhất q_{e,0} ≥ 0)
        e_q = quat_error_vec(eta, eta_d)
        rate_d = np.clip(self.g.k_att * e_q, -self.g.rate_max, self.g.rate_max)

        # Tầng tốc độ góc (PID) → gia tốc góc → mô-men (giữ nguyên như pid_control)
        alpha = self.rate_pid.update(rate_d - omega, dt, limit=limit)
        J = self.p.J
        moment = J @ alpha + np.cross(omega, J @ omega)
        return AttitudeOutput(moment, rate_d)
