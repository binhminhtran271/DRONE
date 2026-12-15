"""Quỹ đạo tham chiếu (p_d, v_d, a_d) trong hệ ENU của MAVROS."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class RefSample:
    p: np.ndarray
    v: np.ndarray
    a: np.ndarray
    done: bool


class MinJerkLine:
    """Đoạn thẳng p0 → p1 dạng min‑jerk (xuất phát và dừng êm, v = a = 0 ở hai đầu).

    s(τ) = 10τ³ − 15τ⁴ + 6τ⁵,  τ = t/T.  Vận tốc đỉnh = 1.875·d/T,
    nên chọn T = 1.875·d / v_max (tối thiểu t_min).
    """

    def __init__(self, p0, p1, v_max: float = 1.5, t_min: float = 2.0):
        self.p0 = np.asarray(p0, dtype=float)
        self.p1 = np.asarray(p1, dtype=float)
        d = float(np.linalg.norm(self.p1 - self.p0))
        self.T = max(t_min, 1.875 * d / max(v_max, 1e-3))

    def sample(self, t: float) -> RefSample:
        tau = min(max(t / self.T, 0.0), 1.0)
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / self.T
        dds = (60 * tau - 180 * tau**2 + 120 * tau**3) / self.T**2
        delta = self.p1 - self.p0
        return RefSample(self.p0 + s * delta, ds * delta, dds * delta, t >= self.T)


class CircleTrajectory:
    """Vòng tròn bắt đầu tại (x0+R, y0), chạy hết góc 2π.

    ramp = 0: giống circle_mission.py, góc = ω·t. Vận tốc tham chiếu nhảy bậc
    0 → R·ω ở đầu và R·ω → 0 ở cuối, gây sai số ~0.6 m trong ~3 s.

    ramp > 0: tốc độ góc tăng mềm 0 → ω trong `ramp` giây (hàm min‑jerk
    S(τ) = 10τ³ − 15τ⁴ + 6τ⁵), chạy đều, rồi giảm mềm ω → 0 trong `ramp` giây.
    Vận tốc và gia tốc liên tục; dừng hẳn tại góc 2π. Mỗi đoạn tăng/giảm đi
    được ω·ramp/2 rad, nên tổng thời gian T = 2π/ω + ramp.
    """

    def __init__(self, center_xy, radius: float, omega: float, z: float,
                 ramp: float = 0.0):
        self.cx, self.cy = float(center_xy[0]), float(center_xy[1])
        self.R = float(radius)
        self.w = float(omega)
        self.z = float(z)
        t_full = 2.0 * math.pi / abs(self.w)
        self.ramp = min(max(float(ramp), 0.0), t_full)
        self.t_cruise = t_full - self.ramp
        self.T = t_full + self.ramp

    @staticmethod
    def _S(tau: float):
        """S, ∫S và S' của min‑jerk trên [0, 1]."""
        S = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        iS = 2.5 * tau**4 - 3 * tau**5 + tau**6
        dS = 30 * tau**2 - 60 * tau**3 + 30 * tau**4
        return S, iS, dS

    def _angle(self, t: float):
        """(θ, θ̇, θ̈) tại thời điểm t."""
        w, Tr, Tc = self.w, self.ramp, self.t_cruise
        if Tr <= 0.0:
            return w * t, w, 0.0
        if t < Tr:
            S, iS, dS = self._S(t / Tr)
            return w * Tr * iS, w * S, w * dS / Tr
        if t < Tr + Tc:
            return w * Tr / 2 + w * (t - Tr), w, 0.0
        tau = min((t - Tr - Tc) / Tr, 1.0)
        S, iS, dS = self._S(tau)
        th = w * Tr / 2 + w * Tc + w * Tr * (tau - iS)
        return th, w * (1.0 - S), -w * dS / Tr

    def sample(self, t: float) -> RefSample:
        t = min(max(t, 0.0), self.T)
        th, dth, ddth = self._angle(t)
        c, s = math.cos(th), math.sin(th)
        R = self.R
        p = np.array([self.cx + R * c, self.cy + R * s, self.z])
        v = np.array([-R * dth * s, R * dth * c, 0.0])
        a = np.array([-R * ddth * s - R * dth * dth * c,
                      R * ddth * c - R * dth * dth * s, 0.0])
        return RefSample(p, v, a, t >= self.T)


class HoldPoint:
    def __init__(self, p):
        self.p = np.asarray(p, dtype=float)

    def sample(self, t: float) -> RefSample:
        z = np.zeros(3)
        return RefSample(self.p.copy(), z, z.copy(), True)
