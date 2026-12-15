"""PID dạng vector (mỗi phần tử là một trục), có chống bão hòa tích phân và lọc khâu D."""

from __future__ import annotations

import math

import numpy as np


def _vec(x, n: int) -> np.ndarray:
    a = np.asarray(x, dtype=float)
    return np.full(n, float(a)) if a.ndim == 0 else a.astype(float).copy()


class PID:
    """
    u = Kp·e + Ki·∫e + Kd·ė

    - ``i_max``: kẹp giá trị tích phân (đơn vị của đầu ra).
    - ``out_max``: kẹp đầu ra.
    - Chống bão hòa tích phân: khi đầu ra đang bão hòa và sai số còn đẩy tiếp
      theo hướng bão hòa thì dừng tích phân.
    - ``d_cutoff_hz``: lọc thông thấp bậc 1 cho khâu D (0 = không lọc).
    - Nếu truyền ``d_error`` vào ``update`` (vd. sai số vận tốc đo được) thì
      dùng trực tiếp, không cần vi phân số.
    - ``limit`` (mảng bool): cờ bão hòa từ tầng sau (vd. mixer). Giống
      AC_PID::update_i của ArduPilot: khi bị giới hạn, chỉ cho tích phân thay đổi
      nếu sai số đang kéo nó về 0.
    """

    def __init__(self, kp, ki, kd, n: int = 3, i_max=math.inf, out_max=math.inf,
                 d_cutoff_hz: float = 0.0):
        self.n = n
        self.kp = _vec(kp, n)
        self.ki = _vec(ki, n)
        self.kd = _vec(kd, n)
        self.i_max = _vec(i_max, n)
        self.out_max = _vec(out_max, n)
        self.d_cutoff_hz = d_cutoff_hz
        self.reset()

    def reset(self) -> None:
        self.integral = np.zeros(self.n)      # đã nhân Ki, đơn vị đầu ra
        self._prev_error = None
        self._d_filt = np.zeros(self.n)
        self.saturated = np.zeros(self.n, dtype=bool)

    def update(self, error, dt: float, d_error=None, limit=None) -> np.ndarray:
        e = np.asarray(error, dtype=float)
        dt = max(float(dt), 1e-4)

        # ── Khâu D ──
        if d_error is not None:
            d = np.asarray(d_error, dtype=float)
        elif self._prev_error is None:
            d = np.zeros(self.n)
        else:
            d = (e - self._prev_error) / dt
        self._prev_error = e.copy()
        if self.d_cutoff_hz > 0.0 and d_error is None:
            alpha = dt / (dt + 1.0 / (2.0 * math.pi * self.d_cutoff_hz))
            self._d_filt += alpha * (d - self._d_filt)
            d = self._d_filt

        p_term = self.kp * e
        d_term = self.kd * d

        # ── Khâu I + chống bão hòa ──
        u_try = p_term + self.integral + d_term
        pushing_further = np.sign(e * self.ki) == np.sign(u_try)
        hold = (np.abs(u_try) > self.out_max) & pushing_further
        if limit is not None:
            lim = np.broadcast_to(np.asarray(limit, dtype=bool), (self.n,))
            unwinding = np.sign(self.integral) * np.sign(e) < 0
            hold |= lim & ~unwinding
        self.integral = np.where(hold, self.integral, self.integral + self.ki * e * dt)
        self.integral = np.clip(self.integral, -self.i_max, self.i_max)

        u = p_term + self.integral + d_term
        self.saturated = np.abs(u) > self.out_max
        return np.clip(u, -self.out_max, self.out_max)
