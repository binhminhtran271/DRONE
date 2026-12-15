# Bộ điều khiển INDI 2 tầng cho x500

INDI (Incremental Nonlinear Dynamic Inversion) 2 tầng cho quadrotor x500 (hệ ENU thế giới / FLU thân). Bộ này dùng chung toàn bộ hạ tầng với `pid_control`: kịch bản bay, cất/hạ cánh bằng ArduPilot, mixer, chuyển quyền qua Lua, an toàn/ABORT và ghi log. **Chỉ thay tầng vị trí (kèm khối tạo quaternion mong muốn) và tầng tư thế.**

---

## 1. Ý tưởng

Thay vì triệt tiêu trực tiếp toàn bộ thành phần phi tuyến $\mathbf{f}(\mathbf{x})$ như NDI chuẩn, INDI khai triển Taylor bậc nhất quanh trạng thái ngay trước đó $(\mathbf{x}_0, \mathbf{u}_0)$:

$$\dot{\mathbf{x}} \approx \dot{\mathbf{x}}_0 + \mathbf{G}(\mathbf{x}_0)\,\Delta\mathbf{u} \implies \mathbf{u} = \mathbf{u}_0 + \mathbf{G}^{-1}(\boldsymbol{\nu} - \dot{\mathbf{x}}_0)$$

Nhờ dùng gia tốc đo được $\dot{\mathbf{x}}_0$ và lệnh điều khiển thực thi ngay trước đó $\mathbf{u}_0$, INDI tự bù nhiễu ngoài, lực cản khí động và sai lệch mô hình ($k_T$, khối lượng, quán tính) mà không cần khâu tích phân.

```mermaid
flowchart LR
    REF["p_d, v_d, a_d, ψ_d"] --> POS["Tầng vị trí INDI<br/>ν_p → u_p = u_p0 + m(ν_p − p̈_0)"]
    POS --> SO3["Ràng buộc & Tạo R_d, q_d<br/>T = u_p·b_3, φ_d, θ_d"]
    SO3 --> ATTQ["Vòng góc Quaternion<br/>q_e = q⁻¹⊗q_d → ω_d"]
    ATTQ --> ATTR["Tầng tốc độ góc INDI<br/>ν_ω → M = u_0 + J(ν_ω − ω̇_0)"]
    ATTR --> MIX["Mixer → PWM 1..4"]
    MIX --> PLANT["x500"]
    PLANT -- "p, v" --> POS
    PLANT -- "η → q" --> ATTQ
    PLANT -- "ω" --> ATTR
```

---

## 2. Tầng vị trí (vòng ngoài, 50 Hz)

- Mô hình: $\ddot{\mathbf{p}} = \mathbf{f}_p(\dot{\mathbf{p}}, \mathbf{d}_p) + \frac{1}{m}\mathbf{u}_p$, với $\mathbf{u}_p = [U_x, U_y, U_z]^\top$ (N).
- **Gia tốc mong muốn:** $\boldsymbol{\nu}_p = \ddot{\mathbf{p}}_d + \mathbf{K}_v(\dot{\mathbf{p}}_d - \dot{\mathbf{p}}) + \mathbf{K}_p(\mathbf{p}_d - \mathbf{p})$.
- **Luật INDI:** $\mathbf{u}_p = \mathbf{u}_{p0,f} + m\,(\boldsymbol{\nu}_p - \ddot{\mathbf{p}}_{0,f})$, với $\mathbf{u}_{p0}$ khởi tạo tại $[0, 0, mg]^\top$ và đóng băng cập nhật trục $z$ khi mixer báo bão hòa lực đẩy.
- **Khối tạo quaternion mong muốn (`force_to_thrust_attitude_so3`):**
  - Ràng buộc $U_z \ge 0.5\,mg$ và góc nghiêng $\le 25^\circ$.
  - Tính $U_1 = \|\mathbf{u}_p\|$, $\mathbf{z}_{B,d} = \mathbf{u}_p / U_1$, dựng $\mathbf{y}_{B,d}, \mathbf{x}_{B,d}$ từ $\mathbf{x}_{C,d} = [\cos\psi_d, \sin\psi_d, 0]^\top$ → $\mathbf{R}_d \in SO(3)$ và $\mathbf{q}_d$.
  - Chiếu lực đẩy lên trục $z$ thân hiện tại: $T = \max(\mathbf{u}_p \cdot \mathbf{b}_3, 0)$.

---

## 3. Tầng tư thế (vòng trong, 100 Hz)

- **Vòng góc quaternion:** $\mathbf{q}_e = \mathbf{q}^{-1} \otimes \mathbf{q}_d$ (chuẩn hóa $q_{e,0} \ge 0$), suy ra $\boldsymbol{\omega}_d = \operatorname{clip}(2\,\mathbf{K}_q\,\mathbf{q}_{e,1:3},\ -\text{rate\_max},\ +\text{rate\_max})$.
- **Gia tốc góc mong muốn:** $\boldsymbol{\nu}_\omega = \mathbf{K}_\omega(\boldsymbol{\omega}_d - \boldsymbol{\omega})$ (dùng $\boldsymbol{\omega}$ trực tiếp ở khâu tỷ lệ để giữ biên độ pha khi có trễ vòng 20–40 ms).
- **Luật INDI:** $\mathbf{u} = \mathbf{u}_{0,f} + \mathbf{J}\,(\boldsymbol{\nu}_\omega - \dot{\boldsymbol{\omega}}_{0,f})$, đóng băng cập nhật $\mathbf{u}_{0,f}$ theo cờ `limit` của `Mixer`.

### Bộ lọc thông thấp đồng bộ (`SyncFilter1`)
Cả tín hiệu đo ($\mathbf{v}, \boldsymbol{\omega}$) để lấy đạo hàm lẫn lệnh chu kỳ trước ($\mathbf{u}_{p0}, \mathbf{u}_0$) đều đi qua cùng bộ lọc bậc 1:
$$\alpha = \frac{\omega_f\,dt}{1 + \omega_f\,dt}, \qquad x_{f,k} = x_{f,k-1} + \alpha(x_k - x_{f,k-1}), \qquad \dot{x}_{f,k} = \frac{x_{f,k} - x_{f,k-1}}{dt}$$

---

## 4. Hệ số (`controllers.py`)

| Tầng | Hệ số | Giá trị | Ghi chú |
|---|---|---|---|
| Vị trí `x, y` | `kp`, `kv`, `omega_f` | `2.25`, `2.8`, `3.5` | `omega_f` chọn dưới băng thông vòng tư thế |
| Vị trí `z` | `kp`, `kv`, `omega_f` | `4.0`, `4.0`, `4.5` | – |
| Vòng góc quaternion | `kq` | `[6.0, 6.0, 3.0]` | Tương ứng `k_att` của PID |
| Tốc độ góc `p, q, r` | `kw`, `omega_f` | `[10.0, 10.0, 8.0]`, `[10.0, 10.0, 10.0]` | Ổn định tới trễ vòng 40 ms |

---

## 5. Chạy và kiểm chứng

```bash
ros2 run drone_control indi_hover_mission           # kT cố định
ros2 run drone_control indi_hover_mission_calib     # tự đo kT khi hover
ros2 run drone_control indi_circle_mission          # bay tròn, kT cố định
ros2 run drone_control indi_circle_mission_calib    # bay tròn, tự đo kT
```

Log được lưu tại `~/UAVLogs/indi[_hover][_calib]_<thời gian>/` và vẽ/so sánh bằng `ros2 run drone_control pid_plot --compare ...`.

### Kết quả mô phỏng vòng kín 6-DOF (`test/test_pid_control.py`)

| Phép thử | Kết quả |
|---|---|
| Hover 6 s (lệch đầu 0.47 m) | sai số 1 s cuối max **0.0065 m** |
| Bay tròn nhảy bậc (`ramp = 0.0`) | đỉnh **0.509 m**, sau 3 s còn **0.056 m** |
| Bay tròn tăng tốc mềm (`ramp = 1.0 s` / `3.0 s`) | sai số max **0.125 m** / **0.022 m** |
| Lệch `kT × 0.8` / `× 1.25` (trễ 20 ms) | sau 8 s sai số max **0.006 m** / **0.023 m** |
| Trễ vòng 40 ms (`test_other_ctrl_stable_with_loop_delay`) | dao động PWM `ptp` = **3.0 µs** (đạt < 20 µs) |

*(Chưa có số liệu bay SITL/Gazebo thực tế — cần chạy thử `indi_hover_mission_calib` trước rồi mới tới `indi_circle_mission_calib`.)*
