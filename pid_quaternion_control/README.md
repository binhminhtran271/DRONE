# Bộ điều khiển PID vòng trong Quaternion cho x500

Phiên bản biến thể trực tiếp của `pid_control`, dùng chung toàn bộ tầng vị trí (`PositionController`), tầng tốc độ góc (`PID`), bộ phân bổ (`Mixer`), node nhiệm vụ (`PidCircleMission`), Lua passthrough, an toàn/ABORT và hệ thống log; **chỉ thay cách tính sai số góc ở vòng trong từ Euler angles sang Quaternion**.

---

## 1. Khác biệt so với `pid_control`

| Thành phần | `pid_control` (Euler) | `pid_quaternion_control` (Quaternion) |
|---|---|---|
| Tầng vị trí (50 Hz) | `PID` + `accel_to_thrust_attitude` | Giữ nguyên (`PositionController` từ `pid_control`) |
| Vòng góc (100 Hz) | $\mathbf{e}_\eta = \boldsymbol{\eta}_d - \boldsymbol{\eta}$, $\boldsymbol{\omega}_d = \mathbf{W}(\boldsymbol{\eta})\,\mathbf{K}_{\text{att}}\,\mathbf{e}_\eta$ | $\mathbf{q}_e = \mathbf{q}^{-1} \otimes \mathbf{q}_d$ ($q_{e,0} \ge 0$), $\boldsymbol{\omega}_d = \mathbf{K}_{\text{att}} \cdot 2\,\mathbf{q}_{e,1:3}$ |
| Vòng tốc độ góc (100 Hz) | `PID` trên $(\boldsymbol{\omega}_d - \boldsymbol{\omega}) + \boldsymbol{\omega} \times \mathbf{J}\boldsymbol{\omega}$ | Giữ nguyên |
| Hệ số mặc định | `PositionGains`, `AttitudeGains` | Giữ nguyên |

Việc chuyển vòng góc sang quaternion giúp:
- Tính sai số hướng trực tiếp trong không gian xoay 3D $SO(3)$ theo đường quay ngắn nhất ($q_{e,0} \ge 0$).
- Tránh kỳ dị (gimbal lock) và ghép trục Euler qua ma trận $\mathbf{W}(\boldsymbol{\eta})$ ở các góc nghiêng lớn.

---

## 2. Chạy

```bash
ros2 run drone_control pid_quaternion_hover_mission
ros2 run drone_control pid_quaternion_hover_mission_calib
ros2 run drone_control pid_quaternion_circle_mission
ros2 run drone_control pid_quaternion_circle_mission_calib
```

Log được lưu trong `~/UAVLogs/pid_quaternion[_hover][_calib]_<thời gian>/` và so sánh trực tiếp với `pid_control` bằng:

```bash
ros2 run drone_control pid_plot --list
ros2 run drone_control pid_plot --compare 2 1
```
