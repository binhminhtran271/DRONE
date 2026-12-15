# Bộ điều khiển ADRC cho x500

ADRC (Active Disturbance Rejection Control) tuyến tính, tham số hóa theo băng thông (Gao 2003). Bộ này dùng chung mọi thứ với `pid_control`: kịch bản bay, cất cánh và hạ cánh bằng ArduPilot, mixer, chuyển quyền qua Lua, an toàn/ABORT và log. **Chỉ thay tầng vị trí và tầng tư thế.** Vì vậy kết quả so sánh với PID và SMC phản ánh đúng khác biệt của luật điều khiển.

## 1. Ý tưởng

Mỗi trục được xem là một khâu tích phân cộng với **nhiễu tổng f**. Nhiễu tổng gồm sai kT, sai khối lượng, gió, ghép kênh, phần mô hình bỏ qua… Bộ quan sát trạng thái mở rộng (ESO) ước lượng f̂ từ đo đạc rồi **trừ thẳng vào lệnh điều khiển**. Nhờ vậy không cần khâu tích phân như PID.

```mermaid
flowchart LR
    REF["p_d, v_d, a_d"] --> CTRL["u = a_d + kp·e_p + kd·e_v − f̂"]
    CTRL --> LIM["giới hạn nghiêng, lực đẩy<br/>(giống PID)"]
    LIM --> PLANT["x500"]
    PLANT -->|"v đo"| ESO["ESO: v̂, f̂"]
    LIM -->|"u đã áp dụng"| ESO
    ESO -->|"f̂"| CTRL
```

## 2. Tầng vị trí (mỗi trục x, y, z)

Mô hình: v̇ = u + f, với u là gia tốc lệnh.

| Thành phần | Công thức |
|---|---|
| ESO (bậc rút gọn, dùng vận tốc đo) | v̂̇ = u + f̂ + β1·(v − v̂),  f̂̇ = β2·(v − v̂),  β1 = 2ωo, β2 = ωo² |
| Luật điều khiển | u = a_d + kp·(p_d − p) + kd·(v_d − v) − f̂,  kp = ωc², kd = 2ωc |
| Chống "windup" của ESO | ESO nhận gia tốc **đã áp dụng** (sau giới hạn nghiêng). Khi mixer cắt lực đẩy, f̂_z bị đóng băng |

Đầu ra gia tốc được đổi thành (T, φ_d, θ_d) bằng hàm dùng chung `accel_to_thrust_attitude`, có cùng giới hạn nghiêng 25° và cùng lực đẩy tối thiểu 0.5·g như PID.

## 3. Tầng tư thế

- **Góc → tốc độ góc:** bộ P giống PID (`k_att`), để chỉ so sánh phần tốc độ góc.
- **Tốc độ góc (mỗi trục p, q, r):** mô hình ω̇ = α + f, với α = J⁻¹·(M − ω×Jω).

| Thành phần | Công thức |
|---|---|
| ESO | ω̂̇ = α + f̂ + β1·(ω − ω̂),  f̂̇ = β2·(ω − ω̂) |
| Luật điều khiển | α = ωc·(ω_d − ω) − f̂,  M = J·α + ω×Jω |
| Khi mixer bão hòa | f̂ của trục đó bị đóng băng (giống cờ `limit` của PID) |

## 4. Hệ số (`controllers.py`)

| | ωc (rad/s) | ωo (rad/s) | Ghi chú |
|---|---|---|---|
| Vị trí x, y | 1.5 | 3 | kp = 2.25, kd = 3.0 (gần PID: 2.25 / 2.7) |
| Vị trí z | 2.0 | 4 | kp = 4, kd = 4 |
| Tốc độ góc roll, pitch | 10 | 15 | |
| Tốc độ góc yaw | 8 | 15 | |

**Vì sao băng thông thấp hơn lý thuyết?** Vòng điều khiển có trễ khoảng 20–30 ms (IMU → MAVROS → node → RC override → Lua → động cơ):
- Bộ hệ số đầu tiên (tốc độ góc ωc = 20, ωo = 40) **dao động 4.9 Hz trong SITL**: nghiêng 4.3°, PWM 1262–1621.
- Mô phỏng Python có thêm trễ tái hiện đúng hiện tượng này. Bộ hiện tại ổn định tới trễ 40 ms. Test `test_other_ctrl_stable_with_loop_delay` giữ ràng buộc đó.
- Tầng vị trí dùng ωo = 2ωc thay vì 3–10ωc. Lý do: vòng tư thế bên trong chậm hơn, và trong mô phỏng ωo lớn làm sai số khi kT lệch 25 % còn 0.12 m, trong khi ωo = 2ωc chỉ còn dưới 0.01 m.

## 5. Chạy

```bash
ros2 run drone_control adrc_hover_mission           # chưa làm mượt: kT cố định
ros2 run drone_control adrc_hover_mission_calib     # đã làm mượt: tự đo kT
ros2 run drone_control adrc_circle_mission          # chưa làm mượt: kT cố định, nhảy bậc
ros2 run drone_control adrc_circle_mission_calib    # đã làm mượt: tự đo kT, tăng/giảm tốc mềm
```

Log nằm trong `~/UAVLogs/adrc[_hover][_calib]_<thời gian>/`, cùng định dạng với PID. So sánh bằng `pid_plot --compare` (xem HUONG_DAN_CHAY.md, mục A8).

## 6. Kết quả đã kiểm chứng

| Phép thử | Kết quả |
|---|---|
| Mô phỏng Python: kT lệch ×0.8 / ×1.25, trễ 20 ms, bay tròn | sai số sau 8 s **< 0.013 m** (PID: 0.07 m) |
| SITL: hover 3 m, 10 s | sai số lớn nhất 0.010 m, nghiêng 0.14°, PWM 1492–1497 |
| SITL: bay tròn nhảy bậc | tới điểm đầu 0.043 m (PID 0.066). Bay tròn: đỉnh 0.56 m, sau 3 s 0.083 m (PID 0.58 / 0.051). Nghiêng chạm giới hạn 25° khi vận tốc nhảy bậc (PID 19°) |

## 7. Ưu và nhược điểm so với PID

- ✅ Bù nhiễu và sai mô hình (kT, khối lượng) nhanh hơn khâu tích phân.
- ✅ Chỉnh hệ số trực quan: 2 thông số ωc và ωo mỗi trục.
- ⚠️ Nhạy với trễ khi ωo lớn, phải chọn băng thông thận trọng.
- ⚠️ Khi tham chiếu nhảy bậc, ESO hiểu sai lệch là nhiễu nên phản ứng mạnh, nghiêng nhiều hơn PID. Dùng bản `_calib` có tăng tốc mềm sẽ hết hiện tượng này.
