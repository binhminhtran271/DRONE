# Bộ điều khiển trượt (SMC) cho x500

SMC (Sliding Mode Control) có lớp biên (boundary layer) để chống rung. Bộ này dùng chung mọi thứ với `pid_control`: kịch bản bay, cất cánh và hạ cánh bằng ArduPilot, mixer, chuyển quyền qua Lua, an toàn/ABORT và log. **Chỉ thay tầng vị trí và tầng tư thế.**

## 1. Ý tưởng

Định nghĩa một **mặt trượt** s = ė + λ·e. Trên mặt trượt (s = 0), sai số tự giảm theo hàm mũ với hằng số thời gian 1/λ. Luật điều khiển đẩy s về 0 với "lực" η đủ lớn để thắng nhiễu bị chặn |d| ≤ η.

Hàm sign(s) gây rung (chattering), nên được thay bằng sat(s/Φ): bên trong lớp biên |s| < Φ, luật điều khiển trở thành tuyến tính.

```mermaid
flowchart LR
    E["e = p_d − p<br/>ė = v_d − v"] --> S["s = ė + λ·e"]
    S --> U["u = a_d + λ·ė + k·s + η·sat(s/Φ)"]
    U --> LIM["giới hạn nghiêng, lực đẩy<br/>(giống PID)"]
    LIM --> PLANT["x500"]
    PLANT --> E
```

## 2. Tầng vị trí (mỗi trục x, y, z)

Mô hình ẍ = u + d.

| Thành phần | Công thức |
|---|---|
| Mặt trượt | s = (v_d − v) + λ·(p_d − p) |
| Luật điều khiển | u = a_d + λ·ė + k·s + η·sat(s/Φ) |
| Động học của s | ṡ = −k·s − η·sat(s/Φ) − d, nên s → 0 khi η > \|d\| (ngoài lớp biên) |
| Sai số xác lập khi có nhiễu hằng d | s ≈ d / (k + η/Φ),  e ≈ s/λ (không có khâu tích phân) |

## 3. Tầng tư thế (mỗi trục φ, θ, ψ)

Mô hình η̈ ≈ α + d, với α = J⁻¹·(M − ω×Jω), góc nhỏ.

| Thành phần | Công thức |
|---|---|
| Sai số | e = η_d − η,  ė = −η̇,  η̇ = W⁻¹(η)·ω |
| Mặt trượt | s = ė + λ·e, trong đó λ·e bị giới hạn bởi `rate_max` như PID |
| Luật điều khiển | α_η = λ·ė + k·s + η·sat(s/Φ),  α = W(η)·α_η,  M = J·α + ω×Jω |

**Không dùng đạo hàm của góc đặt** (η̇_d, η̈_d). Bản đầu có bù trước bằng đạo hàm có lọc của η_d. Trong mô phỏng có trễ, bản đó **mất ổn định từ trễ 30 ms** (bay tròn văng 94 m). Bỏ bù trước thì ổn định tới 50 ms và bám quỹ đạo còn tốt hơn: góc đặt do tầng vị trí tính ra đã có trễ, nên đạo hàm hai lần vừa khuếch đại nhiễu vừa làm lệch pha.

## 4. Hệ số (`controllers.py`)

| | λ (1/s) | k (1/s) | η | Φ |
|---|---|---|---|---|
| Vị trí x, y | 1.2 | 1.8 | 1.0 m/s² | 0.3 m/s |
| Vị trí z | 2.0 | 2.0 | 2.0 m/s² | 0.3 m/s |
| Tư thế roll, pitch | 5 | 8 | 2 rad/s² | 1.0 rad/s |
| Tư thế yaw | 3 | 6 | 2 rad/s² | 0.5 rad/s |

Độ lợi hiệu dụng trên sai số tốc độ góc ≈ λ + k + η/Φ = 15 (PID: `kp_rate` = 20). Bộ ban đầu (λ = 6, k = 14, η = 8, Φ = 0.5, tức khoảng 36) quá cao so với trễ của vòng điều khiển.

## 5. Chạy

```bash
ros2 run drone_control smc_hover_mission            # chưa làm mượt: kT cố định
ros2 run drone_control smc_hover_mission_calib      # đã làm mượt: tự đo kT
ros2 run drone_control smc_circle_mission           # chưa làm mượt: kT cố định, nhảy bậc
ros2 run drone_control smc_circle_mission_calib     # đã làm mượt: tự đo kT, tăng/giảm tốc mềm
```

Log nằm trong `~/UAVLogs/smc[_hover][_calib]_<thời gian>/`. So sánh bằng `pid_plot --compare`.

## 6. Kết quả đã kiểm chứng

| Phép thử | Kết quả |
|---|---|
| Mô phỏng Python: bay tròn tăng tốc mềm, trễ 0–30 ms | sai số lớn nhất ≈ 0.04 m |
| Mô phỏng Python: kT lệch ×0.8 / ×1.25 | **sai số xác lập 0.11–0.14 m**, vì không có khâu tích phân (PID: 0.07 m, ADRC: < 0.013 m) |
| Mô phỏng Python: trễ 50 ms | vẫn ổn định (PID ổn định tới 50 ms, ADRC tới 40 ms) |
| SITL: hover 3 m, 10 s | sai số lớn nhất 0.010 m, nghiêng 0.05°, PWM 1488–1501 |
| SITL: bay tròn | **chưa bay**: lần bay thử bị dừng vì mô phỏng tắt giữa chừng |

## 7. Ưu và nhược điểm so với PID

- ✅ Bền vững với nhiễu bị chặn, không có khâu tích phân nên không bị windup.
- ✅ Chịu trễ tốt nhất trong 3 bộ khi đã bỏ phần bù trước.
- ⚠️ Lớp biên đánh đổi: Φ nhỏ thì bám tốt hơn nhưng dễ rung; Φ lớn thì êm nhưng còn sai số xác lập khi có nhiễu kéo dài (kT sai, gió đều).
- ⚠️ Nhạy với nhiễu lượng tử của cảm biến. Trong SITL, độ cao làm tròn tới 1 cm làm lực đẩy SMC có các gai khoảng ±0.3 N mỗi lần độ cao nhảy một bậc. PID và ADRC gần như không bị.
