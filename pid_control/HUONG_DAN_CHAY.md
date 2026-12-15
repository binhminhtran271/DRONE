# Hướng dẫn chạy bộ PID x500: mô phỏng và bay thực tế

> Thiết kế chi tiết xem [SOLUTION.md](SOLUTION.md). File này chỉ hướng dẫn **cách chạy**.

---

## 0. Các lệnh có sẵn

```mermaid
flowchart LR
    subgraph SETUP["Cài đặt 1 lần"]
        S1["pid_setup_sitl<br/>copy Lua + đặt tham số<br/>rồi chạy lại launch"]
    end
    subgraph HOVER["Kịch bản 1: hover 3 m / 10 s"]
        H1["pid_hover_mission<br/>chưa làm mượt: kT cố định"]
        H2["pid_hover_mission_calib<br/>đã làm mượt: tự đo kT"]
    end
    subgraph CIRCLE["Kịch bản 2: bay tròn R = 5 m ở 5 m"]
        C1["pid_circle_mission<br/>chưa làm mượt: kT cố định,<br/>vận tốc nhảy bậc"]
        C2["pid_circle_mission_calib<br/>đã làm mượt: tự đo kT,<br/>tăng/giảm tốc mềm 1 s"]
    end
    SETUP --> HOVER --> CIRCLE
```

| Lệnh `ros2 run drone_control …` | Kịch bản | Bản | kT | Quỹ đạo tròn | Thư mục log (trong `~/UAVLogs/`) |
|---|---|---|---|---|---|
| `pid_setup_sitl` | Cài đặt Lua và tham số ArduPilot | – | – | – | – |
| `pid_hover_mission` | Lên 3 m → PID giữ 10 s → hạ cánh | chưa làm mượt | cố định `2.98e-5` | – | `pid_hover_<thời gian>/` |
| `pid_hover_mission_calib` | như trên | đã làm mượt | đo khi hover | – | `pid_hover_calib_<thời gian>/` |
| `pid_circle_mission` | Lên 5 m → tròn R = 5 m, ω = 0.3 rad/s → về tâm → hạ cánh | chưa làm mượt | cố định | nhảy bậc như `circle_mission.py` | `pid_<thời gian>/` |
| `pid_circle_mission_calib` | như trên | đã làm mượt | đo khi hover | tăng/giảm tốc mềm 1 s | `pid_calib_<thời gian>/` |

Kịch bản hover chỉ giữ một điểm nên không có bước nhảy vận tốc nào để làm mượt. Hai bản hover chỉ khác nhau ở kT.

**Bộ điều khiển khác để so sánh: ADRC và SMC.** Cùng 4 kịch bản, chỉ thay tiền tố `pid_` bằng `adrc_` hoặc `smc_`. Mọi thứ khác dùng chung với PID: cất cánh, hạ cánh, mixer, Lua, an toàn, log. Thiết kế nằm trong `adrc_control/README.md` và `smc_control/README.md`.

```mermaid
flowchart LR
    N["Node nhiệm vụ dùng chung<br/>(pid_circle_mission.py)"] --> P["pid_control/controllers.py<br/>PID chia tầng"]
    N --> A["adrc_control/controllers.py<br/>ESO bù nhiễu tổng"]
    N --> S["smc_control/controllers.py<br/>mặt trượt + lớp biên"]
    P & A & S --> M["accel_to_thrust_attitude<br/>+ mixer + Lua (dùng chung)"]
```

| Bộ | Hover | Bay tròn | Thư mục log |
|---|---|---|---|
| PID | `pid_hover_mission[_calib]` | `pid_circle_mission[_calib]` | `pid[_hover][_calib]_<thời gian>/` |
| ADRC | `adrc_hover_mission[_calib]` | `adrc_circle_mission[_calib]` | `adrc[_hover][_calib]_<thời gian>/` |
| SMC | `smc_hover_mission[_calib]` | `smc_circle_mission[_calib]` | `smc[_hover][_calib]_<thời gian>/` |

### Diễn biến của kịch bản hover

```mermaid
flowchart LR
    A["🛫 ArduPilot<br/>GUIDED + arm<br/>takeoff 3 m"]:::ap --> B["⏸ Ổn định<br/>|v| < 0.2 m/s"]:::ap
    B --> C{"bản _calib?"}
    C -- có --> D["⚖️ Đo PWM hover 3 s<br/>→ kT"]:::ap --> E
    C -- không --> E["🔀 ENGAGE<br/>CH13 → 2000"]:::ros
    E --> F["🎯 PID giữ (x0, y0, 3 m)<br/>10 s, giữ hướng mũi"]:::ros
    F --> G["🔀 RELEASE<br/>CH13 → 1000"]:::ap
    G --> H["🛬 LAND → disarm<br/>lưu CSV"]:::ap
    classDef ros fill:#dbeafe,stroke:#2563eb,color:#0f172a
    classDef ap fill:#fde68a,stroke:#b45309,color:#0f172a
```

> 🟨 ArduPilot điều khiển  🟦 PID của ROS điều khiển

---

# PHẦN A. MÔ PHỎNG (SITL + Gazebo)

```mermaid
flowchart TD
    A1["① Build workspace"] --> A2["② Khởi động mô phỏng<br/>từ ~/AerialVehicleControl"]
    A2 --> A3{"Lần đầu chạy PID?"}
    A3 -- có --> A4["③ pid_setup_sitl<br/>→ Ctrl+C, chạy lại launch"] --> A5
    A3 -- không --> A5["④ Kiểm tra script Lua đã nạp"]
    A5 --> A6["⑤ Chạy hover trước"]
    A6 --> A7{"Hover ổn?"}
    A7 -- có --> A8["⑥ Chạy bay tròn"]
    A7 -- không --> A9["Xem mục A8 Xử lý sự cố"]
    A8 --> A10["⑦ Vẽ đồ thị, phân tích log"]
```

## A1. Build

```bash
cd ~/AerialVehicleControl
source /opt/ros/humble/setup.bash
colcon build --packages-select drone_control
source install/setup.bash
```

Kiểm tra lõi điều khiển (không cần ROS hay SITL):

```bash
cd ~/AerialVehicleControl/src/drone_control
python3 -m pytest test/test_pid_control.py -v
```

## A2. Khởi động mô phỏng

> ⚠️ **Phải chạy từ `~/AerialVehicleControl`.** SITL đọc script Lua từ thư mục `./scripts`
> của thư mục hiện tại, và lưu tham số vào `./eeprom.bin`.

```bash
cd ~/AerialVehicleControl
source install/setup.bash
ros2 launch ardupilot_gz_bringup x500_runway.launch.py
```

## A3. Cài đặt một lần: `pid_setup_sitl`

Mở terminal thứ hai, cũng đứng ở `~/AerialVehicleControl`. Chạy khi máy bay **chưa arm**:

```bash
cd ~/AerialVehicleControl
source install/setup.bash
ros2 run drone_control pid_setup_sitl
```

```mermaid
flowchart LR
    S["pid_setup_sitl"] --> C["copy pid_passthrough.lua<br/>→ ~/AerialVehicleControl/scripts/"]
    S --> P["đặt tham số qua MAVROS"]
    P --> P1["SCR_ENABLE = 1"]
    P --> P2["RC_OVERRIDE_TIME = 0.5"]
    P --> P3["SYSID_MYGCS = 1 (≤ 4.6)<br/>hoặc MAV_GCS_SYSID = 1,<br/>MAV_GCS_SYSID_HI = 255 (≥ 4.7)"]
    P --> P4["SR0_* = 4<br/>+ ~/.mavproxy/mavinit.scr:<br/>set streamrate -1"]
    P1 & P2 & P3 & P4 --> R["lưu vào eeprom.bin<br/>→ Ctrl+C và chạy lại launch mô phỏng"]
```

- **Sau khi chạy xong, tắt launch mô phỏng (Ctrl+C) rồi chạy lại** để `SCR_ENABLE` có hiệu lực. Không reboot qua MAVLink (lệnh `reboot` của MAVProxy) được: SITL chạy qua `ros2 launch` sẽ báo `PANIC: REBOOT FAILED` rồi chết, máy bay mất kết nối và không arm được.
- **Tần số stream:** cứ 15 s MAVProxy lại gửi lệnh đặt mọi stream về 4 Hz, xóa tần số mà node yêu cầu, làm `imu/data` chỉ còn 4 Hz. Khi đó node ABORT ngay sau khi chiếm quyền với lỗi `dữ liệu imu/data cũ hơn 100 ms`. `pid_setup_sitl` thêm `set streamrate -1` vào `~/.mavproxy/mavinit.scr` (file khởi động của MAVProxy) để tắt việc này, và đặt `SR0_* = 4` làm mức stream nền cho console. File này áp dụng cho mọi lần chạy MAVProxy của bạn; muốn bỏ thì xóa 2 dòng đó, hoặc chạy setup với `-p mavproxy_init:=false`. SITL không có `SERIAL0_OPTIONS` nên không dùng bit "Ignore Streamrate" được. Trước khi chiếm quyền node kiểm tra tần số (tham số `min_stream_hz`, mặc định 30 Hz). Nếu thấp hơn, node không chiếm quyền mà hạ cánh luôn.
- Các tham số được lưu trong `eeprom.bin`, nên **chỉ cần chạy một lần**. Nếu xóa `eeprom.bin` thì phải chạy lại.
- Sysid GCS = 1 là bắt buộc. ArduPilot chỉ nhận RC override từ sysid của GCS, mà MAVROS mặc định dùng sysid 1. Tên tham số tùy phiên bản: ArduPilot ≤ 4.6 là `SYSID_MYGCS`, từ 4.7 là `MAV_GCS_SYSID` (thêm `MAV_GCS_SYSID_HI`). `pid_setup_sitl` tự thử cả hai tên, nên với 4.6 sẽ thấy dòng `Bỏ qua MAV_GCS_SYSID_HI`, đó là bình thường.

## A4. Kiểm tra script Lua đã được nạp

```bash
ros2 topic echo /mavros/statustext/recv --field text
```

Sau khi SITL khởi động lại, phải thấy dòng `PID passthrough script loaded`. Khi chạy mission sẽ thấy thêm `PID: ROS chiem quyen dong co` và `PID: tra quyen cho ArduPilot`.

> Nếu thấy lỗi kiểu `pid_passthrough.lua: ... error` thì script có lỗi cú pháp.
> Script chưa được chạy thử trên ArduPilot thật, nên lần đầu cần xem kỹ bước này.

## A5. Chạy kịch bản hover (nên chạy đầu tiên)

```bash
ros2 run drone_control pid_hover_mission_calib
```

hoặc bản dùng kT cố định:

```bash
ros2 run drone_control pid_hover_mission
```

Log mong đợi (bản calib):

```
Takeoff được chấp nhận, leo lên 3.0 m
Đã đến độ cao, chờ ổn định
Hiệu chỉnh kT: đo PWM hover trong 3 s
PWM hover từng động cơ = [...], trung bình ~1600 µs → kT = 1.xxe-05
PID đã chiếm quyền (kT = ...), giữ độ cao 3.0 m trong 10 s
Hết 10 s hover (sai số hiện tại 0.0x m), trả quyền cho ArduPilot
...
Đã hạ cánh và disarm
```

## A6. Chạy kịch bản bay tròn

```bash
ros2 run drone_control pid_circle_mission_calib
```

hoặc:

```bash
ros2 run drone_control pid_circle_mission
```

## A7. Tham số tùy chỉnh

Truyền thêm `--ros-args -p <tên>:=<giá trị>`, ví dụ:

```bash
ros2 run drone_control pid_hover_mission --ros-args -p altitude:=4.0 -p hover_duration:=20.0
```

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `altitude` | 3.0 (hover) / 5.0 (tròn) | độ cao so với điểm cất cánh (m) |
| `hover_duration` | 10.0 | thời gian PID giữ độ cao (s), chỉ cho kịch bản hover |
| `radius`, `omega` | 5.0, 0.3 | bán kính (m), tốc độ góc (rad/s), chỉ cho kịch bản tròn |
| `transit_speed` | 1.5 | vận tốc đỉnh khi bay tới điểm đầu / về tâm (m/s) |
| `circle_ramp` | 0 (bản thường), 1.0 (bản `_calib`) | thời gian tăng/giảm tốc mềm ở đầu/cuối vòng tròn (s). `0` = nhảy bậc như `circle_mission.py`. Giá trị mặc định của bản `_calib` nằm ở hằng số `SOFT_RAMP_SEC` trong `pid_circle_mission.py` |
| `auto_calib_kt` | theo lệnh | ép bật/tắt hiệu chỉnh kT |
| `thrust_model` | `quadratic` | `quadratic` (Gazebo) hoặc `expo` (giống ArduPilot, dùng khi bay thật) |
| `kt` | 2.98e-5 | kT của mô hình `quadratic` khi không hiệu chỉnh |
| `f_motor_max` | 0 (= kT·838² ≈ 20.9 N) | lực đẩy tối đa một động cơ cho mô hình `expo` (N) |
| `thst_expo`, `spin_min`, `spin_max` | 0.65, 0.15, 0.95 | chép từ `MOT_THST_EXPO`, `MOT_SPIN_MIN`, `MOT_SPIN_MAX` của FC |
| `pwm_min`, `pwm_max` | 1100, 1900 | chép từ `MOT_PWM_MIN`, `MOT_PWM_MAX` |
| `yaw_headroom` | 0.2 | phần dải lực luôn chừa cho yaw khi bão hòa (giống `MOT_YAW_HEADROOM`/1000) |
| `calib_duration` | 3.0 | thời gian đo PWM hover (s) |
| `control_rate` | 100.0 | tần số vòng điều khiển (Hz) |
| `abort_tilt_deg` | 35 | ABORT nếu nghiêng quá (°) |
| `abort_track_err` | 3.0 | ABORT nếu lệch quỹ đạo quá (m) |
| `abort_min_alt` | 1.5 | ABORT nếu thấp hơn mức này so với điểm cất cánh (m) |
| `abort_stale_sec` | 0.1 | ABORT nếu dữ liệu MAVROS cũ hơn (s) |
| `save_log` | true | lưu CSV |
| `log_dir` | `~/UAVLogs` | thư mục gốc chứa log. Mỗi lần chạy tạo một thư mục con `<tiền tố>_<YYYYmmdd_HHMMSS>/` |

Hệ số PID nằm trong `controllers.py` (`PositionGains`, `AttitudeGains`). Thông số vật lý nằm trong `params.py`.

## A8. Xem kết quả

**RViz:** topic `/planned_path` và `/actual_path`, frame `map`.

**Log:** mỗi lần chạy lưu vào một thư mục riêng, ví dụ:

```
~/UAVLogs/pid_calib_20261202_211916/
├── planned_path.csv    quỹ đạo tham chiếu (time_sec, time_nsec, x, y, z)
├── actual_path.csv     quỹ đạo thực (cùng cột)
├── control_log.csv     log bộ điều khiển 100 Hz, chỉ trong pha PID
└── motors.csv          lực đẩy, moment, tốc độ 4 động cơ ~50 Hz, cả chuyến bay (từ lúc arm)
```

**Vẽ đồ thị** (`pid_plot`): đọc một thư mục lần chạy, lưu 4 ảnh PNG vào thư mục con `plots/` của lần chạy đó.

```bash
ros2 run drone_control pid_plot                    # lần chạy mới nhất trong ~/UAVLogs
ros2 run drone_control pid_plot --list             # liệt kê các lần chạy (1 = mới nhất)
ros2 run drone_control pid_plot -n 2               # lần chạy thứ 2 tính từ mới nhất
ros2 run drone_control pid_plot ~/UAVLogs/pid_calib_20261202_211916
ros2 run drone_control pid_plot --show             # mở thêm cửa sổ đồ thị
```

```mermaid
flowchart LR
    R["~/UAVLogs/(lần chạy)/plots/"] --> P1["1_trajectory.png<br/>3D, mặt phẳng XY, x/y/z plan vs actual,<br/>sai số, vận tốc, bảng sai số theo pha"]
    R --> P2["2_attitude.png<br/>roll/pitch/yaw và p/q/r<br/>so với giá trị đặt"]
    R --> P3["3_wrench.png<br/>T, Mx, My, Mz: PID yêu cầu vs sau mixer;<br/>cả chuyến bay từ motors.csv"]
    R --> P4["4_motors.png<br/>PWM, rpm (ω), lực 4 động cơ,<br/>cờ bão hòa mixer"]
```

**So sánh bản chưa làm mượt với bản đã làm mượt:** bay lần lượt hai bản, rồi so sánh theo số thứ tự trong `--list`:

```bash
ros2 run drone_control pid_circle_mission              # chưa làm mượt
ros2 run drone_control pid_circle_mission_calib        # đã làm mượt
ros2 run drone_control pid_plot --list                 # 1 = mới nhất, 2 = lần trước
ros2 run drone_control pid_plot --compare 2 1
```

**So sánh PID / ADRC / SMC** trên cùng kịch bản, ví dụ bay tròn bản chưa làm mượt:

```bash
ros2 run drone_control pid_circle_mission
ros2 run drone_control adrc_circle_mission
ros2 run drone_control smc_circle_mission
ros2 run drone_control pid_plot --compare 3 2 1        # 3 lần chạy gần nhất
```

`--compare` nhận 2–4 lần chạy. Ảnh được lưu vào `~/UAVLogs/compare/<A>__vs__<B>.png`, gồm: đường bay trên mặt phẳng XY, sai số vị trí, góc nghiêng và lực đẩy theo thời gian (t = 0 lúc PID chiếm quyền), cùng bảng sai số lớn nhất và nghiêng lớn nhất theo từng pha. `--compare` nhận số thứ tự, tên thư mục hoặc đường dẫn.

- Vùng nền xanh trên các đồ thị cả chuyến bay là lúc PID điều khiển (`pid_active = 1`).
- Thiếu file hoặc thiếu cột (log cũ) thì script bỏ qua phần đồ thị tương ứng.
- Vẫn dùng được `plot_paths.py` cũ: `python3 plot_paths.py <run>/planned_path.csv <run>/actual_path.csv`.

**Log điều khiển** `control_log.csv` (100 dòng/giây) gồm các cột:

```mermaid
flowchart LR
    L["control_log.csv"] --> L1["t, phase"]
    L --> L2["x y z / x_d y_d z_d<br/>vx vy vz / vx_d vy_d vz_d"]
    L --> L3["roll pitch yaw (°)<br/>roll_d pitch_d yaw_d"]
    L --> L4["p q r / p_d q_d r_d"]
    L --> L5["T, Mx, My, Mz<br/>(PID yêu cầu)"]
    L --> L5b["T_mix, Mx_mix, My_mix, Mz_mix<br/>(thực sự tạo ra sau mixer)"]
    L --> L6["F1..F4 (N), pwm1..pwm4"]
    L --> L6b["omega1..4 (rad/s), rpm1..4"]
    L --> L7["yaw_scale, rpy_scale"]
    L --> L8["lim_roll, lim_pitch, lim_yaw,<br/>lim_thrust_up, lim_thrust_low, lim_tilt"]
    L --> L9["kT, F_max"]
```

**Log động cơ** `motors.csv` (khoảng 50 dòng/giây, từ lúc arm đến lúc disarm, gồm cả các pha ArduPilot điều khiển):

```mermaid
flowchart LR
    M["motors.csv"] --> M1["t, phase, pid_active<br/>(1 = PID đang điều khiển)"]
    M --> M2["pwm1..4: PWM thật FC xuất ra<br/>(/mavros/rc/out)"]
    M --> M3["omega1..4 (rad/s), rpm1..4"]
    M --> M4["F1..F4 (N)"]
    M --> M5["T (N), Mx, My, Mz (N·m)<br/>= A·[F1..F4]"]
```

- Thứ tự động cơ: M1 trước‑phải, M2 sau‑trái, M3 trước‑trái, M4 sau‑phải. Moment tính trong hệ FLU (x trước, y trái, z lên).
- **Tốc độ động cơ được suy ra từ PWM**, không đo trực tiếp: ω = 838·(PWM − 1100)/800, đúng với ánh xạ của plugin Gazebo. Lực và moment tính bằng mô hình lực đẩy hiện tại (sau hiệu chỉnh). Khi bay thật thì đây là giá trị ước lượng; muốn có rpm thật cần ESC có telemetry.
- Vì PWM lấy từ FC, `motors.csv` cho phép so sánh lực và moment khi ArduPilot điều khiển (`pid_active = 0`) với khi PID điều khiển (`pid_active = 1`).

## A9. Xử lý sự cố (mô phỏng)

```mermaid
flowchart TD
    P{"Hiện tượng?"}
    P --> P1["Không thấy 'PID passthrough<br/>script loaded'"]
    P1 --> F1["• SITL có chạy từ ~/AerialVehicleControl không?<br/>• Có file scripts/pid_passthrough.lua chưa?<br/>• SCR_ENABLE = 1 và đã chạy lại launch chưa?"]
    P --> P2["Node báo 'PID đã chiếm quyền'<br/>nhưng không có 'ROS chiem quyen'"]
    P2 --> F2["RC override bị bỏ qua:<br/>kiểm tra SYSID_MYGCS (≤ 4.6)<br/>hoặc MAV_GCS_SYSID (≥ 4.7)"]
    P --> P3["Máy bay rơi hoặc lật<br/>ngay khi chiếm quyền"]
    P3 --> F3["• Xem pwm1..4 trong control_log<br/>• Chạy bản _calib để có kT đúng<br/>• Dấu Mx/My/Mz: xem mục B4"]
    P --> P4["ArduPilot disarm<br/>'Crash: Disarming'"]
    P4 --> F4["Đặt FS_CRASH_CHECK = 0 (chỉ trong SITL)"]
    P --> P5["ABORT 'dữ liệu ... cũ'"]
    P5 --> F5["• Ngay sau khi chiếm quyền: stream 4 Hz,<br/>chạy pid_setup_sitl (mavinit.scr: set streamrate -1)<br/>rồi khởi động lại mô phỏng<br/>• Giữa chừng: máy có đủ tải cho Gazebo không,<br/>hoặc tăng abort_stale_sec"]
    P --> P6["Lệch ~0.6 m ở đầu vòng tròn<br/>hoặc đầu đoạn về tâm"]
    P6 --> F6["Bình thường với bản chưa làm mượt<br/>pid_circle_mission (vận tốc nhảy bậc<br/>như circle_mission.py). Bản _calib không bị"]
```

---

# PHẦN B. BAY THỰC TẾ

> ⚠️ **Cảnh báo.** Khi PID của ROS chiếm quyền, các vòng ổn định của ArduPilot
> **không còn tác động lên động cơ**. Lỗi phần mềm, sai dấu hay sai thông số đều có thể làm
> máy bay lật ngay lập tức. Bắt buộc phải bay thử ở bãi trống, không có người đứng gần,
> và có người giám sát trên GCS (laptop chạy Mission Planner/QGC qua radio telemetry)
> sẵn sàng đổi mode. Bay tự hành, **không cần tay cầm RC**.

```mermaid
flowchart TD
    B1["B1. Kiểm tra phần cứng"] --> B2["B2. Cập nhật thông số thật<br/>trong params.py"]
    B2 --> B3["B3. Cài Lua + tham số lên FC"]
    B3 --> B4["B4. Thử trên mặt đất,<br/>THÁO CÁNH QUẠT"]
    B4 --> Q4{"Thứ tự động cơ và<br/>chuyển quyền đúng?"}
    Q4 -- không --> B4
    Q4 -- có --> B5["B5. Hover thật bằng bản _calib<br/>3 m, 10 s"]
    B5 --> Q5{"Ổn định, kT hợp lý?"}
    Q5 -- không --> B2
    Q5 -- có --> B6["B6. Bay tròn, bắt đầu với<br/>bán kính nhỏ (2 m)"]
    B6 --> B7["Tăng dần đến R = 5 m"]
```

## B1. Yêu cầu phần cứng

| Thành phần | Yêu cầu | Vì sao |
|---|---|---|
| Flight controller | Hỗ trợ Lua scripting: flash ≥ 2 MB và đủ RAM, ví dụ Pixhawk 6C/6X, Cube Orange, Durandal | FC 1 MB như Pixhawk 2.4.8 (FMUv2/v3) thường **không có** scripting |
| Firmware | ArduCopter ≥ 4.3, bản đã thử là 4.6 | có `set_output_pwm_chan_timeout` và `vehicle:get_mode` |
| Máy tính đồng hành | Raspberry Pi nối FC qua **USB** (`/dev/ttyACM0`) như trong `Fly_with_real_board.md` | cần khoảng 100 Hz RC override + 100 Hz attitude. **Không** dùng radio telemetry 57600 |
| Định vị | EKF có vị trí local: GPS ngoài trời (cần fix 3D) hoặc mocap/flow trong nhà | `/mavros/local_position/*` phải có dữ liệu |
| GCS dự phòng | Laptop chạy Mission Planner/QGC qua **radio telemetry riêng**, nối thẳng vào FC (TELEM1), không đi qua Pi | đổi mode LAND/LOITER khi có sự cố (mục B7), kể cả khi Pi treo |
| Không có tay cầm RC | Đặt `FS_THR_ENABLE = 0` và bỏ bit 6 "RC Channels" khỏi `ARMING_CHECK` | không có RC thì ArduPilot mặc định báo failsafe và không cho arm |
| Failsafe mất Pi | `FS_GCS_ENABLE = 5` (Land) | `SYSID_MYGCS = 1` là MAVROS trên Pi, nên mất heartbeat của Pi > 5 s thì FC tự hạ cánh |

## B2. Cập nhật thông số thật

Mô hình Gazebo khác máy bay thật. Cần sửa `params.py`:

```mermaid
flowchart LR
    M["Cân máy bay có pin<br/>→ m"] --> P["params.py"]
    I["Ước lượng hoặc đo quán tính<br/>(con lắc 2 dây)<br/>→ Ixx, Iyy, Izz"] --> P
    L["Đo khoảng cách tâm → trục motor<br/>→ arm = khoảng cách / √2"] --> P
    W["MOT_PWM_MIN / MOT_PWM_MAX<br/>của ESC → pwm_min, pwm_max"] --> P
    K["F_max: dùng bản _calib<br/>(bắt buộc lần đầu)"] --> P
```

**Mô hình lực đẩy khi bay thật: dùng `thrust_model:=expo`.** Mô hình `quadratic` (PWM → ω tuyến tính) chỉ đúng với Gazebo. ESC thật đi theo đường cong expo, giống cách ArduPilot linear hóa. Chép 5 tham số từ FC (Mission Planner → Full Parameter List):

| Tham số FC | Tham số ROS |
|---|---|
| `MOT_THST_EXPO` | `thst_expo` |
| `MOT_SPIN_MIN` | `spin_min` |
| `MOT_SPIN_MAX` | `spin_max` |
| `MOT_PWM_MIN` | `pwm_min` |
| `MOT_PWM_MAX` | `pwm_max` |

Bản `_calib` sẽ đo `F_max` lúc hover. Sau đó ghi lại để lần sau truyền qua `-p f_motor_max:=...`.
Mô hình chưa bù điện áp pin, nên nên bay với pin đầy.

## B3. Cài đặt lên FC

1. **Copy script Lua** vào thẻ SD của FC, đường dẫn `APM/scripts/pid_passthrough.lua`. Có hai cách:
   - Mission Planner: *Config → MAVFtp*, kéo file vào thư mục `APM/scripts`.
   - Tháo thẻ SD, cắm vào máy tính rồi copy.

   File nằm ở `src/drone_control/drone_control/pid_control/lua/pid_passthrough.lua`.

2. **Đặt tham số.** Trên Raspberry Pi, khi MAVROS đang chạy và máy bay chưa arm:

   ```bash
   ros2 run drone_control pid_setup_sitl --ros-args -p copy_lua:=false
   ```

   Hoặc đặt bằng tay trong Mission Planner theo `config/x500_pid.parm`, rồi reboot FC.

3. **Kiểm tra** `SERVO1..4_FUNCTION = 33..36` (Motor1..4, mặc định của Quad‑X).

## B4. Thử trên mặt đất, THÁO CÁNH QUẠT

```mermaid
flowchart TD
    T1["Tháo hết cánh quạt"] --> T2["Mission Planner → Motor Test<br/>A, B, C, D lần lượt quay đúng vị trí<br/>M1 trước‑phải, M4 sau‑phải,<br/>M2 sau‑trái, M3 trước‑trái"]
    T2 --> T3["Kiểm tra chiều quay:<br/>M1, M2 CCW, M3, M4 CW"]
    T3 --> T4["GUIDED + arm (vẫn không có cánh)"]
    T4 --> T5["Gửi thử RC override bằng tay<br/>(lệnh bên dưới)"]
    T5 --> T6{"statustext báo 'ROS chiem quyen'<br/>và động cơ quay theo PWM gửi?"}
    T6 -- có --> T7["Đổi mode trên GCS (vd. LOITER)<br/>→ phải thấy 'tra quyen cho ArduPilot'"]
    T6 -- không --> T8["Xem lại B3"]
```

Lệnh gửi thử: cả 4 động cơ PWM 1200, CH13 bật, gửi 20 Hz. Nhấn Ctrl+C để dừng; sau 0.5 s ArduPilot tự lấy lại quyền.

```bash
ros2 topic pub -r 20 /mavros/rc/override mavros_msgs/msg/OverrideRCIn "{channels: [65535,65535,65535,65535,65535,65535,65535,65535,1200,1200,1200,1200,2000,0,0,0,0,0]}"
```

Để kiểm tra từng động cơ, đổi một trong bốn giá trị 1200 thành 1300. Ví dụ đổi giá trị đầu tiên thì chỉ M1 (trước‑phải) quay nhanh hơn.

## B5. Hover thật

Ví dụ với tham số FC mặc định. Thay số bằng giá trị thật của FC bạn:

```bash
ros2 run drone_control pid_hover_mission_calib --ros-args -p thrust_model:=expo -p thst_expo:=0.65 -p spin_min:=0.15 -p spin_max:=0.95 -p pwm_min:=1000 -p pwm_max:=2000
```

- Người giám sát mở sẵn nút đổi mode **LAND** trên GCS (Mission Planner: Actions → Set Mode).
- Đọc dòng `PWM hover từng động cơ = [...]`: nếu chênh nhau hơn 50 µs thì trọng tâm bị lệch, hãy chỉnh lại pin.
- Đọc dòng `F_max = ... N`, rồi lần sau truyền `-p f_motor_max:=<giá trị đó>`.
- Nếu `F_max / (mg/4)` nằm ngoài khoảng [1.2, 10], node từ chối chiếm quyền và hạ cánh. Hãy kiểm tra lại khối lượng `m` và các tham số PWM.

## B6. Bay tròn

Bắt đầu với bán kính nhỏ và độ cao vừa phải:

```bash
ros2 run drone_control pid_circle_mission_calib --ros-args -p radius:=2.0 -p altitude:=4.0 -p thrust_model:=expo -p thst_expo:=0.65 -p spin_min:=0.15 -p spin_max:=0.95 -p pwm_min:=1000 -p pwm_max:=2000
```

Sau đó tăng dần đến `radius:=5.0`.

## B7. Khi có sự cố

```mermaid
flowchart TD
    E{"Máy bay bất thường<br/>khi PID đang điều khiển"}
    E --> R1["① Đổi mode trên GCS<br/>(LAND / LOITER)"]
    R1 --> X1["Lua thấy mode ≠ GUIDED<br/>→ ngừng ghi đè ngay"]
    X1 --> X2["Node ABORT, trả quyền<br/>và KHÔNG gửi lệnh nào nữa"]
    X2 --> X3["ArduPilot tự bay theo mode<br/>(LAND: hạ cánh tại chỗ)"]
    E --> R2["② Ctrl+C node"]
    R2 --> Y1["Node gửi CH13 = OFF trước khi thoát<br/>→ ArduPilot giữ vị trí (GUIDED)"]
    E --> R3["③ Node treo hoặc Pi mất điện"]
    R3 --> Z1["RC override hết hạn sau 0.5 s<br/>+ Lua timeout 50 ms → ArduPilot lấy lại quyền"]

    classDef best fill:#dcfce7,stroke:#16a34a,color:#0f172a
    class R1 best
```

> 🟩 Cách ① nhanh nhất và an toàn nhất: FC phản ứng ngay khi nhận lệnh đổi mode (trễ qua radio khoảng 0.1–0.3 s), không phụ thuộc ROS hay Pi.
