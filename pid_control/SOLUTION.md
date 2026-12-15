# Bộ điều khiển PID tự xây dựng cho x500 (ROS 2 → ArduPilot)

> **Trạng thái: đã triển khai.** Kết quả kiểm chứng ở mục 13. Cách chạy: [HUONG_DAN_CHAY.md](HUONG_DAN_CHAY.md).
> Thư mục: `src/drone_control/drone_control/pid_control/`
> Các sơ đồ dùng **Mermaid**, xem được trên VS Code (có extension Markdown Preview Mermaid), GitHub, GitLab.

---

## Mục lục

1. [Mục tiêu](#1-mục-tiêu)
2. [Kiến trúc tổng thể](#2-kiến-trúc-tổng-thể)
3. [Nhiệm vụ và quyền điều khiển](#3-nhiệm-vụ-và-quyền-điều-khiển)
4. [Mô hình vật lý x500](#4-mô-hình-vật-lý-x500)
5. [Bộ điều khiển PID chia tầng](#5-bộ-điều-khiển-pid-chia-tầng)
6. [Bộ phân bổ lực (Mixer)](#6-bộ-phân-bổ-lực-mixer)
7. [Chuyển quyền ROS ↔ ArduPilot](#7-chuyển-quyền-ros--ardupilot)
8. [An toàn và ABORT](#8-an-toàn-và-abort)
9. [Hiệu chỉnh kT tự động](#9-hiệu-chỉnh-kt-tự-động)
10. [Topic và tần số dữ liệu](#10-topic-và-tần-số-dữ-liệu)
11. [Cấu trúc thư mục](#11-cấu-trúc-thư-mục)
12. [Kế hoạch kiểm thử](#12-kế-hoạch-kiểm-thử)
13. [Quyết định đã chốt và kết quả kiểm chứng](#13-quyết-định-đã-chốt-và-kết-quả-kiểm-chứng)

---

## 1. Mục tiêu

```mermaid
flowchart LR
    G1["🎯 PID chia tầng tự viết trong ROS 2"] --> O1["Tính lực đẩy T<br/>và moment Mx, My, Mz"]
    G2["📐 Thông số x500<br/>lấy từ SDF của Gazebo"] --> O1
    O1 --> O2["Phân bổ ra 4 động cơ<br/>→ PWM → ArduPilot"]
    G3["🛫 Cất/hạ cánh<br/>do ArduPilot làm"] --> O3["Giữ nguyên code<br/>circle_mission.py"]
    O2 --> O4["Kịch bản 2: bay tròn R = 5 m,<br/>ω = 0.3 rad/s ở độ cao 5 m"]
    O2 --> O6["Kịch bản 1: lên 3 m,<br/>PID giữ độ cao 10 s, hạ cánh"]
    O3 --> O4
    O3 --> O6
    O4 --> O5["📊 Ghi CSV planned/actual<br/>dùng lại plot_paths.py"]
    O6 --> O5
```

---

## 2. Kiến trúc tổng thể

```mermaid
flowchart LR
    subgraph ROS2["ROS 2 – node pid_circle_mission"]
        TRAJ["Sinh quỹ đạo<br/>p_d, v_d, a_d, ψ_d"]
        POS["PID vị trí<br/>→ T, φ_d, θ_d"]
        ATT["PID góc + tốc độ góc<br/>→ Mx, My, Mz"]
        MIX["Bộ phân bổ<br/>(T,M) → F1..F4 → PWM1..4"]
        SM["Máy trạng thái<br/>nhiệm vụ"]
        TRAJ --> POS --> ATT --> MIX
        SM -. bật/tắt .-> MIX
    end

    subgraph MAVROS["MAVROS"]
        RCO["/mavros/rc/override<br/>CH9..12 = PWM, CH13 = công tắc"]
        ST["/mavros/imu/data<br/>/mavros/local_position/pose<br/>/mavros/local_position/velocity_local"]
        SRV["set_mode / arming / command<br/>setpoint_position/local"]
    end

    subgraph AP["ArduPilot SITL (ArduCopter)"]
        LUA["Lua: pid_passthrough.lua<br/>(chạy 200 Hz)"]
        AC["Bộ điều khiển gốc<br/>(GUIDED / LAND)"]
        OUT(("SERVO1..4<br/>Motor 1..4"))
        AC -- "khi PID tắt" --> OUT
        LUA -- "ghi đè khi CH13 bật<br/>timeout 50 ms" --> OUT
    end

    GZ["Gazebo<br/>x500_with_ardupilot"]

    MIX --> RCO --> LUA
    SM --> SRV --> AC
    OUT -- "PWM → ω rotor" --> GZ
    GZ -- "IMU, vị trí" --> AP
    AP -- "MAVLink" --> ST --> POS & ATT

    classDef ros fill:#dbeafe,stroke:#2563eb,color:#0f172a
    classDef ap fill:#fde68a,stroke:#b45309,color:#0f172a
    classDef gz fill:#dcfce7,stroke:#16a34a,color:#0f172a
    class TRAJ,POS,ATT,MIX,SM ros
    class LUA,AC,OUT ap
    class GZ gz
```

**Ý chính:** ArduPilot **luôn** ở chế độ GUIDED và luôn armed. Script Lua chỉ chiếm quyền ghi PWM ra 4 động cơ khi ROS bật công tắc CH13. Nếu ROS tắt công tắc hoặc ngừng gửi lệnh, sau khoảng 50 ms ArduPilot tự lấy lại quyền.

---

## 3. Nhiệm vụ và quyền điều khiển

### 3.1 Máy trạng thái

```mermaid
stateDiagram-v2
    direction LR
    state "ArduPilot điều khiển" as AP1 {
        WAIT_CONN --> GUIDED
        GUIDED --> ARM
        ARM --> TAKEOFF
        TAKEOFF --> CLIMBING : leo lên 5 m
        CLIMBING --> CALIB_HOVER : đã đến độ cao
    }
    state "ROS PID điều khiển (CH13 bật)" as PID {
        ENGAGE --> HOVER : kịch bản hover
        HOVER --> RELEASE : sau 10 s
        ENGAGE --> FLY_TO_START : kịch bản tròn
        FLY_TO_START --> CIRCLE : cách điểm (x0+R, y0) dưới 0.3 m
        CIRCLE --> FLY_TO_CENTER : đã bay hết 2π
        FLY_TO_CENTER --> RELEASE : cách tâm dưới 0.3 m
    }
    state "ArduPilot điều khiển" as AP2 {
        HOLD --> LAND
        LAND --> WAIT_DISARM
        WAIT_DISARM --> DONE : lưu CSV
    }
    CLIMBING --> ENGAGE : bản không hiệu chỉnh
    CALIB_HOVER --> ENGAGE : bản _calib, đo xong kT
    RELEASE --> HOLD
    PID --> HOLD : ABORT
```

### 3.2 Dòng thời gian quyền điều khiển

```mermaid
flowchart LR
    A1["🛫 Takeoff<br/>z: 0 → 5 m<br/>CH13 = 1000"]:::ap --> A2["⚖️ Calib hover<br/>3 s, z = 5 m<br/>CH13 = 1000"]:::ap
    A2 ==>|"ENGAGE<br/>CH13 → 2000"| P1["➡️ Fly to start<br/>tới (x0+R, y0)"]:::ros
    P1 --> P2["⭕ Circle<br/>~21 s (2π / 0.3)"]:::ros
    P2 --> P3["↩️ Về tâm<br/>(x0, y0)"]:::ros
    P3 ==>|"RELEASE<br/>CH13 → 1000"| A3["⏸ Hold<br/>ArduPilot giữ vị trí"]:::ap
    A3 --> A4["🛬 LAND<br/>z: 5 → 0 m"]:::ap
    A4 --> A5["✅ Disarm<br/>lưu CSV"]:::ap

    classDef ros fill:#dbeafe,stroke:#2563eb,color:#0f172a
    classDef ap fill:#fde68a,stroke:#b45309,color:#0f172a
```

> 🟨 Vàng: ArduPilot điều khiển  🟦 Xanh: PID của ROS điều khiển

### 3.3 Quỹ đạo trong pha PID

```mermaid
flowchart LR
    C(("Tâm (x0, y0)<br/>= điểm cất cánh")) -->|"bay thẳng, v ≤ 1.5 m/s"| S(("Điểm đầu<br/>(x0+R, y0)"))
    S -->|"x = x0 + R·cos θ(t)<br/>y = y0 + R·sin θ(t)<br/>θ: 0 → 2π"| S2(("Về lại<br/>(x0+R, y0)"))
    S2 -->|"bay thẳng, v ≤ 1.5 m/s"| C2(("Tâm (x0, y0)"))
```

**Tăng/giảm tốc mềm** (tham số `circle_ramp`: 1 s ở bản `_calib`, hằng số `SOFT_RAMP_SEC`; 0 ở bản thường). Tốc độ góc θ̇ không nhảy bậc 0 → ω như `circle_mission.py` mà đi theo hàm min‑jerk:

```mermaid
flowchart LR
    U["Tăng tốc (ramp s)<br/>θ̇ = ω·S(t/ramp)<br/>S = 10τ³ − 15τ⁴ + 6τ⁵"] --> C["Chạy đều<br/>θ̇ = ω"] --> D["Giảm tốc (ramp s)<br/>θ̇ = ω·(1 − S)"]
    D --> E["Dừng hẳn tại θ = 2π<br/>v = 0 → đoạn về tâm<br/>bắt đầu từ đứng yên"]
```

- Mỗi đoạn tăng/giảm tốc đi được ω·ramp/2 rad, nên thời gian bay tròn là 2π/ω + ramp (20.9 s → 21.9 s).
- Vận tốc và gia tốc tham chiếu liên tục. Gia tốc tiếp tuyến lớn nhất là 1.875·Rω/ramp.
- Chọn ramp là đánh đổi giữa thời gian và độ êm (mô phỏng Python, R = 5 m, 1.5 m/s):

| ramp | Thời gian bay tròn | Gia tốc lớn nhất | Nghiêng ≈ | Sai số lớn nhất |
|---|---|---|---|---|
| 0 (nhảy bậc) | 20.9 s | bậc 0 → 1.5 m/s | ~19° (SITL) | 0.53 m |
| **1 s (mặc định)** | 21.9 s | 2.81 m/s² | 16° | 0.14 m |
| 3 s | 23.9 s | 0.94 m/s² | 5.5° | 0.05 m |
- Hai bản để so sánh: `pid_circle_mission` **chưa làm mượt** (kT cố định, `circle_ramp = 0`, đúng quỹ đạo nhảy bậc của `circle_mission.py`) và `pid_circle_mission_calib` **đã làm mượt** (tự hiệu chỉnh kT, `circle_ramp = 1`). So sánh hai lần bay bằng `pid_plot --compare`.

Đạo hàm của quỹ đạo dùng làm feed‑forward:
v_d = R·θ̇·(−sin θ, cos θ, 0), a_d = R·θ̈·(−sin θ, cos θ, 0) − R·θ̇²·(cos θ, sin θ, 0).
Khi chạy đều với R = 5 m và ω = 0.3 rad/s thì |a_d| = 0.45 m/s², tương đương nghiêng khoảng 2.6°.

---

## 4. Mô hình vật lý x500

### 4.1 Thông số

| Ký hiệu | Giá trị | Nguồn |
|---|---|---|
| m | 2.0 + 4×0.0161 ≈ **2.064 kg** | `x500_base/model.sdf` (`base_link` và `rotor_i`) |
| Ixx = Iyy | **0.02167 kg·m²** | `x500_base/model.sdf` |
| Izz | **0.0400 kg·m²** | `x500_base/model.sdf` |
| l (cánh tay theo trục x và y) | **0.174 m** | pose của `rotor_i` |
| ω_max | **838 rad/s** | `<multiplier>` trong `ArduPilotPlugin` |
| PWM | 1100 → 1900 µs, quan hệ **tuyến tính** với ω | `servo_min` / `servo_max` |
| Mô hình lực đẩy `quadratic` (mặc định, khớp Gazebo) | F = kT·ω², ω tuyến tính theo PWM. kT ≈ **2.98e-5** (đo trong SITL: PWM hover = 1493 µs) | mô hình dùng **LiftDrag**, không có `motorConstant` |
| Mô hình lực đẩy `expo` (giống ArduPilot, cho ESC thật) | t = (1−e)·r + e·r², a = spin_min + (spin_max − spin_min)·r, PWM tuyến tính theo a | `AP_Motors_Thrust_Linearization.cpp`; e = `MOT_THST_EXPO`, spin = `MOT_SPIN_MIN/MAX` |
| c = kM / kT | khởi đầu **0.016 m** | `momentConstant` của model `x500` gốc, sẽ tinh chỉnh |

### 4.2 Nguồn gốc thông số

```mermaid
flowchart LR
    SDF1["x500_base/model.sdf"] --> M["m = 2.064 kg"]
    SDF1 --> J["J = diag(0.02167, 0.02167, 0.040)"]
    SDF1 --> L["l = 0.174 m"]
    SDF2["x500_with_ardupilot/model.sdf<br/>(ArduPilotPlugin)"] --> W["ω_max = 838 rad/s<br/>PWM 1100..1900"]
    SDF2 --> DIR["Chiều quay và kênh<br/>của từng động cơ"]
    SDF3["x500/model.sdf (PX4 gốc)"] --> C["c = 0.016 m (khởi đầu)"]
    CAL["⚖️ CALIB_HOVER<br/>(đo khi bay)"] --> KT["kT"]
    M & J & L & W & DIR & C & KT --> P["params.py<br/>X500Params"]
```

### 4.3 Bố trí động cơ (nhìn từ trên, hệ thân FLU: x tiến, y trái, z lên)

```mermaid
flowchart TB
    subgraph FRONT["▲ Phía trước (mũi, +x)"]
        direction LR
        M3["M3 · ch2 · rotor_2<br/>↻ CW<br/>(+0.174, +0.174)"]:::cw
        M1["M1 · ch0 · rotor_0<br/>↺ CCW<br/>(+0.174, −0.174)"]:::ccw
        M3 ~~~ M1
    end
    subgraph MID[" "]
        direction LR
        Y["◄ +y (trái)"]:::axis ~~~ CG(("Trọng tâm<br/>m = 2.064 kg")) ~~~ R["phải ►"]:::axis
    end
    subgraph BACK["▼ Phía sau (−x)"]
        direction LR
        M2["M2 · ch1 · rotor_1<br/>↺ CCW<br/>(−0.174, +0.174)"]:::ccw
        M4["M4 · ch3 · rotor_3<br/>↻ CW<br/>(−0.174, −0.174)"]:::cw
        M2 ~~~ M4
    end
    FRONT ~~~ MID ~~~ BACK

    classDef ccw fill:#fee2e2,stroke:#dc2626,color:#0f172a
    classDef cw fill:#e0e7ff,stroke:#4f46e5,color:#0f172a
    classDef axis fill:none,stroke:none
```

Bố trí này khớp với **Quad‑X chuẩn của ArduPilot**: M1 trước‑phải CCW, M2 sau‑trái CCW, M3 trước‑trái CW, M4 sau‑phải CW. Mình đã đối chiếu với `control channel` trong SDF.

### 4.4 Động cơ nào tạo ra moment nào

```mermaid
flowchart LR
    MX["Mx > 0<br/>lăn phải"] --> UP1["tăng M2, M3<br/>(bên trái)"]
    MX --> DN1["giảm M1, M4<br/>(bên phải)"]
    MY["My > 0<br/>chúc mũi xuống"] --> UP2["tăng M2, M4<br/>(phía sau)"]
    MY --> DN2["giảm M1, M3<br/>(phía trước)"]
    MZ["Mz > 0<br/>quay ngược chiều kim đồng hồ"] --> UP3["tăng M3, M4<br/>(quay CW)"]
    MZ --> DN3["giảm M1, M2<br/>(quay CCW)"]
    T["T<br/>lực đẩy tổng"] --> UP4["tăng đều cả 4"]

    classDef up fill:#dcfce7,stroke:#16a34a,color:#0f172a
    classDef dn fill:#fee2e2,stroke:#dc2626,color:#0f172a
    class UP1,UP2,UP3,UP4 up
    class DN1,DN2,DN3 dn
```

### 4.5 Ma trận phân bổ và phương trình động lực học

$$
\begin{bmatrix} T \\ M_x \\ M_y \\ M_z \end{bmatrix}
=
\underbrace{\begin{bmatrix}
 1 & 1 & 1 & 1 \\
 -l & +l & +l & -l \\
 -l & +l & -l & +l \\
 -c & -c & +c & +c
\end{bmatrix}}_{A}
\begin{bmatrix} F_1 \\ F_2 \\ F_3 \\ F_4 \end{bmatrix}
\qquad
F = A^{-1}\begin{bmatrix} T \\ M_x \\ M_y \\ M_z \end{bmatrix}
$$

$$
m\ddot{\mathbf p} = R\,(0,0,T)^\top - m g\,\mathbf e_3
\qquad
J\dot{\boldsymbol\omega} = \mathbf M - \boldsymbol\omega\times J\boldsymbol\omega
$$

---

## 5. Bộ điều khiển PID chia tầng

### 5.1 Sơ đồ khối

```mermaid
flowchart LR
    R["Quỹ đạo<br/>p_d, v_d, a_d"] --> S1(("Σ"))
    S1 --> PPOS["PID vị trí<br/>Kp·e_p + Ki∫e_p + Kd·e_v<br/>+ a_d (feed‑forward)"]
    PPOS --> GEO["a_cmd → F_des = m(a_cmd + g·e3)<br/>T = ‖F_des‖<br/>φ_d, θ_d từ F_des và ψ_d<br/>(giới hạn nghiêng 25°)"]
    GEO --> S2(("Σ"))
    S2 --> PATT["P góc<br/>ω_d = K_att·(η_d − η)"]
    PATT --> S3(("Σ"))
    S3 --> PRATE["PID tốc độ góc<br/>M = J(Kp·e_ω + Ki∫e_ω + Kd·ė_ω)<br/>+ ω × Jω"]
    PRATE --> MIX["Bộ phân bổ A⁻¹<br/>→ PWM 1..4"]
    GEO -- T --> MIX
    MIX --> PLANT["x500<br/>(Gazebo)"]
    PLANT -- "p, v (50 Hz)" --> S1
    PLANT -- "η = (φ,θ,ψ) (100 Hz)" --> S2
    PLANT -- "ω = (p,q,r) (100 Hz)" --> S3

    classDef outer fill:#dbeafe,stroke:#2563eb,color:#0f172a
    classDef inner fill:#ede9fe,stroke:#7c3aed,color:#0f172a
    classDef mix fill:#fde68a,stroke:#b45309,color:#0f172a
    class PPOS,GEO outer
    class PATT,PRATE inner
    class MIX mix
```

| Tầng | Tần số | Đầu vào | Đầu ra |
|---|---|---|---|
| Vị trí | 50 Hz | p, v (`local_position`) | T, φ_d, θ_d |
| Góc | 100 Hz | quaternion (`imu/data`) | p_d, q_d, r_d |
| Tốc độ góc | 100 Hz | gyro (`imu/data`) | Mx, My, Mz |
| Phân bổ | 100 Hz | T, M | PWM1..4 → CH9..12 |

### 5.2 Từ gia tốc mong muốn ra T và góc mong muốn

```mermaid
flowchart TD
    A["a_cmd = a_d + PID(e_p, e_v)"] --> B["a = a_cmd + g·e3"]
    B --> C{"a_z < 0.5 g ?"}
    C -- có --> C1["kẹp a_z = 0.5 g<br/>(không cho rơi tự do)"] --> D
    C -- không --> D["T = m·‖a‖"]
    D --> E["θ_d = atan2(a_x cosψ + a_y sinψ, a_z)"]
    D --> F["φ_d = atan2(a_x sinψ − a_y cosψ,<br/>√((a_x cosψ + a_y sinψ)² + a_z²))"]
    E & F --> G{"nghiêng > 25° ?"}
    G -- có --> G1["kẹp φ_d, θ_d về 25°"] --> H
    G -- không --> H["(T, φ_d, θ_d, ψ_d)<br/>→ tầng góc"]
```

### 5.3 Bên trong một khối PID

```mermaid
flowchart LR
    E["e = ref − đo"] --> P["Kp·e"]
    E --> I["∫e·dt"]
    I --> IC{"đầu ra đang bão hòa,<br/>HOẶC tầng sau báo limit<br/>mà sai số không kéo ∫ về 0?"}
    IC -- có --> IF["dừng tích phân"]
    IC -- không --> IK["kẹp trong ±i_max"]
    IF & IK --> KI["Ki·∫e"]
    E --> D["de/dt"] --> LPF["lọc thông thấp<br/>fc ≈ 20 Hz"] --> KD["Kd·ė"]
    P & KI & KD --> S(("Σ")) --> SAT["kẹp ±out_max"] --> U["u"]
    LIM["limit từ mixer (chu kỳ trước)<br/>giống AC_PID::update_i"] -.-> IC
```

Nguồn của cờ `limit`:

| PID | Cờ `limit` lấy từ |
|---|---|
| Tốc độ góc p, q, r | `mixer.limits.roll / pitch / yaw` |
| Vị trí z | `mixer.limits.thrust_upper / thrust_lower` |
| Vị trí x, y | góc nghiêng bị kẹp ở 25° |

### 5.4 Hệ số khởi đầu (sẽ tinh chỉnh trên SITL)

| Tầng | Trục | Kp | Ki | Kd | Ghi chú |
|---|---|---|---|---|---|
| Vị trí | x, y | 2.25 | 0.1 | 2.7 | ωn ≈ 1.5 rad/s, ζ ≈ 0.9 (đơn vị gia tốc) |
| Vị trí | z | 4.0 | 1.5 | 3.6 | ωn ≈ 2 rad/s. Ki = 1.5 để bù nhanh khi kT sai (mục 13) |
| Góc | φ, θ | 6.0 | – | – | P thuần |
| Góc | ψ | 3.0 | – | – | |
| Tốc độ góc | p, q | 20 | 5 | 0.3 | nhân với J nên đơn vị là rad/s² |
| Tốc độ góc | r | 8 | 1 | 0 | |

### 5.5 Một chu kỳ điều khiển (timer 100 Hz)

```mermaid
flowchart TD
    T0(["⏱ timer 100 Hz"]) --> CK{"Dữ liệu trạng thái<br/>cũ hơn 100 ms?"}
    CK -- có --> AB["ABORT"]:::bad
    CK -- không --> PH{"Pha hiện tại là<br/>FLY_TO_START, CIRCLE<br/>hoặc FLY_TO_CENTER?"}
    PH -- không --> SMO["chạy máy trạng thái<br/>(service của ArduPilot)"]
    PH -- có --> TR["trajectory.sample(t)<br/>→ p_d, v_d, a_d, ψ_d"]
    TR --> DIV{"chu kỳ chẵn?<br/>(vị trí chạy 50 Hz)"}
    DIV -- có --> PC["PositionController<br/>→ T, φ_d, θ_d"]
    DIV -- không --> KEEP["giữ T, φ_d, θ_d cũ"]
    PC & KEEP --> AC["AttitudeController<br/>→ Mx, My, Mz"]
    AC --> MX["Mixer → PWM1..4"]
    MX --> PUB["publish rc/override<br/>CH9..12 = PWM, CH13 = 2000"]
    PUB --> SP["publish setpoint_position/local<br/>= vị trí hiện tại"]
    SP --> LOG["ghi planned / actual"]
    LOG --> CHK{"tới đích của pha?"}
    CHK -- có --> NX["chuyển pha tiếp theo"]
    CHK -- không --> END(["chờ chu kỳ sau"])

    classDef bad fill:#fee2e2,stroke:#dc2626,color:#0f172a
```

---

## 6. Bộ phân bổ lực (Mixer)

Làm theo cách của ArduPilot (`AP_MotorsMatrix::output_armed_stabilizing`), nhưng bằng đơn vị vật lý. Thứ tự ưu tiên: **roll/pitch → yaw → lực đẩy**.

```mermaid
flowchart TD
    IN["(T, Mx, My, Mz)"] --> SPLIT["f_rp = A⁻¹·(0, Mx, My, 0)<br/>f_y = A⁻¹·(0, 0, 0, Mz)<br/>f_t = T / 4"]
    SPLIT --> Y1["Bước 1: tính lượng yaw đưa được vào (k ≤ 1)<br/>tại mức lực đẩy canh giữa f_rp trong [F_min, F_max]"]
    Y1 --> Y2["Bước 2: k ≥ yaw_headroom<br/>(luôn chừa 20 % cho yaw, giống MOT_YAW_HEADROOM)"]
    Y2 --> S1{"Bước 3: (f_rp + k·f_y)<br/>rộng hơn dải lực?"}
    S1 -- có --> S2["thu nhỏ chung roll, pitch, yaw<br/>limit.roll = pitch = yaw = true"]
    S1 -- không --> T1
    S2 --> T1["Bước 4: dịch f_t vào khoảng còn lại<br/>(lực đẩy bị hy sinh cuối cùng)<br/>limit.thrust_upper / lower"]
    T1 --> PWM["F_i → PWM_i theo mô hình lực đẩy<br/>(quadratic hoặc expo)"]
    PWM --> OUT["CH9..12"]
    T1 -.-> LIM["MixerLimits → PID ở chu kỳ sau"]
```

So sánh với ArduPilot:

| | ArduPilot | Bộ trộn này |
|---|---|---|
| Hệ số động cơ | roll, pitch, yaw = ±0.5, không thứ nguyên | A⁻¹ vật lý (l, c). **Cùng dấu** sau khi đổi FRD ↔ FLU (đã kiểm bằng số) |
| Thứ tự ưu tiên | roll/pitch → yaw → throttle | giống |
| Yaw tối thiểu | `MOT_YAW_HEADROOM` = 200 (0.2) | `yaw_headroom` = 0.2 |
| Cờ bão hòa về PID | `limit.roll/pitch/yaw/throttle_*` | `MixerLimits` giống vậy |
| Đường cong lực đẩy | expo + spin_min/max + bù pin | `quadratic` (Gazebo) hoặc `expo` (giống AP, chưa bù pin) |

- F_min: mô hình `quadratic` dùng lực ở PWM 1150; mô hình `expo` dùng 0, tức PWM ứng với `spin_min`.
- F_max: `quadratic` là kT·838²; `expo` là `f_motor_max`.

---

## 7. Chuyển quyền ROS ↔ ArduPilot

### 7.1 Trình tự

```mermaid
sequenceDiagram
    autonumber
    participant N as ROS node
    participant M as MAVROS
    participant L as Lua (ArduPilot)
    participant A as ArduPilot GUIDED
    participant G as Gazebo

    Note over A,G: Cất cánh xong, ArduPilot giữ máy bay ở 5 m
    N->>M: đọc /mavros/rc/out trong 3 s (PWM khi hover)
    N->>N: ω_h → kT = m·g / (4·ω_h²)
    N->>N: reset PID, khởi tạo T = m·g (chuyển quyền không giật)
    loop 100 Hz
        N->>M: rc/override CH9..12 = PWM, CH13 = 2000
        M->>L: RC_CHANNELS_OVERRIDE
        L->>G: set_output_pwm_chan_timeout(0..3, PWM, 50 ms)
        N->>M: setpoint_position/local = vị trí hiện tại
        Note right of A: ArduPilot bám theo vị trí thật<br/>nên tích phân không bị dồn
    end
    N->>M: CH13 = 1000 (RELEASE)
    L-->>A: ngừng ghi đè, sau 50 ms PWM trả về ArduPilot
    A->>G: giữ máy bay tại vị trí hiện tại
    N->>M: set_mode LAND
```

### 7.2 Logic script Lua `pid_passthrough.lua`

```mermaid
flowchart TD
    S(["update() mỗi 5 ms"]) --> A{"armed VÀ<br/>mode = GUIDED?"}
    A -- không --> R(["return update, 5"])
    A -- có --> B{"rc:get_pwm(13) > 1800 ?"}
    B -- không --> OFF["không ghi đè<br/>→ ArduPilot tự điều khiển"] --> R
    B -- có --> LOOP["với i = 0..3:<br/>pwm = rc:get_pwm(9 + i)"]
    LOOP --> V{"cả 4 kênh trong<br/>1000..2000 ?"}
    V -- không --> SKIP["không ghi đè kênh nào<br/>(gửi cảnh báo GCS 1 lần)"] --> R
    V -- có --> W["SRV_Channels:set_output_pwm_chan_timeout(i, pwm, 50)<br/>cho cả 4 động cơ"]
    W --> R
```

### 7.3 Chuyển quyền không giật (bumpless)

```mermaid
flowchart LR
    subgraph ENG["ENGAGE (ArduPilot → ROS)"]
        direction TB
        E1["kT đã hiệu chỉnh"] --> E2["reset tích phân của mọi PID"]
        E2 --> E3["T_ff = m·g<br/>p_d = vị trí hiện tại, ψ_d = yaw hiện tại"]
        E3 --> E4["gửi PWM 2–3 chu kỳ với CH13 = 1000<br/>(kiểm tra trước, chưa ghi đè)"]
        E4 --> E5["CH13 = 2000"]
    end
    subgraph REL["RELEASE (ROS → ArduPilot)"]
        direction TB
        R1["giữ PID ở tâm cho đến khi v < 0.2 m/s"] --> R2["setpoint_position = vị trí hiện tại"]
        R2 --> R3["CH13 = 1000"]
        R3 --> R4["chờ 0.5 s cho ArduPilot ổn định"]
        R4 --> R5["set_mode LAND"]
    end
    ENG ~~~ REL
```

---

## 8. An toàn và ABORT

```mermaid
flowchart TD
    subgraph DET["Điều kiện kích hoạt ABORT (kiểm tra mỗi chu kỳ)"]
        D1["Dữ liệu trạng thái cũ hơn 100 ms"]
        D2["|φ| hoặc |θ| > 35°"]
        D3["‖p − p_d‖ > 3 m"]
        D4["z < 1.5 m trong pha PID"]
        D5["Mất kết nối MAVROS<br/>hoặc bị disarm"]
        D6["Mode bị đổi khỏi GUIDED<br/>(GCS đổi mode)"]
    end
    D1 & D2 & D3 & D4 & D5 --> AB["ABORT"]
    D6 --> AB2["ABORT do người can thiệp"]
    AB2 --> PT["CH13 = 1000, trả kênh RC<br/>KHÔNG gửi lệnh mode/setpoint nào nữa"]
    PT --> PW["chờ ArduPilot hạ cánh theo mode GCS chọn → lưu CSV"]
    AB --> S1["CH13 = 1000<br/>(trả quyền ngay)"]
    S1 --> S2["setpoint_position = vị trí hiện tại"]
    S2 --> S3["ArduPilot GUIDED giữ vị trí"]
    S3 --> S4["LAND"]
    S4 --> S5["lưu CSV và log lý do ABORT"]

    subgraph HW["Lớp an toàn phía ArduPilot (không cần ROS)"]
        H1["Node ROS chết"] --> H2["RC override hết hạn<br/>(RC_OVERRIDE_TIME)"]
        H2 --> H3["Lua ngừng ghi đè, sau 50 ms<br/>PWM trả về ArduPilot"]
        H3 --> H4["ArduPilot GUIDED<br/>giữ vị trí cuối cùng"]
        H5["GCS đổi mode"] --> H6["Lua thấy mode ≠ GUIDED<br/>→ ngừng ghi đè trong ~5 ms"]
        H7["Ctrl+C node"] --> H8["node gửi CH13 = OFF trước khi thoát<br/>(đo được: 4 ms)"]
    end

    classDef bad fill:#fee2e2,stroke:#dc2626,color:#0f172a
    classDef safe fill:#dcfce7,stroke:#16a34a,color:#0f172a
    class AB bad
    class S3,H4,H6,H8 safe
```

> Nếu ArduPilot báo crash khi PID của ROS đang điều khiển: node đã liên tục gửi setpoint vị trí hiện tại để góc mong muốn của ArduPilot bám theo góc thật. Nếu vẫn bị báo thì tắt `FS_CRASH_CHECK` (chỉ trong SITL).

---

## 9. Hiệu chỉnh kT tự động

```mermaid
flowchart TD
    A["ArduPilot hover ổn định ở 5 m<br/>(|v| < 0.2 m/s)"] --> B["trung bình /mavros/rc/out<br/>servo 1..4 trong 3 s → PWM_h"]
    B --> C["ω_h = 838 · (PWM_h − 1100) / 800"]
    C --> D["kT = m·g / (4·ω_h²)"]
    D --> E{"1e‑5 ≤ kT ≤ 1e‑4 ?"}
    E -- có --> F["✅ cập nhật X500Params.kT<br/>→ ENGAGE"]
    E -- không --> G["❌ ABORT → LAND<br/>(mô hình lệch quá xa)"]
    B --> H{"chênh lệch PWM giữa<br/>4 động cơ > 50 µs ?"}
    H -- có --> W["⚠️ cảnh báo: lệch trọng tâm<br/>hoặc sai chiều quay"]

    classDef ok fill:#dcfce7,stroke:#16a34a,color:#0f172a
    classDef bad fill:#fee2e2,stroke:#dc2626,color:#0f172a
    class F ok
    class G bad
```

Bước này giúp bộ phân bổ dùng đúng hệ số lực đẩy mà mô hình LiftDrag thực tế đang tạo ra, không cần đoán.

---

## 10. Topic và tần số dữ liệu

```mermaid
flowchart LR
    subgraph SUB["Node nhận (subscribe)"]
        S1["/mavros/state"]
        S2["/mavros/imu/data<br/>quaternion + gyro"]
        S3["/mavros/local_position/pose"]
        S4["/mavros/local_position/velocity_local"]
        S5["/mavros/rc/out<br/>(chỉ dùng khi calib)"]
    end
    subgraph PUB["Node gửi (publish / service)"]
        P1["/mavros/rc/override<br/>100 Hz"]
        P2["/mavros/setpoint_position/local<br/>100 Hz trong pha PID"]
        P3["/planned_path, /actual_path<br/>(RViz)"]
        P4["service: set_mode, arming,<br/>command (takeoff, stream rate)"]
    end
    subgraph RATE["Đặt tần số stream (MAV_CMD_SET_MESSAGE_INTERVAL)"]
        R1["ATTITUDE_QUATERNION (#31) → 100 Hz"]
        R2["HIGHRES_IMU (#105) → 100 Hz"]
        R3["LOCAL_POSITION_NED (#32) → 50 Hz"]
        R4["SERVO_OUTPUT_RAW (#36) → 20 Hz"]
    end
    RATE -. cấu hình .-> SUB
    SUB --> NODE(("pid_circle_mission"))
    NODE --> PUB
```

Tất cả dữ liệu MAVROS đã ở hệ **ENU (thế giới) và FLU (thân)**. Bộ điều khiển làm việc trực tiếp trong hệ này, không tự chuyển sang NED.

---

## 11. Cấu trúc thư mục

```mermaid
flowchart LR
    ROOT["pid_control/"] --> DOC["SOLUTION.md<br/>(tài liệu này)"]
    ROOT --> GUIDE["HUONG_DAN_CHAY.md<br/>mô phỏng + bay thật"]
    ROOT --> SET["setup_sitl.py<br/>cài Lua + tham số"]
    ROOT --> INIT["__init__.py"]
    ROOT --> PAR["params.py<br/>X500Params"]
    ROOT --> PIDF["pid.py<br/>lớp PID"]
    ROOT --> CTL["controllers.py<br/>PositionController<br/>AttitudeController"]
    ROOT --> MIXF["mixer.py<br/>A, A⁻¹, bão hòa, F → PWM"]
    ROOT --> TRJ["trajectory.py<br/>tròn + đoạn thẳng"]
    ROOT --> NODE["pid_circle_mission.py<br/>node ROS 2 + máy trạng thái<br/>(kịch bản tròn và hover)"]
    ROOT --> LUAD["lua/"] --> LUAF["pid_passthrough.lua"]
    ROOT --> CFG["config/"] --> PARM["x500_pid.parm<br/>SCR_ENABLE=1, RC_OVERRIDE_TIME"]

    NODE -. import .-> CTL & MIXF & TRJ & PAR
    CTL -. import .-> PIDF & PAR
    MIXF -. import .-> PAR

    classDef ros fill:#dbeafe,stroke:#2563eb,color:#0f172a
    classDef pure fill:#ede9fe,stroke:#7c3aed,color:#0f172a
    classDef ap fill:#fde68a,stroke:#b45309,color:#0f172a
    class NODE,SET ros
    class PAR,PIDF,CTL,MIXF,TRJ pure
    class LUAF,PARM ap
```

> 🟪 Tím: Python thuần, không phụ thuộc ROS, test được riêng  🟦 Xanh: node ROS  🟨 Vàng: chạy phía ArduPilot

Thay đổi ngoài thư mục:

- `setup.py`: 5 entry point `pid_circle_mission`, `pid_circle_mission_calib`, `pid_hover_mission`, `pid_hover_mission_calib`, `pid_setup_sitl`. Cài thêm `.lua`, `.parm`, `.md` vào `share/drone_control/pid_control/`.
- `package.xml`: thêm `sensor_msgs`, `rcl_interfaces`, `ament_index_python`, `python3-numpy`.
- `test/test_pid_control.py`: unit test và mô phỏng vòng kín 6 bậc tự do, không cần ROS.

---

## 12. Kế hoạch kiểm thử

```mermaid
flowchart TD
    T0["① Unit test (không ROS)<br/>A·A⁻¹ = I, hover cho 4 PWM bằng nhau,<br/>PID chống bão hòa tích phân đúng"] --> Q0{"đạt?"}
    Q0 -- có --> T1["② Test đất: armed, throttle thấp<br/>áp Mx, My, Mz nhỏ, xem động cơ nào tăng"]
    Q0 -- không --> F0["sửa mixer / pid"] --> T0
    T1 --> Q1{"đúng như bảng ở mục 4.4?"}
    Q1 -- có --> T2["③ Hover bằng PID ở 5 m trong 20 s<br/>sai số z < 0.2 m, không dao động"]
    Q1 -- không --> F1["sửa dấu trong ma trận A"] --> T1
    T2 --> Q2{"ổn định?"}
    Q2 -- có --> T3["④ Bước 1 m theo x, y<br/>xem độ vọt lố và thời gian xác lập"]
    Q2 -- không --> F2["chỉnh hệ số tầng tốc độ góc → góc"] --> T2
    T3 --> Q3{"vọt lố < 20%?"}
    Q3 -- có --> T4["⑤ Toàn bộ nhiệm vụ tròn<br/>so planned/actual bằng plot_paths.py"]
    Q3 -- không --> F3["chỉnh hệ số tầng vị trí"] --> T3
    T4 --> DONE(["✅ Hoàn tất"])
```

---

## 13. Quyết định đã chốt và kết quả kiểm chứng

### 13.1 Quyết định

```mermaid
flowchart LR
    Q1["① Hiệu chỉnh kT"] --> A1["Có 2 phiên bản:<br/>*_calib (tự đo) và bản kT cố định"]
    Q2["② Nguồn trạng thái"] --> A2["MAVROS"]
    Q3["③ Kênh RC 9–13"] --> A3["Dùng được: bay tự hành,<br/>không có tay cầm RC"]
    Q4["④ Yaw khi bay"] --> A4["Giữ hướng mũi lúc chuyển quyền"]
    Q5["⑤ Bổ sung"] --> A5["Kịch bản hover 3 m / 10 s"]
```

### 13.2 Kiểm chứng đã làm

| Mức | Nội dung | Kết quả |
|---|---|---|
| Unit test (`pytest`, 31 test) | A·A⁻¹ = I. Khi hover 4 PWM bằng nhau (~1493 µs). Hướng moment khớp bảng 4.4. Thứ tự ưu tiên roll/pitch → yaw → lực đẩy. Yaw headroom giữ được yaw khi roll chiếm hết dải. Không có cờ bão hòa khi bay bình thường. Cờ `limit` dừng tích phân như AC_PID. Mô hình `expo` với e = 1 trùng `quadratic`; đổi xuôi/ngược đúng; MOT_THST_HOVER 0.48 → PWM 1624 như ArduPilot. Hiệu chỉnh đúng cho cả hai mô hình | ✅ đạt |
| Cờ bão hòa trong vòng kín | Nhà máy yếu (F_max/(mg/4) ≈ 1.28), đòi leo 3 m tức thì: vọt lố 0.375 m khi có cờ, 0.42 m khi không | ✅ đạt |
| Vòng kín với mô hình `expo` | Nhà máy và bộ điều khiển cùng dùng `expo`: bay tròn sai số < 0.1 m sau 3 s | ✅ đạt |
| Mô phỏng vòng kín Python (thân cứng 6 bậc tự do + động cơ bậc 1) | Hover; bay tròn với kT đúng, sai số < 0.07 m sau 3 s; kT lệch ±20 %, sai số < 0.15 m sau 8 s | ✅ đạt |
| Phép thử khả năng phát hiện lỗi | Đảo dấu Mx trong bộ điều khiển → mất ổn định (sai số > 100 m), tức là mô phỏng thật sự phát hiện được sai dấu | ✅ đạt |
| End‑to‑end với MAVROS giả (service + topic + Lua giả + động lực học) | Hover có calib: đo kT = 1.430e‑5, giá trị thật 1.428e‑5. Bay tròn kT cố định với nhà máy lệch 15 %: sau 5 s sai số < 0.07 m, nghiêng lớn nhất 18.8°, không bão hòa. GCS đổi mode → ABORT, node không gửi lệnh nữa. Ctrl+C → trả quyền sau 4 ms. Bản `expo` + hiệu chỉnh chạy trên nhà máy `quadratic` (mô hình sai dạng): hover sai số < 5 mm | ✅ đạt |
| Cú pháp Lua | Chưa kiểm tra được (máy không có `luac`) | ⚠️ ArduPilot sẽ báo lỗi khi nạp (HUONG_DAN_CHAY.md, mục A4) |
| SITL + Gazebo thật: hover 3 m, 10 s (ArduCopter 4.6.3) | Script Lua chiếm quyền thật (`SERVO_OUTPUT_RAW` = PWM của PID). Sai số lớn nhất 1 cm, nghiêng < 0.05°, không bão hòa. Hiệu chỉnh × 1.001 với kT = 2.98e‑5 | ✅ đạt |
| SITL + Gazebo thật: bay tròn R = 5 m, 1.5 m/s | Nhảy bậc (`circle_ramp:=0`): sai số lớn nhất 0.58 m ở đầu vòng tròn, 0.56 m ở đầu đoạn về tâm, nghiêng 19°. **Tăng tốc mềm 3 s: sai số lớn nhất 0.08 m (RMS 0.026 m) suốt chuyến bay, nghiêng ≤ 6.4°**, PWM 1489–1499, không bão hòa. (Mặc định hiện là 1 s, chưa bay lại trên SITL) | ✅ đạt |

### 13.3 Hạn chế đã biết

- **Bản chưa làm mượt** `pid_circle_mission` (quỹ đạo nhảy bậc giống `circle_mission.py`) lệch khoảng 0.6 m trong 2–3 s đầu vòng tròn và đầu đoạn về tâm, nghiêng tới khoảng 19°. Bản `_calib` không còn hiện tượng này.
- **Bản kT cố định** bị hụt độ cao khoảng 0.35 m ngay sau khi chiếm quyền nếu kT sai 15 %. Khâu tích phân bù trong vài giây.
- **c = kM/kT chưa nhận dạng**, chỉ ảnh hưởng tới hệ số kênh yaw.
- **Mô hình `expo` chưa bù điện áp pin** (ArduPilot có bù qua `lift_max`). Khi pin yếu dần, khâu tích phân z sẽ phải bù.
- **Cờ bão hòa lấy từ chu kỳ trước** (trễ 10 ms), giống ArduPilot.
