"""Nhiệm vụ bay bằng bộ PID tự xây dựng (SOLUTION.md).

- Cất cánh / hạ cánh: ArduPilot (GUIDED takeoff, LAND), giống circle_mission.py.
- Bay tới điểm đầu → bay tròn → về tâm: PID của node này tính T, Mx, My, Mz,
  phân bổ ra PWM rồi gửi qua /mavros/rc/override (CH9..12, CH13 = công tắc).
  Script Lua pid_passthrough.lua trong ArduPilot ghi PWM đó ra động cơ.

Hai kịch bản × hai phiên bản:
    ros2 run drone_control pid_circle_mission         # bay tròn, kT cố định (params.py)
    ros2 run drone_control pid_circle_mission_calib   # bay tròn, tự đo kT khi hover
    ros2 run drone_control pid_hover_mission          # lên 3 m, PID giữ 10 s, hạ cánh
    ros2 run drone_control pid_hover_mission_calib    # như trên, tự đo kT trước
"""

from __future__ import annotations

import csv
import dataclasses
import math
import os
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import OverrideRCIn, PositionTarget, RCOut, State
from mavros_msgs.srv import CommandBool, CommandLong, SetMode
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from .controllers import (AttitudeController, PositionController, quat_to_rot,
                          rot_to_euler)
from .mixer import Mixer, MixerLimits
from .params import X500Params
from .trajectory import CircleTrajectory, HoldPoint, MinJerkLine

# Kênh RC (đánh số từ 1, giống ArduPilot)
RC_PWM_FIRST = 9          # CH9..12 = PWM M1..M4
RC_SWITCH = 13            # CH13 = công tắc PID
SWITCH_ON, SWITCH_OFF = 2000, 1000
RC_RELEASE_HIGH = 65534   # UINT16_MAX-1: trả kênh 9..18 về giá trị RC thật


class Phase:
    WAIT_CONN = 'WAIT_CONN'
    SEND_GUIDED = 'SEND_GUIDED'
    WAIT_GUIDED = 'WAIT_GUIDED'
    SEND_ARM = 'SEND_ARM'
    WAIT_ARM = 'WAIT_ARM'
    WAIT_STABLE = 'WAIT_STABLE'
    SEND_TAKEOFF = 'SEND_TAKEOFF'
    WAIT_TAKEOFF = 'WAIT_TAKEOFF'
    CLIMBING = 'CLIMBING'
    SETTLE = 'SETTLE'
    CALIB_HOVER = 'CALIB_HOVER'
    ENGAGE = 'ENGAGE'
    FLY_TO_START = 'FLY_TO_START'
    CIRCLE = 'CIRCLE'
    FLY_TO_CENTER = 'FLY_TO_CENTER'
    HOVER = 'HOVER'
    RELEASE = 'RELEASE'
    HOLD = 'HOLD'
    SEND_LAND = 'SEND_LAND'
    WAIT_LAND = 'WAIT_LAND'
    WAIT_DISARM = 'WAIT_DISARM'
    DONE = 'DONE'


PID_PHASES = {Phase.ENGAGE, Phase.FLY_TO_START, Phase.CIRCLE, Phase.FLY_TO_CENTER,
              Phase.HOVER}

# Thời gian tăng/giảm tốc mềm ở đầu/cuối vòng tròn của bản _calib (s). Chỉ sửa ở đây.
SOFT_RAMP_SEC = 0.0

MISSION_DEFAULTS = {
    # mission: (độ cao mặc định, hậu tố tên file log sau tên bộ điều khiển)
    'circle': (5.0, ''),
    'hover': (3.0, '_hover'),
}
LOGGED_PHASES = PID_PHASES | {Phase.CLIMBING, Phase.SETTLE, Phase.CALIB_HOVER,
                              Phase.RELEASE, Phase.HOLD, Phase.SEND_LAND,
                              Phase.WAIT_LAND, Phase.WAIT_DISARM}


class PidCircleMission(Node):
    """Node nhiệm vụ dùng chung cho mọi bộ điều khiển (PID, ADRC, SMC).

    Lớp con chỉ cần đổi CTRL_NAME và _make_controllers(); mọi thứ khác (cất/hạ cánh,
    chuyển quyền qua Lua, mixer, quỹ đạo, an toàn, log) giữ nguyên để so sánh công bằng.
    Bộ điều khiển phải có cùng giao diện với PositionController / AttitudeController:
        reset();  update(...) → PositionOutput / AttitudeOutput.
    """
    CTRL_NAME = 'pid'

    def _make_controllers(self):
        return PositionController(self.params), AttitudeController(self.params)

    def __init__(self, auto_calib_default: bool, mission_default: str = 'circle',
                 ramp_default: float = SOFT_RAMP_SEC):
        super().__init__(f'{self.CTRL_NAME}_{mission_default}_mission')
        self.ctrl_label = self.CTRL_NAME.upper()

        # ── Tham số ROS ──
        dp = self.declare_parameter
        self.mission = dp('mission', mission_default).value
        if self.mission not in MISSION_DEFAULTS:
            raise ValueError(f"mission phải là một trong {list(MISSION_DEFAULTS)}")
        alt_default, suffix = MISSION_DEFAULTS[self.mission]
        self.log_tag = self.CTRL_NAME + suffix
        self.auto_calib = dp('auto_calib_kt', auto_calib_default).value
        self.save_log = dp('save_log', True).value
        # mỗi lần chạy một thư mục con: <log_dir>/<tiền tố>_<thời gian>/
        self.log_dir = os.path.expanduser(str(dp('log_dir', '~/UAVLogs').value))
        self.altitude = float(dp('altitude', alt_default).value)
        self.hover_sec = float(dp('hover_duration', 10.0).value)
        self.radius = float(dp('radius', 5.0).value)
        self.omega = float(dp('omega', 0.3).value)
        self.v_transit = float(dp('transit_speed', 1.5).value)
        # thời gian tăng/giảm tốc mềm ở đầu/cuối vòng tròn (s); 0 = nhảy bậc như circle_mission.py
        self.circle_ramp = max(0.0, float(dp('circle_ramp', ramp_default).value))
        self.rate_hz = float(dp('control_rate', 100.0).value)
        # Mô hình lực đẩy: 'quadratic' (Gazebo) hoặc 'expo' (ArduPilot, ESC thật)
        defaults = X500Params()
        thrust_model = dp('thrust_model', defaults.thrust_model).value
        kt_param = float(dp('kt', defaults.kT).value)
        f_motor_max = float(dp('f_motor_max', 0.0).value)       # 0 → kT·ω_max²
        thst_expo = float(dp('thst_expo', defaults.thst_expo).value)
        spin_min = float(dp('spin_min', defaults.spin_min).value)
        spin_max = float(dp('spin_max', defaults.spin_max).value)
        pwm_min = int(dp('pwm_min', defaults.pwm_min).value)
        pwm_max = int(dp('pwm_max', defaults.pwm_max).value)
        self.yaw_headroom = float(dp('yaw_headroom', 0.2).value)
        self.calib_sec = float(dp('calib_duration', 3.0).value)
        # ngưỡng ABORT
        self.stale_sec = float(dp('abort_stale_sec', 0.1).value)
        # tần số tối thiểu của imu/data và local_position trước khi chiếm quyền
        self.min_stream_hz = float(dp('min_stream_hz', 30.0).value)
        self.tilt_abort = math.radians(float(dp('abort_tilt_deg', 35.0).value))
        self.track_abort = float(dp('abort_track_err', 3.0).value)
        self.min_alt_abort = float(dp('abort_min_alt', 1.5).value)

        self.params = X500Params(
            kT=kt_param, thrust_model=thrust_model, f_motor_max=f_motor_max,
            thst_expo=thst_expo, spin_min=spin_min, spin_max=spin_max,
            pwm_min=pwm_min, pwm_max=pwm_max)
        self._build_controllers()

        # ── QoS: subscribe best‑effort (khớp mọi publisher), publish reliable ──
        qos_sub = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
        qos_pub = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=10)

        self.pub_rc = self.create_publisher(OverrideRCIn, '/mavros/rc/override', qos_pub)
        self.pub_sp = self.create_publisher(PositionTarget, '/mavros/setpoint_raw/local', qos_pub)
        self.pub_planned = self.create_publisher(Path, '/planned_path', 10)
        self.pub_actual = self.create_publisher(Path, '/actual_path', 10)

        self.create_subscription(State, '/mavros/state', self._cb_state, qos_sub)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self._cb_pose, qos_sub)
        self.create_subscription(TwistStamped, '/mavros/local_position/velocity_local',
                                 self._cb_vel, qos_sub)
        self.create_subscription(Imu, '/mavros/imu/data', self._cb_imu, qos_sub)
        self.create_subscription(RCOut, '/mavros/rc/out', self._cb_rcout, qos_sub)

        self.cli_mode = self.create_client(SetMode, '/mavros/set_mode')
        self.cli_arm = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.cli_cmd = self.create_client(CommandLong, '/mavros/cmd/command')
        for cli, name in ((self.cli_mode, 'set_mode'), (self.cli_arm, 'arming'),
                          (self.cli_cmd, 'command')):
            while not cli.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'Đang chờ service {name}...')

        # ── Trạng thái đo ──
        self.state: State | None = None
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.R = np.eye(3)
        self.eta = np.zeros(3)
        self.w = np.zeros(3)
        self.t_pose = self.t_vel = self.t_imu = None
        self.imu_times: deque = deque(maxlen=400)
        self.pose_times: deque = deque(maxlen=400)
        self.rcout_samples: list = []

        # ── Nhiệm vụ ──
        self.phase = Phase.WAIT_CONN
        self.phase_t0 = self._now()
        self.future = None
        self.arm_time = None
        self.settle_t0 = None
        self.hold_p = np.zeros(3)
        self.takeoff_z = 0.0
        self.center = None            # (x0, y0, z)
        self.psi_hold = 0.0
        self.traj = None
        self.traj_t0 = 0.0
        self.tick = 0
        self.pos_out = None
        self.ref = None
        self.engage_cycles = 0
        self.abort_reason = None
        self.pilot_took_over = False      # mode bị đổi từ bên ngoài → node không ra lệnh nữa
        self.last_pwm = np.full(4, self.params.pwm_min)

        # ── Log ──
        self.planned = Path()
        self.planned.header.frame_id = 'map'
        self.actual = Path()
        self.actual.header.frame_id = 'map'
        self.t_actual_pub = 0.0
        self.ctrl_log: list = []
        self.motor_log: list = []   # cả chuyến bay, từ /mavros/rc/out (PWM thật của FC)
        self.t_mission0 = self._now()

        self.dt = 1.0 / self.rate_hz
        self.t_last_ctrl = None
        self.create_timer(self.dt, self._on_timer)
        self.get_logger().info(
            f'{self.ctrl_label} mission "{self.mission}" — độ cao {self.altitude:.1f} m, '
            f'auto_calib_kt={self.auto_calib}, {self._thrust_desc()}'
            + (f', circle_ramp = {self.circle_ramp:.1f} s'
               + (' (nhảy bậc)' if self.circle_ramp <= 0 else ' (tăng tốc mềm)')
               if self.mission == 'circle' else ''))

    # ═════════════════════════ tiện ích ═════════════════════════

    def _build_controllers(self):
        self.mixer = Mixer(self.params, yaw_headroom=self.yaw_headroom)
        self.pos_ctrl, self.att_ctrl = self._make_controllers()
        self.prev_limits = MixerLimits()

    def _thrust_desc(self) -> str:
        p = self.params
        if p.thrust_model == 'quadratic':
            return f'mô hình quadratic, kT = {p.kT:.3e}, F_max = {p.f_max:.2f} N'
        return (f'mô hình expo (e = {p.thst_expo}, spin = [{p.spin_min}, {p.spin_max}]), '
                f'F_max = {p.f_max:.2f} N')

    def _now(self) -> float:
        return time.monotonic()

    def _goto(self, phase: str, msg: str | None = None):
        if msg:
            self.get_logger().info(msg)
        self.phase = phase
        self.phase_t0 = self._now()

    def _in_phase(self) -> float:
        return self._now() - self.phase_t0

    def _set_msg_interval(self, msg_id: int, hz: float):
        req = CommandLong.Request()
        req.command = 511   # MAV_CMD_SET_MESSAGE_INTERVAL
        req.param1 = float(msg_id)
        req.param2 = float(int(1e6 / hz))
        self.cli_cmd.call_async(req)

    # ═════════════════════════ callback ═════════════════════════

    def _cb_state(self, msg: State):
        self.state = msg

    def _cb_pose(self, msg: PoseStamped):
        pp = msg.pose.position
        self.p = np.array([pp.x, pp.y, pp.z])
        self.t_pose = self._now()
        self.pose_times.append(self.t_pose)
        if self.phase in LOGGED_PHASES:
            ps = PoseStamped()
            ps.header = msg.header
            ps.header.frame_id = 'map'
            ps.pose = msg.pose
            self.actual.poses.append(ps)
            if self.t_pose - self.t_actual_pub > 0.1:
                self.actual.header.stamp = msg.header.stamp
                self.pub_actual.publish(self.actual)
                self.t_actual_pub = self.t_pose

    def _cb_vel(self, msg: TwistStamped):
        lv = msg.twist.linear
        self.v = np.array([lv.x, lv.y, lv.z])
        self.t_vel = self._now()

    def _cb_imu(self, msg: Imu):
        q = msg.orientation
        self.R = quat_to_rot(q.w, q.x, q.y, q.z)
        self.eta = rot_to_euler(self.R)
        av = msg.angular_velocity
        self.w = np.array([av.x, av.y, av.z])
        self.t_imu = self._now()
        self.imu_times.append(self.t_imu)

    def _cb_rcout(self, msg: RCOut):
        if len(msg.channels) < 4:
            return
        pwm = list(msg.channels[:4])
        if self.phase == Phase.CALIB_HOVER:
            self.rcout_samples.append(pwm)
        if self.save_log and self.state is not None and self.state.armed:
            # chỉ lưu PWM; lực và moment tính lúc lưu file bằng mô hình cuối cùng (sau hiệu chỉnh)
            self.motor_log.append([self._now() - self.t_mission0, self.phase,
                                   int(self.phase in PID_PHASES), pwm])

    def _motor_row(self, pwm) -> list:
        """Từ PWM 4 động cơ → tốc độ (rad/s, rpm), lực từng động cơ, T và M theo mô hình.

        Tốc độ suy từ PWM theo ánh xạ của Gazebo (ω = ω_max·(PWM − PWM_min)/dải),
        không phải đo trực tiếp. Lực và moment dùng mô hình lực đẩy hiện tại; motors.csv
        được tính lúc lưu file nên cả chuyến bay dùng cùng mô hình đã hiệu chỉnh.
        """
        p = self.params
        omega = [p.pwm_to_omega(x) for x in pwm]
        rpm = [w * 60.0 / (2.0 * math.pi) for w in omega]
        F = np.array([p.pwm_to_force(x) for x in pwm])
        wrench = self.mixer.A @ F
        return [*pwm, *omega, *rpm, *F, *wrench]

    # ═════════════════════════ gửi lệnh ═════════════════════════

    def _send_rc(self, pwm, switch: int):
        msg = OverrideRCIn()
        ch = [OverrideRCIn.CHAN_NOCHANGE] * 18
        for i in range(8, 18):
            ch[i] = 0                     # kênh 9..18: 0 = bỏ qua
        for i in range(4):
            ch[RC_PWM_FIRST - 1 + i] = int(pwm[i])
        ch[RC_SWITCH - 1] = int(switch)
        msg.channels = ch
        self.pub_rc.publish(msg)

    def _release_rc(self):
        msg = OverrideRCIn()
        ch = [OverrideRCIn.CHAN_NOCHANGE] * 18
        for i in range(8, 18):
            ch[i] = 0
        for i in range(RC_PWM_FIRST - 1, RC_SWITCH):
            ch[i] = RC_RELEASE_HIGH
        msg.channels = ch
        self.pub_rc.publish(msg)

    def _send_ap_setpoint(self, p, v=None):
        """Setpoint GUIDED cho ArduPilot. Trong pha PID: vị trí + vận tốc hiện tại,
        để bộ điều khiển của ArduPilot bám theo trạng thái thật (không dồn tích phân,
        không kích hoạt crash check)."""
        sp = PositionTarget()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        mask = (PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY |
                PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW |
                PositionTarget.IGNORE_YAW_RATE)
        if v is None:
            mask |= PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ
            v = np.zeros(3)
        sp.type_mask = mask
        sp.position.x, sp.position.y, sp.position.z = map(float, p)
        sp.velocity.x, sp.velocity.y, sp.velocity.z = map(float, v)
        self.pub_sp.publish(sp)

    def _add_planned(self, p):
        ps = PoseStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = 'map'
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, p)
        ps.pose.orientation.w = 1.0
        self.planned.poses.append(ps)
        self.planned.header.stamp = ps.header.stamp
        if len(self.planned.poses) % 10 == 1:
            self.pub_planned.publish(self.planned)

    # ═════════════════════════ vòng điều khiển ═════════════════════════

    def _abort_check(self) -> str | None:
        now = self._now()
        for t, name in ((self.t_imu, 'imu/data'), (self.t_pose, 'local_position/pose'),
                        (self.t_vel, 'velocity_local')):
            if t is None or now - t > self.stale_sec:
                return f'dữ liệu {name} cũ hơn {self.stale_sec * 1000:.0f} ms'
        if self.state is None or not self.state.connected:
            return 'mất kết nối MAVROS'
        if not self.state.armed:
            return 'bị disarm'
        if self.state.mode != 'GUIDED':
            return f'mode bị đổi sang {self.state.mode} (phi công hoặc GCS can thiệp)'
        if abs(self.eta[0]) > self.tilt_abort or abs(self.eta[1]) > self.tilt_abort:
            return f'nghiêng quá {math.degrees(self.tilt_abort):.0f}°'
        if self.ref is not None and np.linalg.norm(self.ref.p - self.p) > self.track_abort:
            return f'lệch quỹ đạo quá {self.track_abort:.1f} m'
        if self.p[2] < self.takeoff_z + self.min_alt_abort:
            return f'thấp hơn {self.min_alt_abort:.1f} m so với điểm cất cánh'
        return None

    def _control_step(self, switch: int):
        now = self._now()
        dt = self.dt if self.t_last_ctrl is None else min(max(now - self.t_last_ctrl, 1e-3), 0.05)
        self.t_last_ctrl = now

        self.ref = self.traj.sample(now - self.traj_t0)
        if self.tick % 2 == 0 or self.pos_out is None:     # tầng vị trí 50 Hz
            self.pos_out = self.pos_ctrl.update(
                self.p, self.v, self.ref.p, self.ref.v, self.ref.a, self.psi_hold, self.R,
                2 * dt, thrust_limited=self.prev_limits.thrust)
        eta_d = np.array([self.pos_out.phi_d, self.pos_out.theta_d, self.psi_hold])
        # Cờ bão hòa của mixer ở chu kỳ trước → dừng tích phân (giống ArduPilot)
        att = self.att_ctrl.update(self.eta, self.w, eta_d, dt, limit=self.prev_limits.rpy)
        mix = self.mixer.mix(self.pos_out.thrust, att.moment)
        self.prev_limits = mix.limits
        self.last_pwm = mix.pwm

        self._send_rc(mix.pwm, switch)
        if self.tick % 2 == 0:
            self._send_ap_setpoint(self.p, self.v)
        self._add_planned(self.ref.p)

        if self.save_log:
            self.ctrl_log.append([
                now - self.t_mission0, self.phase, *self.p, *self.ref.p, *self.v, *self.ref.v,
                *np.degrees(self.eta), *np.degrees(eta_d), *self.w, *att.rate_d,
                self.pos_out.thrust, *att.moment, *mix.forces, *mix.pwm,
                mix.yaw_scale, mix.rpy_scale, int(mix.limits.roll), int(mix.limits.pitch),
                int(mix.limits.yaw), int(mix.limits.thrust_upper), int(mix.limits.thrust_lower),
                int(self.pos_out.tilt_limited), self.params.kT, self.params.f_max,
                *mix.wrench, *self._motor_row(mix.pwm)[4:12],
            ])

    def _start_traj(self, traj):
        self.traj = traj
        self.traj_t0 = self._now()

    def _on_timer(self):
        self.tick += 1
        ph = self.phase

        # ── Kiểm tra ABORT trong pha PID ──
        if ph in PID_PHASES:
            reason = self._abort_check()
            if reason:
                self.abort_reason = reason
                self.pilot_took_over = (self.state is not None and self.state.connected
                                        and self.state.mode != 'GUIDED')
                self.get_logger().error(f'ABORT: {reason} → trả quyền cho ArduPilot')
                self._send_rc(self.last_pwm, SWITCH_OFF)
                if not self.pilot_took_over:
                    self._send_ap_setpoint(self.p)
                self._goto(Phase.RELEASE)
                return

        handler = getattr(self, f'_ph_{ph.lower()}')
        handler()

    # ═════════════════════════ các pha ═════════════════════════

    def _ph_wait_conn(self):
        if self.state and self.state.connected:
            self._set_msg_interval(30, 100)    # ATTITUDE → imu/data
            self._set_msg_interval(27, 100)    # RAW_IMU (gyro)
            self._set_msg_interval(32, 50)     # LOCAL_POSITION_NED → pose, velocity_local
            self._set_msg_interval(36, 50)     # SERVO_OUTPUT_RAW → rc/out (log động cơ)
            self._goto(Phase.SEND_GUIDED, 'MAVROS đã kết nối')

    def _ph_send_guided(self):
        req = SetMode.Request()
        req.custom_mode = 'GUIDED'
        self.future = self.cli_mode.call_async(req)
        self._goto(Phase.WAIT_GUIDED, 'Chuyển sang GUIDED...')

    def _ph_wait_guided(self):
        if not self.future.done():
            return
        r = self.future.result()
        if r and r.mode_sent:
            self._goto(Phase.SEND_ARM, 'GUIDED đã được chấp nhận')
        else:
            self._goto(Phase.SEND_GUIDED, 'GUIDED bị từ chối, thử lại...')

    def _ph_send_arm(self):
        req = CommandBool.Request()
        req.value = True
        self.future = self.cli_arm.call_async(req)
        self._goto(Phase.WAIT_ARM, 'Arming...')

    def _ph_wait_arm(self):
        if not self.future.done():
            return
        r = self.future.result()
        if r and r.success:
            self.arm_time = None
            self._goto(Phase.WAIT_STABLE, 'Lệnh arm được chấp nhận, chờ FCU xác nhận...')
        else:
            self._goto(Phase.SEND_ARM, 'Arm bị từ chối, thử lại...')

    def _ph_wait_stable(self):
        if self.state and self.state.armed:
            if self.arm_time is None:
                self.arm_time = self._now()
            if self._now() - self.arm_time >= 2.0:
                self._goto(Phase.SEND_TAKEOFF, 'Đã armed, cất cánh')
        else:
            self.arm_time = None

    def _ph_send_takeoff(self):
        req = CommandLong.Request()
        req.command = 22    # MAV_CMD_NAV_TAKEOFF
        req.param4 = float('nan')
        req.param7 = float(self.altitude)
        self.future = self.cli_cmd.call_async(req)
        self._goto(Phase.WAIT_TAKEOFF, 'Gửi lệnh takeoff...')

    def _ph_wait_takeoff(self):
        if not self.future.done():
            return
        r = self.future.result()
        if r and r.success:
            self.takeoff_z = float(self.p[2])
            self._add_planned([self.p[0], self.p[1], self.takeoff_z + self.altitude])
            self._goto(Phase.CLIMBING,
                       f'Takeoff được chấp nhận, leo lên {self.takeoff_z + self.altitude:.1f} m')
        else:
            self._goto(Phase.SEND_TAKEOFF, 'Takeoff bị từ chối, thử lại...')

    def _ph_climbing(self):
        if self.p[2] >= self.takeoff_z + self.altitude - 0.15:
            self.settle_t0 = None
            self._goto(Phase.SETTLE, 'Đã đến độ cao, chờ ổn định')

    def _ph_settle(self):
        # Chờ ArduPilot hover ổn định (|v| < 0.2 m/s liên tục 1 s, tối đa 10 s)
        if np.linalg.norm(self.v) > 0.2:
            self.settle_t0 = None
        elif self.settle_t0 is None:
            self.settle_t0 = self._now()
        stable = self.settle_t0 is not None and self._now() - self.settle_t0 >= 1.0
        if not (stable or self._in_phase() > 10.0):
            return
        self.center = np.array([self.p[0], self.p[1], self.takeoff_z + self.altitude])
        self.psi_hold = float(self.eta[2])
        self.get_logger().info(
            f'Tâm vòng tròn = ({self.center[0]:.2f}, {self.center[1]:.2f}), '
            f'giữ hướng mũi ψ = {math.degrees(self.psi_hold):.1f}°')
        if self.auto_calib:
            self.rcout_samples = []
            self._goto(Phase.CALIB_HOVER,
                       f'Hiệu chỉnh hệ số lực đẩy: đo PWM hover trong {self.calib_sec:.0f} s')
        else:
            self._begin_engage()

    def _ph_calib_hover(self):
        if np.linalg.norm(self.v) > 0.3:
            self.rcout_samples = []
            self.phase_t0 = self._now()
            return
        if self._in_phase() < self.calib_sec:
            return
        if len(self.rcout_samples) < 10:
            self.get_logger().error('Không nhận được /mavros/rc/out → hạ cánh')
            self.abort_reason = 'không có dữ liệu rc/out để hiệu chỉnh'
            self._goto(Phase.SEND_LAND)
            return
        s = np.array(self.rcout_samples, dtype=float)
        per_motor = s.mean(axis=0)
        pwm_h = float(per_motor.mean())
        # Hiệu chỉnh trên bản sao; chỉ áp dụng nếu hợp lệ
        cand = dataclasses.replace(self.params)
        ratio = cand.calibrate_from_hover_pwm(pwm_h)
        twr = cand.f_max / (cand.weight / 4.0)
        lo, hi = cand.twr_valid_range
        self.get_logger().info(
            f'PWM hover từng động cơ = {np.round(per_motor).astype(int).tolist()}, '
            f'trung bình {pwm_h:.0f} µs → hệ số lực đẩy × {ratio:.3f}, '
            f'F_max = {cand.f_max:.2f} N (F_max / (mg/4) = {twr:.2f})')
        if per_motor.max() - per_motor.min() > 50:
            self.get_logger().warn('Chênh lệch PWM giữa 4 động cơ > 50 µs '
                                   '(lệch trọng tâm hoặc sai chiều quay?)')
        if not (math.isfinite(ratio) and cand.calibration_valid()):
            self.abort_reason = (f'hiệu chỉnh không hợp lệ: F_max / (mg/4) = {twr:.2f} '
                                 f'ngoài khoảng [{lo}, {hi}]')
            self.get_logger().error(f'{self.abort_reason} → hạ cánh')
            self._goto(Phase.SEND_LAND)
            return
        self.params = cand
        self._build_controllers()
        self._begin_engage()

    def _stream_hz(self, times: deque, window: float = 1.0) -> float:
        now = self._now()
        return sum(1 for t in times if now - t <= window) / window

    def _begin_engage(self):
        # Kiểm tra tần số dữ liệu trước khi chiếm quyền. Ngưỡng ABORT dữ liệu cũ là
        # abort_stale_sec, nên dữ liệu chậm (vd. 4 Hz do MAVProxy đặt lại stream)
        # sẽ gây ABORT ngay sau khi chiếm quyền.
        hz_imu = self._stream_hz(self.imu_times)
        hz_pose = self._stream_hz(self.pose_times)
        if min(hz_imu, hz_pose) < self.min_stream_hz:
            self.abort_reason = (
                f'tần số dữ liệu quá thấp: imu/data {hz_imu:.0f} Hz, local_position '
                f'{hz_pose:.0f} Hz (< {self.min_stream_hz:.0f} Hz). Trong SITL hãy chạy '
                f'pid_setup_sitl (MAVProxy: set streamrate -1) '
                f'rồi khởi động lại mô phỏng')
            self.get_logger().error(f'{self.abort_reason} → không chiếm quyền, hạ cánh')
            self._goto(Phase.SEND_LAND)
            return
        self.get_logger().info(f'Tần số dữ liệu: imu/data {hz_imu:.0f} Hz, '
                               f'local_position {hz_pose:.0f} Hz')
        self.pos_ctrl.reset()
        self.att_ctrl.reset()
        self.pos_out = None
        self.t_last_ctrl = None
        self.engage_cycles = 0
        self._start_traj(HoldPoint(self.center))
        self._goto(Phase.ENGAGE, 'ENGAGE: kiểm tra PWM trước khi chiếm quyền')

    def _ph_engage(self):
        # 3 chu kỳ đầu: tính và gửi PWM nhưng CH13 vẫn tắt (Lua chưa ghi đè)
        self.engage_cycles += 1
        on = self.engage_cycles > 3
        self._control_step(SWITCH_ON if on else SWITCH_OFF)
        if on and self.mission == 'hover':
            self._start_traj(HoldPoint(self.center))
            self._goto(Phase.HOVER,
                       f'{self.ctrl_label} đã chiếm quyền (F_max = {self.params.f_max:.2f} N), '
                       f'giữ độ cao {self.altitude:.1f} m trong {self.hover_sec:.0f} s')
        elif on:
            start = np.array([self.center[0] + self.radius, self.center[1], self.center[2]])
            self._start_traj(MinJerkLine(self.center, start, v_max=self.v_transit))
            self._goto(Phase.FLY_TO_START,
                       f'{self.ctrl_label} đã chiếm quyền (F_max = {self.params.f_max:.2f} N), '
                       f'bay tới điểm đầu')

    def _ph_fly_to_start(self):
        self._control_step(SWITCH_ON)
        end = self.traj.p1
        if self.ref.done and np.linalg.norm(end - self.p) < 0.3:
            self._start_traj(CircleTrajectory(self.center[:2], self.radius, self.omega,
                                              self.center[2], ramp=self.circle_ramp))
            kind = (f'tăng/giảm tốc mềm {self.circle_ramp:.1f} s' if self.circle_ramp > 0
                    else 'vận tốc nhảy bậc như circle_mission.py')
            self._goto(Phase.CIRCLE, f'Tới điểm đầu, bắt đầu bay tròn ({kind})')
        elif self.ref.done and self._now() - self.traj_t0 > self.traj.T + 10.0:
            self.abort_reason = 'không tới được điểm đầu sau 10 s'
            self._send_rc(self.last_pwm, SWITCH_OFF)
            self._goto(Phase.RELEASE, f'ABORT: {self.abort_reason}')

    def _ph_circle(self):
        self._control_step(SWITCH_ON)
        if self.ref.done:
            self._start_traj(MinJerkLine(self.ref.p, self.center, v_max=self.v_transit))
            self._goto(Phase.FLY_TO_CENTER, 'Hoàn thành vòng tròn, về tâm')

    def _ph_fly_to_center(self):
        self._control_step(SWITCH_ON)
        if (self.ref.done and np.linalg.norm(self.center - self.p) < 0.3
                and np.linalg.norm(self.v) < 0.3):
            self._send_ap_setpoint(self.p)
            self._send_rc(self.last_pwm, SWITCH_OFF)
            self._goto(Phase.RELEASE, 'Về tới tâm, trả quyền cho ArduPilot')
        elif self.ref.done and self._now() - self.traj_t0 > self.traj.T + 10.0:
            self.abort_reason = 'không về được tâm sau 10 s'
            self._send_rc(self.last_pwm, SWITCH_OFF)
            self._goto(Phase.RELEASE, f'ABORT: {self.abort_reason}')

    def _ph_hover(self):
        self._control_step(SWITCH_ON)
        if self._in_phase() >= self.hover_sec:
            self._send_ap_setpoint(self.p)
            self._send_rc(self.last_pwm, SWITCH_OFF)
            err = np.linalg.norm(self.center - self.p)
            self._goto(Phase.RELEASE, f'Hết {self.hover_sec:.0f} s hover (sai số hiện tại '
                                      f'{err:.2f} m), trả quyền cho ArduPilot')

    def _ph_release(self):
        # 0.3 s đầu tiếp tục gửi CH13 = OFF để chắc chắn Lua thấy, sau đó trả kênh RC
        if self._in_phase() < 0.3:
            self._send_rc(self.last_pwm, SWITCH_OFF)
        else:
            self._release_rc()
            self.hold_p = self.p.copy()
            if self.pilot_took_over:
                self._goto(Phase.WAIT_DISARM, 'Đã trả quyền. Mode do phi công/GCS quyết định, '
                                              'node không gửi lệnh nữa, chờ disarm...')
            else:
                self._goto(Phase.HOLD, 'ArduPilot đã lấy lại quyền, giữ vị trí')

    def _ph_hold(self):
        self._send_ap_setpoint(self.hold_p)
        if self._in_phase() >= 1.0:
            steps = int(self.altitude / 0.1)
            for i in range(steps + 1):
                self._add_planned([self.hold_p[0], self.hold_p[1],
                                   self.takeoff_z + self.altitude - i * 0.1])
            self.pub_planned.publish(self.planned)
            self._goto(Phase.SEND_LAND)

    def _ph_send_land(self):
        req = SetMode.Request()
        req.custom_mode = 'LAND'
        self.future = self.cli_mode.call_async(req)
        self._goto(Phase.WAIT_LAND, 'Gửi lệnh LAND...')

    def _ph_wait_land(self):
        if not self.future.done():
            return
        r = self.future.result()
        if r and r.mode_sent:
            self._goto(Phase.WAIT_DISARM, 'LAND đã được chấp nhận, chờ hạ cánh...')
        else:
            self._goto(Phase.SEND_LAND, 'LAND bị từ chối, thử lại...')

    def _ph_wait_disarm(self):
        if self.state and not self.state.armed:
            self.get_logger().info('Đã hạ cánh và disarm')
            if self.save_log:
                self._save_logs()
            self._goto(Phase.DONE)

    def _ph_done(self):
        pass

    # ═════════════════════════ lưu log ═════════════════════════

    def _save_logs(self):
        ts = time.strftime('%Y%m%d_%H%M%S')
        tag = self.log_tag + ('_calib' if self.auto_calib else '')
        run_dir = os.path.join(self.log_dir, f'{tag}_{ts}')
        os.makedirs(run_dir, exist_ok=True)
        self.get_logger().info(f'Lưu log vào {run_dir}/')

        for name, path in (('planned', self.planned), ('actual', self.actual)):
            fn = os.path.join(run_dir, f'{name}_path.csv')
            with open(fn, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['time_sec', 'time_nsec', 'x', 'y', 'z'])
                for ps in path.poses:
                    w.writerow([ps.header.stamp.sec, ps.header.stamp.nanosec,
                                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z])
            self.get_logger().info(f'Đã lưu {fn} ({len(path.poses)} điểm)')

        fn = os.path.join(run_dir, 'control_log.csv')
        with open(fn, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow([
                't', 'phase', 'x', 'y', 'z', 'x_d', 'y_d', 'z_d', 'vx', 'vy', 'vz',
                'vx_d', 'vy_d', 'vz_d', 'roll_deg', 'pitch_deg', 'yaw_deg',
                'roll_d_deg', 'pitch_d_deg', 'yaw_d_deg', 'p', 'q', 'r', 'p_d', 'q_d', 'r_d',
                'T', 'Mx', 'My', 'Mz', 'F1', 'F2', 'F3', 'F4',
                'pwm1', 'pwm2', 'pwm3', 'pwm4', 'yaw_scale', 'rpy_scale',
                'lim_roll', 'lim_pitch', 'lim_yaw', 'lim_thrust_up', 'lim_thrust_low',
                'lim_tilt', 'kT', 'F_max',
                'T_mix', 'Mx_mix', 'My_mix', 'Mz_mix',
                'omega1', 'omega2', 'omega3', 'omega4', 'rpm1', 'rpm2', 'rpm3', 'rpm4',
            ])
            w.writerows(self.ctrl_log)
        self.get_logger().info(f'Đã lưu {fn} ({len(self.ctrl_log)} dòng)')

        fn = os.path.join(run_dir, 'motors.csv')
        with open(fn, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow([
                't', 'phase', 'pid_active', 'pwm1', 'pwm2', 'pwm3', 'pwm4',
                'omega1', 'omega2', 'omega3', 'omega4', 'rpm1', 'rpm2', 'rpm3', 'rpm4',
                'F1', 'F2', 'F3', 'F4', 'T', 'Mx', 'My', 'Mz',
            ])
            w.writerows([[t, ph, act, *self._motor_row(pwm)]
                         for t, ph, act, pwm in self.motor_log])
        self.get_logger().info(f'Đã lưu {fn} ({len(self.motor_log)} dòng)')
        if self.abort_reason:
            self.get_logger().warn(f'Chuyến bay có ABORT / lỗi: {self.abort_reason}')


def _run(auto_calib: bool, mission: str = 'circle', node_cls=None):
    # Bản thường: kT cố định, quỹ đạo nhảy bậc như circle_mission.py (để so sánh).
    # Bản _calib: tự hiệu chỉnh kT và tăng/giảm tốc mềm SOFT_RAMP_SEC giây.
    ramp = SOFT_RAMP_SEC if auto_calib else 0.0
    # Tự xử lý Ctrl+C (không để rclpy tắt context trước) để còn kịp gửi CH13 = OFF
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node_cls = node_cls or PidCircleMission
    node = node_cls(auto_calib_default=auto_calib, mission_default=mission, ramp_default=ramp)
    try:
        while rclpy.ok() and node.phase != Phase.DONE:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Đảm bảo trả quyền nếu bị dừng giữa chừng
        if node.phase in PID_PHASES and rclpy.ok():
            node.get_logger().warn(f'Bị dừng giữa pha {node.ctrl_label} → gửi CH13 = OFF, '
                                   f'ArduPilot giữ vị trí')
            for _ in range(5):
                node._send_ap_setpoint(node.p)
                node._send_rc(node.last_pwm, SWITCH_OFF)
                time.sleep(0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    """Chưa làm mượt: kT cố định, vận tốc tham chiếu nhảy bậc như circle_mission.py."""
    _run(auto_calib=False)


def main_calib():
    """Đã làm mượt: tự hiệu chỉnh kT từ PWM hover, tăng/giảm tốc mềm SOFT_RAMP_SEC (1 s)."""
    _run(auto_calib=True)


def main_hover():
    """Lên 3 m (ArduPilot), PID giữ độ cao 10 s, hạ cánh (ArduPilot). kT cố định."""
    _run(auto_calib=False, mission='hover')


def main_hover_calib():
    """Như main_hover nhưng tự hiệu chỉnh kT trước khi PID chiếm quyền."""
    _run(auto_calib=True, mission='hover')


if __name__ == '__main__':
    main()
