"""Cài đặt một lần cho SITL: copy script Lua và đặt tham số ArduPilot qua MAVROS.

Chạy khi SITL + MAVROS đang chạy, máy bay chưa arm, từ thư mục mà SITL được
khởi động (thư mục chứa eeprom.bin, thường là ~/AerialVehicleControl):

    cd ~/AerialVehicleControl
    ros2 run drone_control pid_setup_sitl

Tùy chọn:
    --ros-args -p scripts_dir:=/duong/dan/scripts -p reboot:=true

Mặc định KHÔNG reboot: SITL chạy qua ros2 launch không tự khởi động lại được
(PANIC: REBOOT FAILED) và bị chết. Sau khi chạy xong, hãy Ctrl+C rồi chạy lại
launch mô phỏng. Tham số đã lưu trong eeprom.bin nên vẫn còn.

Board thật: script Lua phải nằm trên thẻ SD của FC (APM/scripts/), không copy
được từ đây. Dùng  -p copy_lua:=false  và copy thủ công (xem HUONG_DAN_CHAY.md).
"""

from __future__ import annotations

import os
import shutil

import rclpy
from ament_index_python.packages import get_package_share_directory
from mavros_msgs.srv import CommandLong, ParamSetV2
from rcl_interfaces.msg import ParameterType, ParameterValue
from rclpy.node import Node

# Mỗi mục là danh sách tên thay thế, thử lần lượt đến khi được.
# ArduPilot ≤ 4.6 dùng SYSID_MYGCS; từ 4.7 đổi thành MAV_GCS_SYSID (+ MAV_GCS_SYSID_HI).
# RC override chỉ được nhận từ sysid của GCS, MAVROS dùng sysid 1.
PARAMS = [
    ([('SCR_ENABLE', 1)], True),
    ([('RC_OVERRIDE_TIME', 0.5)], True),
    ([('MAV_GCS_SYSID', 1), ('SYSID_MYGCS', 1)], True),
    ([('MAV_GCS_SYSID_HI', 255)], False),   # chỉ có từ 4.7, thiếu thì bỏ qua
    # Mức stream nền 4 Hz (thay cho MAVProxy, xem MAVINIT_LINES bên dưới).
    # Node tự tăng ATTITUDE, LOCAL_POSITION_NED... lên 50–100 Hz.
] + [([(f'MAV1_{s}', 4), (f'SR0_{s}', 4)], True) for s in (
    'RAW_SENS', 'EXT_STAT', 'RC_CHAN', 'POSITION', 'EXTRA1', 'EXTRA2', 'EXTRA3')]

# MAVProxy cứ 15 s gửi REQUEST_DATA_STREAM ALL = 4 Hz. ArduPilot dùng lệnh đó đặt lại
# tần số mọi bản tin, xóa SET_MESSAGE_INTERVAL của node → imu/data chỉ còn 4 Hz → ABORT
# "dữ liệu cũ". SITL không có SERIAL0_OPTIONS (bit 12 Ignore Streamrate), nên tắt việc
# này ở phía MAVProxy bằng file khởi động của nó.
MAVINIT_PATH = os.path.expanduser('~/.mavproxy/mavinit.scr')
MAVINIT_LINES = ['set streamrate -1', 'set streamrate2 -1']


def _write_mavinit(log) -> None:
    os.makedirs(os.path.dirname(MAVINIT_PATH), exist_ok=True)
    old = open(MAVINIT_PATH).read() if os.path.isfile(MAVINIT_PATH) else ''
    have = {ln.strip() for ln in old.splitlines()}
    missing = [ln for ln in MAVINIT_LINES if ln not in have]
    if not missing:
        log.info(f'{MAVINIT_PATH} đã có "set streamrate -1"')
        return
    with open(MAVINIT_PATH, 'a') as f:
        if old and not old.endswith('\n'):
            f.write('\n')
        f.write('# pid_setup_sitl: không để MAVProxy đặt lại tần số stream (SR0_* lo phần này)\n')
        f.write('\n'.join(missing) + '\n')
    log.info(f'Đã thêm {missing} vào {MAVINIT_PATH} (có hiệu lực khi MAVProxy khởi động lại)')


def _find_lua() -> str:
    here = os.path.join(os.path.dirname(__file__), 'lua', 'pid_passthrough.lua')
    if os.path.isfile(here):
        return here
    share = get_package_share_directory('drone_control')
    return os.path.join(share, 'pid_control', 'pid_passthrough.lua')


class SetupSitl(Node):
    def __init__(self):
        super().__init__('pid_setup_sitl')
        self.scripts_dir = self.declare_parameter(
            'scripts_dir', os.path.join(os.getcwd(), 'scripts')).value
        self.reboot = self.declare_parameter('reboot', False).value
        self.copy_lua = self.declare_parameter('copy_lua', True).value
        self.mavinit = self.declare_parameter('mavproxy_init', True).value
        self.cli_param = self.create_client(ParamSetV2, '/mavros/param/set')
        self.cli_cmd = self.create_client(CommandLong, '/mavros/cmd/command')

    def _call(self, cli, req, timeout=5.0):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def _set_param(self, pid, val) -> bool:
        req = ParamSetV2.Request()
        req.force_set = True
        req.param_id = pid
        pv = ParameterValue()
        if isinstance(val, int):
            pv.type = ParameterType.PARAMETER_INTEGER
            pv.integer_value = val
        else:
            pv.type = ParameterType.PARAMETER_DOUBLE
            pv.double_value = float(val)
        req.value = pv
        res = self._call(self.cli_param, req)
        return res is not None and res.success

    def run(self) -> bool:
        log = self.get_logger()

        # 1) Copy script Lua (chỉ SITL)
        src = _find_lua()
        if self.copy_lua:
            os.makedirs(self.scripts_dir, exist_ok=True)
            dst = os.path.join(self.scripts_dir, 'pid_passthrough.lua')
            shutil.copyfile(src, dst)
            log.info(f'Đã copy {src} → {dst}')
        else:
            log.info(f'Bỏ qua copy Lua. Hãy tự copy {src} vào APM/scripts/ trên thẻ SD của FC.')

        if self.mavinit:
            _write_mavinit(log)

        # 2) Đặt tham số
        for cli, name in ((self.cli_param, '/mavros/param/set'),
                          (self.cli_cmd, '/mavros/cmd/command')):
            if not cli.wait_for_service(timeout_sec=10.0):
                log.error(f'Không thấy service {name}. SITL + MAVROS đã chạy chưa?')
                return False
        ok = True
        for alts, required in PARAMS:
            done = False
            for pid, val in alts:
                if self._set_param(pid, val):
                    log.info(f'  {pid} = {val}')
                    done = True
                    break
            if done:
                continue
            names = ' / '.join(p for p, _ in alts)
            if required:
                log.error(f'  Không đặt được {names}')
                ok = False
            else:
                log.info(f'  Bỏ qua {names} (firmware không có tham số này)')

        # 3) Reboot để SCR_ENABLE có hiệu lực
        if ok and self.reboot:
            req = CommandLong.Request()
            req.command = 246   # MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
            req.param1 = 1.0
            res = self._call(self.cli_cmd, req)
            if res is not None and res.success:
                log.info('Đã gửi lệnh reboot. Chờ khoảng 10 s rồi chạy mission. '
                         'Trên console GCS sẽ thấy dòng "PID passthrough script loaded".')
            else:
                log.warn('Reboot bị từ chối (đang armed?). Hãy reboot SITL thủ công.')
        elif ok:
            log.warn('Đã lưu tham số vào eeprom.bin. HÃY TẮT (Ctrl+C) VÀ CHẠY LẠI '
                     'launch mô phỏng để SCR_ENABLE có hiệu lực. Không reboot qua '
                     'MAVLink được vì SITL chạy qua ros2 launch sẽ bị crash.')
        return ok


def main():
    rclpy.init()
    node = SetupSitl()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
