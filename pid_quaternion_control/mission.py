"""Nhiệm vụ bay bằng PID vòng trong Quaternion, cùng kịch bản với pid_control.

    ros2 run drone_control pid_quaternion_hover_mission           # kT cố định
    ros2 run drone_control pid_quaternion_hover_mission_calib     # tự đo kT khi hover
    ros2 run drone_control pid_quaternion_circle_mission          # bay tròn, kT cố định
    ros2 run drone_control pid_quaternion_circle_mission_calib    # bay tròn, tự đo kT

Log: ~/UAVLogs/pid_quaternion[_hover][_calib]_<thời gian>/  (cùng định dạng với PID → pid_plot --compare)
"""

from __future__ import annotations

from ..pid_control.pid_circle_mission import PidCircleMission, _run
from .controllers import AttitudeController, PositionController


class PIDQuaternionMission(PidCircleMission):
    CTRL_NAME = 'pid_quaternion'

    def _make_controllers(self):
        return PositionController(self.params), AttitudeController(self.params)


def main():
    _run(auto_calib=False, node_cls=PIDQuaternionMission)


def main_calib():
    _run(auto_calib=True, node_cls=PIDQuaternionMission)


def main_hover():
    _run(auto_calib=False, mission='hover', node_cls=PIDQuaternionMission)


def main_hover_calib():
    _run(auto_calib=True, mission='hover', node_cls=PIDQuaternionMission)


if __name__ == '__main__':
    main()
