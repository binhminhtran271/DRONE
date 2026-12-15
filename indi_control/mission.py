"""Nhiệm vụ bay bằng bộ INDI, cùng kịch bản với pid_control (hover 3 m / bay tròn R = 5 m).

    ros2 run drone_control indi_hover_mission           # chưa làm mượt: kT cố định
    ros2 run drone_control indi_hover_mission_calib     # đã làm mượt: tự đo kT
    ros2 run drone_control indi_circle_mission          # chưa làm mượt: kT cố định, nhảy bậc
    ros2 run drone_control indi_circle_mission_calib    # đã làm mượt: tự đo kT, tăng/giảm tốc mềm

Log: ~/UAVLogs/indi[_hover][_calib]_<thời gian>/  (cùng định dạng với PID → pid_plot --compare)
"""

from __future__ import annotations

from ..pid_control.pid_circle_mission import PidCircleMission, _run
from .controllers import AttitudeController, PositionController


class INDIMission(PidCircleMission):
    CTRL_NAME = 'indi'

    def _make_controllers(self):
        return PositionController(self.params), AttitudeController(self.params)


def main():
    _run(auto_calib=False, node_cls=INDIMission)


def main_calib():
    _run(auto_calib=True, node_cls=INDIMission)


def main_hover():
    _run(auto_calib=False, mission='hover', node_cls=INDIMission)


def main_hover_calib():
    _run(auto_calib=True, mission='hover', node_cls=INDIMission)


if __name__ == '__main__':
    main()
