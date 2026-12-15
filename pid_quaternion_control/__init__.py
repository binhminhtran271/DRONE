"""Bộ điều khiển PID chia tầng với vòng góc Quaternion ở vòng trong cho x500.

Dùng chung node nhiệm vụ, tầng vị trí, mixer, quỹ đạo, chuyển quyền qua Lua và log
với pid_control; chỉ thay tầng góc trong AttitudeController từ Euler angles sang Quaternion.
Xem README.md trong cùng thư mục để biết chi tiết.
"""
