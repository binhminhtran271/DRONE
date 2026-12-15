"""Bộ điều khiển INDI (Incremental Nonlinear Dynamic Inversion) 2 tầng cho x500.

Dùng chung node nhiệm vụ, mixer, quỹ đạo, chuyển quyền qua Lua và log với pid_control,
chỉ thay tầng vị trí (kèm khối tạo quaternion mong muốn) và tầng tư thế.
Xem README.md trong cùng thư mục để biết chi tiết công thức và tham số.
"""
