"""Vẽ đồ thị từ một lần chạy trong ~/UAVLogs.

Mỗi lần chạy là một thư mục (xem HUONG_DAN_CHAY.md, mục A8):
    planned_path.csv, actual_path.csv, control_log.csv, motors.csv

Cách dùng:
    ros2 run drone_control pid_plot                       # lần chạy mới nhất
    ros2 run drone_control pid_plot ~/UAVLogs/pid_calib_20261202_211916
    ros2 run drone_control pid_plot --list                # liệt kê các lần chạy
    ros2 run drone_control pid_plot -n 2                  # lần chạy thứ 2 tính từ mới nhất
    ros2 run drone_control pid_plot --show                # mở cửa sổ ngoài việc lưu PNG
    ros2 run drone_control pid_plot --compare 3 2 1       # so sánh 2–4 lần chạy (số trong --list)
        → ~/UAVLogs/compare/<A>__vs__<B>__vs__<C>.png

Ảnh PNG được lưu vào thư mục con plots/ của lần chạy đó:
    1_trajectory.png  quỹ đạo plan vs actual (3D, mặt phẳng XY, x/y/z theo thời gian, sai số)
    2_attitude.png    góc roll/pitch/yaw và tốc độ góc p/q/r so với giá trị đặt
    3_wrench.png      lực đẩy T và moment Mx/My/Mz (PID yêu cầu vs sau mixer, cả chuyến bay)
    4_motors.png      PWM, tốc độ (rpm) và lực của 4 động cơ, cờ bão hòa

File thiếu hoặc cột thiếu (log cũ) thì bỏ qua phần đồ thị tương ứng.
"""

from __future__ import annotations

import argparse
import glob
import os
import sys

import matplotlib
import numpy as np
import pandas as pd

DEFAULT_ROOT = os.path.expanduser('~/UAVLogs')
MOTOR_NAMES = ['M1 trước-phải', 'M2 sau-trái', 'M3 trước-trái', 'M4 sau-phải']
MOTOR_COLORS = ['tab:red', 'tab:blue', 'tab:green', 'tab:orange']
PHASE_LABELS = {
    'FLY_TO_START': 'tới điểm đầu', 'CIRCLE': 'bay tròn', 'FLY_TO_CENTER': 'về tâm',
    'HOVER': 'hover', 'ENGAGE': 'engage',
}


# ───────────────────────── tìm và đọc log ─────────────────────────

def list_runs(root: str) -> list[str]:
    """Các thư mục lần chạy (có planned_path.csv hoặc control_log.csv), cũ → mới."""
    runs = [d for d in glob.glob(os.path.join(root, '*')) if os.path.isdir(d) and (
        os.path.isfile(os.path.join(d, 'control_log.csv'))
        or os.path.isfile(os.path.join(d, 'planned_path.csv')))]
    return sorted(runs, key=os.path.getmtime)


class _Log(pd.DataFrame):
    """DataFrame trả về mảng numpy khi lấy một cột (df['x'] hoặc df.x).

    matplotlib 3.5 (Ubuntu 22.04) không nhận Series của pandas ≥ 2 khi vẽ.
    """

    def __getitem__(self, key):
        r = super().__getitem__(key)
        return np.asarray(r) if isinstance(r, pd.Series) else r

    def __getattr__(self, name):
        if name in self.columns:
            return self[name]
        return super().__getattr__(name)


def _read(run: str, name: str) -> pd.DataFrame | None:
    fn = os.path.join(run, name)
    if not os.path.isfile(fn):
        print(f'  (không có {name}, bỏ qua)')
        return None
    df = pd.read_csv(fn)
    if df.empty:
        print(f'  ({name} rỗng, bỏ qua)')
        return None
    return _Log(df)


def _path_time(df: pd.DataFrame) -> np.ndarray:
    t = np.asarray(df['time_sec']) + np.asarray(df['time_nsec']) * 1e-9
    return t


def _has(df: pd.DataFrame | None, cols) -> bool:
    return df is not None and all(c in df.columns for c in cols)


# ───────────────────────── tiện ích vẽ ─────────────────────────

def _shade_pid(ax, t: np.ndarray, active: np.ndarray, label: bool = False):
    """Tô nền các khoảng PID đang điều khiển."""
    if len(t) == 0:
        return
    active = active.astype(bool)
    edges = np.flatnonzero(np.diff(active.astype(int))) + 1
    starts = [0] + edges.tolist()
    ends = edges.tolist() + [len(t)]
    first = True
    for s, e in zip(starts, ends):
        if active[s]:
            ax.axvspan(t[s], t[e - 1], color='tab:green', alpha=0.08,
                       label='PID điều khiển' if (label and first) else None)
            first = False


def _phase_marks(ax, t: np.ndarray, phase: pd.Series):
    """Vạch dọc tại các lần đổi pha PID, kèm tên pha."""
    ph = np.asarray(phase)
    idx = [0] + (np.flatnonzero(ph[1:] != ph[:-1]) + 1).tolist()
    idx = [i for i in idx if ph[i] != 'ENGAGE']   # ENGAGE chỉ 30 ms, nhãn đè lên pha sau
    ymax = ax.get_ylim()[1]
    for i in idx:
        ax.axvline(t[i], color='0.6', lw=0.8, ls=':')
        ax.text(t[i], ymax, ' ' + PHASE_LABELS.get(ph[i], ph[i].lower()),
                fontsize=7, color='0.4', va='top', rotation=90)


def _finish(fig, out_dir: str, name: str, saved: list):
    fn = os.path.join(out_dir, name)
    fig.savefig(fn, dpi=130)
    saved.append(fn)


# ───────────────────────── 1. quỹ đạo ─────────────────────────

def plot_trajectory(plt, run, plan, act, ctrl, out_dir, saved):
    if plan is None and act is None and ctrl is None:
        return
    fig = plt.figure(figsize=(16, 10))
    fig.suptitle(f'Quỹ đạo — {os.path.basename(run)}', fontweight='bold')
    gs = fig.add_gridspec(3, 3)

    ax3 = fig.add_subplot(gs[0:2, 0], projection='3d')
    axy = fig.add_subplot(gs[2, 0])
    if plan is not None:
        ax3.plot(plan.x, plan.y, plan.z, 'r--', lw=1.5, label='plan')
        axy.plot(plan.x, plan.y, 'r--', lw=1.5, label='plan')
    if act is not None:
        ax3.plot(act.x, act.y, act.z, 'b-', lw=1, label='actual')
        axy.plot(act.x, act.y, 'b-', lw=1, label='actual')
    ax3.set_xlabel('x (m)')
    ax3.set_ylabel('y (m)')
    ax3.set_zlabel('z (m)')
    ax3.legend(fontsize=8)
    axy.set_aspect('equal', adjustable='datalim')
    axy.set_xlabel('x (m)')
    axy.set_ylabel('y (m)')
    axy.set_title('Mặt phẳng XY')
    axy.grid(alpha=0.3)
    axy.legend(fontsize=8)

    if _has(ctrl, ['x', 'x_d']):
        # control_log: plan và actual cùng một mốc thời gian, chỉ trong pha PID
        t = np.asarray(ctrl.t)
        for k, c in enumerate('xyz'):
            ax = fig.add_subplot(gs[k, 1])
            ax.plot(t, ctrl[f'{c}_d'], 'r--', lw=1.5, label=f'{c} plan')
            ax.plot(t, ctrl[c], 'b-', lw=1, label=f'{c} actual')
            ax.set_ylabel(f'{c} (m)')
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8, loc='upper right')
            if k == 0:
                ax.set_title('Vị trí trong pha PID (control_log)')
                _phase_marks(ax, t, ctrl.phase)
        ax.set_xlabel('t (s)')

        e_xyz = np.vstack([ctrl[c] - ctrl[f'{c}_d'] for c in 'xyz'])
        e = np.linalg.norm(e_xyz, axis=0)
        e_xy = np.linalg.norm(e_xyz[:2], axis=0)
        ax = fig.add_subplot(gs[0, 2])
        ax.plot(t, e, 'k-', lw=1, label='|e| 3D')
        ax.plot(t, e_xy, 'tab:purple', lw=0.8, alpha=0.7, label='|e| XY')
        ax.plot(t, np.abs(e_xyz[2]), 'tab:green', lw=0.8, alpha=0.7, label='|e| z')
        ax.set_title(f'Sai số vị trí: max {e.max():.3f} m, RMS {np.sqrt((e ** 2).mean()):.3f} m')
        ax.set_ylabel('m')
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)

        if _has(ctrl, ['vx', 'vx_d']):
            ax = fig.add_subplot(gs[1, 2])
            sp = np.hypot(ctrl.vx, ctrl.vy)
            sp_d = np.hypot(ctrl.vx_d, ctrl.vy_d)
            ax.plot(t, sp_d, 'r--', lw=1.5, label='|v_xy| plan')
            ax.plot(t, sp, 'b-', lw=1, label='|v_xy| actual')
            ax.plot(t, ctrl.vz, 'tab:green', lw=0.8, label='vz actual')
            ax.set_ylabel('m/s')
            ax.set_title('Vận tốc')
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8)

        # bảng tóm tắt theo pha
        ax = fig.add_subplot(gs[2, 2])
        ax.axis('off')
        rows = []
        for ph, g in ctrl.groupby('phase', sort=False):
            if ph == 'ENGAGE':
                continue
            ee = e[g.index]
            rows.append([PHASE_LABELS.get(ph, ph.lower()), f'{g.t.iloc[-1] - g.t.iloc[0]:.1f}',
                         f'{ee.max():.3f}', f'{np.sqrt((ee ** 2).mean()):.3f}'])
        tb = ax.table(cellText=rows, colLabels=['pha', 'thời gian (s)', 'max |e| (m)',
                                                'RMS (m)'], loc='center')
        tb.auto_set_font_size(False)
        tb.set_fontsize(9)
        tb.scale(1, 1.4)
    elif plan is not None and act is not None:
        # log cũ: chỉ có planned/actual, vẽ theo thời gian ROS
        t0 = min(_path_time(plan)[0], _path_time(act)[0])
        for k, c in enumerate('xyz'):
            ax = fig.add_subplot(gs[k, 1:])
            ax.plot(_path_time(plan) - t0, plan[c], 'r--', label=f'{c} plan')
            ax.plot(_path_time(act) - t0, act[c], 'b-', label=f'{c} actual')
            ax.set_ylabel(f'{c} (m)')
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8)
        ax.set_xlabel('t (s)')

    fig.tight_layout()
    _finish(fig, out_dir, '1_trajectory.png', saved)


# ───────────────────────── 2. tư thế ─────────────────────────

def plot_attitude(plt, run, ctrl, out_dir, saved):
    if not _has(ctrl, ['roll_deg', 'roll_d_deg', 'p', 'p_d']):
        return
    t = np.asarray(ctrl.t)
    fig, axs = plt.subplots(3, 2, figsize=(16, 9), sharex=True)
    fig.suptitle(f'Tư thế (pha PID) — {os.path.basename(run)}', fontweight='bold')
    for k, (a, r, name) in enumerate([('roll', 'p', 'Roll'), ('pitch', 'q', 'Pitch'),
                                      ('yaw', 'r', 'Yaw')]):
        ax = axs[k, 0]
        ax.plot(t, ctrl[f'{a}_d_deg'], 'r--', lw=1.2, label=f'{a} đặt')
        ax.plot(t, ctrl[f'{a}_deg'], 'b-', lw=1, label=f'{a} thực')
        ax.set_ylabel(f'{name} (°)')
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='upper right')
        ax = axs[k, 1]
        ax.plot(t, ctrl[f'{r}_d'], 'r--', lw=1.2, label=f'{r} đặt')
        ax.plot(t, ctrl[r], 'b-', lw=1, label=f'{r} thực')
        ax.set_ylabel(f'{r} (rad/s)')
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='upper right')
    axs[0, 0].set_title('Góc Euler')
    axs[0, 1].set_title('Tốc độ góc thân (FLU)')
    _phase_marks(axs[0, 0], t, ctrl.phase)
    for ax in axs[-1]:
        ax.set_xlabel('t (s)')
    fig.tight_layout()
    _finish(fig, out_dir, '2_attitude.png', saved)


# ───────────────────────── 3. lực đẩy và moment ─────────────────────────

def plot_wrench(plt, run, ctrl, motors, out_dir, saved):
    has_ctrl = _has(ctrl, ['T', 'Mx', 'My', 'Mz'])
    has_mot = _has(motors, ['T', 'Mx', 'My', 'Mz', 'pid_active'])
    if not (has_ctrl or has_mot):
        return
    ncol = int(has_ctrl) + int(has_mot)
    fig, axs = plt.subplots(4, ncol, figsize=(8 * ncol, 10), squeeze=False)
    fig.suptitle(f'Lực đẩy và moment — {os.path.basename(run)}', fontweight='bold')
    labels = [('T', 'T (N)'), ('Mx', 'Mx (N·m)'), ('My', 'My (N·m)'), ('Mz', 'Mz (N·m)')]
    col = 0
    if has_ctrl:
        t = np.asarray(ctrl.t)
        mixed = _has(ctrl, ['T_mix'])
        for k, (c, yl) in enumerate(labels):
            ax = axs[k, col]
            ax.plot(t, ctrl[c], 'r-', lw=1, label='PID yêu cầu')
            if mixed:
                ax.plot(t, ctrl[f'{c}_mix'], 'b--', lw=1, label='sau mixer')
            ax.set_ylabel(yl)
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8, loc='upper right')
        axs[0, col].set_title('Pha PID (control_log)')
        _phase_marks(axs[0, col], t, ctrl.phase)
        axs[-1, col].set_xlabel('t (s)')
        col += 1
    if has_mot:
        t = np.asarray(motors.t)
        for k, (c, yl) in enumerate(labels):
            ax = axs[k, col]
            ax.plot(t, motors[c], 'k-', lw=0.8)
            _shade_pid(ax, t, np.asarray(motors.pid_active), label=(k == 0))
            ax.set_ylabel(yl)
            ax.grid(alpha=0.3)
        axs[0, col].legend(fontsize=8, loc='upper right')
        axs[0, col].set_title('Cả chuyến bay, tính từ PWM thật của FC (motors.csv)')
        axs[-1, col].set_xlabel('t (s)')
    fig.tight_layout()
    _finish(fig, out_dir, '3_wrench.png', saved)


# ───────────────────────── 4. động cơ ─────────────────────────

def plot_motors(plt, run, ctrl, motors, out_dir, saved):
    src = motors if _has(motors, ['pwm1', 'rpm1', 'F1']) else None
    from_ctrl = src is None and _has(ctrl, ['pwm1', 'F1'])
    if src is None and not from_ctrl:
        return
    df = src if src is not None else ctrl
    t = np.asarray(df.t)
    has_rpm = 'rpm1' in df.columns
    has_lim = _has(ctrl, ['lim_roll', 'lim_thrust_up'])
    rows = 2 + int(has_rpm) + int(has_lim)
    fig, axs = plt.subplots(rows, 1, figsize=(15, 3 * rows), sharex=(not has_lim))
    fig.suptitle(f'Động cơ — {os.path.basename(run)}'
                 + ('' if src is not None else ' (chỉ pha PID, log không có motors.csv)'),
                 fontweight='bold')
    groups = [('pwm', 'PWM (µs)')] + ([('rpm', 'Tốc độ (rpm)')] if has_rpm else []) \
        + [('F', 'Lực từng động cơ (N)')]
    for ax, (pre, yl) in zip(axs, groups):
        for i in range(4):
            ax.plot(t, df[f'{pre}{i + 1}'], color=MOTOR_COLORS[i], lw=0.9, label=MOTOR_NAMES[i])
        if 'pid_active' in df.columns:
            _shade_pid(ax, t, np.asarray(df.pid_active), label=(pre == 'pwm'))
        ax.set_ylabel(yl)
        ax.grid(alpha=0.3)
    axs[0].legend(fontsize=8, ncol=5, loc='upper right')
    if has_rpm:
        ax = axs[1].secondary_yaxis('right', functions=(lambda r: r * 2 * np.pi / 60,
                                                        lambda w: w * 60 / (2 * np.pi)))
        ax.set_ylabel('ω (rad/s)')
    axs[len(groups) - 1].set_xlabel('t (s)')
    if has_lim:
        ax = axs[-1]
        tc = np.asarray(ctrl.t)
        names = ['lim_roll', 'lim_pitch', 'lim_yaw', 'lim_thrust_up', 'lim_thrust_low',
                 'lim_tilt']
        for k, n in enumerate(names):
            ax.fill_between(tc, k, k + 0.8 * np.asarray(ctrl[n]), step='mid', alpha=0.7)
        ax.set_yticks(np.arange(len(names)) + 0.4)
        ax.set_yticklabels([n.replace('lim_', '') for n in names])
        n_sat = int(ctrl[names].to_numpy().any(axis=1).sum())
        ax.set_title(f'Cờ bão hòa mixer (pha PID): {n_sat}/{len(ctrl)} chu kỳ có cờ')
        ax.set_xlim(axs[0].get_xlim())   # cùng trục thời gian với các ô trên
        ax.set_xlabel('t (s)')
        ax.grid(alpha=0.3)
    fig.tight_layout()
    _finish(fig, out_dir, '4_motors.png', saved)


# ───────────────────────── 5. so sánh hai lần chạy ─────────────────────────

def _metrics(ctrl) -> dict:
    """Sai số và nghiêng theo từng pha (bỏ ENGAGE)."""
    e = np.linalg.norm(np.vstack([ctrl[c] - ctrl[f'{c}_d'] for c in 'xyz']), axis=0)
    tilt = np.degrees(np.arccos(np.clip(
        np.cos(np.radians(ctrl.roll_deg)) * np.cos(np.radians(ctrl.pitch_deg)), -1, 1)))
    out = {}
    phases = [p for p in dict.fromkeys(np.asarray(ctrl.phase)) if p != 'ENGAGE']
    for ph in phases + ['__all__']:
        m = np.ones(len(e), bool) if ph == '__all__' else (np.asarray(ctrl.phase) == ph)
        if m.any():
            out[ph] = (e[m].max(), np.sqrt((e[m] ** 2).mean()), tilt[m].max())
    return out, e, tilt


def plot_compare(plt, run_dirs, out_fn):
    """So sánh 2–4 lần chạy (vd. PID / ADRC / SMC, hoặc nhảy bậc / tăng tốc mềm)."""
    runs = []
    for run in run_dirs:
        ctrl = _read(run, 'control_log.csv')
        if not _has(ctrl, ['x', 'x_d', 'roll_deg', 'T']):
            print(f'{run}: thiếu control_log.csv, không so sánh được', file=sys.stderr)
            return False
        runs.append((os.path.basename(run), ctrl, _read(run, 'motors.csv')))
    colors = ['tab:red', 'tab:blue', 'tab:green', 'tab:purple']

    fig = plt.figure(figsize=(17, 11))
    fig.suptitle('So sánh: ' + '  vs  '.join(r[0] for r in runs), fontweight='bold')
    gs = fig.add_gridspec(3, 3)
    axy = fig.add_subplot(gs[0:2, 0])
    ae = fig.add_subplot(gs[0, 1:])
    at = fig.add_subplot(gs[1, 1:], sharex=ae)
    aT = fig.add_subplot(gs[2, 1:], sharex=ae)
    atab = fig.add_subplot(gs[2, 0])
    atab.axis('off')

    rows, phase_names = [], []
    for k, (name, ctrl, _m) in enumerate(runs):
        t = np.asarray(ctrl.t) - np.asarray(ctrl.t)[0]   # t = 0 lúc PID chiếm quyền
        met, e, tilt = _metrics(ctrl)
        c = colors[k]
        if k == 0:
            axy.plot(ctrl.x_d, ctrl.y_d, 'k--', lw=1, label='plan (lần 1)')
        axy.plot(ctrl.x, ctrl.y, color=c, lw=1, label=name)
        rms = np.sqrt((e ** 2).mean())
        ae.plot(t, e, color=c, lw=1, label=f'{name}: max {e.max():.3f} m, RMS {rms:.3f} m')
        at.plot(t, tilt, color=c, lw=1, label=f'{name}: max {tilt.max():.1f}°')
        aT.plot(t, ctrl['T_mix'] if 'T_mix' in ctrl.columns else ctrl['T'], color=c, lw=0.8,
                label=name)
        for ph, (emax, erms, tmax) in met.items():
            if ph not in phase_names:
                phase_names.append(ph)
        rows.append(met)

    axy.set_aspect('equal', adjustable='datalim')
    axy.set_title('Mặt phẳng XY (pha điều khiển)')
    axy.set_xlabel('x (m)')
    axy.set_ylabel('y (m)')
    axy.grid(alpha=0.3)
    axy.legend(fontsize=8)
    ae.set_title('Sai số vị trí |e| (t = 0 lúc bộ điều khiển ROS chiếm quyền)')
    ae.set_ylabel('m')
    at.set_title('Góc nghiêng')
    at.set_ylabel('°')
    aT.set_title('Lực đẩy tổng T (sau mixer)')
    aT.set_ylabel('N')
    aT.set_xlabel('t (s)')
    for ax in (ae, at, aT):
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='upper right')

    cell = []
    for ph in phase_names:
        label = 'cả pha điều khiển' if ph == '__all__' else PHASE_LABELS.get(ph, ph.lower())
        r = [label]
        for met in rows:
            r += [f'{met[ph][0]:.3f}', f'{met[ph][2]:.1f}'] if ph in met else ['–', '–']
        cell.append(r)
    heads = ['pha']
    for k in range(len(runs)):
        heads += [f'max|e| {k + 1} (m)', f'nghiêng {k + 1} (°)']
    tb = atab.table(cellText=cell, colLabels=heads, loc='center')
    tb.auto_set_font_size(False)
    tb.set_fontsize(8 if len(runs) <= 2 else 7)
    tb.scale(1, 1.4)
    atab.set_title('\n'.join(f'{k + 1} = {r[0]}' for k, r in enumerate(runs)), fontsize=8)

    fig.tight_layout()
    fig.savefig(out_fn, dpi=130)
    print(f'  Đã lưu {out_fn}')
    return True


def _resolve(spec: str, runs: list, root: str) -> str | None:
    """'3' → lần chạy thứ 3 tính từ mới nhất; tên thư mục hoặc đường dẫn → thư mục đó."""
    if spec.isdigit():
        n = int(spec)
        return runs[-n] if 1 <= n <= len(runs) else None
    for cand in (os.path.expanduser(spec), os.path.join(root, spec)):
        if os.path.isdir(cand):
            return os.path.abspath(cand)
    return None


# ───────────────────────── main ─────────────────────────

def main(argv=None):
    ap = argparse.ArgumentParser(description='Vẽ đồ thị một lần chạy trong ~/UAVLogs.')
    ap.add_argument('run', nargs='?', help='thư mục lần chạy (mặc định: mới nhất)')
    ap.add_argument('--root', default=DEFAULT_ROOT, help='thư mục gốc (mặc định ~/UAVLogs)')
    ap.add_argument('-n', type=int, default=1, help='lần chạy thứ n tính từ mới nhất')
    ap.add_argument('--list', action='store_true', help='liệt kê các lần chạy rồi thoát')
    ap.add_argument('--show', action='store_true', help='mở cửa sổ đồ thị')
    ap.add_argument('--compare', nargs='+', metavar='RUN',
                    help='so sánh 2–4 lần chạy (số thứ tự trong --list, tên hoặc đường dẫn)')
    args = ap.parse_args(argv)

    root = os.path.expanduser(args.root)
    runs = list_runs(root)
    if args.list:
        if not runs:
            print(f'Không có lần chạy nào trong {root}')
        for k, r in enumerate(reversed(runs), 1):
            print(f'{k:3d}  {os.path.basename(r)}')
        return 0

    if args.compare:
        if not 2 <= len(args.compare) <= 4:
            print('--compare cần 2–4 lần chạy', file=sys.stderr)
            return 1
        sel = [_resolve(s, runs, root) for s in args.compare]
        if any(r is None for r in sel):
            print(f'Không tìm thấy lần chạy {args.compare}. Xem --list', file=sys.stderr)
            return 1
        if not args.show:
            matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        out_dir = os.path.join(root, 'compare')
        os.makedirs(out_dir, exist_ok=True)
        out_fn = os.path.join(out_dir, '__vs__'.join(os.path.basename(r) for r in sel) + '.png')
        print('So sánh:\n  ' + '\n  '.join(sel))
        if not plot_compare(plt, sel, out_fn):
            return 1
        if args.show:
            plt.show()
        return 0

    if args.run:
        run = os.path.abspath(os.path.expanduser(args.run))
    else:
        if len(runs) < args.n:
            print(f'Không tìm thấy lần chạy thứ {args.n} trong {root}', file=sys.stderr)
            return 1
        run = runs[-args.n]
    if not os.path.isdir(run):
        print(f'Không có thư mục {run}', file=sys.stderr)
        return 1

    if not args.show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    print(f'Đọc {run}')
    plan = _read(run, 'planned_path.csv')
    act = _read(run, 'actual_path.csv')
    ctrl = _read(run, 'control_log.csv')
    motors = _read(run, 'motors.csv')

    out_dir = os.path.join(run, 'plots')
    os.makedirs(out_dir, exist_ok=True)
    saved: list = []
    plot_trajectory(plt, run, plan, act, ctrl, out_dir, saved)
    plot_attitude(plt, run, ctrl, out_dir, saved)
    plot_wrench(plt, run, ctrl, motors, out_dir, saved)
    plot_motors(plt, run, ctrl, motors, out_dir, saved)

    for fn in saved:
        print(f'  Đã lưu {fn}')
    if not saved:
        print('Không có dữ liệu để vẽ.')
        return 1
    if args.show:
        plt.show()
    return 0


if __name__ == '__main__':
    sys.exit(main())
