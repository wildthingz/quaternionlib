"""Render media/gimbal_flip.gif: the same smooth motion driving two physical gimbals.

Left gimbal: angles from a standard stateless converter (SciPy, same behaviour as Eigen/GLM).
Right gimbal: angles from QuaternionLib. Both describe the same orientation at every frame;
only the motor commands differ. Bottom: how far the busiest motor must turn per frame.

    pip install . matplotlib pillow scipy && python scripts/make_readme_animation.py
"""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from scipy.spatial.transform import Rotation

import quaternionlib as ql

OUT = Path(__file__).resolve().parent.parent / "media" / "gimbal_flip.gif"
FRAMES, FPS, SLEW = 120, 20, 30   # SLEW: slow-motion frames for the stateless motors' one-frame jump
STATELESS, QUATLIB = "#f47230", "#257de0"
INK, INK_2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"

# --- The motion: one smooth climb over the top (pitch -30 -> 210 at constant rate) ---
pitch_in = np.linspace(-30, 210, FRAMES)
rots = Rotation.from_euler("ZYX", np.c_[np.full(FRAMES, 25.0), pitch_in, np.full(FRAMES, 15.0)], degrees=True)

stateless = np.degrees(np.unwrap(rots.as_euler("ZYX"), axis=0))  # unwrap: be generous to it
conv = ql.Converter(ql.RotationOrder.ZYX)
quatlib = np.degrees([conv.update(q).angles for q in rots.as_quat()])


def motor_step(angles):
    """Largest single-axis change from the previous frame (deg)."""
    return np.r_[0, np.abs(np.diff(angles, axis=0)).max(axis=1)]


step_sl, step_ql = motor_step(stateless), motor_step(quatlib)
flip = int(np.argmax(step_sl))
# Timeline of (frame, slew): at the flip, time stops and the stateless motors' one-frame jump plays
# in slow motion, because a real gimbal has to physically turn through it.
ease = (1 - np.cos(np.linspace(0, np.pi, SLEW))) / 2
timeline = ([(i, None) for i in range(flip)] + [(flip, a) for a in ease]
            + [(i, None) for i in range(flip, FRAMES)] + [(FRAMES - 1, None)] * 10)

# --- Gimbal geometry (ZYX): outer ring turns about Z, middle about Y, inner about X ---
t = np.linspace(0, 2 * np.pi, 64)
c, s, z = np.cos(t), np.sin(t), np.zeros_like(t)
RINGS = [np.c_[z, c, s] * 1.0,    # outer: YZ plane, pivots on Z (base) and Y (middle ring)
         np.c_[c, s, z] * 0.84,   # middle: XY plane, pivots on Y and X
         np.c_[c, z, s] * 0.68]   # inner: XZ plane, pivots on X
# Payload: a small dart, nose along +X, wings along Y, fin along +Z
DART = [np.array(p) * 0.5 for p in (
    [[1, 0, 0], [-0.6, 0.55, 0], [-0.35, 0, 0], [-0.6, -0.55, 0], [1, 0, 0]],
    [[-0.35, 0, 0], [-0.6, 0, 0.4], [-0.1, 0, 0]],
)]


def ring_frames(yaw, pitch, roll):
    rz = Rotation.from_euler("Z", yaw, degrees=True)
    ry = rz * Rotation.from_euler("Y", pitch, degrees=True)
    rx = ry * Rotation.from_euler("X", roll, degrees=True)
    return [rz, ry, rx]


fig = plt.figure(figsize=(9.6, 6.4), dpi=100, facecolor="white")
fig.text(0.5, 0.955, "One smooth motion through pitch 90°. Two ways to drive the motors.",
         ha="center", color=INK, fontsize=14, weight="bold")

panels = []
for idx, (name, color, data) in enumerate([("Stateless converter (SciPy / Eigen style)", STATELESS, stateless),
                                           ("QuaternionLib", QUATLIB, quatlib)]):
    ax = fig.add_axes([0.02 + idx * 0.49, 0.36, 0.47, 0.55], projection="3d")
    ax.set_axis_off()
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=18, azim=40)
    lim = 1.05
    ax.set_xlim(-lim, lim), ax.set_ylim(-lim, lim), ax.set_zlim(-lim, lim)
    ax.plot([0, 0], [0, 0], [-1.35, -1.0], color=INK_2, lw=3)  # stand
    rings = [ax.plot([], [], [], color=color, lw=w, solid_capstyle="round")[0] for w in (4.5, 3.5, 2.5)]
    dart = [ax.plot([], [], [], color=INK, lw=2)[0] for _ in DART]
    fig.text(0.255 + idx * 0.49, 0.885, name, ha="center", color=INK, fontsize=11.5, weight="bold")
    readout = fig.text(0.255 + idx * 0.49, 0.37, "", ha="center", color=INK_2, fontsize=10.5, family="monospace")
    panels.append((rings, dart, readout, data))

flip_note = fig.text(0.255, 0.865, "", ha="center", va="top", color=INK, fontsize=11.5, weight="bold")

# --- Strip chart: per-frame motor step ---
ch = fig.add_axes([0.08, 0.08, 0.88, 0.22])
ch.set_xlim(0, FRAMES - 1), ch.set_ylim(0, 190)
ch.set_yticks([0, 90, 180]), ch.set_xticks([])
ch.tick_params(colors=INK_2, labelsize=9, length=0)
for sp in ("top", "right"):
    ch.spines[sp].set_visible(False)
for sp in ("left", "bottom"):
    ch.spines[sp].set_color(GRID)
ch.grid(axis="y", color=GRID, lw=0.8)
ch.set_ylabel("deg / frame", color=INK_2, fontsize=9)
ch.set_title("Fastest gimbal motor: how far it must turn each frame", color=INK, fontsize=10.5, loc="left")
ch.set_xlabel("time", color=INK_2, fontsize=9, loc="right")
line_sl, = ch.plot([], [], color=STATELESS, lw=2)
line_ql, = ch.plot([], [], color=QUATLIB, lw=2)
cursor = ch.axvline(0, color=INK_2, lw=1, ls=":")
peak = ch.text(flip + 2, step_sl[flip] - 12, "", color=INK, fontsize=10, va="top")
ch.text(2, step_ql.max() + 8, "QuaternionLib: steady", color=INK, fontsize=10)


def draw(k):
    i, slew = timeline[k]
    for n, (rings, dart, readout, data) in enumerate(panels):
        angles = data[i]
        if slew is not None:  # left: motors mid-jump; right: holds the previous frame
            angles = data[i - 1] + slew * (data[i] - data[i - 1]) if n == 0 else data[i - 1]
        frames = ring_frames(*angles)
        for line, ring, r in zip(rings, RINGS, frames):
            p = r.apply(ring)
            line.set_data_3d(p[:, 0], p[:, 1], p[:, 2])
        for line, shape in zip(dart, DART):
            p = frames[2].apply(shape)
            line.set_data_3d(p[:, 0], p[:, 1], p[:, 2])
        y, p_, r_ = angles
        readout.set_text(f"yaw {y:7.1f}°   pitch {p_:6.1f}°   roll {r_:7.1f}°")
    flip_note.set_text("" if slew is None else
                       f"Motors must spin {step_sl[flip]:.0f}° in one frame\n(slow motion)")
    xs = np.arange(i + 1)
    line_sl.set_data(xs, step_sl[: i + 1])
    line_ql.set_data(xs, step_ql[: i + 1])
    cursor.set_xdata([xs[-1]] * 2)
    peak.set_text(f"Stateless: {step_sl[flip]:.0f}° in one frame" if xs[-1] >= flip else "")
    return []


anim = FuncAnimation(fig, draw, frames=len(timeline))
anim.save(OUT, writer=PillowWriter(fps=FPS))
print(f"wrote {OUT} ({OUT.stat().st_size / 1e6:.1f} MB), flip at frame {flip}: "
      f"stateless {step_sl[flip]:.0f} deg, quaternionlib max {step_ql.max():.1f} deg/frame")
