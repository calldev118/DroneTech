"""Draw a quadcopter in 3D at any attitude (book Chapter 4, Lab 4.1).

  python3 attitude_viz.py --roll 20 --pitch 10 --yaw 30      # one attitude
  python3 attitude_viz.py --sequence --yaw 40 --pitch 25 --roll 30
                                       # yaw, then pitch, then roll, step by step
  python3 attitude_viz.py --log ../sitl/sample_attitude.csv  # replay a flight
  python3 attitude_viz.py --live tcp:127.0.0.1:5763          # live from SITL
Add --save picture.png to write a file instead of opening a window.

The drone is drawn in NED, but the plot shows East to the right, North into
the page and Up upwards, because "down" pointing up on the screen confuses
everybody.  Red arm = front.  Arrows: x_b (forward), y_b (right), z_b (down).
"""
import argparse
import csv

import numpy as np
import matplotlib.pyplot as plt

import rotlib as rl

ARM_M = 0.225            # RD-2: 450 mm motor-to-motor diagonal
PROP_R_M = 0.12          # 10-inch propeller radius (drawing only)
COLORS = {"front": "#b83227", "rear": "#1d4e89", "body": "#333333",
          "x": "#d9731a", "y": "#2a8a4a", "z": "#1d4e89"}


def ned_to_plot(p):
    """NED point(s) -> plot axes (East, North, Up)."""
    p = np.atleast_2d(p)
    return np.column_stack([p[:, 1], p[:, 0], -p[:, 2]])


def draw_quad(ax, R, origin=(0, 0, 0), scale=1.0, axes=True, colors=COLORS,
              label_axes=True, lw=2.2):
    """Draw an X quadcopter whose body-to-NED rotation matrix is R."""
    o = np.asarray(origin, float)
    arm, pr = ARM_M * scale, PROP_R_M * scale
    for k, ang in enumerate([45, 135, -135, -45]):        # FR, BR, BL, FL
        a = np.radians(ang)
        tip_b = np.array([np.cos(a), np.sin(a), 0]) * arm
        front = ang in (45, -45)
        c = colors["front"] if front else colors["rear"]
        seg = ned_to_plot(np.vstack([o, o + R @ tip_b]))
        ax.plot(*seg.T, color=c, lw=lw, solid_capstyle="round")
        t = np.linspace(0, 2 * np.pi, 40)                   # propeller disc
        disc_b = tip_b + pr * np.column_stack([np.cos(t), np.sin(t),
                                               np.zeros_like(t)])
        disc = ned_to_plot(o + disc_b @ R.T)
        ax.plot(*disc.T, color=c, lw=0.9, alpha=0.8)
    body = np.array([[0.06, 0.04, 0], [0.06, -0.04, 0], [-0.06, -0.04, 0],
                     [-0.06, 0.04, 0], [0.06, 0.04, 0]]) * scale
    ax.plot(*ned_to_plot(o + body @ R.T).T, color=colors["body"], lw=1.4)
    if axes:
        L = 0.36 * scale
        for i, (name, key) in enumerate([("x_b", "x"), ("y_b", "y"),
                                         ("z_b", "z")]):
            tip = ned_to_plot(o + R[:, i] * L)[0]
            base = ned_to_plot(o)[0]
            ax.quiver(*base, *(tip - base), color=colors[key], lw=1.8,
                      arrow_length_ratio=0.18)
            if label_axes:
                lab = ned_to_plot(o + R[:, i] * L * 1.18)[0]
                ax.text(*lab, name, color=colors[key], fontsize=9,
                        ha="center", va="center")


def setup_axes(ax, half=0.45):
    ax.set_xlim(-half, half)
    ax.set_ylim(-half, half)
    ax.set_zlim(-half, half)
    ax.set_box_aspect((1, 1, 1))
    ax.set_xlabel("East")
    ax.set_ylabel("North")
    ax.set_zlabel("Up")
    ax.view_init(elev=22, azim=-60)


def show_one(args):
    R = rl.euler_to_dcm(*np.radians([args.roll, args.pitch, args.yaw]))
    fig = plt.figure(figsize=(6, 6))
    ax = fig.add_subplot(projection="3d")
    setup_axes(ax)
    draw_quad(ax, R)
    q = rl.dcm_to_q(R)
    ax.set_title(f"roll {args.roll}°, pitch {args.pitch}°, yaw {args.yaw}°\n"
                 f"q = [{q[0]:.3f}, {q[1]:.3f}, {q[2]:.3f}, {q[3]:.3f}]")
    return fig


def show_sequence(args):
    """Yaw first, then pitch about the new y, then roll about the newest x."""
    r, p, y = np.radians([args.roll, args.pitch, args.yaw])
    steps = [("start", np.eye(3)),
             (f"1. yaw {args.yaw}°", rl.rot_z(y)),
             (f"2. pitch {args.pitch}°", rl.rot_z(y) @ rl.rot_y(p)),
             (f"3. roll {args.roll}°", rl.euler_to_dcm(r, p, y))]
    fig = plt.figure(figsize=(12, 3.6))
    for k, (title, R) in enumerate(steps):
        ax = fig.add_subplot(1, 4, k + 1, projection="3d")
        setup_axes(ax)
        draw_quad(ax, R)
        ax.set_title(title)
    return fig


def read_log(path):
    """CSV with columns t_s, qw, qx, qy, qz (from ../sitl/record_attitude.py)."""
    with open(path) as f:
        rows = [r for r in csv.DictReader(f) if r.get("qw")]
    t = np.array([float(r["t_s"]) for r in rows])
    q = np.array([[float(r[k]) for k in ("qw", "qx", "qy", "qz")]
                  for r in rows])
    return t, q


def animate(get_q, title):
    from matplotlib.animation import FuncAnimation
    fig = plt.figure(figsize=(6, 6))
    ax = fig.add_subplot(projection="3d")

    def frame(_):
        got = get_q()
        if got is None:
            return
        t, q = got
        ax.cla()
        setup_axes(ax)
        draw_quad(ax, rl.q_to_dcm(q))
        r, p, y = np.degrees(rl.q_to_euler(q))
        ax.set_title(f"{title}  t = {t:6.1f} s\n"
                     f"roll {r:6.1f}°  pitch {p:6.1f}°  yaw {y:6.1f}°")

    anim = FuncAnimation(fig, frame, interval=50, cache_frame_data=False)
    plt.show()
    return anim


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--roll", type=float, default=20)
    ap.add_argument("--pitch", type=float, default=10)
    ap.add_argument("--yaw", type=float, default=30)
    ap.add_argument("--sequence", action="store_true")
    ap.add_argument("--log")
    ap.add_argument("--live")
    ap.add_argument("--save")
    args = ap.parse_args()

    if args.live:
        from pymavlink import mavutil
        m = mavutil.mavlink_connection(args.live)
        m.wait_heartbeat()
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                0, 31, 50_000, 0, 0, 0, 0, 0)   # 20 Hz
        last = [None]

        def get_q():
            while True:
                msg = m.recv_match(type="ATTITUDE_QUATERNION", blocking=False)
                if msg is None:
                    return last[0]
                last[0] = (msg.time_boot_ms / 1000,
                           np.array([msg.q1, msg.q2, msg.q3, msg.q4]))
        animate(get_q, "live")
        return
    if args.log:
        t, q = read_log(args.log)
        idx = iter(range(0, len(t), 2))

        def get_q():
            i = next(idx, None)
            return None if i is None else (t[i], q[i])
        if args.save:          # save one frame from the middle of the flight
            i = len(t) // 2
            fig = plt.figure(figsize=(6, 6))
            ax = fig.add_subplot(projection="3d")
            setup_axes(ax)
            draw_quad(ax, rl.q_to_dcm(q[i]))
            ax.set_title(f"t = {t[i]:.1f} s")
            fig.savefig(args.save, dpi=150)
            return
        animate(get_q, "replay")
        return
    fig = show_sequence(args) if args.sequence else show_one(args)
    if args.save:
        fig.savefig(args.save, dpi=150, bbox_inches="tight")
        print("saved", args.save)
    else:
        plt.show()


if __name__ == "__main__":
    main()
