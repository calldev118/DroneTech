"""Section 30.8 and Worked examples 30.10 and 30.11: frames between PX4 and ROS 2, and a
small transform tree like tf2's.

    tools/venv/bin/python labs/ch30/tf_lab.py        # under a second

PX4 works in NED (north, east, down) for the world and FRD (forward, right, down) for the
body; ROS (REP 103) uses ENU (east, north, up) and FLU (forward, left, up), and a camera's
"optical" frame has z forward, x right, y down. Converting is a fixed rotation on each side:
    R_enu_flu = A R_ned_frd B,   A = [[0,1,0],[1,0,0],[0,0,-1]],   B = diag(1,-1,-1)
Then a target seen by RD-2's camera (pitched 30 degrees down) goes through
map -> base_link -> camera_link -> camera_optical, as tf2 would chain it, and comes out
as a PX4 setpoint in NED. Writes results/tf.json.
"""
import json
import math
from pathlib import Path

import numpy as np

RES = Path(__file__).resolve().parent / "results"
A = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]], float)     # NED vector -> ENU vector
B = np.diag([1.0, -1.0, -1.0])                               # FLU vector -> FRD vector
OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)  # optical vector -> camera_link


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ned_to_enu(v):
    return A @ np.asarray(v, float)


def att_ned_frd_to_enu_flu(R_ned_frd):
    return A @ R_ned_frd @ B


def yaw_ned_to_enu(yaw):
    """PX4 heading (from north, clockwise) to ROS yaw (from east, anticlockwise)."""
    return (math.pi / 2 - yaw + math.pi) % (2 * math.pi) - math.pi


class Transform:
    """A rigid transform: rotation R and translation t (parent <- child)."""

    def __init__(self, R=None, t=(0, 0, 0)):
        self.R = np.eye(3) if R is None else np.asarray(R, float)
        self.t = np.asarray(t, float)

    def __mul__(self, o):
        return Transform(self.R @ o.R, self.R @ o.t + self.t)

    def apply(self, p):
        return self.R @ np.asarray(p, float) + self.t


class Tree:
    """parent <- child transforms, looked up through the chain, as tf2's buffer does."""

    def __init__(self):
        self.edges = {}

    def set(self, parent, child, tf):
        self.edges[child] = (parent, tf)

    def lookup(self, target, source):
        tf, frame = Transform(), source
        while frame != target:
            parent, step = self.edges[frame]
            tf = step * tf
            frame = parent
        return tf


def main():
    RES.mkdir(exist_ok=True)
    out = {}
    # 1  frame conversion: RD-2 heading 060 (north-east), pitched 10 deg nose down
    yaw, pitch = math.radians(60), math.radians(-10)
    R_ned_frd = rot_z(yaw) @ rot_y(pitch)            # PX4: z-y-x Euler, NED <- FRD
    R_enu_flu = att_ned_frd_to_enu_flu(R_ned_frd)
    fwd_ned = R_ned_frd @ [1, 0, 0]
    fwd_enu = R_enu_flu @ [1, 0, 0]
    out["conversion"] = {
        "heading_ned_deg": 60, "yaw_enu_deg": round(math.degrees(yaw_ned_to_enu(yaw)), 3),
        "forward_ned": np.round(fwd_ned, 4).tolist(), "forward_enu": np.round(fwd_enu, 4).tolist(),
        "forward_enu_from_ned": np.round(ned_to_enu(fwd_ned), 4).tolist(),
        "det": round(float(np.linalg.det(R_enu_flu)), 6),
        "orthonormal": bool(np.allclose(R_enu_flu.T @ R_enu_flu, np.eye(3))),
        "yaw_from_matrix_deg": round(math.degrees(math.atan2(R_enu_flu[1, 0], R_enu_flu[0, 0])), 3)}
    # 2  the tree: RD-2 at 10 m east, 5 m north, 5 m up, facing east; camera 0.10 m ahead,
    #    0.05 m below the centre, pitched 30 deg down; a target 4.0 m in front of the lens,
    #    0.5 m right of and 0.3 m below the image centre (optical frame x right, y down)
    tree = Tree()
    tree.set("map", "base_link", Transform(rot_z(yaw_ned_to_enu(math.radians(90))), (10, 5, 5)))
    tree.set("base_link", "camera_link", Transform(rot_y(math.radians(30)), (0.10, 0, -0.05)))
    tree.set("camera_link", "camera_optical", Transform(OPT))
    p_opt = (0.5, 0.3, 4.0)
    p_map = tree.lookup("map", "camera_optical").apply(p_opt)
    p_base = tree.lookup("base_link", "camera_optical").apply(p_opt)
    sp_ned = np.array([p_map[1], p_map[0], -p_map[2]])
    out["tree"] = {"target_optical": p_opt, "target_base_link": np.round(p_base, 3).tolist(),
                   "target_map_enu": np.round(p_map, 3).tolist(),
                   "setpoint_ned": np.round(sp_ned, 3).tolist(),
                   "range_m": round(float(np.linalg.norm(p_opt)), 3)}
    print(json.dumps(out, indent=1))
    (RES / "tf.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
