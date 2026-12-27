"""Forward and inverse kinematics for the helmet sorting robot.

Run from any folder:  python kr16_kinematics.py      (needs numpy)

1. Full-size KUKA KR16-2: DH forward kinematics and closed-form inverse kinematics.
2. Scaled robot in the CoppeliaSim scene: DH forward kinematics checked against
   the tool positions recorded in data/joint_log.csv.
"""
import csv
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parent.parent / "data"

# KR16-2 dimensions in metres (from robot/kr16_2.urdf)
D1, A1, A2, A3, D4, D6 = 0.675, 0.260, 0.680, -0.035, 0.670, 0.158


def dh(theta, d, a, alpha):
    """Standard DH transform: Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1]])


def forward(q):
    """KR16-2 flange pose from the KUKA axis angles A1..A6 (radians)."""
    h = np.pi / 2
    rows = [(-q[0], D1, A1, -h), (q[1], 0, A2, 0), (q[2] - h, 0, A3, -h),
            (-q[3], D4, 0, h), (q[4], 0, 0, -h), (np.pi - q[5], D6, 0, 0)]
    T = np.eye(4)
    for r in rows:
        T = T @ dh(*r)
    return T


def inverse(T, elbow=1, wrist=1):
    """Closed-form solution. elbow and wrist (+1 or -1) select the branch."""
    h = np.pi / 2
    pw = T[:3, 3] - D6 * T[:3, 2]                      # wrist centre
    t1 = np.arctan2(pw[1], pw[0])
    r, s = np.hypot(pw[0], pw[1]) - A1, pw[2] - D1
    L3 = np.hypot(D4, A3)
    c = (r * r + s * s - A2 ** 2 - L3 ** 2) / (2 * A2 * L3)
    if abs(c) > 1:
        raise ValueError("target is out of reach")
    beta = elbow * np.arccos(c)
    q2 = np.arctan2(-s, r) - np.arctan2(L3 * np.sin(beta), A2 + L3 * np.cos(beta))
    q3 = beta - np.arctan2(-A3, D4)
    T3 = dh(t1, D1, A1, -h) @ dh(q2, 0, A2, 0) @ dh(q3 - h, 0, A3, -h)
    R = T3[:3, :3].T @ T[:3, :3]                       # wrist rotation
    q5 = wrist * np.arccos(np.clip(R[2, 2], -1, 1))
    t4 = np.arctan2(-R[1, 2] * wrist, -R[0, 2] * wrist)
    t6 = np.arctan2(-R[2, 1] * wrist, R[2, 0] * wrist)
    q = np.array([-t1, q2, q3, -t4, q5, np.pi - t6])
    q[[0, 2, 3, 5]] = (q[[0, 2, 3, 5]] + np.pi) % (2 * np.pi) - np.pi
    return q


def scene_forward(q, rows):
    """Tool position in scene coordinates. DH x0 points along -Y of the scene."""
    T = np.array([[0, 1, 0, -0.305], [-1, 0, 0, 0.475], [0, 0, 1, 0.083726239], [0, 0, 0, 1.0]])
    for (off, d, a, alpha), angle in zip(rows, q):
        T = T @ dh(off + angle, d, a, alpha)
    return T[:3, 3]


if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    q = np.radians([30, -60, 90, 0, 60, 0])
    T = forward(q)
    print("KR16-2 worked example, A1..A6 =", np.degrees(q))
    print("Flange pose:\n", T)
    print("Inverse kinematics gives", np.degrees(inverse(T)))

    rng, worst = np.random.default_rng(1), 0
    for q in rng.uniform([-3, -2, .1, -3, .1, -3], [3, .5, 2.4, 3, 2.2, 3], (1000, 6)):
        T = forward(q)
        worst = max(worst, min(np.abs(forward(inverse(T, e, w)) - T).max() for e in (1, -1) for w in (1, -1)))
    print(f"IK round trip over 1000 random poses, largest error: {worst:.1e}")

    with open(DATA / "scene_dh.csv") as f:
        rows = [(np.radians(float(r["theta_offset_deg"])), float(r["d_mm"]) / 1000, float(r["a_mm"]) / 1000,
                 np.radians(float(r["alpha_deg"]))) for r in csv.DictReader(f)]
    with open(DATA / "joint_log.csv") as f:
        log = np.array([[float(v) for v in r] for r in list(csv.reader(f))[1:]])
    err = [1000 * np.linalg.norm(scene_forward(np.radians(r[1:7]), rows) - r[7:10]) for r in log]
    print(f"Scene FK against {len(log)} logged positions: mean {np.mean(err):.4f} mm, max {np.max(err):.4f} mm")
