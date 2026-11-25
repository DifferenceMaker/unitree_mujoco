#!/usr/bin/env python3
"""replay_foot_edge.py [variant ...] -- does the STANCE FOOT ride its edge? robot vs the closed-loop sim replays (real2sim, 2026-11-25).

results/OPENLOOP_WALK_2026-11-24.md: in right-vy steps the robot's measured joints + IMU put its stance foot 5-8 deg off flat.
Here the same forward kinematics on both sides, per command phase:
    robot: the bag's 27 joints + IMU attitude (tools/replay_robot.py)        sim: state.bin of a replay run with --record (ground truth)
    foot roll = asin(R[2, 1]) of the ankle-roll link (deg, + = the foot's right edge down); stance foot = the lower sole (FK).
A flat stance foot reads 0. The sim's value is exact; the robot's also carries its encoder errors on the hip-roll / ankle-roll chain.
Variants: base = logs/replay/vid_* or fit_*_zero with a state.bin, others = mot_<run>_<variant>."""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mujoco  # noqa: E402
import replay_align as ra  # noqa: E402
import replay_fitted as rf  # noqa: E402
import replay_robot as rr  # noqa: E402

SIM = os.path.normpath(os.path.join(HERE, ".."))
M = mujoco.MjModel.from_xml_path(os.path.join(SIM, "..", "unitree_robots", "h1_2", "h1_2_comx06_armature_hand790.xml"))
D = mujoco.MjData(M)
FEET = [mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, n) for n in ("left_ankle_roll_link", "right_ankle_roll_link")]
PH = ["fwd", "left", "right", "turnL", "turnR"]


def stance_roll(t, Q, segs):
    """per phase: the mean and the 90th percentile of |roll| of the stance foot (deg), frames from 0.3 s into each block"""
    out = {p: [] for p in PH}
    blocks = [(p, b0, b1) for p, b0, b1, _ in ra.blocks_of(segs) if p in out]
    for i in range(0, len(t), 2):
        b = next((p for p, b0, b1 in blocks if b0 + 0.3 <= t[i] < b1), None)
        if b is None: continue
        D.qpos[:34] = Q[i, :34]
        mujoco.mj_kinematics(M, D)
        f = int(np.argmin([D.xpos[k][2] for k in FEET]))
        if abs(D.xpos[FEET[0]][2] - D.xpos[FEET[1]][2]) < 0.015: continue        # double support: no single stance foot
        out[b].append((f, np.degrees(np.arcsin(np.clip(D.xmat[FEET[f]].reshape(3, 3)[2, 1], -1, 1)))))
    res = {}
    for p, v in out.items():
        for f, nm in ((0, "L"), (1, "R")):
            x = [r for k, r in v if k == f]
            res[p, nm] = (float(np.mean(x)), len(x)) if len(x) >= 5 else None
    return res


def main():
    names = sys.argv[1:] or ["base", "fr", "fr10"]
    cell = lambda r: "—" if r is None else f"{r[0]:+.1f}"
    for run, stamp, _ in rf.RUNS:
        R = rr.load_robot(os.path.join(rf.BAGS, "bag_" + stamp))
        t, Q, _ = rr.robot_state(R, "legodo", hz=50.0)
        segs = R["plan"]["segments"]
        rows = [("robot", stance_roll(t, Q, segs))]
        for n in names:
            cands = [f"mot_{run}_{n}"] if n != "base" else [f"fit_{run}_zero"] + [x for x in sorted(os.listdir(os.path.join(SIM, "logs", "replay"))) if x.startswith("vid_") and x.endswith("_zero") and stamp.split("balance_")[1] in x]
            d = next((os.path.join(SIM, "logs", "replay", c) for c in cands if os.path.exists(os.path.join(SIM, "logs", "replay", c, "state.bin"))), None)
            if d is None: continue
            rep = ra.load_replay(d)
            ts, qs = ra.load_state(rep)[:2]
            rows.append((n, stance_roll(ts, qs, rep["plan"]["segments"])))
        print(f"\n#### {run}: stance-foot roll, deg (+ = the foot's right edge down); columns = phase / stance foot\n")
        cols = [(p, f) for p in PH for f in ("L", "R") if any(r[1].get((p, f)) for r in rows)]
        print("| side | " + " | ".join(f"{p} {f}" for p, f in cols) + " |"); print("|" + "---|" * (1 + len(cols)))
        for n, r in rows:
            print(f"| {n} | " + " | ".join(cell(r.get(c)) for c in cols) + " |")


if __name__ == "__main__":
    main()
