#!/usr/bin/env python3
"""stance_compliance.py -- is the robot's "stance foot on its edge" a roll the encoders do not see, and does it grow with the load?
(real2sim, 2026-11-25)

The robot's joints + IMU put its stance foot 2-8 deg off flat while walking (tools/replay_foot_edge.py); the closed-loop sim's stance
foot stays within 1-2.5 deg. If the real sole is flat on the floor, the FK foot roll is roll the kinematic chain has but the encoders
do not report: a constant part (IMU mounting, encoder zeros) and a part that grows with the load on the leg (play / flex in the hip-roll
and ankle-roll joints, the sole). Per run and stance leg, least squares over the single-support frames of the walk:
    phi_foot = a + c * tau_hip_roll            (deg; tau = the stance hip roll's reported torque, Nm)
a = the constant offset, c = deg of unseen roll per Nm. Worked: c 0.04 deg/Nm at 80 Nm of stance abduction torque -> 3.2 deg.
Double-support frames (both soles within 1.5 cm) are reported separately: there the load per hip is small and the feet must be flat."""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mujoco  # noqa: E402
import replay_fitted as rf  # noqa: E402
import replay_robot as rr  # noqa: E402

SIM = os.path.normpath(os.path.join(HERE, ".."))
M = mujoco.MjModel.from_xml_path(os.path.join(SIM, "..", "unitree_robots", "h1_2", "h1_2_comx06_armature_hand790.xml"))
D = mujoco.MjData(M)
FEET = [mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, n) for n in ("left_ankle_roll_link", "right_ankle_roll_link")]
HR, AR = (2, 8), (5, 11)


def main():
    print("| run | leg | single-support frames | mean foot roll deg | mean hip-roll torque Nm | a deg | c deg/Nm | r | double support: foot roll L / R deg |")
    print("|" + "---|" * 9)
    allc = {0: [], 1: []}
    for run, stamp, _ in rf.RUNS:
        R = rr.load_robot(os.path.join(rf.BAGS, "bag_" + stamp))
        t, Q, _ = rr.robot_state(R, "legodo", hz=50.0)
        tau = np.stack([np.interp(t, R["rob_t"], R["B"]["ji_tau"][:, j]) for j in HR + AR], axis=1)
        t1 = R["plan"]["duration"]
        rows, ds = {0: [], 1: []}, []
        for i in np.nonzero((t > 1.0) & (t < t1))[0]:
            D.qpos[:34] = Q[i, :34]
            mujoco.mj_kinematics(M, D)
            z = [D.xpos[k][2] for k in FEET]
            ro = [np.degrees(np.arcsin(np.clip(D.xmat[k].reshape(3, 3)[2, 1], -1, 1))) for k in FEET]
            if abs(z[0] - z[1]) < 0.015: ds.append(ro); continue
            f = int(np.argmin(z))
            rows[f].append((ro[f], tau[i, f], tau[i, 2 + f]))
        ds = np.array(ds)
        for f, nm in ((0, "L"), (1, "R")):
            A = np.array(rows[f])
            if len(A) < 50: continue
            X = np.stack([np.ones(len(A)), A[:, 1]], axis=1)
            (a, c), *_ = np.linalg.lstsq(X, A[:, 0], rcond=None)
            r = np.corrcoef(A[:, 1], A[:, 0])[0, 1]
            allc[f].append((a, c, r))
            print(f"| {run} | {nm} | {len(A)} | {A[:, 0].mean():+.2f} | {A[:, 1].mean():+.1f} | {a:+.2f} | {c:+.4f} | {r:+.2f} | {ds[:, 0].mean():+.2f} / {ds[:, 1].mean():+.2f} |")
    for f, nm in ((0, "L"), (1, "R")):
        v = np.array(allc[f])
        print(f"\n{nm} stance over {len(v)} runs: a median {np.median(v[:, 0]):+.2f} deg (range {v[:, 0].min():+.2f}..{v[:, 0].max():+.2f}), "
              f"c median {np.median(v[:, 1]):+.4f} deg/Nm (range {v[:, 1].min():+.4f}..{v[:, 1].max():+.4f}), r median {np.median(v[:, 2]):+.2f}")


if __name__ == "__main__":
    main()
