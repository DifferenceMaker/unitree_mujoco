#!/usr/bin/env python3
"""flex_from_bags.py [run ...] -- how much of the ankle / hip-roll angle the encoders do NOT see, read straight off the robot bags
(2026-11-26; no sim, no fit).

The idea. While the robot stands, both soles lie flat on the floor. Then each leg's joint angles alone say how the pelvis is tilted
(forward kinematics, foot flat), and the IMU says it too. On a perfect robot the two agree. Per foot f:

    d_f = lean_IMU - lean_FK_f(q_reported)                     (roll and pitch, deg)

If a joint's link sits away from its encoder by an offset o_j plus a part that grows with the load, k_j tau_j (flex), then to first order
    d_f = - sum_j S_fj (o_j + k_j tau_j),        S_fj = d lean_FK_f / d q_j   (deg per rad, from the model by a 1 mrad step)
so a least-squares fit of d_f on [1, -S tau] over the standing samples gives k_j in rad/Nm (the slope) and the offsets' sum (the
intercept). PLAY shows as a loop: the same torque, a different d, depending on which way the torque was moving -- reported as the
gap between the fit's residual on rising and on falling torque.

Samples: the settled part of every stand (from 2.5 s after the command went to zero) and the balance stand before the switch, 50 ms
means, both feet loaded. Worked: k = 0.0034 rad/Nm and S = -57.3 deg/rad -> 10 Nm more ankle-roll torque moves d by 1.9 deg.

    ~/Projects/robot_projects/venvs/plantfit/bin/python tools/flex_from_bags.py            # the eleven runs of tools/plant_fit_cl.py
    ... tools/flex_from_bags.py 1125a uni --out logs/plant_fit_cl/flex_from_bags.json
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bag_read as br            # noqa: E402
import plant_fit_cl as cl        # noqa: E402
import replay_align as ra        # noqa: E402
import replay_robot as rr        # noqa: E402

FEET = ("left_ankle_roll_link", "right_ankle_roll_link")
NAMES = ["hy", "hp", "hr", "kn", "ap", "ar"]


class FlatFoot:
    """lean of the pelvis (roll, pitch in deg, MovementModule's convention) if foot f lies flat, from the joints alone"""

    def __init__(self):
        import mujoco
        self.mj = mujoco
        k = rr.Kin()
        self.m, self.d = k.m, k.d
        self.bid = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, n) for n in FEET]

    def lean(self, q):
        d = self.d
        d.qpos[:] = 0.0
        d.qpos[3] = 1.0
        d.qpos[7:7 + len(q)] = q
        self.mj.mj_kinematics(self.m, d)
        out = []
        for b in self.bid:
            up = d.xmat[b].reshape(3, 3)[:, 2]                         # the sole's normal in the pelvis frame = world up, foot flat
            out.append((np.degrees(np.arcsin(np.clip(up[1], -1, 1))), np.degrees(np.arcsin(np.clip(-up[0], -1, 1)))))
        return np.array(out)                                             # [foot, (roll, pitch)]


def samples(run, ff, win=25, hz_out=20):
    R = rr.load_robot(os.path.join(cl.BAGS, "bag_" + cl.RUNS[run][0]))
    B, tsw = R["B"], R["align"]["t_switch"]
    t = B["ji_t"] - tsw
    keep = np.concatenate([[True], np.diff(t) > 0])
    t, q, tau, quat = t[keep], B["ji_q"][keep].astype(float), B["ji_tau"][keep].astype(float), B["ji_quat"][keep].astype(float)
    quat = quat * np.sign(np.sum(quat * quat[0], axis=1))[:, None]
    pel = rr.qmul(quat, rr.qz(-q[:, 12]))                                # torso IMU -> pelvis
    roll, pitch = br.lean_of(pel)
    step = max(1, int(round(1.0 / (hz_out * np.median(np.diff(t))))))
    ker = np.ones(win) / win
    sm = lambda v: np.convolve(v, ker, mode="valid")[::step]             # 50 ms mean, valid part only (no edge artefact)
    ts = sm(t)
    qs = np.stack([sm(q[:, j]) for j in range(27)], axis=1)
    taus = np.stack([sm(tau[:, j]) for j in range(12)], axis=1)
    rs, ps = sm(roll), sm(pitch)
    blocks = [["balance", -6.0, -0.5, None]] + ra.blocks_of(R["plan"]["segments"])
    rows = []
    for bi, (p, b0, b1, _) in enumerate(blocks):
        if p not in ("balance", "stand"):
            continue
        a = b0 if p == "balance" else b0 + 2.5
        for k in np.where((ts >= a) & (ts < b1))[0]:
            L = ff.lean(qs[k])
            S = np.zeros((2, 2, 6))                                      # [foot, (roll, pitch), joint] deg per rad
            for f in range(2):
                for j in range(6):
                    qq = qs[k].copy(); qq[6 * f + j] += 1e-3
                    S[f, :, j] = (ff.lean(qq)[f] - L[f]) / 1e-3
            rows.append((run, bi, ts[k], rs[k], ps[k], L, S, taus[k].copy()))
    return rows


def fit(rows, f, axis, joints):
    """d = lean_IMU - lean_FK over the rows, least squares on [1, -S_j tau_j for j in joints] -> dict"""
    d = np.array([(r[3], r[4])[axis] - r[5][f, axis] for r in rows])
    X = [np.ones(len(rows))] + [np.array([-r[6][f, axis, j] * r[7][6 * f + j] for r in rows]) for j in joints]
    X = np.stack(X, axis=1)
    c, *_ = np.linalg.lstsq(X, d, rcond=None)
    res = d - X @ c
    # the loop: residual where the main joint's torque is rising vs falling (per stand block, 0.5 s slope)
    tj = np.array([r[7][6 * f + joints[0]] for r in rows])
    blk = np.array([hash((r[0], r[1])) for r in rows])
    dtau = np.zeros(len(rows))
    for b in np.unique(blk):
        k = np.where(blk == b)[0]
        if len(k) > 12:
            dtau[k] = np.gradient(np.convolve(tj[k], np.ones(9) / 9, mode="same"))
    up, dn = res[dtau > 0.02], res[dtau < -0.02]
    # the spread BETWEEN stands that the load does not explain = how far apart the robot can rest at the same torque
    bm = np.array([res[blk == b].mean() for b in np.unique(blk)])
    return {"n": len(rows), "d_mean": float(d.mean()), "d_sd": float(d.std()), "intercept_deg": float(c[0]),
            "k_rad_per_Nm": {NAMES[j]: float(c[1 + i]) for i, j in enumerate(joints)},
            "tau_range_Nm": {NAMES[j]: [float(np.percentile([r[7][6 * f + j] for r in rows], q)) for q in (2, 50, 98)] for j in joints},
            "res_sd_deg": float(res.std()), "between_stands_sd_deg": float(bm.std()), "stands": int(len(bm)),
            "loop_deg": float(up.mean() - dn.mean()) if len(up) > 20 and len(dn) > 20 else None}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="*", default=list(cl.RUNS))
    ap.add_argument("--out", default=os.path.join(cl.OUT, "flex_from_bags.json"))
    a = ap.parse_args()
    ff = FlatFoot()
    rows = []
    for run in a.runs:
        r = samples(run, ff)
        rows += r
        print(f"{run}: {len(r)} standing samples in {len({x[1] for x in r})} stands", flush=True)
    out = {"runs": a.runs, "n": len(rows)}
    for f, side in enumerate(("left", "right")):
        for axis, ax, joints in ((0, "roll", (5, 2)), (1, "pitch", (4, 3, 1))):
            o = fit(rows, f, axis, joints)
            o1 = fit(rows, f, axis, joints[:1])
            out[f"{side}_{ax}"] = {"both": o, "ankle_only": o1}
            print(f"{side} leg, {ax}: IMU - FK = {o['d_mean']:+.2f} deg (sd {o['d_sd']:.2f}) over {o['n']} samples, {o['stands']} stands")
            for nm, x in (("  ankle only ", o1), ("  with " + "+".join(NAMES[j] for j in joints[1:]), o)):
                print(f"{nm}: k " + ", ".join(f"{j} {k:+.5f} rad/Nm (tau {x['tau_range_Nm'][j][0]:+.1f} .. {x['tau_range_Nm'][j][2]:+.1f} Nm)" for j, k in x["k_rad_per_Nm"].items())
                      + f" | intercept {x['intercept_deg']:+.2f} deg | left over: sd {x['res_sd_deg']:.2f} deg, between stands {x['between_stands_sd_deg']:.2f} deg"
                      + (f", loop {x['loop_deg']:+.2f} deg" if x["loop_deg"] is not None else ""))
    json.dump(out, open(a.out, "w"), indent=1)
    print(a.out)


if __name__ == "__main__":
    main()
