#!/usr/bin/env python3
"""replay_robot.py <bag dir> [--sim <replay dir>] [--pos legodo|inplace] [--csv] -- the REAL robot of a bag as a kinematic state on the
replay clock, for tools/replay_video.py's robot panel and its charts (real2sim, 2026-11-24).

From tools/bag_read.py (the bag as numpy; t = 0 at the bag's own POLICY SWITCH, /MovementModule/policy_active):
  joints     /BridgeModule/joints_imu_b q[27] as recorded: table-C ENCODER-CORRECTED on the real robot (the Bridge subtracts
             encoder_offsets.json before publishing), i.e. the stack's estimate of the TRUE joint angles; SDK order = the MJCF order
  attitude   the torso IMU's quaternion (the MJCF's "imu" site sits on torso_link, above the waist-yaw joint), so the pelvis is
                 R_pelvis = R_imu Rz(-q_torso)
             roll / pitch exact; yaw = the IMU's own yaw (it integrates the gyro: over a 180 deg turn the two agree within ~2 deg)
  height     forward kinematics: the lowest sole point of either foot sits on the floor, z_base = -min_i z_i (sole points = the foot
             mesh's vertices within 5 mm of its bottom, in the pelvis-at-origin frame of that attitude)
  position   /dog_odom is ALL ZERO in these bags (Unitree's estimator does not run under our controller), so it is not used. Instead
             LEG ODOMETRY (--pos legodo, default): the stance foot (the lower one, 4 mm hysteresis) is held fixed on the floor, and the
             base moves by minus that foot's displacement relative to the base, in the world-aligned frame of the IMU attitude:
                 p_base(k) = p_base(k-1) - (c_s(k) - c_s(k-1))_xy     c_s = the stance sole's centroid relative to the pelvis
             Worked: the stance foot moves 0.10 m backwards relative to the pelvis during one step -> the pelvis moves 0.10 m forward.
             --pos inplace holds the base xy at its t = 0 position (the legs then step on the spot)
  lean       MovementModule's LEAN formula on the IMU quaternion (bag_read.lean_of), minus the BALANCE baseline of tools/replay_gap.py:
             the median of the tab log's LEAN lines before the switch (replay_plan.json balance_lean roll_med / pitch_med)

  python3 tools/replay_robot.py ~/robot_bags/bag_2026-11-23_091854_balance_lm7s_enc02 --sim logs/replay/vid_lm7s_enc02_P6
prints the per-command-block displacement of the leg odometry against the command (and the sim's), the sanity check of --pos legodo.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bag_read as br  # noqa: E402

FEET = ("left_ankle_roll_link", "right_ankle_roll_link")
SOLE_MM = 5.0


def qmul(a, b):
    """Hamilton product of wxyz quaternions [n, 4]"""
    w1, x1, y1, z1 = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    w2, x2, y2, z2 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], axis=1)


def qz(a):
    """rotations about z by angle a [n] as wxyz quaternions"""
    return np.stack([np.cos(a / 2), np.zeros_like(a), np.zeros_like(a), np.sin(a / 2)], axis=1)


def tab_plan(bag):
    td = br.tab_dir_of(bag)
    f = td and os.path.join(td, "replay_plan.json")
    if not f or not os.path.exists(f):
        raise FileNotFoundError(f"no tab log replay_plan.json for {bag} (expected ~/robot_recordings/tabs_<stamp>_<name>/)")
    return json.load(open(f)), td


def load_robot(bag, plan=None):
    """the bag's lean on the replay clock + its alignment report (no MuJoCo needed)"""
    B = br.load(bag)
    tplan, td = tab_plan(B["dir"])
    plan = plan or tplan
    if os.path.normpath(os.path.dirname(plan["log"])) != os.path.normpath(td):
        raise SystemExit(f"bag {B['bag']} is not the robot run of the plan ({plan['log']})")
    al = br.align(B, plan, td)
    base = (plan["balance_lean"]["roll_med"], plan["balance_lean"]["pitch_med"])
    S = br.robot_series(B, al["t_switch"], base)
    # the bag's OWN balance-stand median before the switch, over the span the tab log printed LEAN lines (= engaged; the bag starts
    # earlier, while the robot is still lowered onto its feet) -- the tab baseline is the median of those 1 Hz samples of the same IMU
    tsw, lean = br.tab_events(td)
    t_first = (lean[0, 0] - tsw[0]) if tsw and len(lean) else S["t"][0]
    pre = (S["t"] < 0) & (S["t"] >= t_first)
    own = (float(np.median(S["roll"][pre]) + base[0]), float(np.median(S["pitch"][pre]) + base[1])) if pre.any() else None
    return {"B": B, "bag": B["bag"], "dir": B["dir"], "align": al, "base": base, "own_base": own, "plan": plan, "tab_dir": td,
            "walk": al["walk"], **{"rob_" + k: v for k, v in S.items()}}


class Kin:
    """the H1-2 MJCF for forward kinematics: the feet's sole points in their body frames"""

    def __init__(self):
        import mujoco
        from homing_video_render import ROBOT_XML
        self.mj = mujoco
        self.m = mujoco.MjModel.from_xml_path(ROBOT_XML)
        self.d = mujoco.MjData(self.m)
        self.bid, self.pts = [], []
        for name in FEET:
            b = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, name)
            g = next(g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] == b and self.m.geom_dataid[g] >= 0)
            mid = self.m.geom_dataid[g]
            V = self.m.mesh_vert[self.m.mesh_vertadr[mid]:self.m.mesh_vertadr[mid] + self.m.mesh_vertnum[mid]]
            R = np.zeros(9); mujoco.mju_quat2Mat(R, self.m.geom_quat[g])
            Vb = self.m.geom_pos[g] + V @ R.reshape(3, 3).T
            self.bid.append(b)
            self.pts.append(Vb[Vb[:, 2] < Vb[:, 2].min() + SOLE_MM * 1e-3])

    def feet(self, quat, q):
        """pelvis at the origin with attitude quat (wxyz) and joints q[27] -> per foot (lowest z, sole centroid xyz)"""
        d = self.d
        d.qpos[:] = 0.0
        d.qpos[3:7] = quat
        d.qpos[7:7 + len(q)] = q
        self.mj.mj_kinematics(self.m, d)
        out = []
        for b, P in zip(self.bid, self.pts):
            W = d.xpos[b] + P @ d.xmat[b].reshape(3, 3).T
            out.append((float(W[:, 2].min()), W.mean(axis=0)))
        return out


def robot_state(R, pos="legodo", hz=100.0, anchor=None, kin=None, q_off=None):
    """the robot's kinematic qpos on the replay clock: t[n], Q[n, 34] (pelvis xyz, pelvis quat wxyz, 27 joints) at hz, + info.
    anchor = (x, y, yaw) puts the robot's t = 0 pose there (the first sim's), so light and floor read alike at the start.
    q_off[27] = an extra encoder offset (reported = true + offset): the joints become q - q_off (tools/replay_openloop.py --d)"""
    B, t_sw = R["B"], R["align"]["t_switch"]
    t_src = B["ji_t"] - t_sw
    keep = np.concatenate([[True], np.diff(t_src) > 0])
    t_src = t_src[keep]
    t = np.arange(math.ceil(t_src[0] * hz) / hz, t_src[-1], 1.0 / hz)
    q = np.stack([np.interp(t, t_src, B["ji_q"][keep, j].astype(np.float64)) for j in range(27)], axis=1)
    if q_off is not None:
        q = q - np.asarray(q_off, np.float64)[None, :]
    qi = B["ji_quat"][keep].astype(np.float64)
    qi = qi * np.sign(np.sum(qi * qi[0], axis=1))[:, None]           # one hemisphere (q and -q are the same rotation)
    quat = np.stack([np.interp(t, t_src, qi[:, k]) for k in range(4)], axis=1)
    quat /= np.linalg.norm(quat, axis=1)[:, None]
    quat = qmul(quat, qz(-q[:, 12]))                                  # torso IMU -> pelvis: R_pelvis = R_imu Rz(-q_torso)
    if anchor is not None:                                            # turn the world so the t = 0 heading is the anchor's
        i0 = int(np.searchsorted(t, 0.0))
        y0 = br.yaw_of(quat[i0:i0 + 1])[0]
        quat = qmul(qz(np.full(len(t), anchor[2] - y0)), quat)
    kin = kin or Kin()
    n = len(t)
    zmin = np.empty((n, 2)); cen = np.empty((n, 2, 3))
    for k in range(n):
        for f, (zm, c) in enumerate(kin.feet(quat[k], q[k])):
            zmin[k, f], cen[k, f] = zm, c
    z = -zmin.min(axis=1)
    xy = np.zeros((n, 2))
    stance = np.zeros(n, int)
    if pos == "legodo":
        s = int(np.argmin(zmin[0]))
        for k in range(1, n):
            o = 1 - s
            if zmin[k, o] < zmin[k, s] - 0.004:                      # the other foot is now clearly the lower one
                s = o
            stance[k] = s
            xy[k] = xy[k - 1] - (cen[k, s, :2] - cen[k - 1, s, :2])
    i0 = int(np.clip(np.searchsorted(t, 0.0), 0, n - 1))
    xy -= xy[i0]
    if anchor is not None:
        xy += np.array(anchor[:2])
    Q = np.concatenate([xy, z[:, None], quat, q], axis=1)
    return t, Q, {"pos": pos, "hz": hz, "stance": stance, "z_med": float(np.median(z)), "n": n}


def block_check(R, t, Q, sim=None):
    """per command block: the leg odometry's displacement in the body frame at the block start vs the command x duration (and the
    sim's, from its rows.csv) -- the sanity check of the position estimate"""
    import replay_align as ra
    yaw = np.unwrap(br.yaw_of(Q[:, 3:7]))
    rows = []
    if sim is not None:
        import csv
        rr = list(csv.DictReader(open(os.path.join(sim["dir"], "rows.csv"))))
        st = np.array([float(r["t"]) for r in rr]) - sim["rows_t0"]
        sxy = np.array([(float(r["x"]), float(r["y"])) for r in rr])
        syaw = np.unwrap(np.radians([float(r["yaw_deg"]) for r in rr]))
    for p, b0, b1, pk in ra.blocks_of(R["plan"]["segments"]):
        if b1 - b0 < 1.0 or b1 > t[-1]:
            continue
        i, j = np.searchsorted(t, b0), np.searchsorted(t, b1) - 1
        dxy = Q[j, :2] - Q[i, :2]
        c, s = math.cos(yaw[i]), math.sin(yaw[i])
        fwd, left = c * dxy[0] + s * dxy[1], -s * dxy[0] + c * dxy[1]
        dur = b1 - b0
        row = [p, b0, dur, pk, fwd, left, math.degrees(yaw[j] - yaw[i])]
        if sim is not None:
            a, b = np.searchsorted(st, b0), min(np.searchsorted(st, b1) - 1, len(st) - 1)
            d2 = sxy[b] - sxy[a]
            c2, s2 = math.cos(syaw[a]), math.sin(syaw[a])
            row += [c2 * d2[0] + s2 * d2[1], -s2 * d2[0] + c2 * d2[1], math.degrees(syaw[b] - syaw[a])]
        rows.append(row)
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag")
    ap.add_argument("--sim", default="", help="a replay dir of the same run: its displacement per block, side by side")
    ap.add_argument("--pos", default="legodo", choices=("legodo", "inplace"))
    ap.add_argument("--csv", action="store_true", help="write <bag>/robot_lean_50hz.csv with the leg-odometry base velocity")
    a = ap.parse_args()
    import replay_align as ra
    R = load_robot(a.bag)
    sim = ra.load_replay(a.sim) if a.sim else None
    al = R["align"]
    print(f"[robot] {R['bag']}: {R['walk']}, baseline (tab LEAN median) roll {R['base'][0]:+.3f} pitch {R['base'][1]:+.3f}; the bag's own "
          f"balance median roll {R['own_base'][0]:+.3f} pitch {R['own_base'][1]:+.3f}; switch residuals tab {al['res_tab'] * 1e3:+.1f} ms, "
          f"cmd {al['res_cmd'] * 1e3:+.1f} ms, LEAN fit {al['res_lean'] * 1e3:+.1f} ms")
    t, Q, info = robot_state(R, a.pos)
    print(f"[state] {info['n']} frames at {info['hz']:g} Hz, t {t[0]:.1f} .. {t[-1]:.1f} s, pelvis z median {info['z_med']:.3f} m, "
          f"stance switches {int(np.abs(np.diff(info['stance'])).sum())}")
    print(f"{'block':6s} {'t0':>6s} {'dur':>5s} {'command':>22s} | {'robot fwd':>9s} {'left':>6s} {'yaw':>6s} | {'cmd x dur':>10s}"
          + (f" | {'sim fwd':>8s} {'left':>6s} {'yaw':>6s}" if sim else ""))
    for r in block_check(R, t, Q, sim):
        p, b0, dur, pk, fw, le, dy = r[:7]
        exp = f"{pk[0] * dur:+.2f}/{pk[1] * dur:+.2f}" if p not in ("turnL", "turnR") else f"{math.degrees(pk[2] * dur):+.0f} deg"
        print(f"{p:6s} {b0:6.1f} {dur:5.1f} {str(tuple(round(v, 2) for v in pk)):>22s} | {fw:+9.2f} {le:+6.2f} {dy:+6.0f} | {exp:>10s}"
              + (f" | {r[7]:+8.2f} {r[8]:+6.2f} {r[9]:+6.0f}" if sim else ""))
    if a.csv:
        # base velocity in the body frame from the leg odometry (differenced at 100 Hz, binned to 50 Hz by bag_read.lean_csv)
        yaw = br.yaw_of(Q[:, 3:7])
        v = np.gradient(Q[:, :2], t, axis=0)
        vb = np.stack([np.cos(yaw) * v[:, 0] + np.sin(yaw) * v[:, 1], -np.sin(yaw) * v[:, 0] + np.cos(yaw) * v[:, 1]], axis=1)
        p = os.path.join(R["dir"], "robot_lean_50hz.csv")
        n = br.lean_csv(R["B"], al["t_switch"], R["base"], p, extra={"legodo_vx": (t, vb[:, 0]), "legodo_vy": (t, vb[:, 1])})
        print(f"[csv] {p}: {n} rows")
    return 0


if __name__ == "__main__":
    sys.exit(main())
