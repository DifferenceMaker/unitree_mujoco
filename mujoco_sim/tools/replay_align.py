#!/usr/bin/env python3
"""replay_align.py -- the shared time base and lean series of tools/replay_video.py and tools/replay_figure.py (real2sim, 2026-11-24).

The SAME alignment as tools/replay_gap.py (re-implemented: its committed version runs its CLI at import; keep the two in step):
  time 0      = the robot's POLICY SWITCH = the first rows.csv row whose seg is not "bal_settle" (the first replay segment)
  roll, pitch = each side minus its OWN balance-stand median before the switch (robot: replay_plan.json "balance_lean" roll_med /
                pitch_med; sim: the median of the rig's MovementModule LEAN lines in rig.log before "POLICY SWITCH:")
  signs       = roll + = right side down, pitch + = forward (deg)
The robot's LEAN samples are instantaneous IMU readings at 1 Hz; the sim's comparable value at a robot sample t_i is its mean over
(t_i - 1, t_i] (replay_gap.py's pairing) -- trailing_mean() gives that on the sim's own 10 Hz grid for the charts.

state.bin (tools/sim_state_recorder.py, 50 Hz of SIM time) has its own clock: load_state() finds the offset sim_t = rows_t + c that
puts the recorded pelvis on the rows.csv pelvis (both are the sim's ground-truth base pose), then t_replay = sim_t - c - rows_t0.
"""
import csv
import json
import math
import os
import re

import numpy as np

LEAN = re.compile(r"\] LEAN pitch ([+-][\d.]+) deg \(\w+\)\s+roll ([+-][\d.]+) deg")
PHASE_TEXT = {"stand": "stand", "fwd": "forward", "back": "backward", "left": "step left", "right": "step right",
              "turnL": "turn left", "turnR": "turn right"}


def phase(vx, vy, wz):
    """replay_gap.py's phase of a command: its dominant axis, wz in rad/s weighing half a m/s"""
    if not (vx or vy or wz):
        return "stand"
    ax = max((abs(vx), "x"), (abs(vy), "y"), (abs(wz) * 0.5, "z"))[1]
    return {"x": "fwd" if vx > 0 else "back", "y": "left" if vy > 0 else "right", "z": "turnL" if wz > 0 else "turnR"}[ax]


def blocks_of(segs):
    """consecutive commands of one phase merged (a click ramp vx 0.05 -> 0.20 is one 'fwd' block): [phase, t0, t1, peak command]"""
    out, cur = [], None
    for s in segs:
        p = phase(s["vx"], s["vy"], s["wz"])
        if cur and cur[0] == p:
            cur[2] = s["t0"] + s["dur"]
            if max(abs(s["vx"]), abs(s["vy"]), abs(s["wz"])) > max(abs(v) for v in cur[3]):
                cur[3] = (s["vx"], s["vy"], s["wz"])
        else:
            cur = [p, s["t0"], s["t0"] + s["dur"], (s["vx"], s["vy"], s["wz"])]
            out.append(cur)
    return out


def cmd_at(segs, t):
    """(vx, vy, wz, phase) of the plan's command at replay time t (before the switch / after the end: balance stand)"""
    for s in segs:
        if s["t0"] <= t < s["t0"] + s["dur"]:
            return s["vx"], s["vy"], s["wz"], phase(s["vx"], s["vy"], s["wz"])
    return 0.0, 0.0, 0.0, ("balance" if t < 0 else "stand")


def trailing_mean(t, v, win=1.0):
    """the mean of v over (t_i - win, t_i] for every sample i (replay_gap.py's sim value at a robot sample)"""
    out = np.empty_like(v)
    j = 0
    for i in range(len(t)):
        while t[j] <= t[i] - win:
            j += 1
        out[i] = v[j:i + 1].mean()
    return out


def load_replay(d):
    d = os.path.normpath(d)
    plan = json.load(open(os.path.join(d, "replay_plan.json")))
    rows = list(csv.DictReader(open(os.path.join(d, "rows.csv"))))
    i0 = next(i for i, r in enumerate(rows) if r["seg"] != "bal_settle")
    rows_t0 = float(rows[i0]["t"])
    bl = []
    for line in open(os.path.join(d, "rig.log"), errors="replace"):
        if "POLICY SWITCH:" in line:
            break
        m = LEAN.search(line)
        if m:
            bl.append((float(m.group(2)), float(m.group(1))))
    med = lambda v: sorted(v)[len(v) // 2]
    sb = (med([b[0] for b in bl]), med([b[1] for b in bl])) if bl else (0.0, 0.0)
    rb = (plan["balance_lean"]["roll_med"], plan["balance_lean"]["pitch_med"])
    S = np.array([(float(r["t"]) - rows_t0, float(r["roll"]) - sb[0], float(r["pitch"]) - sb[1]) for r in rows[i0:] if r["roll"] != "nan"])
    R = np.array([(t, ro - rb[0], pi - rb[1]) for t, pi, ro in plan["lean"]])
    pose = np.array([(float(r["t"]), float(r["x"]), float(r["y"])) for r in rows])   # the whole file (incl. bal_settle) for load_state
    enc_f = os.path.join(d, "enc_label.txt" if os.path.exists(os.path.join(d, "enc_label.txt")) else "enc.txt")
    rec = json.load(open(os.path.join(d, "record.json")))
    return {"dir": d, "tag": os.path.basename(d), "walk": plan["walk"], "plan": plan, "segs": plan["segments"],
            "blocks": blocks_of(plan["segments"]), "enc": open(enc_f).read().strip()[:40], "rows_t0": rows_t0,
            "sim_bal": sb, "rob_bal": rb, "falls": len(rec.get("falls") or []),
            "sim_t": S[:, 0], "sim_roll": S[:, 1], "sim_pitch": S[:, 2],
            "sim_roll1": trailing_mean(S[:, 0], S[:, 1]), "sim_pitch1": trailing_mean(S[:, 0], S[:, 2]),
            "rob_t": R[:, 0], "rob_roll": R[:, 1], "rob_pitch": R[:, 2], "pose_rows": pose}


def load_state(rep, max_err_m=0.05):
    """state.bin -> (t_replay[n], qpos[n, 7 + nj]) on the replay clock; the clock offset c (sim_t = rows_t + c) is the one that puts the
    recorded pelvis xy on rows.csv's (least squares over every rows sample, searched on the 50 Hz grid, then refined)"""
    d = rep["dir"]
    meta = json.load(open(os.path.join(d, "state.json")))
    A = np.fromfile(os.path.join(d, "state.bin")).reshape(-1, meta["width"])
    A = A[np.argsort(A[:, 0], kind="stable")]
    keep = np.concatenate([[True], np.diff(A[:, 0]) > 1e-9])        # a re-sent sample: the same sim t twice
    A = A[keep]
    ts, xy = A[:, 0], A[:, 2:4]
    P = rep["pose_rows"]
    pr_t, pr_xy = P[:, 0], P[:, 1:3]

    def err(c):
        q = pr_t + c
        ok = (q >= ts[0]) & (q <= ts[-1])
        if ok.sum() < 0.8 * len(q):
            return np.inf
        x = np.interp(q[ok], ts, xy[:, 0]); y = np.interp(q[ok], ts, xy[:, 1])
        return float(np.sqrt(np.mean((x - pr_xy[ok, 0]) ** 2 + (y - pr_xy[ok, 1]) ** 2)))

    lo, hi = ts[0] - pr_t[0], ts[-1] - pr_t[-1]
    cands = np.arange(lo, hi + 0.02, 0.02) if hi > lo else np.array([lo])
    e = np.array([err(c) for c in cands])
    c = float(cands[int(np.argmin(e))])
    for step in (0.005, 0.001):                                          # refine around the grid minimum
        fine = np.arange(c - 4 * step, c + 4 * step + 1e-12, step)
        c = float(fine[int(np.argmin([err(x) for x in fine]))])
    e_best = err(c)
    if not e_best < max_err_m:
        raise RuntimeError(f"{d}: state.bin does not match rows.csv (best clock offset {c:.3f} s, pelvis rms {e_best:.3f} m)")
    t_rep = ts - c - rep["rows_t0"]
    gaps = np.diff(A[:, 1])
    return t_rep, A[:, 2:], {"offset": c, "rms_m": e_best, "seq_gaps": int((gaps[gaps > 1] - 1).sum()), "n": len(A)}


def qpos_at(t_rep, Q, t):
    """the recorded qpos at replay time t (held at the ends): linear for positions / joints, normalised lerp for the base quaternion"""
    if t <= t_rep[0]:
        return Q[0].copy()
    if t >= t_rep[-1]:
        return Q[-1].copy()
    i = int(np.searchsorted(t_rep, t))
    f = (t - t_rep[i - 1]) / max(t_rep[i] - t_rep[i - 1], 1e-9)
    a, b = Q[i - 1], Q[i]
    out = a + f * (b - a)
    qa, qb = a[3:7], b[3:7]
    if np.dot(qa, qb) < 0:
        qb = -qb
    qq = qa + f * (qb - qa)
    out[3:7] = qq / np.linalg.norm(qq)
    return out


def yaw_of(q):
    """heading (rad) of a wxyz quaternion"""
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def gap_stats(dirs):
    """replay_gap.py's own numbers (rmse / bias / r per robot sample) for these dirs, via its --json (so figure and tables agree)"""
    import subprocess
    import tempfile
    here = os.path.dirname(os.path.abspath(__file__))
    with tempfile.NamedTemporaryFile(suffix=".json", delete=False) as f:
        out = f.name
    try:
        subprocess.run(["python3", os.path.join(here, "replay_gap.py"), *dirs, "--json", out], check=True, stdout=subprocess.DEVNULL)
        return json.load(open(out))
    finally:
        os.unlink(out)
