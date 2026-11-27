#!/usr/bin/env python3
"""balance_exam_score.py -- the STILLNESS score of the balance exam (2026-11-26; results/BALANCE_EXAM_SPEC.md).

What is measured. The arm solver resolves a hand target in the TORSO frame and assumes the torso stays where it is. Every bit the
body moves under the arms carries the hand away from where it was sent. So the metric is taken at the hand:

    d(t) = | T(t) h(t) - T(t0) h(t) |          T(t) x = p(t) + R(t) x

h(t) = the COMMANDED hand point in the torso frame at time t (forward kinematics of the commanded arm joints, not the measured
ones: arm sag is the arm controller's business and is recorded elsewhere), T(t) = the torso's pose in the world (base position p,
base attitude times the torso yaw joint), t0 = the frame the motion starts on. d is the distance between where the commanded
point is and where it would be had the body not moved since t0. Lean, yaw and sliding all count, each with its own lever arm.

    d_item = max over both hands and over the motion + its hold          (mm)
    score  = 10 * clip(1 - (d_item - 2) / 18, 0, 1)                      10 up to 2 mm, 0 from 20 mm (operator: "be brutal")
    score_log = 10 * clip(1 - log10(d_item / 2) / log10(200 / 2), 0, 1)  the LOG scale beside it (2026-11-27, OPEN): 2 mm = 10, 20 mm = 5,
                                                                          200 mm = 0 -- resolution where today's policies are (40-130 mm)
Worked (log): d = 60 mm -> 10 * (1 - log10(30) / 2) = 10 * (1 - 1.477 / 2) = 2.6 / 10 (linear: 0).

Worked: the 2026-09-10 hardware lean of p13e_calm, 1.03 deg backward about the ankles with the hands at shoulder height (1.39 m
above the ankle): 1.39 * sin(1.03 deg) = 25 mm -> 0 / 10. One degree of torso yaw with a hand 0.5 m ahead: 8.7 mm -> 6.3 / 10.

Also per motion: the settle time (from the end of the arm motion until the body-caused hand speed stays under 5 mm/s), and what
the worst frame was made of (base shift mm, tilt change deg, yaw change deg).

Input = one reach record per test block, written by the rig's commander (JSON):
    {"test": "B1", "dt": 0.02, "t": [...], "p": [[x, y, z], ...], "quat": [[w, x, y, z], ...], "torso": [...],
     "items": [{"name": ..., "t0": seconds}, ...]}          # items in the order of the target list's test
    ~/Projects/robot_projects/venvs/plantfit/bin/python tools/balance_exam_score.py <record.json> [--targets results/balance_exam_targets_v1.json]
    ... tools/balance_exam_score.py --selftest
"""
import argparse
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TARGETS = os.path.abspath(os.path.join(HERE, "..", "results", "balance_exam_targets_v1.json"))
D_FULL_MM, D_ZERO_MM = 2.0, 20.0       # 10 / 10 up to here, 0 / 10 from here
D_LOG_ZERO_MM = 200.0                  # the log scale: 10 at D_FULL_MM, 5 at 20 mm, 0 from here (2026-11-27, OPEN for the operator)
SETTLE_MM_S, SETTLE_WIN_S = 5.0, 0.2
STEP_M = 0.015                         # a foot lift-off counts as a STEP when the foot rises more than this above its last loaded height
LOADED_N = 1.0
# the motor torque limits (N m), the sim's "tq" order = the MJCF actuator order (h1_2_comx06_armature_hand790.xml actuatorfrcrange)
TAU_LIMIT = [200, 200, 200, 300, 60, 40, 200, 200, 200, 300, 60, 40, 200] + [40, 40, 18, 18, 19, 19, 19] * 2
TAU_WIN_S = 10.0                       # the torque part: rms over a sliding 10 s window (an I^2 t average) / the limit
CHEST = np.array([0.0, 0.0, 0.423])    # the point between the shoulder joints in the torso frame (the torso_link origin = the pelvis origin)
DESK_XY = (0.35, 1.15, -0.60, 0.60)    # the desk top in the rig scene (scene_comx06_armature_hand790_desk.xml: body x 0.75, half 0.40 x 0.60)


def score_of(d_mm):
    return 10.0 * float(np.clip(1.0 - (d_mm - D_FULL_MM) / (D_ZERO_MM - D_FULL_MM), 0.0, 1.0))


def score_log(d_mm):
    """the log scale beside the approved linear one: 10 * clip(1 - log10(d / 2) / log10(200 / 2), 0, 1)"""
    return 10.0 * float(np.clip(1.0 - np.log10(max(float(d_mm), 1e-9) / D_FULL_MM) / np.log10(D_LOG_ZERO_MM / D_FULL_MM), 0.0, 1.0))


def lift_steps(fz, fh, idx, t=None):
    """STEPS among the frames idx: per foot, a run of unloaded frames (fz <= LOADED_N) whose height rises more than STEP_M above the
    foot's last loaded height (a 20 ms unloading of a rocking foot is not a step). [(foot 0 = L / 1 = R, first frame, last frame, apex m)]"""
    out = []
    for f in (0, 1):
        ref, run = None, None
        for i in idx:
            if fz[i] is None or fh[i] is None:
                continue
            if fz[i][f] > LOADED_N:
                if run is not None:
                    out.append((f, run[0], run[2], run[1])); run = None
                ref = fh[i][f]
            else:
                if ref is None:
                    ref = fh[i][f]
                a = fh[i][f] - ref
                run = (i, a, i) if run is None else (run[0], max(run[1], a), i)
        if run is not None:
            out.append((f, run[0], run[2], run[1]))
    return sorted([s for s in out if s[3] > STEP_M], key=lambda s: s[1])


def torque_share(tq, t):
    """the torque part: per leg / torso motor the rms torque over a sliding TAU_WIN_S window divided by its limit; the max over the
    13 motors and the windows (an I^2 t load: 0.3 = a motor carried 30 % of its limit as a 10 s average). None without torques"""
    rows = [i for i, v in enumerate(tq) if v is not None and len(v) >= 13]
    if len(rows) < 10:
        return None
    Q = np.asarray([tq[i][:13] for i in rows], float) / np.asarray(TAU_LIMIT[:13], float)
    tt = np.asarray([t[i] for i in rows], float)
    n = max(1, int(round(TAU_WIN_S / float(np.median(np.diff(tt))))))
    c = np.vstack([np.zeros((1, 13)), np.cumsum(Q ** 2, axis=0)])
    if len(Q) <= n:
        ms = c[-1] / len(Q)
        return {"share": round(float(np.sqrt(ms.max())), 4), "motor": int(np.argmax(ms)), "win_s": round(float(tt[-1] - tt[0]), 1)}
    ms = (c[n:] - c[:-n]) / n                                                             # [windows, 13] mean square / limit^2
    j = np.unravel_index(int(np.argmax(ms)), ms.shape)
    return {"share": round(float(np.sqrt(ms[j])), 4), "motor": int(j[1]), "win_s": TAU_WIN_S,
            "share_mean": round(float(np.sqrt(ms.mean(axis=0)).max()), 4)}


def torso_numbers(p, R, k):
    """the TORSO itself over the frames k against the first of them (recorded, not scored; operator 2026-11-27 "why not at the torso
    too?"): torso_link origin displacement (mm; in this body it is the pelvis origin), the chest point's displacement (mm; CHEST =
    0.42 m up the torso, where a lean shows), tilt change (deg, the angle between the torso z axes = roll / pitch) and yaw change
    (deg, signed, the largest |.|)"""
    o = p[k]
    ch = p[k] + np.einsum("nij,j->ni", R[k], CHEST)
    z = R[k][:, :, 2]
    dR = np.einsum("ji,njk->nik", R[k[0]], R[k])
    yaw = np.degrees(np.arctan2(dR[:, 1, 0], dR[:, 0, 0]))
    iy = int(np.argmax(np.abs(yaw)))
    return {"torso_mm": round(float(np.linalg.norm(o - o[0], axis=1).max()) * 1000.0, 2),
            "chest_mm": round(float(np.linalg.norm(ch - ch[0], axis=1).max()) * 1000.0, 2),
            "torso_tilt_deg": round(float(np.degrees(np.arccos(np.clip(z @ z[0], -1.0, 1.0))).max()), 3),
            "torso_yaw_deg": round(float(yaw[iy]), 3)}


def block_extras(rec, rest, hands_fn):
    """per block (any raw record): the base drift and yaw drift first -> last frame, the creep at the rest hand point (both ends of
    a reach block are at rest), mechanical energy and power, the torque share, the steps over the whole block"""
    t = np.asarray(rec["t"], float)
    p = np.asarray(rec["p"], float)
    R = rot(np.asarray(rec["quat"], float)) @ rot_z(np.asarray(rec["torso"], float))
    h = hands_fn(np.asarray(rest, float))
    a, b = p[0][:, None] + R[0] @ h.T, p[-1][:, None] + R[-1] @ h.T                       # [3, 2] the two rest hand points
    yaw = lambda M: float(np.degrees(np.arctan2(M[1, 0], M[0, 0])))
    out = {"dur_s": round(float(t[-1] - t[0]), 2), "base_drift_mm": round(float(np.linalg.norm(p[-1, :2] - p[0, :2])) * 1000.0, 1),
           "yaw_drift_deg": round((yaw(R[-1]) - yaw(R[0]) + 180.0) % 360.0 - 180.0, 2),
           "creep_mm": round(float(np.linalg.norm(b - a, axis=0).max()) * 1000.0, 1)}
    en = [v for v in rec.get("en") or [] if v is not None]
    if len(en) >= 2:
        out["energy_J"] = round(float(en[-1] - en[0]), 1); out["power_W"] = round(out["energy_J"] / max(out["dur_s"], 1e-6), 2)
    if rec.get("tq"):
        out["torque"] = torque_share(rec["tq"], rec["t"])
    dx = np.maximum(0.0, np.maximum(DESK_XY[0] - p[:, 0], p[:, 0] - DESK_XY[1]))
    dy = np.maximum(0.0, np.maximum(DESK_XY[2] - p[:, 1], p[:, 1] - DESK_XY[3]))
    out["desk_min_m"] = round(float(np.hypot(dx, dy).min()), 2)                              # the base's closest approach to the desk top
    if rec.get("fz") and rec.get("fh"):
        st = lift_steps(rec["fz"], rec["fh"], range(len(t)))
        out["steps"] = len(st); out["step_t"] = [round(float(t[s[1]] - t[0]), 2) for s in st]
    return out


def rot(q):
    """unit quaternions [n, (w, x, y, z)] -> rotation matrices [n, 3, 3]"""
    w, x, y, z = (q[:, i] for i in range(4))
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def rot_z(a):
    c, s, o, i = np.cos(a), np.sin(a), np.zeros_like(a), np.ones_like(a)
    return np.stack([np.stack([c, -s, o], -1), np.stack([s, c, o], -1), np.stack([o, o, i], -1)], -2)


def commanded_q(item, prev, t):
    """the commanded 14 arm joints t seconds into the motion: straight lines prev -> via knots -> item q, each joint at most
    item v (rad/s), then held"""
    knots = [np.asarray(prev, float)] + [np.asarray(k, float) for k in item.get("via", [])] + [np.asarray(item["q"], float)]
    for a, b in zip(knots[:-1], knots[1:]):
        dur = float(np.max(np.abs(b - a)) / item["v"])
        if t < dur:
            return a + (b - a) * (t / dur)
        t -= dur
    return knots[-1]


def score_block(rec, items, rest, hands_fn):
    """one test block -> a row per motion. hands_fn(q14) = the two commanded wrist points in the torso frame [2, 3]"""
    t = np.asarray(rec["t"], float)
    p = np.asarray(rec["p"], float)
    R = rot(np.asarray(rec["quat"], float)) @ rot_z(np.asarray(rec["torso"], float))      # torso attitude in the world
    rows, prev = [], np.asarray(rest, float)
    for it, mark in zip(items, rec["items"]):
        t0, t1 = float(mark["t0"]), float(mark["t0"]) + it["move_s"] + it["hold_s"]
        k = np.where((t >= t0 - 1e-9) & (t < t1 - 1e-9))[0]
        if len(k) < 2:
            rows.append({"name": it["name"], "d_mm": None, "score": 0.0, "score_log": 0.0, "note": "no frames"})
            prev = np.asarray(it["q"], float)
            continue
        h = np.stack([hands_fn(commanded_q(it, prev, ti - t0)) for ti in t[k]])           # [n, 2, 3] commanded, torso frame
        now = p[k][:, None, :] + np.einsum("nij,nhj->nhi", R[k], h)                        # where the commanded points are
        ref = p[k[0]][None, None, :] + np.einsum("ij,nhj->nhi", R[k[0]], h)                # ... had the body stayed at t0
        d = np.linalg.norm(now - ref, axis=2).max(axis=1) * 1000.0                         # mm, the worse hand per frame
        w = int(np.argmax(d))
        # settle: the last frame after the arm motion where the body-caused hand speed is above the threshold
        dt = float(np.median(np.diff(t[k])))
        n = max(1, int(round(SETTLE_WIN_S / dt)))
        off = (now - ref)[:, :, :]
        sp = np.linalg.norm(off[n:] - off[:-n], axis=2).max(axis=1) / (n * dt) * 1000.0    # mm/s over the window
        tm = t[k][n:] - t0
        late = np.where((tm >= it["move_s"]) & (sp > SETTLE_MM_S))[0]
        settle = 0.0 if len(late) == 0 else float(tm[late[-1]] - it["move_s"])
        dR = R[k[0]].T @ R[k[w]]
        mv = (t[k] - t0) < it["move_s"]                                                    # the arm's move phase, then its hold
        # d over the hold measured from the hold's OWN first frame (d_hold_mm keeps t0: it carries what the move left behind)
        hk = np.where(~mv)[0]
        d_ho = None
        if len(hk) > 1:
            refh = p[k[hk[0]]][None, None, :] + np.einsum("ij,nhj->nhi", R[k[hk[0]]], h[hk])
            d_ho = round(float(np.linalg.norm(now[hk] - refh, axis=2).max(axis=1).max()) * 1000.0, 2)
        rows.append({"name": it["name"], "speed": it["speed"], "d_mm": round(float(d[w]), 2), "score": round(score_of(float(d[w])), 2),
                     "d_move_mm": round(float(d[mv].max()), 2) if mv.any() else None, "d_hold_mm": round(float(d[~mv].max()), 2) if (~mv).any() else None,
                     "d_hold_own_mm": d_ho,
                     "score_log": round(score_log(float(d[w])), 2),
                     "t_worst_s": round(float(t[k][w] - t0), 2), "during": "move" if t[k][w] - t0 < it["move_s"] else "hold",
                     "settle_s": round(settle, 2), "settled": bool(settle < it["hold_s"] - SETTLE_WIN_S),
                     "base_shift_mm": round(float(np.linalg.norm(p[k[w]] - p[k[0]]) * 1000.0), 2),
                     "tilt_deg": round(float(np.degrees(np.arccos(np.clip(dR[2, 2], -1, 1)))), 3),
                     "yaw_deg": round(float(np.degrees(np.arctan2(dR[1, 0], dR[0, 0]))), 3),
                     "in_trained_box": it.get("in_trained_box")})
        rows[-1].update(torso_numbers(p, R, k))
        rows[-1].update(extras(rec, k, hands_fn))
        prev = np.asarray(it["q"], float)
    for it in items[len(rec["items"]):]:                      # a fall ended the block: the motions after it were never played
        rows.append({"name": it["name"], "speed": it["speed"], "d_mm": None, "score": 0.0, "score_log": 0.0, "note": "not played"})
    return rows


def extras(rec, k, hands_fn):
    """what the commander's raw record adds for the frames k of one motion: foot lifts (a loaded foot going to 0 N), arm hits (the
    sim's seconds-above-20 N counter growing), arm sag (measured against commanded wrist, torso frame, mm). {} for a bare record."""
    out = {}
    fz = rec.get("fz")
    if fz and all(fz[i] is not None for i in k):
        on = np.asarray([fz[i] for i in k], float) > 1.0                                  # [n, 2] loaded
        out["foot_lifts"] = int((on[:-1] & ~on[1:]).sum())
        out["foot_unloaded_s"] = round(float((~on).any(axis=1).sum() * float(rec.get("dt", 0.02))), 2)
        if rec.get("fh"):                                                                 # 2026-11-27: lift-offs > STEP_M = steps
            out["steps"] = len(lift_steps(fz, rec["fh"], k))
    scd = rec.get("scd")
    if scd and scd[k[0]] is not None and scd[k[-1]] is not None:
        g = np.diff(np.asarray([scd[i] for i in k], float)) > 0                           # intervals with an arm contact above 20 N
        out["arm_hits"] = int(g[0]) + int((g[1:] & ~g[:-1]).sum()) if len(g) else 0
        out["arm_contact_peak_N"] = round(float(max(rec["sc"][i] for i in k)), 1) if rec.get("sc") else None
    if rec.get("arms") and rec.get("arms_cmd"):
        j = k[:: max(1, len(k) // 25)]                                                    # 25 frames per motion are enough for a peak
        sag = [np.linalg.norm(hands_fn(np.asarray(rec["arms"][i], float)) - hands_fn(np.asarray(rec["arms_cmd"][i], float)), axis=1).max() for i in j]
        out["arm_sag_mm"] = round(float(max(sag)) * 1000.0, 1)
    return out


def score_stand(rec, rest, hands_fn):
    """B0, the quiet stand: the same hand-point distance with the arms at rest, against the block's first frame, over the whole
    block (so slow creep counts in full); + the worst 5 s window against that window's own first frame (what a 5 s reach would see)"""
    t = np.asarray(rec["t"], float)
    p = np.asarray(rec["p"], float)
    R = rot(np.asarray(rec["quat"], float)) @ rot_z(np.asarray(rec["torso"], float))
    h = hands_fn(np.asarray(rest, float))                                                 # [2, 3]
    pos = p[:, None, :] + np.einsum("nij,hj->nhi", R, h)                                  # [n, 2, 3] the rest hand points in the world
    d = np.linalg.norm(pos - pos[0], axis=2).max(axis=1) * 1000.0
    n = max(1, int(round(5.0 / float(np.median(np.diff(t))))))
    win = [float(np.linalg.norm(pos[i:i + n] - pos[i], axis=2).max()) * 1000.0 for i in range(0, max(1, len(t) - n), max(1, n // 5))]
    k = np.arange(len(t))
    return dict({"name": "quiet stand", "dur_s": round(float(t[-1] - t[0]), 1), "d_mm": round(float(d.max()), 2), "d_end_mm": round(float(d[-1]), 2),
                 "d_5s_worst_mm": round(max(win), 2), "score_5s": round(score_of(max(win)), 2),
                 "score_log_5s": round(score_log(max(win)), 2), "score_60s": round(score_of(float(d.max())), 2),
                 "score_log_60s": round(score_log(float(d.max())), 2)}, **torso_numbers(p, R, k), **extras(rec, k, hands_fn))


def summary(rows):
    s = [r["score"] for r in rows]
    sl = [r.get("score_log", 0.0) for r in rows]
    d = [r["d_mm"] for r in rows if r["d_mm"] is not None]
    out = {"n": len(rows), "score_mean": round(float(np.mean(s)), 2), "score_min": round(float(np.min(s)), 2),
           "score_log_mean": round(float(np.mean(sl)), 2), "score_log_min": round(float(np.min(sl)), 2),
           "d_mm_median": round(float(np.median(d)), 2) if d else None, "d_mm_p90": round(float(np.percentile(d, 90)), 2) if d else None,
           "d_mm_max": round(float(np.max(d)), 2) if d else None,
           "perfect": int(sum(x >= 10.0 for x in s)), "zero": int(sum(x <= 0.0 for x in s)),
           "unsettled": int(sum(1 for r in rows if r.get("settled") is False)), "not_played": int(sum(1 for r in rows if r.get("note") == "not played"))}
    for key in ("foot_lifts", "arm_hits", "steps"):           # the hard constraints' counts over the block
        if any(key in r for r in rows): out[key] = int(sum(r.get(key, 0) for r in rows))
    if any("arm_sag_mm" in r for r in rows): out["arm_sag_mm_max"] = max(r.get("arm_sag_mm", 0.0) for r in rows)
    tb = [r for r in rows if r.get("in_trained_box") and r["d_mm"] is not None]
    if tb and len(tb) < len(rows): out["score_mean_in_trained_box"] = round(float(np.mean([r["score"] for r in tb])), 2)
    st = [r.get("settle_s") for r in rows if r.get("settle_s") is not None]
    if st: out["settle_s_median"] = round(float(np.median(st)), 2)
    # 2026-11-27 (operator): the hand-point distance while the arm MOVES and while it HOLDS, and the torso itself (recorded, not scored)
    for key, name in (("d_move_mm", "d_move_mm"), ("d_hold_mm", "d_hold_mm"), ("d_hold_own_mm", "d_hold_own_mm"), ("torso_mm", "torso_mm"), ("chest_mm", "chest_mm"),
                      ("torso_tilt_deg", "tilt_deg"), ("torso_yaw_deg", "yaw_deg")):
        v = [abs(r[key]) for r in rows if r.get(key) is not None]
        if v:
            out[f"{name}_median"] = round(float(np.median(v)), 3); out[f"{name}_p90"] = round(float(np.percentile(v, 90)), 3)
    return out


PUSH_STEPS_ZERO, PUSH_DIST_ZERO_M = 4, 0.5      # B4 push points (OPEN): 1 - 0.5 min(1, steps / 4) - 0.5 min(1, dist / 0.5); a fall = 0
HO_STEPS_ZERO, HO_QUIET_FULL_S, HO_QUIET_ZERO_S, HO_LATE_S = 6, 2.0, 10.0, 10.0   # B5 handover points (OPEN) + the late-step limit


def push_points(held, steps, dist_m):
    """B4 (OPEN): one push in 0..1. Worked: held, 2 steps, 0.2 m -> 1 - 0.5 x 0.5 - 0.5 x 0.4 = 0.55"""
    if not held:
        return 0.0
    return float(1.0 - 0.5 * min(1.0, steps / PUSH_STEPS_ZERO) - 0.5 * min(1.0, (dist_m or 0.0) / PUSH_DIST_ZERO_M))


def handover_points(ok, steps, t_quiet):
    """B5 (OPEN): one handover in 0..1 = 0.7 clip(1 - steps / 6) + 0.3 clip(1 - (t_quiet - 2) / 8); a fall / failed switch = 0.
    Worked: 3 steps, the last one over 4 s after the switch -> 0.7 x 0.5 + 0.3 x 0.75 = 0.575"""
    if not ok:
        return 0.0
    return float(0.7 * np.clip(1.0 - steps / HO_STEPS_ZERO, 0.0, 1.0)
                 + 0.3 * np.clip(1.0 - (t_quiet - HO_QUIET_FULL_S) / (HO_QUIET_ZERO_S - HO_QUIET_FULL_S), 0.0, 1.0))


def seg_hits(seg):
    return int((seg.get("self_contact") or {}).get("hits") or 0)


def score_pushes(rec):
    """B4: one row per push from the commander's push metrics + the steps (lift-offs > STEP_M) of the push segment's raw frames"""
    t = np.asarray(rec["t"], float); seg = rec.get("seg") or []
    rows = []
    for sg in rec["segments"]:
        if not sg["name"].startswith("push:") or "push" not in sg:
            continue
        P = sg["push"]
        idx = [i for i, n in enumerate(seg) if n == sg["name"]]
        st = lift_steps(rec["fz"], rec["fh"], idx) if idx and rec.get("fz") else []
        held = bool(P.get("held")) and not sg.get("fell")
        rows.append({"name": sg["name"], "mode": P["mode"], "level": P["level"], "dir": P["dir"], "held": held, "steps": len(st),
                     "lifts": P.get("steps"), "dist_m": P.get("dist_m"), "tilt_peak_deg": P.get("tilt_peak_deg"),
                     "lean_first_deg": P.get("lean_first_deg"), "counter_sway_deg": P.get("counter_sway_deg"), "recovery_s": P.get("recovery_s"),
                     "energy_J": P.get("energy_J"), "arm_hits": seg_hits(sg), "arm_peak_deg": P.get("arm_peak_deg"),
                     "points": round(push_points(held, len(st), P.get("dist_m")), 3)})
    n_planned = 8 * (len(rec.get("push_levels") or [0.5, 1.0, 1.5]) + 1)
    hd = [r for r in rows if r["held"]]
    sm = {"n": len(rows), "n_planned": n_planned, "held": len(hd), "falls": len(rec.get("falls") or []),
          "points_mean": round(float(np.sum([r["points"] for r in rows]) / n_planned), 3),
          "steps": int(sum(r["steps"] for r in rows)), "steps_held": int(sum(r["steps"] for r in hd)),
          "dist_m_median_held": round(float(np.median([r["dist_m"] for r in hd])), 3) if hd else None,
          "lean_deg_max_held": round(float(max(r["lean_first_deg"] or 0.0 for r in hd)), 2) if hd else None,
          "tilt_deg_max_held": round(float(max(r["tilt_peak_deg"] or 0.0 for r in hd)), 2) if hd else None,
          "energy_J": round(float(sum(r["energy_J"] or 0.0 for r in rows)), 1),
          "arm_hits": int(sum(seg_hits(sg) for sg in rec["segments"])), "arm_hits_pushes": int(sum(r["arm_hits"] for r in rows))}
    for mode in ("stand", "reach"):
        m = [r for r in rows if r["mode"] == mode]
        if m: sm[f"held_{mode}"] = sum(r["held"] for r in m); sm[f"n_{mode}"] = len(m)
    return rows, sm


def score_handover(rec):
    """B5 (one variant): the steps after the switch (lift-offs > STEP_M in the 'after' segment's raw frames, timed from its first
    frame = the switch), the time of the last one (the time to quiet), late steps (> HO_LATE_S after the switch), the final stance"""
    t = np.asarray(rec["t"], float); seg = rec.get("seg") or []
    idx = [i for i, n in enumerate(seg) if n == "after"]
    aft = next((sg for sg in rec["segments"] if sg["name"] == "after"), None)
    ok = rec.get("result") == "DONE" and not rec.get("falls") and bool(idx) and aft is not None and not aft.get("fell")
    row = {"name": rec.get("test"), "variant": rec.get("variant"), "trigger": (rec.get("bho") or {}).get("trigger"), "ok": ok, "result": rec.get("result"),
           "falls": len(rec.get("falls") or []), "switch_wait_s": rec.get("switch_wait_s"), "arm_hits": int(sum(seg_hits(sg) for sg in rec["segments"]))}
    iw = [i for i, n in enumerate(seg) if n == "switch_wait"]
    if iw and rec.get("fz"):
        row["steps_wait"] = len(lift_steps(rec["fz"], rec["fh"], iw))                    # the OLD policy's steps between the request and the switch
    if idx:
        t0 = t[idx[0]]
        st = lift_steps(rec["fz"], rec["fh"], idx)
        on = [round(float(t[s[1]] - t0), 2) for s in st]; off = [round(float(t[s[2]] - t0), 2) for s in st]
        row.update({"steps": len(st), "step_t": on, "step_apex_cm": [round(s[3] * 100, 1) for s in st],
                    "t_quiet_s": max(off) if off else 0.0, "late_steps": sum(1 for x in on if x > HO_LATE_S),
                    "after_s": round(float(t[idx[-1]] - t0), 2)})
        p = np.asarray([rec["p"][i] for i in idx], float)
        row["drift_after_mm"] = round(float(np.linalg.norm(p[-1, :2] - p[0, :2])) * 1000.0, 1)
    if aft is not None:
        row.update({k: aft.get(k) for k in ("sep_end", "stag_end", "toe_L", "toe_R", "yaw_change_deg", "tilt_max", "rate_peak2", "qt_jump_deg")})
        row["swings_engine"] = (aft.get("swing") or {}).get("swings")
    row["points"] = round(handover_points(ok, row.get("steps", 0), row.get("t_quiet_s", 0.0)), 3)
    return [row], dict(row)


def selftest():
    """synthetic bodies with a known answer (no rig): still, the September lean about the ankles, 1 deg of torso yaw"""
    it = {"name": "x", "q": [0.0] * 14, "v": 1.0, "speed": "fast", "move_s": 1.0, "hold_s": 3.0}
    n, dt = 200, 0.02
    t = np.arange(n) * dt
    ramp = np.clip(t / 1.0, 0.0, 1.0)

    def rec(p, quat, torso):
        return {"t": t.tolist(), "p": p.tolist(), "quat": quat.tolist(), "torso": torso.tolist(), "items": [{"name": "x", "t0": 0.0}]}

    still_q = np.tile([1.0, 0, 0, 0], (n, 1))
    p0 = np.tile([0.0, 0.0, 0.97], (n, 1))
    out = {}
    # 1. nothing moves
    hands = lambda q: np.array([[0.30, 0.20, 0.42], [0.30, -0.20, 0.42]])
    out["still"] = score_block(rec(p0, still_q, np.zeros(n)), [it], [0.0] * 14, hands)[0]
    # 2. the whole body pitches BACK 1.03 deg about the ankles (0.97 m under the base); hands straight above the base at shoulder height
    a = -np.radians(1.03) * ramp                                    # pitch about y, negative = backward
    quat = np.stack([np.cos(a / 2), np.zeros(n), np.sin(a / 2), np.zeros(n)], 1)
    p = np.stack([0.97 * np.sin(a), np.zeros(n), 0.97 * np.cos(a)], 1)
    sh = lambda q: np.array([[0.0, 0.15, 0.42], [0.0, -0.15, 0.42]])
    out["sept_lean"] = score_block(rec(p, quat, np.zeros(n)), [it], [0.0] * 14, sh)[0]
    # 3. the torso yaws 1 deg, one hand 0.5 m ahead on the yaw axis's x
    fw = lambda q: np.array([[0.50, 0.0, 0.30], [0.0, -0.20, 0.0]])
    out["yaw_1deg"] = score_block(rec(p0, still_q, np.radians(1.0) * ramp), [it], [0.0] * 14, fw)[0]
    want = {"still": (0.0, 10.0), "sept_lean": (1.39 * np.sin(np.radians(1.03)) * 1000, 0.0), "yaw_1deg": (0.5 * np.radians(1.0) * 1000, 6.26)}
    ok = True
    for k, (d, s) in want.items():
        good = abs(out[k]["d_mm"] - d) < 0.15 and abs(out[k]["score"] - s) < 0.1
        ok &= good
        print(f"{'OK ' if good else 'BAD'} {k}: d {out[k]['d_mm']} mm (expected {d:.2f}), score {out[k]['score']} (expected {s:.2f}), "
              f"base shift {out[k]['base_shift_mm']} mm, tilt {out[k]['tilt_deg']} deg, yaw {out[k]['yaw_deg']} deg, settle {out[k]['settle_s']} s")
    # the commanded path: a 2-knot motion at 1 rad/s takes max|dq| per leg
    item = {"q": [1.0] + [0.0] * 13, "via": [[0.0, 0.5] + [0.0] * 12], "v": 1.0}
    q = commanded_q(item, [0.0] * 14, 1.0)                          # 0.5 s to the via knot, then 0.5 s of the 1.0 s second leg
    good = np.allclose(q[:2], [0.5, 0.25])
    ok &= good
    print(f"{'OK ' if good else 'BAD'} commanded path through a via knot: q[0:2] at 1.0 s = {np.round(q[:2], 3)} (expected [0.5 0.25])")
    print("SELFTEST PASS" if ok else "SELFTEST FAIL")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("record", nargs="?")
    ap.add_argument("--targets", default=TARGETS)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--json", default="", help="also write the rows + the summary here")
    a = ap.parse_args()
    if a.selftest or not a.record:
        raise SystemExit(0 if selftest() else 1)
    from balance_exam_targets import Arms
    T, rec, A = json.load(open(a.targets)), json.load(open(a.record)), Arms()
    if rec["test"] == "B0":
        rows, sm = [], score_stand(rec, T["rest"], A.hands)
    elif rec["test"] == "B4":
        rows, sm = score_pushes(rec)
    elif rec["test"].startswith("B5"):
        rows, sm = score_handover(rec)
    else:
        rows = score_block(rec, T["tests"][rec["test"]], T["rest"], A.hands)
        sm = summary(rows)
    if rec.get("t") and len(rec["t"]) > 2:
        sm["block"] = block_extras(rec, T["rest"], A.hands)
    if rec["test"] == "B4" or rec["test"].startswith("B5"):
        for r in rows:
            print(json.dumps(r)[:300])
        print(rec["test"], rec.get("result", ""), json.dumps(sm))
        if a.json:
            json.dump({"test": rec["test"], "result": rec.get("result"), "balance": rec.get("balance"), "fell": rec.get("fell"), "summary": sm,
                       "rows": rows}, open(a.json, "w"), indent=1)
        return
    for r in rows:
        if r["d_mm"] is None:
            print(f"{r['name']:44s} {r.get('note')}: score 0"); continue
        print(f"{r['name']:44s} d {r['d_mm']:7.2f} mm  score {r['score']:5.2f}  worst at {r['t_worst_s']:5.2f} s ({r['during']})  settle {r['settle_s']:.2f} s  "
              f"shift {r['base_shift_mm']:.1f} mm tilt {r['tilt_deg']:.2f} deg yaw {r['yaw_deg']:+.2f} deg"
              + (f"  lifts {r['foot_lifts']}" if r.get("foot_lifts") else "") + (f"  ARM HITS {r['arm_hits']}" if r.get("arm_hits") else "")
              + (f"  sag {r['arm_sag_mm']:.0f} mm" if "arm_sag_mm" in r else ""))
    print(rec["test"], rec.get("result", ""), json.dumps(sm))
    if a.json:
        json.dump({"test": rec["test"], "result": rec.get("result"), "balance": rec.get("balance"), "fell": rec.get("fell"), "summary": sm, "rows": rows,
                   "segments": rec.get("segments")}, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
