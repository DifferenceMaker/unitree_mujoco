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
SETTLE_MM_S, SETTLE_WIN_S = 5.0, 0.2


def score_of(d_mm):
    return 10.0 * float(np.clip(1.0 - (d_mm - D_FULL_MM) / (D_ZERO_MM - D_FULL_MM), 0.0, 1.0))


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
            rows.append({"name": it["name"], "d_mm": None, "score": 0.0, "note": "no frames"})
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
        rows.append({"name": it["name"], "speed": it["speed"], "d_mm": round(float(d[w]), 2), "score": round(score_of(float(d[w])), 2),
                     "t_worst_s": round(float(t[k][w] - t0), 2), "during": "move" if t[k][w] - t0 < it["move_s"] else "hold",
                     "settle_s": round(settle, 2), "settled": bool(settle < it["hold_s"] - SETTLE_WIN_S),
                     "base_shift_mm": round(float(np.linalg.norm(p[k[w]] - p[k[0]]) * 1000.0), 2),
                     "tilt_deg": round(float(np.degrees(np.arccos(np.clip(dR[2, 2], -1, 1)))), 3),
                     "yaw_deg": round(float(np.degrees(np.arctan2(dR[1, 0], dR[0, 0]))), 3),
                     "in_trained_box": it.get("in_trained_box")})
        rows[-1].update(extras(rec, k, hands_fn))
        prev = np.asarray(it["q"], float)
    for it in items[len(rec["items"]):]:                      # a fall ended the block: the motions after it were never played
        rows.append({"name": it["name"], "speed": it["speed"], "d_mm": None, "score": 0.0, "note": "not played"})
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
                 "d_5s_worst_mm": round(max(win), 2), "score_5s": round(score_of(max(win)), 2)}, **extras(rec, k, hands_fn))


def summary(rows):
    s = [r["score"] for r in rows]
    d = [r["d_mm"] for r in rows if r["d_mm"] is not None]
    out = {"n": len(rows), "score_mean": round(float(np.mean(s)), 2), "score_min": round(float(np.min(s)), 2),
           "d_mm_median": round(float(np.median(d)), 2) if d else None, "d_mm_p90": round(float(np.percentile(d, 90)), 2) if d else None,
           "d_mm_max": round(float(np.max(d)), 2) if d else None,
           "perfect": int(sum(x >= 10.0 for x in s)), "zero": int(sum(x <= 0.0 for x in s)),
           "unsettled": int(sum(1 for r in rows if r.get("settled") is False)), "not_played": int(sum(1 for r in rows if r.get("note") == "not played"))}
    for key in ("foot_lifts", "arm_hits"):                    # the hard constraints' counts over the block
        if any(key in r for r in rows): out[key] = int(sum(r.get(key, 0) for r in rows))
    if any("arm_sag_mm" in r for r in rows): out["arm_sag_mm_max"] = max(r.get("arm_sag_mm", 0.0) for r in rows)
    tb = [r for r in rows if r.get("in_trained_box") and r["d_mm"] is not None]
    if tb and len(tb) < len(rows): out["score_mean_in_trained_box"] = round(float(np.mean([r["score"] for r in tb])), 2)
    return out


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
    else:
        rows = score_block(rec, T["tests"][rec["test"]], T["rest"], A.hands)
        sm = summary(rows)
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
