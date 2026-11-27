#!/usr/bin/env python3
"""balance_exam_report.py <run dir> [--out record_<slug>.json] [--tag T] [--stamp S] [--walk W] [--error WHY] -- the BALANCE EXAM's
record of one policy (2026-11-27; results/BALANCE_EXAM_SPEC.md section 7; the contract shared with the study side:
balance_record_contract.md -- keys may be ADDED, never renamed).

Input = one tools/balance_exam.sh output dir: summary.json, score_<block>.json (B0 B1 B1w B3 B4 B5_<v> B6), pay<NN>/score_B2.json.
Output = {"kind": "balance_exam", "version": 1, "complete", "error", "balance", "meta", "score", "constraints", "feasible", "metrics",
"blocks"}. Every part is computed twice: on the APPROVED linear motion scale (score = 10 clip(1 - (d - 2) / 18, 0, 1)) and on the LOG
scale beside it (10 clip(1 - log10(d / 2) / log10(100), 0, 1)); parts without a distance (pushes, handover, survival, energy, torque)
are the same on both.

    part        max  formula (s = the motion score 0..10 on the scale; OPEN = an exam-side choice for the operator)
    manip        35  B1 15 + B1w 8 + B3 7 + B2 5, each x mean motion score / 10 (B2 = the mean over the payload levels)
    push         15  15 x mean over the 32 planned pushes of: 0 if it fell, else 1 - 0.5 min(1, steps / 4) - 0.5 min(1, dist / 0.5 m)   OPEN
    handover     10  10 x mean over the 5 variants of: 0 if it fell / the switch failed, else
                     0.7 clip(1 - steps after the switch / 6) + 0.3 clip(1 - (t of the last step's touchdown - 2 s) / 8 s)              OPEN
    stand        10  B0: 0.5 s(worst 5 s window) + 0.5 s(whole 60 s), minus 2.5 per step > 1.5 cm, floor 0                             OPEN
    endurance    10  B6: 0.5 x mean motion score + 0.5 s(creep: the rest hand point's distance first -> last frame of B6)            OPEN
    survival     10  10 x max(0, 1 - falls / 4); falls = every block but the pushes (a push fall is scored in push: the walk
                     exam's convention)                                                                                              OPEN
    energy        5  5 x clip(1 - (P - 10 W) / 40 W), P = mean mechanical power sum |tau qdot| over B1 + B6                            OPEN
    torque        5  5 x clip(1 - (share - 0.10) / 0.30), share = max over the 13 leg / torso motors and every 10 s window of
                     rms(tau) / limit over B0 B1 B1w B3 B6 (an I^2 t average)                                                       OPEN
Constraints (c <= 0 = satisfied): no_falls (falls outside the pushes), no_lift_manip (steps > 1.5 cm in B1 B1w B2 B3 B6), arm_hits
(arm contacts > 20 N in every block, pushes included: the operator's rule), ho_late_step (steps later than 10 s after a handover switch).
"""
import argparse
import glob
import json
import math
import os
import re
import statistics

HERE = os.path.dirname(os.path.abspath(__file__))
MAX = {"manip": 35, "push": 15, "handover": 10, "stand": 10, "endurance": 10, "survival": 10, "energy": 5, "torque": 5}
MANIP = {"B1": 15, "B1w": 8, "B3": 7, "B2": 5}
BVARS = ["fwd", "side", "turn", "comb", "b2w"]               # the SCORED B5 variants (the request in the step the command drops to zero)
BVARS_HOLD = ["fwd_hold", "side_hold", "turn_hold", "comb_hold"]   # recorded only: the homing commander's 1 s hold before the request
STAND_STEP_PEN = 2.5
SURV_FALLS_ZERO = 4
P_FULL_W, P_ZERO_W = 10.0, 50.0
TQ_FULL, TQ_ZERO = 0.10, 0.40
MANIP_BLOCKS = ("B1", "B1w", "B2", "B3", "B6")   # no foot lift here (the constraint)
TORQUE_BLOCKS = ("B0", "B1", "B1w", "B3", "B6")
ENERGY_BLOCKS = ("B1", "B6")
# list defects: motions whose arm hits are the LIST's (the v1 centre_mid poses put the shoulder into the torso: the arm-hit audit,
# spec section 7); v2 has none
LIST_DEFECT = {1: re.compile(r"centre_mid")}


def clip01(x):
    return max(0.0, min(1.0, float(x)))


def s_lin(d):
    return 10.0 * clip01(1.0 - (d - 2.0) / 18.0)


def s_log(d):
    return 10.0 * clip01(1.0 - math.log10(max(d, 1e-9) / 2.0) / 2.0)


def load(path):
    try:
        return json.load(open(path))
    except Exception:
        return None


def report(run, tag=None, stamp=None, walk=None, error=None):
    S = load(os.path.join(run, "summary.json")) or {}
    bal = S.get("balance") or os.path.basename(os.path.normpath(run))
    sc = {b: load(os.path.join(run, f"score_{b}.json")) for b in ["B0", "B1", "B1w", "B3", "B4", "B6"] + [f"B5_{v}" for v in BVARS + BVARS_HOLD]}
    pays = sorted(glob.glob(os.path.join(run, "pay*", "score_B2.json")))
    b2 = [(os.path.basename(os.path.dirname(f)), load(f)) for f in pays]
    b2 = [(k, v) for k, v in b2 if v]
    psum = [load(os.path.join(os.path.dirname(f), "summary.json")) or {} for f in pays]
    targets = S.get("targets") or ""
    tver = int(re.search(r"_v(\d+)\.json", targets).group(1)) if re.search(r"_v(\d+)\.json", targets) else None
    missing, parts = [], {"lin": {}, "log": {}}
    M = {}
    blocks = {}
    for b, d in sc.items():
        if d: blocks[b] = dict(d["summary"], result=d.get("result"), fell=d.get("fell"))
    for k, d in b2:
        blocks[f"B2_{k}"] = dict(d["summary"], result=d.get("result"), fell=d.get("fell"))

    # ── manipulation ──
    def mean_score(b, key):
        if b == "B2":
            v = [d["summary"].get(key) for _, d in b2 if d["summary"].get(key) is not None]
            return (sum(v) / len(v)) if v else None
        d = sc.get(b)
        return None if not d else d["summary"].get(key)
    for sk, key in (("lin", "score_mean"), ("log", "score_log_mean")):
        tot = 0.0
        for b, pts in MANIP.items():
            m = mean_score(b, key)
            if m is None:
                if sk == "lin": missing.append(f"manip:{b}")
                continue
            tot += pts * m / 10.0
        parts[sk]["manip"] = round(tot, 3)

    # ── pushes ──
    p4 = sc.get("B4")
    if p4:
        v = 15.0 * float(p4["summary"].get("points_mean") or 0.0)
    else:
        v = 0.0; missing.append("push")
    parts["lin"]["push"] = parts["log"]["push"] = round(v, 3)

    # ── handover ──
    hv = [sc.get(f"B5_{x}") for x in BVARS]
    if any(hv):
        v = 10.0 * sum((h["summary"].get("points") or 0.0) if h else 0.0 for h in hv) / len(BVARS)
        for x, h in zip(BVARS, hv):
            if not h: missing.append(f"handover:{x}")
    else:
        v = 0.0; missing.append("handover")
    parts["lin"]["handover"] = parts["log"]["handover"] = round(v, 3)

    # ── stand (B0) ──
    b0 = (sc.get("B0") or {}).get("summary")
    if b0:
        steps0 = int(b0.get("steps") or 0)
        for sk, f in (("lin", s_lin), ("log", s_log)):
            parts[sk]["stand"] = round(max(0.0, 0.5 * f(b0["d_5s_worst_mm"]) + 0.5 * f(b0["d_mm"]) - STAND_STEP_PEN * steps0), 3)
    else:
        parts["lin"]["stand"] = parts["log"]["stand"] = 0.0; missing.append("stand")

    # ── endurance (B6) ──
    b6 = (sc.get("B6") or {}).get("summary")
    if b6 and (b6.get("block") or {}).get("creep_mm") is not None:
        cr = b6["block"]["creep_mm"]
        parts["lin"]["endurance"] = round(0.5 * b6["score_mean"] + 0.5 * s_lin(cr), 3)
        parts["log"]["endurance"] = round(0.5 * b6["score_log_mean"] + 0.5 * s_log(cr), 3)
    else:
        parts["lin"]["endurance"] = parts["log"]["endurance"] = 0.0; missing.append("endurance")

    # ── falls (survival + no_falls), steps in manipulation, arm hits ──
    falls_by = {}
    for b, d in sc.items():
        if not d or b == "B4": continue
        if b.startswith("B5"):
            n = int(d["summary"].get("falls") or 0)
        else:
            n = 1 if d.get("fell") or d.get("result") == "FELL" else 0
        if n: falls_by[b] = n
    for k, d in b2:
        if d.get("fell") or d.get("result") == "FELL": falls_by[f"B2_{k}"] = 1
    falls = sum(falls_by.values())
    ran_any = any(sc.values())
    parts["lin"]["survival"] = parts["log"]["survival"] = round(10.0 * clip01(1.0 - falls / SURV_FALLS_ZERO), 3) if ran_any else 0.0
    if not ran_any: missing.append("survival")

    lift_by = {}
    for b in MANIP_BLOCKS:
        if b == "B2":
            for k, d in b2:
                n = int(d["summary"].get("steps") or 0)
                if n: lift_by[f"B2_{k}"] = n
        elif sc.get(b):
            n = int(sc[b]["summary"].get("steps") or 0)
            if n: lift_by[b] = n
    hits_by = {}
    hits_list = 0
    rx = LIST_DEFECT.get(tver)
    for b, d in list(sc.items()) + [(f"B2_{k}", d) for k, d in b2]:
        if not d: continue
        n = int(d["summary"].get("arm_hits") or 0)
        if n: hits_by[b] = n
        if rx is not None:
            hits_list += sum(int(r.get("arm_hits") or 0) for r in d.get("rows", []) if rx.search(r.get("name") or ""))
    late = sum(int((sc.get(f"B5_{x}") or {}).get("summary", {}).get("late_steps") or 0) for x in BVARS + BVARS_HOLD)

    # ── energy, torque ──
    E = T = 0.0
    for b in ENERGY_BLOCKS:
        bl = ((sc.get(b) or {}).get("summary") or {}).get("block") or {}
        if bl.get("energy_J") is not None:
            E += bl["energy_J"]; T += bl["dur_s"]
    if T > 0:
        P = E / T
        parts["lin"]["energy"] = parts["log"]["energy"] = round(5.0 * clip01(1.0 - (P - P_FULL_W) / (P_ZERO_W - P_FULL_W)), 3)
    else:
        P = None; parts["lin"]["energy"] = parts["log"]["energy"] = 0.0; missing.append("energy")
    shares = {}
    for b in TORQUE_BLOCKS:
        tq = (((sc.get(b) or {}).get("summary") or {}).get("block") or {}).get("torque")
        if tq: shares[b] = tq["share"]
    if shares:
        share = max(shares.values())
        parts["lin"]["torque"] = parts["log"]["torque"] = round(5.0 * clip01(1.0 - (share - TQ_FULL) / (TQ_ZERO - TQ_FULL)), 3)
    else:
        share = None; parts["lin"]["torque"] = parts["log"]["torque"] = 0.0
        missing.append("torque")

    # ── metrics (flat; the contract's keys first) ──
    g = lambda b, k: ((sc.get(b) or {}).get("summary") or {}).get(k)
    gb = lambda b, k: (((sc.get(b) or {}).get("summary") or {}).get("block") or {}).get(k)
    b4 = (p4 or {}).get("summary") or {}
    h_ok = [(sc.get(f"B5_{x}") or {}).get("summary") for x in BVARS]
    h_ok = [h for h in h_ok if h]
    h_hold = [h for h in ((sc.get(f"B5_{x}") or {}).get("summary") for x in BVARS_HOLD) if h]
    b2_names = {r["name"] for _, d in b2 for r in d.get("rows", [])}
    b2_zero_d = [r["d_mm"] for r in (sc.get("B1") or {}).get("rows", []) if r["name"] in b2_names and r.get("d_mm") is not None]
    b2_zero = round(float(statistics.median(b2_zero_d)), 2) if b2_zero_d else None
    pay_kg = lambda k: f"{int(k[3:]) / 100:.2f}" if k[3:].isdigit() and len(k) == 6 else f"{int(k[3:]) / 10:.2f}"   # pay025 -> 0.25 (pay05 = the 11-27 tenths)
    settle = [g(b, "settle_s_median") for b in ("B1", "B1w", "B3", "B6") if g(b, "settle_s_median") is not None]
    M.update({
        "b0_d_mm": g("B0", "d_mm"), "b0_d5_mm": g("B0", "d_5s_worst_mm"), "b0_yaw_deg": gb("B0", "yaw_drift_deg"),
        "b0_drift_mm": gb("B0", "base_drift_mm"), "b0_lifts": g("B0", "steps"),
        "b1_d_median_mm": g("B1", "d_mm_median"), "b1_d_p90_mm": g("B1", "d_mm_p90"),
        "b1w_d_median_mm": g("B1w", "d_mm_median"), "b1w_d_p90_mm": g("B1w", "d_mm_p90"),
        "b3_d_median_mm": g("B3", "d_mm_median"), "b3_d_p90_mm": g("B3", "d_mm_p90"),
        "b6_d_median_mm": g("B6", "d_mm_median"), "b6_creep_mm": gb("B6", "creep_mm"),
        "b2_d_median_mm": (lambda v: round(sum(v) / len(v), 2) if v else None)([d["summary"]["d_mm_median"] for _, d in b2 if d["summary"].get("d_mm_median") is not None]),   # mean of the levels' medians
        "b4_held": b4.get("held"), "b4_n": b4.get("n_planned"), "b4_steps": b4.get("steps"), "b4_lean_deg_max": b4.get("lean_deg_max_held"),
        "b4_arm_hits": b4.get("arm_hits"),
        "b5_steps_after_switch": sum(int(h.get("steps") or 0) for h in h_ok) if h_ok else None,
        "b5_time_to_quiet_s": max((h.get("t_quiet_s") or 0.0) for h in h_ok) if h_ok else None,
        "arm_hits_total": sum(hits_by.values()), "arm_hits_list": hits_list,
        "falls": falls, "energy_J": round(E, 1) if T > 0 else None, "torque_share": share, "settle_s_median": round(sorted(settle)[len(settle) // 2], 2) if settle else None,
        # added keys (not in the contract's list; never renamed)
        "b0_drift_rate_mm_min": round(gb("B0", "base_drift_mm") / gb("B0", "dur_s") * 60.0, 1) if gb("B0", "base_drift_mm") is not None and gb("B0", "dur_s") else None,
        "b1_score_lin": g("B1", "score_mean"), "b1_score_log": g("B1", "score_log_mean"),
        "b1w_score_log": g("B1w", "score_log_mean"), "b3_score_log": g("B3", "score_log_mean"), "b6_score_log": g("B6", "score_log_mean"),
        "b2_score_log": mean_score("B2", "score_log_mean"),
        "b4_falls": b4.get("falls"), "b4_held_stand": b4.get("held_stand"), "b4_held_reach": b4.get("held_reach"),
        "b4_dist_m_median": b4.get("dist_m_median_held"), "b4_energy_J": b4.get("energy_J"),
        "b5_late_steps": late,
        "b5_hold_steps_after_switch": sum(int(h.get("steps") or 0) for h in h_hold) if h_hold else None,
        "b5_hold_drift_after_mm_max": max((h.get("drift_after_mm") or 0.0) for h in h_hold) if h_hold else None,
        "b5_by_variant": {h["variant"]: {k: h.get(k) for k in ("steps", "steps_wait", "switch_wait_s", "t_quiet_s", "drift_after_mm", "yaw_change_deg", "points")}
                          for h in h_ok + h_hold},
        "arm_hits_manip": sum(v for b, v in hits_by.items() if b != "B4"), "arm_hits_push": int(hits_by.get("B4", 0)), "b5_drift_after_mm_max": max((h.get("drift_after_mm") or 0.0) for h in h_ok) if h_ok else None,
        "b5_yaw_after_deg_max": max(abs(h.get("yaw_change_deg") or 0.0) for h in h_ok) if h_ok else None,
        "power_W": round(P, 2) if P is not None else None, "lifts_manip": sum(lift_by.values()),
        # falls: "falls" = every block BUT the pushes (survival, no_falls); a push the policy did not hold is a push fall, scored in the
        # push points only -- the walk exam's Test 2 rule (EXAM2_SPEC 11.4, exam_score.py survival / no_falls). Both are here:
        **({"b2_d_median_mm_0.00": b2_zero} if b2_zero is not None else {}),   # level 0 = the same motions in B1 (no payload)
        **{f"b2_d_median_mm_{pay_kg(k)}": d["summary"].get("d_mm_median") for k, d in b2},
        **{f"b2_score_log_{pay_kg(k)}": d["summary"].get("score_log_mean") for k, d in b2},
        **{f"{b.lower()}_{n}_median": g(b, f"{n}_median") for b in ("B1", "B1w", "B3", "B6") for n in ("torso_mm", "chest_mm", "tilt_deg", "yaw_deg")},
        # B0 = one stand: its 60 s numbers under the same names
        "b0_torso_mm_median": g("B0", "torso_mm"), "b0_chest_mm_median": g("B0", "chest_mm"), "b0_tilt_deg_median": g("B0", "torso_tilt_deg"),
        "b0_yaw_deg_median": abs(g("B0", "torso_yaw_deg")) if g("B0", "torso_yaw_deg") is not None else None,
        **{f"{b.lower()}_{n}_p90": g(b, f"{n}_p90") for b in ("B1", "B1w", "B3", "B6") for n in ("torso_mm", "chest_mm", "tilt_deg", "yaw_deg")},
        **{f"{b.lower()}_d_{n}_median_mm": g(b, f"d_{n}_mm_median") for b in ("B1", "B1w", "B3", "B6") for n in ("move", "hold", "hold_own")},
        "falls_push": int(b4.get("falls") or 0), "falls_all": falls + int(b4.get("falls") or 0),
        "desk_min_m": min([v for v in (gb(b, "desk_min_m") for b in sc) if v is not None] or [None]) if any(gb(b, "desk_min_m") is not None for b in sc) else None,
        "falls_by_block": falls_by, "arm_hits_by_block": hits_by, "lifts_by_block": lift_by, "torque_share_by_block": shares,
    })
    cons = {"no_falls": float(falls), "no_lift_manip": float(sum(lift_by.values())), "arm_hits": float(sum(hits_by.values())), "ho_late_step": float(late)}
    b4rows = (p4 or {}).get("rows") or []
    pfell = [r["name"].split(":", 1)[1] for r in b4rows if not r.get("held")]
    phits = {r["name"].split(":", 1)[1]: r["arm_hits"] for r in b4rows if r.get("arm_hits")}
    cons_detail = {
        "no_falls": f"{falls} falls outside the pushes {falls_by or ''}; push falls {len(pfell)} {pfell} are scored in the push points, "
                    "not counted here and not in survival (the walk exam's Test 2 rule, EXAM2_SPEC 11.4); metrics.falls_push / falls_all",
        "no_lift_manip": f"steps > 1.5 cm in B1 B1w B2 B3 B6: {lift_by or 0}",
        "arm_hits": f"arm contacts > 20 N (the sim's arm self-contact: arm vs torso / pelvis / legs / the other arm; floor and desk are not "
                    f"in it), every block, pushes included: {hits_by or 0}; in B4 per push {phits or 0}",
        "ho_late_step": f"steps later than 10 s after a B5 switch: {late}"}
    complete = error is None and all(sc.get(b) for b in ("B0", "B1", "B1w", "B3", "B4", "B6")) and all(sc.get(f"B5_{x}") for x in BVARS) and len(b2) >= 1
    if error is None and not complete:
        error = "incomplete: " + ", ".join([b for b in ("B0", "B1", "B1w", "B3", "B4", "B6") if not sc.get(b)] + [f"B5_{x}" for x in BVARS if not sc.get(f"B5_{x}")]
                                           + ([] if b2 else ["B2"]))
    tot = {k: round(sum(parts[k].get(p, 0.0) for p in MAX), 3) for k in ("lin", "log")}
    walls = [S.get("wall_s")] + [p.get("wall_s") for p in psum]
    drops = [S.get("dropped_frames")] + [p.get("dropped_frames") for p in psum]
    rec = {"kind": "balance_exam", "version": 1, "complete": bool(complete), "error": error, "balance": bal,
           "meta": {"tag": tag, "stamp": stamp, "contact": S.get("contact"), "plant": S.get("plant"), "walk": walk or S.get("walk"),
                    "targets": targets, "blocks": sorted(set(["B2"] if b2 else []) | {b.split("_")[0] for b, d in sc.items() if d}),
                    "rig_wall_s": round(sum(w for w in walls if w), 1) if any(walls) else None,
                    "dropped_frames": sum(d for d in drops if d) if any(d is not None for d in drops) else None,
                    "payload_kg": [p.get("payload_kg") for p in psum], "run_dir": os.path.abspath(run), "scene": S.get("scene")},
           "score": {"total_lin": tot["lin"], "total_log": tot["log"],
                     "parts_lin": {p: parts["lin"].get(p, 0.0) for p in MAX}, "parts_log": {p: parts["log"].get(p, 0.0) for p in MAX},
                     "max": MAX, "missing": sorted(set(m.split(":")[0] if m.startswith(("handover:",)) else m for m in missing))},
           "constraints": cons, "constraints_detail": cons_detail, "feasible": all(v <= 0 for v in cons.values()) and bool(complete),
           "metrics": M, "blocks": blocks}
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--out", default="")
    ap.add_argument("--tag"); ap.add_argument("--stamp"); ap.add_argument("--walk"); ap.add_argument("--error")
    a = ap.parse_args()
    rec = report(a.run, a.tag, a.stamp, a.walk, a.error)
    out = a.out or os.path.join(a.run, f"record_{rec['balance']}.json")
    tmp = out + ".tmp"
    json.dump(rec, open(tmp, "w"), indent=1)
    os.replace(tmp, out)
    s = rec["score"]
    print(f"{rec['balance']}: total lin {s['total_lin']:.1f} / log {s['total_log']:.1f} of 100; feasible {rec['feasible']}; "
          f"constraints {rec['constraints']}; missing {s['missing']}; complete {rec['complete']} {rec['error'] or ''}")
    print("  parts lin " + " ".join(f"{k} {v:.2f}" for k, v in s["parts_lin"].items()))
    print("  parts log " + " ".join(f"{k} {v:.2f}" for k, v in s["parts_log"].items()))
    print(out)


if __name__ == "__main__":
    main()
