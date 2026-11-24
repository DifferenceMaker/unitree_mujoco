#!/usr/bin/env python3
"""replay_fitted.py <command> -- does the open-loop FITTED pitch-chain offset predict the robot's WALKING better than P6 and perfect
encoders? Closed-loop replays of every robot run under each offset variant (real2sim, 2026-11-24; results/REPLAY_FITTED_2026-11-24.md).

The open-loop scan (results/OPENLOOP_SCAN_2026-11-24.md) found one robot property on quiet stands: a left-minus-right pitch-chain zero
offset, 2-D optimum ankle-pitch d -0.105, c -0.015 (tools/openloop_mscan.py's convention, per joint pair):
    o_L = c + d/2,   o_R = c - d/2          (rad; reported = true + offset; d = o_L - o_R)
Worked: d -0.105, c -0.015 -> o_L = -0.015 - 0.0525 = -0.0675, o_R = -0.015 + 0.0525 = +0.0375 rad.
Which joint carries it is not identified (hip pitch, knee and ankle pitch all rotate about +y), so the variants put the SAME chain sums
(d, c) on different joints:
    zero     perfect encoders                         P6   enc_patterns' P6 (ankle pitch d -0.061, c 0)
    F_ap     ankle pitch d -0.105, c -0.015           F_hp the same on hip pitch
    F_split  d / 3 and c / 3 on each of hip pitch, knee, ankle pitch (the chain sum is F_ap's)
  information only (not in the pre-registered verdict):
    F_kn     the same on the knee                     F_ap0  ankle pitch d -0.105, c 0 (is c doing anything?)
The IMU-mounting part of the scan's other fit (IMU p0 -0.97 deg) has no sim knob (the sim's IMU is the true torso attitude); F_ap is
the scan's all-ENCODER 2-D optimum, in which c -0.015 plays that role.

Commands
  vectors            build the variants (enc_patterns' joint order), check the sign convention against openloop_mscan, print the
                     table, write logs/replay/fitted/variants.json (the 27-number --enc strings tools/replay_fitted_runs.sh sends)
  analyze            every logs/replay/fit_<run>_<variant> dir -> replay_gap numbers + the walking behaviours (sim rows.csv; robot bag)
                     -> logs/replay/fitted/analysis.json + the markdown tables (stdout)
  figure             logs/replay/fitted/fitted_summary.png
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import enc_patterns as ep  # noqa: E402   the exam's file: imported, never edited

SIM = os.path.normpath(os.path.join(HERE, ".."))
OUT = os.path.join(SIM, "logs", "replay", "fitted")
REC = os.path.expanduser("~/robot_recordings")
BAGS = os.path.expanduser("~/robot_bags")

D_FIT, C_FIT = -0.105, -0.015          # the scan's 2-D ankle-pitch d x c optimum (pooled train J, held out 4 / 4)
CHAIN = ("hip_pitch", "knee", "ankle_pitch")
MAIN = ["zero", "P6", "F_ap", "F_hp", "F_split"]          # the pre-registered set
EXTRA = ["F_kn", "F_ap0"]                                  # information only
POST = ["F_kn0", "F_kn08"]   # POST HOC (added after F_kn met both criteria as an information variant): is the knee result smooth in c, d?

# the robot runs (8 = every tab log with a policy switch AND user commands; 11-24 11:41:12 hung, the 11-12 / 11-13 / 11-20 morning
# logs have a switch but no "(user)" command lines -> no replay plan)
RUNS = [  # (short name, tab / bag stamp_name, rig walk folder if it differs from the robot's)
    ("1124_uni", "2026-11-24_114159_balance_lm7t_enc02_uni", None),
    ("1124_cover", "2026-11-24_160401_balance_lm7t_enc02_cover", None),
    ("1124_surg1", "2026-11-24_161335_balance_lm7t_t58w_surg", None),
    ("1124_surg2", "2026-11-24_161813_balance_lm7t_t58w_surg", None),
    ("1123_enc02", "2026-11-23_091854_balance_lm7s_enc02", None),
    ("1123_t58", "2026-11-23_092509_balance_s5_t58", "s5_stillness_t58"),
    ("1123_t94", "2026-11-23_105404_balance_s5_t94", "s5_stillness_t94"),
    ("1120_t28w", "2026-11-20_165257_balance_lm7r_encup_t28w", None),
]


def chain_vec(d, c, joints):
    """the pair split o_L = c + d/2, o_R = c - d/2 on each named joint pair, 27 values in enc_patterns.JOINTS order"""
    v = [0.0] * ep.N_MOTOR
    for j in joints:
        iL, iR = ep.JOINTS.index("L_" + j), ep.JOINTS.index("R_" + j)
        v[iL] += c + d / 2.0
        v[iR] += c - d / 2.0
    return [round(x + 0.0, 5) for x in v]


def variants():
    V = {"zero": [0.0] * ep.N_MOTOR, "P6": list(ep.BY_KEY["P6"][2]),
         "F_ap": chain_vec(D_FIT, C_FIT, ["ankle_pitch"]),
         "F_hp": chain_vec(D_FIT, C_FIT, ["hip_pitch"]),
         "F_split": chain_vec(D_FIT / 3.0, C_FIT / 3.0, CHAIN),
         "F_kn": chain_vec(D_FIT, C_FIT, ["knee"]),
         "F_ap0": chain_vec(D_FIT, 0.0, ["ankle_pitch"]),
         "F_kn0": chain_vec(D_FIT, 0.0, ["knee"]),
         "F_kn08": chain_vec(-0.08, C_FIT, ["knee"])}   # d -0.08 = the kinematic closure's L - R foot pitch
    return V


def chain_dc(v):
    """(d, c) of the pitch CHAIN (hip pitch + knee + ankle pitch, all about +y: their sum is the foot's pitch relative to the pelvis)"""
    L = sum(v[ep.JOINTS.index("L_" + j)] for j in CHAIN)
    R = sum(v[ep.JOINTS.index("R_" + j)] for j in CHAIN)
    return L - R, (L + R) / 2.0


def check_convention(V):
    """the scan's (d, c) and the closed loop's --enc are ONE convention: the same joints, the same sign, the same split"""
    import openloop_mscan as om          # the scan's own vector() and joint pairs (numpy only at import)
    # 1. the scan's joint pairs are enc_patterns' joints (SDK order = MJCF order, both files)
    for j, (iL, iR) in om.PAIRS.items():
        assert (ep.JOINTS[iL], ep.JOINTS[iR]) == ("L_" + j, "R_" + j), (j, iL, iR)
    # 2. P6 is d = -0.061 in BOTH: the scan's P6 dict -> its vector == the exam's P6 wire vector, and the exam's P6 read back as d
    p6_scan = om.vector(om.P6)
    p6_exam = np.array(ep.BY_KEY["P6"][2])
    assert np.allclose(p6_scan, p6_exam, atol=1e-12), (p6_scan, p6_exam)
    iL, iR = ep.JOINTS.index("L_ankle_pitch"), ep.JOINTS.index("R_ankle_pitch")
    d_exam = p6_exam[iL] - p6_exam[iR]
    assert abs(d_exam - om.P6["ankle_pitch_d"]) < 1e-12 and abs(d_exam - (-0.061)) < 1e-12, d_exam
    # 3. every fitted variant equals the scan's vector() of its own parameters (F_ap = the scan's 2-D optimum; 6e-6 = the 5-decimal wire rounding)
    pars = {"F_ap": {"ankle_pitch_d": D_FIT, "ankle_pitch_c": C_FIT}, "F_hp": {"hip_pitch_d": D_FIT, "hip_pitch_c": C_FIT},
            "F_kn": {"knee_d": D_FIT, "knee_c": C_FIT}, "F_ap0": {"ankle_pitch_d": D_FIT},
            "F_kn0": {"knee_d": D_FIT}, "F_kn08": {"knee_d": -0.08, "knee_c": C_FIT},
            "F_split": {f"{j}_{p}": (D_FIT if p == "d" else C_FIT) / 3.0 for j in CHAIN for p in ("d", "c")}}
    for k, p in pars.items():
        assert np.allclose(om.vector(p), V[k], atol=6e-6), k
    # 4. the same physical sign on both paths: open loop true = reported - offset (the sim tracks q_bag - q_off), closed loop
    #    reported = true + offset (the sim publishes sensordata + off) -- read from the two sources
    src_ol = open(os.path.join(HERE, "replay_openloop.py")).read()
    src_cl = open(os.path.join(SIM, "..", "simulate", "src", "unitree_sdk2_bridge.h")).read()
    assert 'B["ji_q"][keep].astype(float) - self.q_off' in src_ol
    assert "motor_state()[i].q() = mj_data_->sensordata[i] + off[i]" in src_cl
    # 5. every fitted variant carries the SAME pitch-chain sums (d -0.105, c -0.015), F_ap0 c 0
    for k in ("F_ap", "F_hp", "F_split", "F_kn"):
        d, c = chain_dc(V[k])
        assert abs(d - D_FIT) < 2e-5 and abs(c - C_FIT) < 2e-5, (k, d, c)
    return {"p6_d_scan": om.P6["ankle_pitch_d"], "p6_d_exam": round(float(d_exam), 6)}


def wire(v):
    return "zero" if not any(v) else " ".join(f"{x:.5f}" for x in v)


def cmd_vectors(a):
    V = variants()
    chk = check_convention(V)
    print(f"sign convention OK: P6 d = {chk['p6_d_scan']} in openloop_mscan, {chk['p6_d_exam']} in enc_patterns (o_L - o_R); "
          "both paths reported = true + offset")
    names = MAIN + EXTRA + POST
    print(f"{'joint (mrad)':15s}" + "".join(f"{n:>9s}" for n in names))
    for i in range(13):
        if any(V[n][i] for n in names):
            print(f"{ep.JOINTS[i]:15s}" + "".join(f"{1000 * V[n][i]:9.2f}" for n in names))
    print(f"{'chain d / c':15s}" + "".join(f"{1000 * chain_dc(V[n])[0]:5.0f}/{1000 * chain_dc(V[n])[1]:<3.0f}" for n in names))
    os.makedirs(OUT, exist_ok=True)
    json.dump({"variants": {n: V[n] for n in names}, "wire": {n: wire(V[n]) for n in names}, "main": MAIN, "extra": EXTRA, "post": POST,
               "d_fit": D_FIT, "c_fit": C_FIT, "check": chk, "runs": RUNS}, open(os.path.join(OUT, "variants.json"), "w"), indent=1)
    print(f"-> {os.path.join(OUT, 'variants.json')}")


# ── analysis: replay_gap's numbers + the walking behaviours the operator judged, robot (bag) vs sim (rows.csv) ──────────────────────
FIT = ["F_ap", "F_hp", "F_split"]
PHASES = ["fwd", "back", "left", "right", "turnL", "turnR"]


def body_drift(t, x, y, psi, b0, b1):
    """the mean BODY-frame velocity over [b0, b1] (m/s; forward, left): each position step rotated into the heading of that step,
        v_lat = (1/T) sum_k (-sin psi_k dx_k + cos psi_k dy_k)
    -- a turn in place that keeps sliding to its own right reads v_lat < 0 however far it turns"""
    k = (t >= b0) & (t <= b1)
    if k.sum() < 3:
        return None
    tt, xx, yy, ps = t[k], x[k], y[k], psi[k]
    dx, dy, pm = np.diff(xx), np.diff(yy), 0.5 * (ps[1:] + ps[:-1])
    T = tt[-1] - tt[0]
    return float(np.sum(np.cos(pm) * dx + np.sin(pm) * dy) / T), float(np.sum(-np.sin(pm) * dx + np.cos(pm) * dy) / T)


def behaviours(segs, tr, roll, tp, x, y, psi):
    """per command block (>= 1 s, inside the data): the mean roll over the WHOLE block, the body-frame drift, the heading change"""
    import replay_align as ra
    out = []
    for p, b0, b1, pk in ra.blocks_of(segs):
        if p == "stand" or b1 - b0 < 1.0 or b1 > min(tr[-1], tp[-1]):
            continue
        k = (tr >= b0) & (tr < b1)
        dr = body_drift(tp, x, y, psi, b0, b1)
        straight = all(s["wz"] == 0 for s in segs if b0 <= s["t0"] < b1)
        out.append({"phase": p, "t0": round(b0, 2), "dur": round(b1 - b0, 2), "cmd": list(pk), "straight": straight,
                    "roll": float(np.mean(roll[k])), "fwd": dr[0], "left": dr[1],
                    "dyaw": float(np.degrees(np.interp(b1, tp, psi) - np.interp(b0, tp, psi)))})
    return out


def robot_side(stamp):
    """the bag: full-rate roll (minus the tab log's balance median, replay_gap's baseline), leg odometry + pelvis yaw (100 Hz)"""
    import bag_read as br
    import replay_robot as rr
    R = rr.load_robot(os.path.join(BAGS, "bag_" + stamp))
    t, Q, info = rr.robot_state(R, "legodo", hz=100.0)
    psi = np.unwrap(br.yaw_of(Q[:, 3:7]))
    beh = behaviours(R["plan"]["segments"], R["rob_t"], R["rob_roll"], t, Q[:, 0], Q[:, 1], psi)
    return {"beh": beh, "t_end": float(R["rob_t"][-1]), "base": list(R["base"]), "duration": R["plan"]["duration"],
            "roll1": (R["rob_t"], R["rob_roll1"])}


def sim_side(d):
    import replay_align as ra
    rep = ra.load_replay(d)
    rows = list(csv.DictReader(open(os.path.join(d, "rows.csv"))))
    i0 = next(i for i, r in enumerate(rows) if r["seg"] != "bal_settle")
    t = np.array([float(r["t"]) for r in rows[i0:]]) - rep["rows_t0"]
    x = np.array([float(r["x"]) for r in rows[i0:]]); y = np.array([float(r["y"]) for r in rows[i0:]])
    psi = np.unwrap(np.radians([float(r["yaw_deg"]) for r in rows[i0:]]))
    beh = behaviours(rep["plan"]["segments"], rep["sim_t"], rep["sim_roll"], t, x, y, psi)
    return rep, beh


def enc_check(d, v):
    """the offsets the sim reports it applied ([ENC] lines of its log) are the variant's (zero: no line, nothing sent)"""
    f = os.path.join(d, "enc_sim.log")
    lines = [l for l in open(f)] if os.path.exists(f) else []
    if not any(v):
        return "ok (zero, nothing sent)" if not lines else f"UNEXPECTED [ENC] line: {lines[-1][:80]}"
    import re
    m = re.search(r"sim_t=([\d.]+) encoder offsets ON: (\d+) joints non-zero, max \|offset\| ([\d.]+) rad \[([^\]]*)", lines[-1]) if lines else None
    if not m:
        return "MISSING [ENC] line"
    got = [float(s) for s in m.group(4).split()]
    ok = len(got) == 27 and max(abs(g - e) for g, e in zip(got, v)) < 1e-6 and int(m.group(2)) == sum(1 for e in v if e)
    return f"ok (sim_t {float(m.group(1)):.3f}, {m.group(2)} joints, max {m.group(3)})" if ok else f"MISMATCH {m.group(0)[:120]}"


def fullrate_moving_rmse(rep, rob_roll1):
    """secondary: the moving-roll rmse on the sim's 10 Hz grid (1 s means on both sides; the robot from the bag at full rate), from 1 s
    into each moving block as replay_gap does, robot samples only while its joint stream is alive"""
    import replay_align as ra
    tR, r1 = rob_roll1
    blocks = ra.blocks_of(rep["plan"]["segments"])
    e = []
    for ts, s1 in zip(rep["sim_t"], rep["sim_roll1"]):
        b = next(((p, b0) for p, b0, b1, _ in blocks if b0 <= ts < b1), None)
        if b is None or b[0] == "stand" or ts - b[1] < 1.0 or ts > tR[-1]:
            continue
        e.append(s1 - np.interp(ts, tR, r1))
    return (float(np.sqrt(np.mean(np.square(e)))), len(e)) if e else (float("nan"), 0)


def standing_alive(rep, t_end):
    """replay_gap's standing rmse (1 Hz LEAN samples vs the sim's 1 s mean, stand blocks), robot samples only while the bag's joint
    stream is alive: on 4 runs the stream stops 1-13 s before the plan ends and the tab log keeps printing the LAST IMU value"""
    import replay_align as ra
    blocks = ra.blocks_of(rep["plan"]["segments"])
    out = {}
    for ax, rk, sk in (("roll", "rob_roll", "sim_roll"), ("pitch", "rob_pitch", "sim_pitch")):
        e = []
        for t, v in zip(rep["rob_t"], rep[rk]):
            b = next((p for p, b0, b1, _ in blocks if b0 <= t < b1), None)
            w = (rep["sim_t"] > t - 1.0) & (rep["sim_t"] <= t)
            if b != "stand" or t > t_end or not w.any():
                continue
            e.append(float(np.mean(rep[sk][w])) - v)
        out[ax] = (float(np.sqrt(np.mean(np.square(e)))) if e else float("nan"), len(e))
    return out


def cmd_analyze(a):
    import replay_gap as rg
    V = variants()
    names = MAIN + EXTRA + POST
    A = {"runs": {}, "variants": {n: V[n] for n in names}}
    for run, stamp, _ in RUNS:
        rob = robot_side(stamp)
        RA = {"robot": {k: v for k, v in rob.items() if k != "roll1"}, "sim": {}}
        for n in names:
            d = os.path.join(SIM, "logs", "replay", f"fit_{run}_{n}")
            if not (os.path.exists(os.path.join(d, "rows.csv")) and os.path.exists(os.path.join(d, "record.json"))):
                continue
            g = rg.load(d, 1.0)
            rep, beh = sim_side(d)
            fr = fullrate_moving_rmse(rep, rob["roll1"])
            RA["sim"][n] = {"gap": g, "beh": beh, "enc": enc_check(d, V[n]), "falls": g["falls"], "fullrate_moving_roll_rmse": fr,
                            "standing_alive": standing_alive(rep, rob["t_end"])}
        A["runs"][run] = RA
        print(f"[analyze] {run}: robot t_end {rob['t_end']:.1f} s; variants {sorted(RA['sim'])}", file=sys.stderr, flush=True)
    json.dump(A, open(os.path.join(OUT, "analysis.json"), "w"), indent=1, default=float)
    report(A)


def blk(beh, phase, straight=None):
    return [b for b in beh if b["phase"] == phase and (straight is None or b["straight"] == straight)]


def verdict(A):
    """the pre-registered rules (results/REPLAY_FITTED_2026-11-24.md): (a) moving-roll rmse below zero AND P6 on a majority of runs;
    (b) the 11-24 right-tendency ranking under the same variant"""
    R = A["runs"]
    res = {}
    for n in MAIN + EXTRA + POST:
        wins, N = 0, 0
        for run, RA in R.items():
            S = RA["sim"]
            if not all(k in S and S[k]["gap"]["moving"]["roll"] for k in ("zero", "P6", n)):
                continue
            N += 1
            m = {k: S[k]["gap"]["moving"]["roll"]["rmse"] for k in ("zero", "P6", n)}
            wins += m[n] < m["zero"] and m[n] < m["P6"]
        res[n] = {"a_wins": wins, "a_n": N, "a": N > 0 and wins > N / 2}
        def rv(run):
            S = R[run]["sim"].get(n)
            b = S and blk(S["beh"], "right")
            return b[0]["roll"] if b else None
        def tr(run):
            S = R[run]["sim"].get(n)
            b = S and blk(S["beh"], "turnR")
            return -b[0]["left"] if b else None
        u, c, s1, s2 = rv("1124_uni"), rv("1124_cover"), rv("1124_surg1"), tr("1124_surg2")
        tu = tr("1124_uni")
        ok = None not in (u, c, s1, s2, tu)
        res[n].update(rv_uni=u, rv_cover=c, rv_surg=s1, tr_uni=tu, tr_surg=s2,
                      b1=ok and c > u and c > s1, b2=ok and s1 <= u, b3=ok and s2 <= tu)
        res[n]["b"] = bool(res[n]["b1"] and res[n]["b2"] and res[n]["b3"])
        med = [R[r]["sim"][n]["gap"]["moving"]["roll"]["rmse"] for r in R if n in R[r]["sim"] and R[r]["sim"][n]["gap"]["moving"]["roll"]]
        res[n]["median_moving_roll_rmse"] = float(np.median(med)) if med else None
        res[n]["pass"] = bool(res[n]["a"] and res[n]["b"])
    passing = sorted([n for n in FIT if res[n]["pass"]], key=lambda n: (-res[n]["a_wins"], res[n]["median_moving_roll_rmse"]))
    return res, (passing[0] if passing else None)


f2 = lambda v, p=2: "—" if v is None or v != v else f"{v:+.{p}f}"


def report(A):
    R = A["runs"]
    names = [n for n in MAIN + EXTRA + POST if any(n in RA["sim"] for RA in R.values())]
    print("### Sim health: falls / encoder offsets applied (the sim's [ENC] line)\n")
    print("| run | " + " | ".join(names) + " |\n|---|" + "---|" * len(names))
    for run, RA in R.items():
        print(f"| {run} | " + " | ".join(("—" if n not in RA["sim"] else f"{RA['sim'][n]['falls']} falls, {RA['sim'][n]['enc'].split(' (')[0]}") for n in names) + " |")
    for scope, ax in (("moving", "roll"), ("standing", "roll"), ("standing", "pitch"), ("moving", "pitch")):
        print(f"\n### {scope} {ax} rmse (deg; replay_gap.py, 1 Hz robot LEAN samples; bold = below zero AND P6)\n")
        print("| run | n | " + " | ".join(names) + " |\n|---|---|" + "---|" * len(names))
        for run, RA in R.items():
            S = RA["sim"]
            v = {n: (S[n]["gap"][scope][ax] or {}).get("rmse") if n in S else None for n in names}
            nn = next((S[n]["gap"][scope][ax]["n"] for n in names if n in S and S[n]["gap"][scope][ax]), 0)
            cells = []
            for n in names:
                x = v[n]
                bold = scope == "moving" and ax == "roll" and n not in ("zero", "P6") and None not in (x, v.get("zero"), v.get("P6")) and x < v["zero"] and x < v["P6"]
                cells.append("—" if x is None else (f"**{x:.2f}**" if bold else f"{x:.2f}"))
            print(f"| {run} | {nn} | " + " | ".join(cells) + " |")
    print("\n### moving roll bias / r (replay_gap.py: bias = mean sim - robot, deg; r = Pearson, scale-blind)\n")
    print("| run | " + " | ".join(names) + " |\n|---|" + "---|" * len(names))
    for run, RA in R.items():
        S = RA["sim"]
        print(f"| {run} | " + " | ".join("—" if n not in S or not S[n]["gap"]["moving"]["roll"] else
                                          f"{f2(S[n]['gap']['moving']['roll']['bias'])} / {f2(S[n]['gap']['moving']['roll']['r'])}" for n in names) + " |")
    print("\n### moving roll rmse, full rate (secondary: 10 Hz sim grid, the bag's IMU 1 s mean; n = paired samples)\n")
    print("| run | n | " + " | ".join(names) + " |\n|---|---|" + "---|" * len(names))
    for run, RA in R.items():
        S = RA["sim"]
        nn = next((S[n]["fullrate_moving_roll_rmse"][1] for n in names if n in S), 0)
        print(f"| {run} | {nn} | " + " | ".join("—" if n not in S else f"{S[n]['fullrate_moving_roll_rmse'][0]:.2f}" for n in names) + " |")
    print("\n### per-direction roll gap, sim - robot (deg; replay_gap.py phase means from 1 s into each block; robot value first)\n")
    print("| run | phase | robot | " + " | ".join(names) + " |\n|---|---|---|" + "---|" * len(names))
    for run, RA in R.items():
        S = RA["sim"]
        ref = next((S[n]["gap"]["phases"] for n in names if n in S), {})
        for p in PHASES:
            if p not in ref:
                continue
            cells = []
            for n in names:
                q = S[n]["gap"]["phases"].get(p) if n in S else None
                cells.append("—" if not q else f2(q["roll"][1] - q["roll"][0]))
            print(f"| {run} | {p} | {f2(ref[p]['roll'][0])} | " + " | ".join(cells) + " |")
    print("\n### walking behaviours per block, robot vs sim (roll deg = whole-block mean; drift m/s body frame, + = left; heading deg, + = left)\n")
    print("| run | block | robot roll / left / heading | " + " | ".join(names) + " |\n|---|---|---|" + "---|" * len(names))
    for run, RA in R.items():
        for i, b in enumerate(RA["robot"]["beh"]):
            cells = []
            for n in names:
                S = RA["sim"].get(n)
                q = next((c for c in S["beh"] if abs(c["t0"] - b["t0"]) < 1e-6), None) if S else None
                cells.append("—" if not q else f"{f2(q['roll'])} / {f2(q['left'], 3)} / {f2(q['dyaw'], 1)}")
            tag = f"{b['phase']}{'' if b['straight'] else '~'}@{b['t0']:.0f}+{b['dur']:.1f}"
            print(f"| {run} | {tag} | {f2(b['roll'])} / {f2(b['left'], 3)} / {f2(b['dyaw'], 1)} | " + " | ".join(cells) + " |")
    res, win = verdict(A)
    rb = {r: A["runs"][r]["robot"]["beh"] for r in A["runs"]}
    g = lambda r, p, k, s=1.0: next((s * b[k] for b in rb[r] if b["phase"] == p), None)
    print("\n### The 11-24 ranking: right-vy roll (deg), right-turn rightward drift (m/s), straight-forward heading change (deg)\n")
    print("| quantity | robot | " + " | ".join(names) + " |\n|---|---|" + "---|" * len(names))
    for lab, key in (("right-vy roll, enc02_uni (114159)", "rv_uni"), ("right-vy roll, enc02_cover (160401)", "rv_cover"),
                     ("right-vy roll, t58w_surg (161335)", "rv_surg"), ("right-turn drift, enc02_uni (114159)", "tr_uni"),
                     ("right-turn drift, t58w_surg (161813)", "tr_surg")):
        rob = {"rv_uni": g("1124_uni", "right", "roll"), "rv_cover": g("1124_cover", "right", "roll"), "rv_surg": g("1124_surg1", "right", "roll"),
               "tr_uni": g("1124_uni", "turnR", "left", -1.0), "tr_surg": g("1124_surg2", "turnR", "left", -1.0)}[key]
        p = 3 if key.startswith("tr") else 2
        print(f"| {lab} | {f2(rob, p)} | " + " | ".join(f2(res[n][key], p) for n in names) + " |")
    for run in ("1124_uni", "1124_cover", "1124_surg1", "1124_surg2"):
        for b in blk(rb[run], "fwd", True):
            cells = []
            for n in names:
                S = A["runs"][run]["sim"].get(n)
                q = next((c for c in S["beh"] if abs(c["t0"] - b["t0"]) < 1e-6), None) if S else None
                cells.append("—" if not q else f2(q["dyaw"], 1))
            print(f"| fwd heading, {run} @{b['t0']:.0f} s ({b['dur']:.1f} s) | {f2(b['dyaw'], 1)} | " + " | ".join(cells) + " |")
    yn = lambda v: "yes" if v else "no"
    print("\n### Pre-registered verdict per variant\n")
    print("| variant | (a) moving roll below zero AND P6 | b1 cover worst | b2 surg <= uni | b3 turnR surg <= uni | (b) | PASS | median moving roll rmse |")
    print("|---|---|---|---|---|---|---|---|")
    for n in names:
        r = res[n]
        a_cell = "(baseline)" if n in ("zero", "P6") else f"{r['a_wins']} / {r['a_n']} -> {yn(r['a'])}"
        pas = "(info)" if n in EXTRA else "(post hoc)" if n in POST else ("—" if n in ("zero", "P6") else yn(r["pass"]))
        print(f"| {n} | {a_cell} | {yn(r['b1'])} | {yn(r['b2'])} | {yn(r['b3'])} | {yn(r['b'])} | {pas} | {f2(r['median_moving_roll_rmse'])} |")
    print(f"\nVERDICT: {'PASS (' + win + ')' if win else 'FAIL'}")
    # ── post hoc (NOT pre-registered): the same question on other yardsticks ──
    post = {}
    print("\n### Post hoc, not in the verdict\n")
    print("| yardstick | " + " | ".join(names) + " |\n|---|" + "---|" * len(names))
    for n in names:
        w = N = 0
        for RA in R.values():
            S = RA["sim"]
            if all(k in S for k in ("zero", "P6", n)):
                m = {k: S[k]["fullrate_moving_roll_rmse"][0] for k in ("zero", "P6", n)}
                N += 1; w += m[n] < m["zero"] and m[n] < m["P6"]
        hd = {sc: [] for sc in ("1124", "all")}
        for run, RA in R.items():
            S = RA["sim"].get(n)
            for b in blk(RA["robot"]["beh"], "fwd", True):
                q = next((c for c in S["beh"] if abs(c["t0"] - b["t0"]) < 1e-6), None) if S else None
                if q:
                    hd["all"].append(q["dyaw"] - b["dyaw"])
                    if run.startswith("1124"):
                        hd["1124"].append(q["dyaw"] - b["dyaw"])
        rg_ = [RA["sim"][n]["beh"] for RA in R.values() if n in RA["sim"]]
        gaps = [q["roll"] - b["roll"] for RA in R.values() if n in RA["sim"] for b in RA["robot"]["beh"]
                for q in RA["sim"][n]["beh"] if abs(q["t0"] - b["t0"]) < 1e-6 and b["phase"] == "right"]
        sa = [RA["sim"][n]["standing_alive"]["roll"][0] for RA in R.values() if n in RA["sim"]]
        post[n] = {"fullrate_a": (w, N), "heading_rmse_1124": float(np.sqrt(np.mean(np.square(hd["1124"])))) if hd["1124"] else None,
                   "heading_rmse_all": float(np.sqrt(np.mean(np.square(hd["all"])))) if hd["all"] else None, "n_heading": len(hd["all"]),
                   "right_vy_gap_mean": float(np.mean(gaps)) if gaps else None,
                   "standing_alive_roll_median": float(np.median(sa)) if sa else None}
    rows_ = [("moving roll rmse at full rate: runs below zero AND P6", lambda p: f"{p['fullrate_a'][0]} / {p['fullrate_a'][1]}"),
             ("straight-forward heading change, rmse sim - robot, 11-24 (5 blocks, deg)", lambda p: f"{p['heading_rmse_1124']:.1f}"),
             (f"straight-forward heading change, rmse sim - robot, all runs ({post[names[0]]['n_heading']} blocks, deg)", lambda p: f"{p['heading_rmse_all']:.1f}"),
             ("right-vy roll gap sim - robot, mean of the 3 right-vy blocks (deg)", lambda p: f2(p["right_vy_gap_mean"])),
             ("standing roll rmse, robot stream alive, median of 8 runs (deg)", lambda p: f"{p['standing_alive_roll_median']:.2f}")]
    for lab, fn in rows_:
        print(f"| {lab} | " + " | ".join(fn(post[n]) for n in names) + " |")
    print("\n### standing roll / pitch rmse, robot stream alive only (deg; the bag's joint stream ends before the plan on 4 runs)\n")
    print("| run | n | " + " | ".join(names) + " |\n|---|---|" + "---|" * len(names))
    for run, RA in R.items():
        S = RA["sim"]
        nn = next((S[n]["standing_alive"]["roll"][1] for n in names if n in S), 0)
        print(f"| {run} | {nn} | " + " | ".join("—" if n not in S else f"{S[n]['standing_alive']['roll'][0]:.2f} / {S[n]['standing_alive']['pitch'][0]:.2f}" for n in names) + " |")
    A["verdict"] = {"per_variant": res, "winner": win, "post_hoc": post}
    json.dump(A, open(os.path.join(OUT, "analysis.json"), "w"), indent=1, default=float)


COL = {"zero": "#2a78d6", "P6": "#eb6834", "F_ap": "#1baf7a", "F_hp": "#eda100", "F_split": "#e87ba4", "F_kn": "#008300"}   # slots 1-6
MRK = {"zero": "o", "P6": "s", "F_ap": "^", "F_hp": "v", "F_split": "D", "F_kn": "X"}                                # the second encoding


def cmd_figure(a):
    """three small multiples: (A) moving-roll rmse per run, (B) right-vy roll of the three 11-24 policies, (C) right-turn drift"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    A = json.load(open(os.path.join(OUT, "analysis.json")))
    R, res = A["runs"], A["verdict"]["per_variant"]
    names = [n for n in MAIN + ["F_kn"] if n in res]   # F_kn = information only (not in the verdict), shown because it met both
    ink, muted, grid = "#1f1f1e", "#6b6a65", "#e4e3df"
    plt.rcParams.update({"font.size": 10, "axes.edgecolor": muted, "axes.labelcolor": ink, "xtick.color": muted, "ytick.color": muted,
                         "axes.spines.top": False, "axes.spines.right": False})
    fig, ax = plt.subplots(1, 3, figsize=(16, 5.2), gridspec_kw={"width_ratios": [2.3, 1.45, 1.05]})
    fig.patch.set_facecolor("#fcfcfb")
    off = {n: (i - (len(names) - 1) / 2) * 0.13 for i, n in enumerate(names)}
    # (A) moving-roll rmse per run
    runs = list(R)
    for n in names:
        xs, ys = [], []
        for i, r in enumerate(runs):
            S = R[r]["sim"].get(n)
            if S and S["gap"]["moving"]["roll"]:
                xs.append(i + off[n]); ys.append(S["gap"]["moving"]["roll"]["rmse"])
        ax[0].scatter(xs, ys, s=46, marker=MRK[n], color=COL[n], edgecolor="#fcfcfb", linewidth=1.2, zorder=3,
                      label=n + (f"  (a) {res[n]['a_wins']}/{res[n]['a_n']}" if n in FIT else "") + ("  (a) "
                      f"{res[n]['a_wins']}/{res[n]['a_n']}, info only" if n in EXTRA else ""))
    ax[0].set_xticks(range(len(runs)), [r.replace("_", "\n", 1) for r in runs])
    ax[0].set_ylabel("moving-roll rmse, sim vs robot (deg)")
    ax[0].set_title("A  Walking roll error per robot run (lower = closer to the robot)", loc="left", color=ink, fontsize=11)
    ax[0].set_ylim(bottom=0)
    # (B) right-vy roll, (C) right-turn rightward drift: robot (black bar) vs each variant (dots)
    rb = {r: R[r]["robot"]["beh"] for r in R}
    rob = lambda r, p, k, s=1.0: next((s * b[k] for b in rb[r] if b["phase"] == p), None)
    for k_ax, title, ylab, items in (
            (1, "B  Right-vy roll (cover worst on the robot)", "roll over the right-vy block (deg, + = right down)",
             [("uni", "rv_uni", rob("1124_uni", "right", "roll")), ("cover", "rv_cover", rob("1124_cover", "right", "roll")),
              ("surg", "rv_surg", rob("1124_surg1", "right", "roll"))]),
            (2, "C  Right-turn drift", "rightward drift while turning right (m/s)",
             [("uni", "tr_uni", rob("1124_uni", "turnR", "left", -1.0)), ("surg", "tr_surg", rob("1124_surg2", "turnR", "left", -1.0))])):
        axx = ax[k_ax]
        for i, (lab, key, rv) in enumerate(items):
            axx.bar(i, rv, width=0.72, color="#d6d5d0", edgecolor="none", zorder=1, label="robot" if i == 0 else None)
            axx.text(i, rv, f"robot\n{rv:+.2f}", ha="center", va="bottom" if rv >= 0 else "top", fontsize=8, color=ink)
            for n in names:
                v = res[n].get(key)
                if v is not None:
                    axx.scatter(i + off[n], v, s=46, marker=MRK[n], color=COL[n], edgecolor="#fcfcfb", linewidth=1.2, zorder=3)
        axx.axhline(0, color=muted, linewidth=0.8)
        lo, hi = axx.get_ylim()
        axx.set_ylim(lo, max(hi, 1.3 * max(rv for _, _, rv in items)))   # room for the robot labels under the title
        axx.set_xticks(range(len(items)), [f"lm7t\nenc02_{l}" if l != "surg" else "lm7t\nt58w_surg" for l, _, _ in items])
        axx.set_title(title, loc="left", color=ink, fontsize=11)
        axx.set_ylabel(ylab)
    for axx in ax:
        axx.set_facecolor("#fcfcfb")
        axx.grid(axis="y", color=grid, linewidth=0.8, zorder=0)
    win = A["verdict"]["winner"]
    fig.suptitle(f"Closed-loop replays of 8 robot runs, 5 pre-registered encoder-offset variants (+ F_kn, information only) -- verdict: "
                 f"{'PASS (' + win + ')' if win else 'FAIL'}", x=0.01, ha="left", color=ink, fontsize=12)
    h, l = ax[0].get_legend_handles_labels()
    fig.legend(h, l + [], frameon=False, fontsize=9.5, ncol=6, loc="lower center")
    fig.tight_layout(rect=(0, 0.06, 1, 0.95))
    p = os.path.join(SIM, "results", "replay_fitted_2026-11-24.png")
    fig.savefig(p, dpi=130, facecolor=fig.get_facecolor())
    print(f"-> {p}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("cmd", choices=["vectors", "analyze", "figure"])
    a = ap.parse_args()
    if a.cmd == "vectors":
        return cmd_vectors(a)
    if a.cmd == "analyze":
        return cmd_analyze(a)
    return cmd_figure(a)


if __name__ == "__main__":
    sys.exit(main())
