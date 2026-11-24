#!/usr/bin/env python3
"""openloop_mscan.py <command> -- constant joint zero offsets (and the IMU's mounting offset) scanned with the OPEN-LOOP sim on QUIET-STAND
windows of every usable robot bag (real2sim, 2026-11-24). Generalises tools/openloop_dscan.py (one parameter, one bag, all windows).

Question: is there a small set of constant joint zero offsets that keeps the open-loop sim with the robot, and is it THE SAME set on every
bag (a property of the robot) or a different one per bag (not a plant property)?

The sim: tools/replay_openloop.py --mode joints (free base, gravity + floor contact, the joints track the bag's q - o stiffly), re-synced to
the robot every 2 s; only the quiet windows are run (OpenLoop.run_windows: the rows are bit-identical to a full run's, see `verify`).
Offsets (rad, reported = true + offset, the sim follows q_bag - o): per joint pair a common part c and a left-minus-right part d,
    o_L = c + d/2,   o_R = c - d/2           (tools/replay_fit.py's convention; d = o_L - o_R)
for ankle_pitch (SDK 4 / 10), hip_roll (2 / 8), ankle_roll (5 / 11), hip_pitch (1 / 7), knee (3 / 9): 10 parameters. ankle_pitch_d is
openloop_dscan's d (the same vector bit for bit); P6 = ankle_pitch_d -0.061 (o_L -0.0305, o_R +0.0305).
IMU offset r0, p0 (deg, the confounder): the torso IMU reads roll / pitch that much MORE than the torso's true attitude (LEAN signs: roll
+ = right side down, pitch + = forward), i.e. R_imu = R_torso R_m with lean(R_m) = (r0, p0); the sim syncs to and is compared with the
corrected attitude R_torso = R_imu R_m^T (gyro: w_torso = R_m w_imu). Worked: r0 +0.5 turns a measured roll +0.83 into +0.33.

QUIET-STAND window (2 s, on the re-sync grid t_switch + 2 k; k < 0 = the BALANCE policy standing before the switch), from the bag alone
(/BridgeModule/joints_imu_b ~470 Hz, /MovementModule/cmd_applied 50 Hz), all five must hold:
  engaged    cmd_applied (published only while a policy is engaged) covers the window: first <= start + 0.05 s, last >= end - 0.05 s,
             no gap > 0.1 s
  zero cmd   the USER command (vx, vy, wz_user) is exactly 0 over the window and the 0.5 s before it (wz_sent may carry the yaw-hold)
  loaded     |tau_est knee L| + |tau_est knee R| (window means) > 20 Nm: not hanging (a hanging robot reads < 1 Nm; standing reads
             >= 34 Nm in every candidate window, also with the weight on one leg: L -8 / R -32 Nm on 11-23 s5_t94's balance stand)
  feet down  the higher foot's lowest sole point <= 10 mm above the lower one's, all window (zero-offset FK on the IMU attitude;
             openloop_dscan's rule)
  still      p99 over the window of max_j |dq_j| (12 leg joints) < 0.25 rad/s and p99 of |gyro| < 0.10 rad/s
Objective of a bag (divergence = sim - robot of the IMU-equivalent roll / pitch, deg, 1 s after the re-sync; openloop_dscan's "quiet"):
  J = mean over the quiet windows of |d_roll| + |d_pitch|;  bias = the mean signed d_roll, d_pitch;  J2 = J at the window end (2 s)
Pooled over bags: the mean of the bags' J (each bag weighs the same).

Commands (results cached per bag in logs/replay/openloop/mscan/cache/<bag>.jsonl; every command runs only what is missing; -j 8):
  quiet               the rule per window -> mscan/quiet/<bag>.json, mscan/quiet.csv, the table
  closure             no physics: the zero-offset FK foot tilts / height difference per quiet window (feet flat = consistent) -> closure.csv
  verify              run_windows == run() row for row; the old dscan quiet numbers from the windowed path (11-24 114159)
  scan1 / scan2       the 1-D scans of the 10 parameters (+-0.06 rad, 5 mrad, the pitch-chain d's down to -0.12; 1 mrad around each bag's
                      minimum) / the 2-D grids ankle_pitch_d x hip_roll_d and ankle_pitch_d x ankle_pitch_c (10 mrad, 5 mrad around minima)
  imu                 the IMU-offset-only baseline (zero joint offsets): per bag and one common offset fitted on the 11-20 / 11-23 bags
  shiftcheck          does a simulated IMU offset act as the constant shift J_c assumes (d -> d + r0)? 6 ankle_pitch_d points per bag
  fit                 the pooled fit on the 11-20 / 11-23 bags: 10 joint parameters (coordinate descent), and the same + r0, p0
  heldout             the fitted sets on the 11-24 bag(s) vs zero and P6
  report              csv + PNGs + the markdown tables (printed; mscan/report.md)
  ~/miniconda3/envs/tv/bin/python tools/openloop_mscan.py quiet && ... scan1 && ... scan2 && ... imu && ... fit && ... heldout && ... report
"""
import os

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import argparse  # noqa: E402
import csv  # noqa: E402
import hashlib  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import sys  # noqa: E402
import time  # noqa: E402
from concurrent.futures import ProcessPoolExecutor, as_completed  # noqa: E402

import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bag_read as br  # noqa: E402
import replay_robot as rr  # noqa: E402

OUTD = os.path.normpath(os.path.join(HERE, "..", "logs", "replay", "openloop", "mscan"))
BAGDIR = os.path.expanduser("~/robot_bags")
BAGS = {                                    # short name -> bag dir (11-23 104830 ls5_t94 = the typo launch: not used)
    "1120_t28w": "bag_2026-11-20_165257_balance_lm7r_encup_t28w",
    "1123_enc02": "bag_2026-11-23_091854_balance_lm7s_enc02",
    "1123_t58": "bag_2026-11-23_092509_balance_s5_t58",
    "1123_t94": "bag_2026-11-23_105404_balance_s5_t94",
    "1124_114112": "bag_2026-11-24_114112_balance_lm7t_enc02_uni",
    "1124_114159": "bag_2026-11-24_114159_balance_lm7t_enc02_uni",
    # recorded 11-24 afternoon, added after the scans: HELD-OUT only (quiet rule, closure, the fitted sets; never scanned)
    "1124_160401_cover": "bag_2026-11-24_160401_balance_lm7t_enc02_cover",
    "1124_161335_surg": "bag_2026-11-24_161335_balance_lm7t_t58w_surg",
    "1124_161813_surg": "bag_2026-11-24_161813_balance_lm7t_t58w_surg",
}
TRAIN = ["1120_t28w", "1123_enc02", "1123_t58", "1123_t94"]
NEW = ["1124_160401_cover", "1124_161335_surg", "1124_161813_surg"]
HELD = ["1124_114112", "1124_114159"] + NEW
PAIRS = {"ankle_pitch": (4, 10), "hip_roll": (2, 8), "ankle_roll": (5, 11), "hip_pitch": (1, 7), "knee": (3, 9)}
PARAMS = [f"{j}_{p}" for j in PAIRS for p in ("d", "c")]
P6 = {"ankle_pitch_d": -0.061}
WINDOW = 2.0
RULE = {"pre_cmd_s": 0.5, "cmd_edge_s": 0.05, "cmd_gap_s": 0.1, "knee_tau_sum_nm": 20.0, "foot_up_mm": 10.0, "dq_p99": 0.25,
        "gyro_p99": 0.10}
SCAN1_HALF, SCAN1_STEP, APD_LO = 0.06, 0.005, -0.12
GRIDS2 = [("ankle_pitch_d", "hip_roll_d"), ("ankle_pitch_d", "ankle_pitch_c")]
PY = sys.executable


# ── parameters ───────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def vector(p):
    """{param: rad} -> the 27 offsets, SDK order: o_L = c + d/2, o_R = c - d/2 per pair, everything else 0"""
    o = np.zeros(27)
    for name, v in p.items():
        j, part = name.rsplit("_", 1)
        iL, iR = PAIRS[j]
        if part == "c":
            o[iL] += v; o[iR] += v
        else:
            o[iL] += v / 2.0; o[iR] -= v / 2.0
    return o


def key_of(p, imu=(0.0, 0.0)):
    s = ";".join(f"{n}={v:+.5f}" for n, v in sorted(p.items()) if abs(v) > 5e-7)
    return s + f"|imu={imu[0]:+.3f},{imu[1]:+.3f}"


def grid(lo, hi, st):
    return [round(float(x), 5) for x in np.arange(lo, hi + st / 2, st)]


# ── the IMU mounting offset ──────────────────────────────────────────────────────────────────────────────────────────────────────
def q_lean(r_deg, p_deg):
    """the rotation whose LEAN (bag_read.lean_of) at the level pose is (r_deg, p_deg): Ry(p) Rx(r), wxyz"""
    a, b = math.radians(r_deg) / 2, math.radians(p_deg) / 2
    return rr.qmul(np.array([[math.cos(b), 0.0, math.sin(b), 0.0]]), np.array([[math.cos(a), math.sin(a), 0.0, 0.0]]))[0]


def imu_corrected(R, r0, p0):
    """a shallow copy of load_robot's R whose IMU quaternion / gyro are the torso's under the IMU offset (r0, p0) deg"""
    if not (r0 or p0):
        return R
    qm = q_lean(r0, p0)
    w, x, y, z = qm
    Rm = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                   [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                   [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    B = dict(R["B"])
    q = B["ji_quat"].astype(np.float64)
    B["ji_quat"] = rr.qmul(q, np.repeat((qm * np.array([1.0, -1.0, -1.0, -1.0]))[None, :], len(q), axis=0))
    B["ji_gyro"] = B["ji_gyro"].astype(np.float64) @ Rm.T
    R2 = dict(R)
    R2["B"] = B
    return R2


# ── the quiet-stand rule ─────────────────────────────────────────────────────────────────────────────────────────────────────────
def bag_path(name):
    return os.path.join(BAGDIR, BAGS[name])


def grid_of(R, t_k):
    """replay_openloop's window grid for a loaded run: (k_min, n_syncs, t1) -- windows k_min .. n_syncs - 1 lie inside the data"""
    B, tsw = R["B"], R["align"]["t_switch"]
    ts = B["ji_t"] - tsw
    ts = ts[np.concatenate([[True], np.diff(ts) > 0])]
    t1 = min(float(R["plan"]["duration"]), float(t_k[-1]) - 0.05, float(ts[-1]) - 0.05)
    n_syncs = len(np.arange(0.0, t1 - 1e-9, WINDOW))
    k_min = int(math.ceil((float(t_k[0]) + 0.1) / WINDOW))
    return k_min, n_syncs, t1


def window_stats(B, t_ref, starts, kin, t_end=None):
    """per window [s, s + 2) on the clock t = bag time - t_ref: every quantity of the rule (see the module doc)"""
    tj = B["ji_t"] - t_ref
    keep = np.concatenate([[True], np.diff(tj) > 0])
    tj = tj[keep]
    dq = np.abs(B["ji_dq"][keep][:, :12]).max(axis=1)
    gy = np.linalg.norm(B["ji_gyro"][keep], axis=1)
    tau = B["ji_tau"][keep]
    roll, pitch = br.lean_of(B["ji_quat"][keep])
    t, Q, _ = rr.robot_state({"B": B, "align": {"t_switch": t_ref}}, "inplace", kin=kin)
    up = np.array([[f[0] for f in kin.feet(q[3:7], q[7:])] for q in Q]) + Q[:, 2:3]
    up = up.max(axis=1)
    has_cmd = "cmd_t" in B
    ct = B["cmd_t"] - t_ref if has_cmd else np.zeros(0)
    cu = np.abs(B["cmd"][:, [0, 1, 3]]).max(axis=1) if has_cmd else np.zeros(0)
    out = []
    for s in starts:
        e = s + WINDOW
        m = (tj >= s) & (tj < e)
        mk = (t >= s) & (t < e)
        mc = (ct >= s) & (ct < e)
        mz = (ct >= s - RULE["pre_cmd_s"]) & (ct < e)
        st = {"t0": round(float(s), 3)}
        if mc.any():
            cw = ct[mc]
            gaps = np.diff(np.concatenate([[s], cw, [e]]))
            st["engaged"] = bool(cw[0] <= s + RULE["cmd_edge_s"] and cw[-1] >= e - RULE["cmd_edge_s"] and gaps.max() <= RULE["cmd_gap_s"])
        else:
            st["engaged"] = False
        st["cmd_max"] = float(cu[mz].max()) if mz.any() else float("nan")
        st["zero_cmd"] = bool(mz.any() and cu[mz].max() < 1e-6)
        st["knee_tau_L"], st["knee_tau_R"] = float(tau[m, 3].mean()), float(tau[m, 9].mean())
        st["loaded"] = bool(abs(st["knee_tau_L"]) + abs(st["knee_tau_R"]) > RULE["knee_tau_sum_nm"])
        st["foot_up_mm"] = float(1e3 * up[mk].max()) if mk.any() else float("nan")
        st["feet_down"] = bool(mk.any() and st["foot_up_mm"] <= RULE["foot_up_mm"])
        st["dq_p99"] = float(np.percentile(dq[m], 99))
        st["gyro_p99"] = float(np.percentile(gy[m], 99))
        st["still"] = bool(st["dq_p99"] < RULE["dq_p99"] and st["gyro_p99"] < RULE["gyro_p99"])
        st["roll"], st["pitch"] = float(roll[m].mean()), float(pitch[m].mean())
        st["quiet"] = bool(st["engaged"] and st["zero_cmd"] and st["loaded"] and st["feet_down"] and st["still"])
        if t_end is not None and e > t_end:
            st["quiet"] = False
        out.append(st)
    return out


def quiet_of(name):
    f = os.path.join(OUTD, "quiet", name + ".json")
    if not os.path.exists(f):
        sys.exit(f"no {f}: run `quiet` first")
    return json.load(open(f))


def quiet_ks(name):
    Qj = quiet_of(name)
    return [w["k"] for w in Qj["windows"] if w["quiet"]] if Qj.get("usable") else []


def usable():
    return [n for n in BAGS if os.path.exists(os.path.join(OUTD, "quiet", n + ".json")) and quiet_of(n).get("usable")]


def scanned():
    """the bags the scans ran on (the held-out-only NEW bags excluded)"""
    return [n for n in usable() if n not in NEW]


def cmd_quiet(a):
    os.makedirs(os.path.join(OUTD, "quiet"), exist_ok=True)
    kin = rr.Kin()
    rows = []
    for name in (a.bags.split(",") if a.bags else BAGS):
        B = br.load(bag_path(name))
        try:
            R = rr.load_robot(bag_path(name))
        except (FileNotFoundError, RuntimeError, SystemExit) as e:
            R = None
            why = str(e)
        if R is None:
            # no replay plan / no switch: the rule on a grid from the first joint sample, to say why the bag cannot be used
            t_ref = float(B["ji_t"][0])
            starts = np.arange(0.0, float(B["ji_t"][-1]) - t_ref - WINDOW, WINDOW)
            W = window_stats(B, t_ref, starts, kin)
            for i, w in enumerate(W):
                w["k"] = i
            info = {"bag": name, "usable": False, "why": why, "t_ref": "first joint sample", "windows": W}
        else:
            tsw = R["align"]["t_switch"]
            tk, _, _ = rr.robot_state(R, "inplace", kin=kin)
            k_min, n_syncs, t1 = grid_of(R, tk)
            ks = list(range(k_min, n_syncs))
            W = window_stats(B, tsw, [k * WINDOW for k in ks], kin, t_end=t1)
            for k, w in zip(ks, W):
                w["k"] = k
                w["policy"] = R["align"]["balance"] if k < 0 else R["walk"]
            info = {"bag": name, "usable": True, "walk": R["walk"], "balance": R["align"]["balance"], "t1": t1, "windows": W}
        info["rule"] = RULE
        json.dump(info, open(os.path.join(OUTD, "quiet", name + ".json"), "w"), indent=0)
        W = info["windows"]
        nq = sum(w["quiet"] for w in W)
        fail = {c: sum(1 for w in W if not w[c]) for c in ("engaged", "zero_cmd", "loaded", "feet_down", "still")}
        nb = sum(1 for w in W if w["quiet"] and w["k"] < 0) if info["usable"] else 0
        rows.append((name, info, len(W), nq, nb, fail))
    print("| bag | policy (walk) | windows on the grid | quiet: all / balance (before the switch) / walk | fails: engaged / zero cmd / "
          "loaded / feet down / still |")
    print("|---|---|---|---|---|")
    for name, info, n, nq, nb, fail in rows:
        pol = info.get("walk", "— (" + info.get("why", "")[:60] + ")")
        print(f"| {name} | {pol} | {n} | {nq} / {nb} / {nq - nb} | {fail['engaged']} / {fail['zero_cmd']} / {fail['loaded']} / "
              f"{fail['feet_down']} / {fail['still']} |")
    with open(os.path.join(OUTD, "quiet.csv"), "w", newline="") as f:
        keys = ["bag", "k", "t0", "policy", "quiet", "engaged", "zero_cmd", "loaded", "feet_down", "still", "cmd_max", "knee_tau_L",
                "knee_tau_R", "foot_up_mm", "dq_p99", "gyro_p99", "roll", "pitch"]
        wr = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        wr.writeheader()
        for name in BAGS:                                   # every bag with a quiet json (also those not re-run with --bags)
            fq = os.path.join(OUTD, "quiet", name + ".json")
            if not os.path.exists(fq):
                continue
            for w in json.load(open(fq))["windows"]:
                wr.writerow({"bag": name, **{k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in w.items()}})
    return 0


# ── evaluation (worker processes) ────────────────────────────────────────────────────────────────────────────────────────────────
def _compact(rows):
    c = lambda k: [round(float(r[k]), 6) for r in rows]
    return {"k": [int(r["k"]) for r in rows], "d05r": c("d05_roll"), "d05p": c("d05_pitch"), "d1r": c("d1_roll"), "d1p": c("d1_pitch"),
            "der": c("dend_roll"), "dep": c("dend_pitch"), "max": c("max_div"), "fall": [int(r["t_fall"] == r["t_fall"]) for r in rows]}


def _job(name, ks, items):
    import replay_openloop as ro
    R0 = rr.load_robot(bag_path(name))
    out = []
    for key, p, imu in items:
        w = time.time()
        R = imu_corrected(R0, *imu)
        ol = ro.OpenLoop(R, q_off=vector(p), quiet=True)
        rows = ol.run_windows(ks)
        out.append({"key": key, "p": p, "imu": list(imu), "pen": ol.pen, "ks": hashlib.md5(str(ks).encode()).hexdigest()[:10],
                    "wall": round(time.time() - w, 1), "w": _compact(rows)})
    return name, out


_CACHE = {}


def cache(name):
    if name not in _CACHE:
        f = os.path.join(OUTD, "cache", name + ".jsonl")
        ksh = hashlib.md5(str(quiet_ks(name)).encode()).hexdigest()[:10]
        C = {}
        if os.path.exists(f):
            for line in open(f):
                try:
                    e = json.loads(line)
                except json.JSONDecodeError:          # a line still being appended by a running scan
                    continue
                if e["ks"] == ksh:
                    C[e["key"]] = e
        _CACHE[name] = C
    return _CACHE[name]


def ensure(reqs, jobs=8, chunk=6):
    """reqs = [(bag, params, imu)]: evaluate the missing ones in parallel, append them to the cache"""
    todo = {}
    for name, p, imu in reqs:
        imu = (round(float(imu[0]), 3), round(float(imu[1]), 3))
        p = {k: round(float(v), 5) for k, v in p.items() if abs(v) > 5e-7}
        k = key_of(p, imu)
        if k not in cache(name):
            todo.setdefault(name, {})[k] = (k, p, imu)
    n = sum(len(v) for v in todo.values())
    if not n:
        return
    os.makedirs(os.path.join(OUTD, "cache"), exist_ok=True)
    chunk = max(1, min(chunk, math.ceil(n / jobs)))           # small batches: enough tasks to keep every process busy
    tasks = []
    for name, items in todo.items():
        it = list(items.values())
        ks = quiet_ks(name)
        for i in range(0, len(it), chunk):
            tasks.append((name, ks, it[i:i + chunk]))
    print(f"[ensure] {n} evaluations in {len(tasks)} tasks, {jobs} processes", flush=True)
    import multiprocessing as mp
    done, wall = 0, time.time()
    with ProcessPoolExecutor(jobs, mp_context=mp.get_context("spawn")) as ex:
        futs = [ex.submit(_job, *t) for t in tasks]
        for fu in as_completed(futs):
            name, out = fu.result()
            with open(os.path.join(OUTD, "cache", name + ".jsonl"), "a") as f:
                for e in out:
                    f.write(json.dumps(e) + "\n")
                    cache(name)[e["key"]] = e
            done += len(out)
            el = time.time() - wall
            print(f"[ensure] {done}/{n} ({el:.0f} s, ~{el / done * (n - done):.0f} s left)", flush=True)


def stats(name, p, imu=(0.0, 0.0), group="all"):
    """the bag's objective for one parameter set: J (1 s), J2 (window end), signed bias roll / pitch, n, falls; group all / bal / walk"""
    imu = (round(float(imu[0]), 3), round(float(imu[1]), 3))
    p = {k: round(float(v), 5) for k, v in p.items() if abs(v) > 5e-7}
    e = cache(name).get(key_of(p, imu))
    if e is None:
        return None
    w = e["w"]
    k = np.array(w["k"])
    sel = np.ones(len(k), bool) if group == "all" else ((k < 0) if group == "bal" else (k >= 0))
    if not sel.any():
        return None
    a = lambda x: np.array(w[x], float)[sel]
    d1r, d1p, der, dep = a("d1r"), a("d1p"), a("der"), a("dep")
    mr, mp = float(np.nanmedian(d1r)), float(np.nanmedian(d1p))
    return {"J": float(np.nanmean(np.abs(d1r) + np.abs(d1p))), "J2": float(np.nanmean(np.abs(der) + np.abs(dep))),
            # Jc: J after the best CONSTANT attitude shift (an IMU offset in the shift model d -> d + r0: the L1 optimum r0 = -median)
            "Jc": float(np.nanmean(np.abs(d1r - mr) + np.abs(d1p - mp))), "med_roll": mr, "med_pitch": mp,
            "roll": float(np.nanmean(d1r)), "pitch": float(np.nanmean(d1p)), "n": int(sel.sum()), "falls": int(np.array(w["fall"])[sel].sum()),
            "J_rms": float(np.sqrt(np.nanmean(d1r ** 2 + d1p ** 2))), "d1r": d1r, "d1p": d1p}


def pooled(names, p, imu=(0.0, 0.0), group="all", key="J"):
    S = [stats(n, p, imu, group) for n in names]
    if any(s is None for s in S):
        return None
    return float(np.mean([s[key] for s in S]))


# ── verify ───────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def cmd_verify(a):
    """(1) run_windows rows == run() rows (all fields) on 11-24 114159 for d -0.019 and a 4-parameter vector; (2) the old dscan quiet
    numbers (dscan.csv quiet_mean_1s / roll / pitch) from the windowed path with the old quiet set, for 5 d values"""
    import replay_openloop as ro
    name = "1124_114159"
    R = rr.load_robot(bag_path(name))
    ok = True
    for p in ({"ankle_pitch_d": -0.019}, {"ankle_pitch_d": -0.03, "hip_roll_d": 0.01, "knee_c": 0.005, "ankle_roll_c": -0.004}):
        A = ro.OpenLoop(R, q_off=vector(p), quiet=True)
        full = {r["k"]: r for r in A.run(quiet=True)}
        Bw = ro.OpenLoop(R, q_off=vector(p), quiet=True)
        ks = [k for k in quiet_ks(name) if k >= 0][::3] + [k for k in quiet_ks(name) if k < 0][:3]
        rows = Bw.run_windows(ks)
        bad = 0
        for r in rows:
            if r["k"] < 0:
                continue
            f = full[r["k"]]
            bad += sum(1 for x in r if not (r[x] == f[x] or (isinstance(r[x], float) and r[x] != r[x] and f[x] != f[x])))
        print(f"[verify] {key_of(p)}: {len([r for r in rows if r['k'] >= 0])} windows vs run(): {bad} differing fields; "
              f"{len([r for r in rows if r['k'] < 0])} balance-stand windows ran (k < 0)")
        ok &= bad == 0
    # (2) the old scan's quiet objective from the windowed path
    old = {round(float(r["d"]), 4): r for r in csv.DictReader(open(os.path.join(OUTD, "..", "dscan", "dscan.csv")))}
    quiet = json.load(open(os.path.join(OUTD, "..", "dscan", "quiet.json")))
    W0 = list(csv.DictReader(open(os.path.join(OUTD, "..", "dscan", "d-0.000", "windows.csv"))))
    ks = [int(r["k"]) for r in W0 if int(r["k"]) < len(quiet) and quiet[int(r["k"])] and r["phase"] == "stand"]
    for d in (0.0, -0.01, -0.019, -0.061, 0.02):
        ol = ro.OpenLoop(R, q_off=vector({"ankle_pitch_d": d}), quiet=True)
        rows = ol.run_windows(ks)
        f4 = lambda v: float(f"{v:.4f}")                           # windows.csv's 4 decimals, as openloop_dscan read them
        q1 = np.nanmean([abs(f4(r["d1_roll"])) + abs(f4(r["d1_pitch"])) for r in rows])
        qr = np.nanmean([f4(r["d1_roll"]) for r in rows]); qp = np.nanmean([f4(r["d1_pitch"]) for r in rows])
        o = old[round(d, 4)]
        same = (f"{q1:.4f}", f"{qr:.4f}", f"{qp:.4f}") == (o["quiet_mean_1s"], o["quiet_roll_1s"], o["quiet_pitch_1s"])
        print(f"[verify] d {d:+.3f}: windowed quiet mean {q1:.4f} roll {qr:+.4f} pitch {qp:+.4f} (n {len(rows)}) | dscan.csv "
              f"{o['quiet_mean_1s']} {o['quiet_roll_1s']} {o['quiet_pitch_1s']} (n {o['quiet_n']}) -> {'SAME' if same else 'DIFFERENT'}")
        ok &= same
    # (3) the IMU correction's sign
    qm = q_lean(0.5, -0.3)
    r_, p_ = br.lean_of(qm[None, :])
    B = rr.load_robot(bag_path(name))["B"]
    R2 = imu_corrected({"B": B}, 0.5, -0.3)
    r1, p1 = br.lean_of(B["ji_quat"][:2000:100]); r2, p2 = br.lean_of(R2["B"]["ji_quat"][:2000:100])
    print(f"[verify] q_lean(+0.5, -0.3) has lean {r_[0]:+.4f} / {p_[0]:+.4f}; the corrected IMU reads roll {np.mean(r2 - r1):+.4f} pitch "
          f"{np.mean(p2 - p1):+.4f} relative to the raw (expected -0.5 / +0.3)")
    print("[verify] ALL OK" if ok else "[verify] MISMATCH")
    return 0 if ok else 1


# ── scans ────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
PITCH_D = ("ankle_pitch_d", "hip_pitch_d", "knee_d")     # the three L-R pitch-chain offsets (all about +y): scanned down to -0.12


def scan1_values(param):
    lo = APD_LO if param in PITCH_D else -SCAN1_HALF
    return grid(lo, SCAN1_HALF, SCAN1_STEP)


def curve1(name, param, imu=(0.0, 0.0), group="all"):
    """the bag's 1-D curve: every cached value of the parameter (all others 0), sorted"""
    out = []
    imu_k = f"|imu={imu[0]:+.3f},{imu[1]:+.3f}"
    for k, e in cache(name).items():
        p = e["p"]
        if not k.endswith(imu_k) or any(n != param for n in p):
            continue
        s = stats(name, p, imu, group)
        if s:
            out.append((p.get(param, 0.0), s))
    return sorted(out, key=lambda x: x[0])


def argmin1(cur, key="J"):
    """the minimum of a 1-D curve, refined by a parabola through the best point and its neighbours (in the grid's own spacing)"""
    x = np.array([c[0] for c in cur]); y = np.array([c[1][key] for c in cur])
    i = int(np.argmin(y))
    if 0 < i < len(x) - 1:
        x0, x1, x2 = x[i - 1:i + 2]; y0, y1, y2 = y[i - 1:i + 2]
        den = (x0 - x1) * (x0 - x2) * (x1 - x2)
        A = (x2 * (y1 - y0) + x1 * (y0 - y2) + x0 * (y2 - y1)) / den
        Bq = (x2 ** 2 * (y0 - y1) + x1 ** 2 * (y2 - y0) + x0 ** 2 * (y1 - y2)) / den
        if A > 0:
            xv = -Bq / (2 * A)
            if x0 <= xv <= x2:
                return float(x[i]), float(y[i]), float(xv), i
    return float(x[i]), float(y[i]), float(x[i]), i


def crossings(cur, key):
    x = np.array([c[0] for c in cur]); y = np.array([c[1][key] for c in cur])
    out = []
    for i in range(len(x) - 1):
        if y[i] == 0:
            out.append(float(x[i]))
        elif y[i] * y[i + 1] < 0:
            out.append(float(x[i] - y[i] * (x[i + 1] - x[i]) / (y[i + 1] - y[i])))
    return out


def cmd_scan1(a):
    names = scanned()
    params = a.params.split(",") if a.params else PARAMS
    ensure([(n, {p: v}, (0, 0)) for n in names for p in params for v in scan1_values(p)], a.j)
    # refine: 1 mrad steps within +-4 mrad of each bag's coarse minimum
    reqs = []
    for n in names:
        for p in params:
            cur = [c for c in curve1(n, p) if abs(round(c[0] / SCAN1_STEP) * SCAN1_STEP - c[0]) < 1e-9]
            xm = argmin1(cur)[0]
            reqs += [(n, {p: round(xm + s * 0.001, 4)}, (0, 0)) for s in range(-4, 5) if s]
    ensure(reqs, a.j)
    return 0


def cmd_scan2(a):
    names = scanned()
    for px, py in GRIDS2:
        xs = grid(APD_LO, SCAN1_HALF, 0.01) if px == "ankle_pitch_d" else grid(-SCAN1_HALF, SCAN1_HALF, 0.01)
        ys = grid(-SCAN1_HALF, SCAN1_HALF, 0.01)
        ensure([(n, {px: x, py: y}, (0, 0)) for n in names for x in xs for y in ys], a.j)
        reqs = []
        for n in names + ["pooled_train"]:
            Z = surface2(n, px, py, xs, ys)
            i, j = np.unravel_index(np.nanargmin(Z), Z.shape)
            for dx in (-0.01, -0.005, 0, 0.005, 0.01):
                for dy in (-0.01, -0.005, 0, 0.005, 0.01):
                    reqs += [(m, {px: round(xs[j] + dx, 4), py: round(ys[i] + dy, 4)}, (0, 0))
                             for m in (TRAIN if n == "pooled_train" else [n])]
        ensure(reqs, a.j)
    return 0


def surface2(name, px, py, xs, ys, key="J"):
    Z = np.full((len(ys), len(xs)), np.nan)
    for i, y in enumerate(ys):
        for j, x in enumerate(xs):
            if name == "pooled_train":
                v = pooled(TRAIN, {px: x, py: y}, key=key)
            else:
                s = stats(name, {px: x, py: y})
                v = s[key] if s else None
            Z[i, j] = np.nan if v is None else v
    return Z


def best2(name, px, py, key="J"):
    """the best cached point of a 2-D pair (all other parameters 0): (x, y, J)"""
    best = None
    pool = TRAIN if name == "pooled_train" else [name]
    for k, e in cache(pool[0]).items():
        p = e["p"]
        if not k.endswith("|imu=+0.000,+0.000") or any(n not in (px, py) for n in p):
            continue
        v = pooled(pool, p, key=key)
        if v is not None and (best is None or v < best[2]):
            best = (p.get(px, 0.0), p.get(py, 0.0), v)
    return best


# ── the IMU baseline ─────────────────────────────────────────────────────────────────────────────────────────────────────────────
def imu_search_multi(groups, starts, joints=None, steps=(0.4, 0.2, 0.1, 0.05), jobs=8):
    """independent pattern searches of an IMU offset (r0, p0), run side by side (one batch per step for all of them):
    groups = {label: [bags]} (the pooled objective of those bags), starts = {label: (r0, p0)}; joint offsets fixed"""
    joints = joints or {}
    cur = {g: (round(starts[g][0], 3), round(starts[g][1], 3)) for g in groups}
    for st in steps:
        active = set(groups)
        while active:
            cand = {g: [(round(cur[g][0] + i * st, 3), round(cur[g][1] + j * st, 3)) for i in (-1, 0, 1) for j in (-1, 0, 1)] for g in active}
            ensure([(n, joints, c) for g in active for n in groups[g] for c in cand[g]], jobs)
            for g in sorted(active):
                vals = {c: pooled(groups[g], joints, c) for c in cand[g]}
                nxt = min(vals, key=vals.get)
                if nxt == cur[g]:
                    active.discard(g)
                else:
                    cur[g] = nxt
    return {g: (cur[g], pooled(groups[g], joints, cur[g])) for g in groups}


def imu_search(names, start, joints=None, steps=(0.4, 0.2, 0.1, 0.05), jobs=8):
    """pattern search of a common IMU offset (r0, p0) on the pooled objective of names, joint offsets fixed"""
    return imu_search_multi({"x": names}, {"x": start}, joints, steps, jobs)["x"]


def cmd_imu(a):
    names = scanned()
    ensure([(n, {}, (0, 0)) for n in names], a.j)
    # a pure attitude offset shifts the settled divergence by itself (d -> d + r0): the L1 optimum starts at minus the medians
    tr = [n for n in TRAIN if n in names]
    allw = np.concatenate([np.stack([stats(n, {})["d1r"], stats(n, {})["d1p"]], 1) for n in tr])
    groups = {n: [n] for n in names}
    starts = {n: (-stats(n, {})["med_roll"], -stats(n, {})["med_pitch"]) for n in names}
    groups["common"], starts["common"] = tr, (-float(np.median(allw[:, 0])), -float(np.median(allw[:, 1])))
    R_ = imu_search_multi(groups, starts, jobs=a.j)
    res = {n: R_[n] for n in names}
    for n in names:
        print(f"[imu] {n}: start {starts[n][0]:+.2f} / {starts[n][1]:+.2f} -> r0 {res[n][0][0]:+.3f} p0 {res[n][0][1]:+.3f} deg, J "
              f"{stats(n, {})['J']:.3f} -> {res[n][1]:.3f}", flush=True)
    common = R_["common"]
    print(f"[imu] common on {', '.join(tr)}: r0 {common[0][0]:+.3f} p0 {common[0][1]:+.3f} deg, pooled J {pooled(tr, {}):.3f} -> {common[1]:.3f}")
    ensure([(n, {}, common[0]) for n in names], a.j)
    json.dump({"per_bag": {n: list(v[0]) for n, v in res.items()}, "common_train": list(common[0])},
              open(os.path.join(OUTD, "imu.json"), "w"), indent=1)
    return 0


SHIFT_APD = (0.0, -0.02, -0.04, -0.06, -0.08, -0.1)


def cmd_shiftcheck(a):
    """is a real IMU offset the constant shift J_c assumes? per bag and ankle_pitch_d in SHIFT_APD: simulate the IMU offset
    (r0, p0) = (-median d_roll, -median d_pitch) of that point and compare its J with the J_c predicted from the zero-IMU windows"""
    names = scanned()
    reqs = []
    for n in names:
        for x in SHIFT_APD:
            s0 = stats(n, {"ankle_pitch_d": x})
            reqs.append((n, {"ankle_pitch_d": x}, (-s0["med_roll"], -s0["med_pitch"])))
    ensure(reqs, a.j)
    out = []
    print("| bag | ankle_pitch_d (mrad) | J (IMU 0) | IMU r0 / p0 (deg) | J_c predicted | J simulated with that IMU offset | sim / predicted |")
    print("|---|---|---|---|---|---|---|")
    for n, p, m in reqs:
        s0, s1 = stats(n, p), stats(n, p, m)
        out.append({"bag": n, "apd": p["ankle_pitch_d"], "J0": s0["J"], "r0": m[0], "p0": m[1], "Jc": s0["Jc"], "Jsim": s1["J"]})
        print(f"| {n} | {p['ankle_pitch_d'] * 1e3:+.0f} | {s0['J']:.3f} | {m[0]:+.2f} / {m[1]:+.2f} | {s0['Jc']:.3f} | {s1['J']:.3f} | "
              f"{s1['J'] / s0['Jc']:.2f} |")
    r = np.array([o["Jsim"] / o["Jc"] for o in out])
    print(f"[shiftcheck] simulated / predicted: median {np.median(r):.2f}, range {r.min():.2f} .. {r.max():.2f} (n {len(r)})")
    json.dump(out, open(os.path.join(OUTD, "shiftcheck.json"), "w"), indent=1)
    return 0


# ── the pooled multi-parameter fit ───────────────────────────────────────────────────────────────────────────────────────────────
def coord_descent(names, params, start, imu_free=False, imu0=(0.0, 0.0), steps=(0.01, 0.005), imu_steps=(0.2, 0.1),
                  jobs=8, max_moves=10, log=None):
    """best-improvement coordinate search on the pooled J of names: each round tries every parameter +- step (and r0 / p0 +- the IMU
    step when imu_free), takes the single best move; the step halves when no move improves"""
    cur, imu = dict(start), tuple(imu0)
    best = None
    for li, st in enumerate(steps):
        ist = imu_steps[li]
        for _ in range(max_moves):
            cands = []
            for p in params:
                for sgn in (-1, 1):
                    c = dict(cur); c[p] = round(c.get(p, 0.0) + sgn * st, 4)
                    cands.append((c, imu))
            if imu_free:
                for i in (0, 1):
                    for sgn in (-1, 1):
                        m = list(imu); m[i] = round(m[i] + sgn * ist, 3)
                        cands.append((dict(cur), tuple(m)))
            cands.append((dict(cur), imu))
            ensure([(n, c, m) for n in names for c, m in cands], jobs)
            vals = [(pooled(names, c, m), c, m) for c, m in cands]
            vals.sort(key=lambda v: v[0])
            base = pooled(names, cur, imu)
            msg = f"[fit] step {st * 1e3:.1f} mrad: J {base:.4f} -> best move {vals[0][0]:.4f}"
            if log:
                log.append({"step": st, "J": base, "cur": dict(cur), "imu": list(imu)})
            if vals[0][0] < base - 1e-6:
                _, cur, imu = vals[0]
                print(msg + f" ({key_of(cur, imu)})", flush=True)
            else:
                print(msg + " (no improving move)", flush=True)
                break
        best = (dict(cur), tuple(imu), pooled(names, cur, imu))
    return best


def cmd_fit(a):
    names = [n for n in TRAIN if n in usable()]
    out = {}
    save = lambda: json.dump(out, open(os.path.join(OUTD, "fit.json"), "w"), indent=1)
    imu = json.load(open(os.path.join(OUTD, "imu.json")))["common_train"]
    # (1) the small physical set: ankle_pitch_d + ONE common IMU offset, from the pooled J_c optimum of the ankle-pitch 2-D grid
    bc = best2("pooled_train", "ankle_pitch_d", "ankle_pitch_c", "Jc")
    log = []
    ja = coord_descent(names, ["ankle_pitch_d"], {"ankle_pitch_d": bc[0]}, imu_free=True, imu0=tuple(imu), jobs=a.j, log=log)
    out["apd_imu"] = {"p": ja[0], "imu": list(ja[1]), "J": ja[2], "log": log}
    print(f"[fit] ankle_pitch_d + IMU: {key_of(ja[0], ja[1])} J {ja[2]:.4f}", flush=True)
    save()
    b2 = best2("pooled_train", "ankle_pitch_d", "hip_roll_d")
    print(f"[fit] start: the pooled 2-D optimum ankle_pitch_d {b2[0]:+.4f} hip_roll_d {b2[1]:+.4f} (J {b2[2]:.4f})", flush=True)
    log = []
    j10 = coord_descent(names, PARAMS, {"ankle_pitch_d": b2[0], "hip_roll_d": b2[1]}, jobs=a.j, log=log)
    out["joints10"] = {"p": j10[0], "imu": list(j10[1]), "J": j10[2], "log": log}
    print(f"[fit] 10 joint parameters: {key_of(j10[0])} J {j10[2]:.4f}", flush=True)
    save()
    log = []
    j12 = coord_descent(names, PARAMS, j10[0], imu_free=True, imu0=tuple(imu), jobs=a.j, log=log)
    out["joints10_imu"] = {"p": j12[0], "imu": list(j12[1]), "J": j12[2], "log": log}
    print(f"[fit] 10 joint parameters + IMU: {key_of(j12[0], j12[1])} J {j12[2]:.4f}", flush=True)
    save()
    return 0


def heldout_sets():
    sets = [("zero", {}, (0.0, 0.0)), ("P6", P6, (0.0, 0.0))]
    b2 = best2("pooled_train", "ankle_pitch_d", "hip_roll_d")
    if b2:
        sets.append(("2-D apd x hrd (train)", {"ankle_pitch_d": b2[0], "hip_roll_d": b2[1]}, (0.0, 0.0)))
    b2c = best2("pooled_train", "ankle_pitch_d", "ankle_pitch_c")
    if b2c:
        sets.append(("2-D apd x apc (train)", {"ankle_pitch_d": b2c[0], "ankle_pitch_c": b2c[1]}, (0.0, 0.0)))
    fj = os.path.join(OUTD, "imu.json")
    if os.path.exists(fj):
        sets.append(("IMU only (train)", {}, tuple(json.load(open(fj))["common_train"])))
    ff = os.path.join(OUTD, "fit.json")
    if os.path.exists(ff):
        F = json.load(open(ff))
        for k, lab in (("apd_imu", "ankle_pitch_d + IMU (train)"), ("joints10", "10 joints (train)"), ("joints10_imu", "10 joints + IMU (train)")):
            if k in F:
                sets.append((lab, F[k]["p"], tuple(F[k]["imu"])))
    return sets


def cmd_heldout(a):
    names = usable()
    ensure([(n, p, m) for n in names for _, p, m in heldout_sets()], a.j)
    return 0


# ── the kinematic closure (no physics): how the robot's own FK puts its feet on the floor in the quiet windows ─────────────────────
def foot_lean(kin, quat, q):
    """pelvis at the origin with attitude quat, joints q -> per foot (roll, pitch) of the foot frame in the LEAN convention (deg; the
    frame is the sole's within 0.1 deg: +0.01 rad of ankle pitch = +0.573 deg toe down) and its lowest sole point z"""
    import mujoco
    d = kin.d
    d.qpos[:] = 0.0
    d.qpos[3:7] = quat
    d.qpos[7:7 + len(q)] = q
    mujoco.mj_kinematics(kin.m, d)
    out = []
    for b, P in zip(kin.bid, kin.pts):
        Rb = d.xmat[b].reshape(3, 3)
        g = Rb.T @ np.array([0.0, 0.0, -1.0])
        out.append((math.degrees(math.asin(-g[1])), math.degrees(math.asin(g[0])), float((d.xpos[b] + P @ Rb.T)[:, 2].min())))
    return out


def cmd_closure(a):
    """per quiet window, the zero-offset FK of both feet on the IMU attitude: if the soles stand flat on a flat floor, every tilt here
    is an inconsistency of the joint zeros / the IMU. Equivalents (flat-foot closure only, rad = deg / 57.3): ankle_pitch_d = L - R foot
    pitch, ankle_roll_d (or hip_roll_d) = L - R foot roll, ankle_pitch_c or IMU p0 = the mean foot pitch, ankle_roll_c or IMU r0 = the
    mean foot roll"""
    kin = rr.Kin()
    rows = []
    for n in usable():
        R = rr.load_robot(bag_path(n))
        t, Qs, _ = rr.robot_state(R, "inplace", kin=kin)
        for w in quiet_of(n)["windows"]:
            if not w["quiet"]:
                continue
            m = (t >= w["t0"]) & (t < w["t0"] + WINDOW)
            F = np.array([[v for f in foot_lean(kin, q[3:7], q[7:]) for v in f] for q in Qs[m][::5]])   # 20 Hz is plenty when still
            mu = F.mean(axis=0)
            rows.append({"bag": n, "k": w["k"], "group": "bal" if w["k"] < 0 else "walk", "Lr": mu[0], "Lp": mu[1], "Rr": mu[3], "Rp": mu[4],
                         "dz_mm": 1e3 * (mu[2] - mu[5]), "robot_roll": w["roll"], "robot_pitch": w["pitch"]})
    with open(os.path.join(OUTD, "closure.csv"), "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (f"{v:+.4f}" if isinstance(v, float) else v) for k, v in r.items()})
    print("| bag | windows | foot pitch L - R (deg) = ankle_pitch_d (mrad) | foot roll L - R (deg) | mean foot pitch (deg) | mean foot roll "
          "(deg) | sole height L - R (mm) |")
    print("|---|---|---|---|---|---|---|")
    for n in usable():
        for g in ("all", "bal", "walk"):
            S = [r for r in rows if r["bag"] == n and (g == "all" or r["group"] == g)]
            if not S:
                continue
            v = lambda f: np.array([f(r) for r in S])
            dp, dr = v(lambda r: r["Lp"] - r["Rp"]), v(lambda r: r["Lr"] - r["Rr"])
            cp, cr, dz = v(lambda r: (r["Lp"] + r["Rp"]) / 2), v(lambda r: (r["Lr"] + r["Rr"]) / 2), v(lambda r: r["dz_mm"])
            ms = lambda x: f"{x.mean():+.2f} ± {x.std():.2f}"
            print(f"| {n}{'' if g == 'all' else ' ' + g} | {len(S)} | {ms(dp)} = {math.radians(dp.mean()) * 1e3:+.1f} | {ms(dr)} | {ms(cp)} | "
                  f"{ms(cr)} | {ms(dz)} |")
    return 0


# ── report ───────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def fmt_x(v, unit="mrad"):
    return "—" if v is None else f"{v * 1e3:+.1f}"


def cmd_report(a):
    import matplotlib
    matplotlib.use("Agg")
    names = scanned()
    L = []
    P = lambda s="": L.append(s)
    # the quiet windows and the zero-offset baseline
    P("### Quiet-stand windows and the zero-offset baseline (divergence = sim - robot at 1 s, deg)")
    P()
    P("| bag | walk policy | quiet windows: balance / walk | J zero (balance / walk) | bias roll / pitch | J2 at 2 s | falls | J P6 |")
    P("|---|---|---|---|---|---|---|---|")
    for n in BAGS:
        Qj = quiet_of(n)
        if not Qj.get("usable"):
            W = Qj["windows"]
            P(f"| {n} | — | 0 (not usable: {Qj.get('why', '')[:70]}; knee tau max {max(max(abs(w['knee_tau_L']), abs(w['knee_tau_R'])) for w in W):.1f} Nm"
              f" in {sum(1 for w in W if w['engaged'])} engaged windows) | — | — | — | — | — |")
            continue
        s, sb, sw, s6 = stats(n, {}), stats(n, {}, group="bal"), stats(n, {}, group="walk"), stats(n, P6)
        P(f"| {n} | {Qj['walk']} | {sb['n'] if sb else 0} / {sw['n'] if sw else 0} | {s['J']:.3f} ({sb['J'] if sb else float('nan'):.3f} / "
          f"{sw['J'] if sw else float('nan'):.3f}) | {s['roll']:+.3f} / {s['pitch']:+.3f} | {s['J2']:.3f} | {s['falls']} | "
          + (f"{s6['J']:.3f} |" if s6 else "— |"))
    P()
    # 1-D: per parameter, per bag
    P("### 1-D scans: the minimum per bag (mrad; parabola vertex through the 1 mrad refinement), depth = J_min / J_zero - 1, and the signed "
      "bias zero crossings (mrad)")
    P()
    P("| parameter | bag | min at (grid / vertex) | J min | J zero | depth | roll bias = 0 at | pitch bias = 0 at |")
    P("|---|---|---|---|---|---|---|---|")
    summ = {}
    for p in PARAMS:
        for n in names:
            cur = curve1(n, p)
            if len(cur) < 5:
                continue
            xg, jm, xv, _ = argmin1(cur)
            j0 = stats(n, {})["J"]
            cr, cp = crossings(cur, "roll"), crossings(cur, "pitch")
            summ.setdefault(p, {})[n] = {"x": xg, "xv": xv, "J": jm, "J0": j0, "roll0": cr, "pitch0": cp,
                                         "edge": xg <= cur[0][0] + 1e-9 or xg >= cur[-1][0] - 1e-9}
            xgc, jmc, xvc, _ = argmin1(cur, "Jc")
            summ[p][n]["c"] = {"x": xgc, "xv": xvc, "J": jmc, "J0": j0, "Jc0": stats(n, {})["Jc"],
                               "edge": xgc <= cur[0][0] + 1e-9 or xgc >= cur[-1][0] - 1e-9}
            P(f"| {p} | {n} | {xg * 1e3:+.0f} / {xv * 1e3:+.1f}{' (EDGE)' if summ[p][n]['edge'] else ''} | {jm:.3f} | {j0:.3f} | "
              f"{100 * (jm / j0 - 1):+.0f} % | {', '.join(f'{c * 1e3:+.1f}' for c in cr) or 'none'} | "
              f"{', '.join(f'{c * 1e3:+.1f}' for c in cp) or 'none'} |")
    P()
    for key in ("J", "Jc"):
        P("### Cross-bag consistency of the 1-D minima (mrad; in brackets the depth vs J at zero offsets; * = at the scan edge)" +
          (": J" if key == "J" else ": J_c, the best constant attitude shift (IMU offset) removed at every point"))
        P()
        P("| parameter | " + " | ".join(names) + " | train spread (max - min) | all spread | sd | mean depth |")
        P("|---|" + "---|" * (len(names) + 4))
        g = (lambda p, n: summ[p][n]) if key == "J" else (lambda p, n: summ[p][n]["c"])
        for p in PARAMS:
            if p not in summ:
                continue
            xs = [g(p, n)["xv"] for n in names if n in summ[p]]
            xt = [g(p, n)["xv"] for n in TRAIN if n in summ[p]]
            P(f"| {p} | " + " | ".join(f"{g(p, n)['xv'] * 1e3:+.1f}{'*' if g(p, n)['edge'] else ''} ({100 * (g(p, n)['J'] / g(p, n)['J0'] - 1):+.0f} %)"
                                       for n in names if n in summ[p])
              + f" | {1e3 * (max(xt) - min(xt)):.1f} | {1e3 * (max(xs) - min(xs)):.1f} | {1e3 * np.std(xs):.1f} | "
                f"{100 * np.mean([g(p, n)['J'] / g(p, n)['J0'] - 1 for n in names if n in summ[p]]):+.0f} % |")
        P()
    json.dump(summ, open(os.path.join(OUTD, "scan1_summary.json"), "w"), indent=1)
    for p in PARAMS:
        with open(os.path.join(OUTD, f"scan1_{p}.csv"), "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["bag", p, "J_1s", "Jc_1s", "J_2s", "bias_roll_1s", "bias_pitch_1s", "n", "falls"])
            for n in names:
                for x, s in curve1(n, p):
                    wr.writerow([n, f"{x:+.4f}", f"{s['J']:.4f}", f"{s['Jc']:.4f}", f"{s['J2']:.4f}", f"{s['roll']:+.4f}", f"{s['pitch']:+.4f}",
                                 s["n"], s["falls"]])
        plot1(p, names, os.path.join(OUTD, f"scan1_{p}.png"))
    plot1_overview(names, os.path.join(OUTD, "scan1_overview.png"))
    plot1_overview(names, os.path.join(OUTD, "scan1_overview_Jc.png"), "Jc")
    if os.path.exists(os.path.join(OUTD, "closure.csv")):
        plot_closure(os.path.join(OUTD, "closure.png"))
    # 2-D
    for px, py in GRIDS2:
        if best2("pooled_train", px, py) is None or any(best2(n, px, py) is None for n in names):
            continue
        P(f"### 2-D {px} x {py}: the minimum per bag (mrad) and its depth; J_c = the best constant attitude shift removed")
        P()
        P("| bag | J: min at x / y | J min | J zero | depth | J at P6 (x -61, y 0) | J_c: min at x / y | J_c min | J_c zero |")
        P("|---|---|---|---|---|---|---|---|---|")
        tag = f"scan2_{px}__{py}"
        with open(os.path.join(OUTD, tag + ".csv"), "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["bag", px, py, "J_1s", "Jc_1s", "J_2s", "bias_roll_1s", "bias_pitch_1s", "n", "falls"])
            for n in names:
                for k, e in sorted(cache(n).items()):
                    pp = e["p"]
                    if not k.endswith("|imu=+0.000,+0.000") or any(m not in (px, py) for m in pp):
                        continue
                    s = stats(n, pp)
                    wr.writerow([n, f"{pp.get(px, 0):+.4f}", f"{pp.get(py, 0):+.4f}", f"{s['J']:.4f}", f"{s['Jc']:.4f}", f"{s['J2']:.4f}", f"{s['roll']:+.4f}",
                                 f"{s['pitch']:+.4f}", s["n"], s["falls"]])
        for n in names + ["pooled_train"]:
            b = best2(n, px, py)
            j0 = pooled(TRAIN, {}) if n == "pooled_train" else stats(n, {})["J"]
            j6 = pooled(TRAIN, P6) if n == "pooled_train" else (stats(n, P6) or {}).get("J")
            bc = best2(n, px, py, "Jc")
            jc0 = pooled(TRAIN, {}, key="Jc") if n == "pooled_train" else stats(n, {})["Jc"]
            P(f"| {n} | {b[0] * 1e3:+.0f} / {b[1] * 1e3:+.0f} | {b[2]:.3f} | {j0:.3f} | {100 * (b[2] / j0 - 1):+.0f} % | "
              + ("—" if j6 is None else f"{j6:.3f}") + f" | {bc[0] * 1e3:+.0f} / {bc[1] * 1e3:+.0f} | {bc[2]:.3f} | {jc0:.3f} |")
        P()
        plot2(px, py, names, os.path.join(OUTD, tag + ".png"))
        plot2(px, py, names, os.path.join(OUTD, tag + "_Jc.png"), "Jc")
    # IMU baseline
    fj = os.path.join(OUTD, "imu.json")
    if os.path.exists(fj):
        I = json.load(open(fj))
        P("### The IMU-offset baseline (zero joint offsets; r0 / p0 = how much MORE the IMU reads than the torso, deg)")
        P()
        P("| bag | per-bag r0 / p0 | J zero | J per-bag IMU | common (train) r0 / p0 -> J | share of the zero-offset mean square removed by "
          "subtracting the bag's mean (a pure constant) |")
        P("|---|---|---|---|---|---|")
        c = tuple(I["common_train"])
        for n in names:
            s0 = stats(n, {})
            m = tuple(I["per_bag"][n])
            si, sc = stats(n, {}, m), stats(n, {}, c)
            ss = np.sum(s0["d1r"] ** 2 + s0["d1p"] ** 2)
            ssr = np.sum((s0["d1r"] - s0["d1r"].mean()) ** 2 + (s0["d1p"] - s0["d1p"].mean()) ** 2)
            P(f"| {n} | {m[0]:+.2f} / {m[1]:+.2f} | {s0['J']:.3f} | {si['J']:.3f} ({100 * (si['J'] / s0['J'] - 1):+.0f} %) | "
              f"{c[0]:+.2f} / {c[1]:+.2f} -> {sc['J']:.3f} ({100 * (sc['J'] / s0['J'] - 1):+.0f} %) | {100 * (1 - ssr / ss):.0f} % |")
        P()
    # held-out
    P("### Held-out: the sets fitted on the 11-20 / 11-23 bags (J per bag, deg; the 11-24 rows are held out)")
    P()
    sets = heldout_sets()
    names = usable()
    P("| set | parameters (mrad; IMU deg) | " + " | ".join(names) + " | pooled train |")
    P("|---|---|" + "---|" * (len(names) + 1))
    for lab, p, m in sets:
        cells = []
        for n in names:
            s = stats(n, p, m)
            sb, sw = stats(n, p, m, "bal"), stats(n, p, m, "walk")
            cells.append("—" if s is None else f"{s['J']:.3f}" + (f" (bal {sb['J']:.2f} / walk {sw['J']:.2f})" if n in HELD and sb and sw else ""))
        pt = pooled([n for n in TRAIN if n in names], p, m)
        desc = ", ".join(f"{k} {v * 1e3:+.1f}" for k, v in sorted(p.items()) if abs(v) > 5e-7) or "0"
        if m[0] or m[1]:
            desc += f"; IMU {m[0]:+.2f} / {m[1]:+.2f}"
        P(f"| {lab} | {desc} | " + " | ".join(cells) + (f" | {pt:.3f} |" if pt is not None else " | — |"))
    P()
    txt = "\n".join(L)
    open(os.path.join(OUTD, "report.md"), "w").write(txt + "\n")
    print(txt)
    return 0


# ── figures (the dataviz reference palette, light; bags = categorical slots 1-5 in fixed order + a marker shape each) ──────────────
SURFACE, INK, INK2, MUTED, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#8a8984", "#e4e3df"
SLOTS = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"]
MARKS = ["o", "s", "^", "D", "v", "P", "X", "h"]
SEQ = ["#cde2fb", "#b7d3f6", "#9ec5f4", "#86b6ef", "#6da7ec", "#5598e7", "#3987e5", "#2a78d6", "#256abf", "#1c5cab", "#184f95",
       "#104281", "#0d366b"]


def bag_style(n):
    i = list(BAGS).index(n) - (1 if list(BAGS).index(n) > list(BAGS).index("1124_114112") else 0)
    return SLOTS[i], MARKS[i]


def _axes(ax):
    ax.set_facecolor(SURFACE)
    ax.grid(True, axis="y", color=GRID, lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(MUTED)
    ax.tick_params(colors=INK2, labelsize=9)


def plot1(p, names, path):
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(4, 1, figsize=(10, 11.5), sharex=True, dpi=130, facecolor=SURFACE)
    for ax in axs:
        _axes(ax)
        ax.axvline(0.0, color=MUTED, lw=0.9, ls="--", zorder=1)
        if p == "ankle_pitch_d":
            ax.axvline(-61.0, color=MUTED, lw=0.9, ls=":", zorder=1)
    axs[0].text(0.0, 1.0, " zero", transform=axs[0].get_xaxis_transform(), color=INK2, fontsize=9, va="top")
    if p == "ankle_pitch_d":
        axs[0].text(-61.0, 1.0, " P6", transform=axs[0].get_xaxis_transform(), color=INK2, fontsize=9, va="top")
    for n in names:
        cur = curve1(n, p)
        if not cur:
            continue
        col, mk = bag_style(n)
        x = np.array([c[0] for c in cur]) * 1e3
        lab = n + (" (held out)" if n in HELD else "")
        axs[0].plot(x, [c[1]["J"] for c in cur], color=col, lw=2, marker=mk, ms=4, label=lab)
        xg, jm, xv, _ = argmin1(cur)
        axs[0].plot([xg * 1e3], [jm], marker=mk, ms=10, mfc="none", mec=INK, mew=1.4, zorder=5)
        axs[1].plot(x, [c[1]["Jc"] for c in cur], color=col, lw=2, marker=mk, ms=3.5)
        xg, jm, xv, _ = argmin1(cur, "Jc")
        axs[1].plot([xg * 1e3], [jm], marker=mk, ms=10, mfc="none", mec=INK, mew=1.4, zorder=5)
        axs[2].plot(x, [c[1]["roll"] for c in cur], color=col, lw=2, marker=mk, ms=3.5)
        axs[3].plot(x, [c[1]["pitch"] for c in cur], color=col, lw=2, marker=mk, ms=3.5)
    for ax in axs[2:]:
        ax.axhline(0.0, color=MUTED, lw=0.8)
    axs[0].set_ylabel("J = mean |roll| + |pitch|\ndivergence at 1 s [deg]", color=INK2, fontsize=10)
    axs[1].set_ylabel("J_c: J after the best\nconstant attitude shift\n(an IMU offset) [deg]", color=INK2, fontsize=10)
    axs[2].set_ylabel("mean signed roll\nat 1 s [deg] (+ = sim\nmore right side down)", color=INK2, fontsize=10)
    axs[3].set_ylabel("mean signed pitch\nat 1 s [deg] (+ = sim\nmore forward)", color=INK2, fontsize=10)
    j, part = p.rsplit("_", 1)
    what = "o_L - o_R (left minus right)" if part == "d" else "(o_L + o_R) / 2 (common)"
    axs[3].set_xlabel(f"{p}: {what} [mrad]   (reported = true + offset; the sim follows q - o)", color=INK2, fontsize=10)
    axs[0].legend(frameon=False, fontsize=9, loc="upper left", bbox_to_anchor=(1.0, 1.0))
    fig.suptitle(f"Open-loop quiet-stand divergence vs {p}, every bag (ringed = the bag's minimum)", x=0.07, ha="left", fontsize=12,
                 color=INK, fontweight="bold")
    fig.subplots_adjust(left=0.13, right=0.8, top=0.95, bottom=0.06, hspace=0.1)
    fig.savefig(path, facecolor=SURFACE)
    plt.close(fig)


def plot1_overview(names, path, key="J"):
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2, 5, figsize=(17, 7.2), dpi=120, facecolor=SURFACE, sharey=True)
    for ax, p in zip(axs.T.ravel(), PARAMS):
        _axes(ax)
        ax.axvline(0.0, color=MUTED, lw=0.8, ls="--")
        ax.axhline(1.0, color=MUTED, lw=0.8)
        for n in names:
            cur = curve1(n, p)
            if not cur:
                continue
            col, mk = bag_style(n)
            j0 = stats(n, {})["J"]
            ax.plot([c[0] * 1e3 for c in cur], [c[1][key] / j0 for c in cur], color=col, lw=1.8, marker=mk, ms=2.5,
                    label=n + (" (held out)" if n in HELD else ""))
        ax.set_title(p, color=INK, fontsize=11, loc="left")
        ax.set_xlim(-122 if p in PITCH_D else -62, 62)
    for ax in axs[:, 0]:
        ax.set_ylabel(("J" if key == "J" else "J_c") + " / J at zero offsets", color=INK2, fontsize=10)
    for ax in axs[1, :]:
        ax.set_xlabel("offset [mrad]", color=INK2, fontsize=10)
    axs[0, 0].set_ylim(0.2 if key == "Jc" else 0.4, 2.5)
    h, lab = axs[0, 0].get_legend_handles_labels()
    fig.legend(h, lab, frameon=False, fontsize=10, loc="upper left", bbox_to_anchor=(0.04, 0.94), ncol=5)
    fig.suptitle("All ten parameters, one at a time: quiet-stand " + ("J" if key == "J" else "J_c (after the best constant attitude shift)")
                 + " relative to J at zero offsets (below 1 = closer to the robot)", x=0.04, ha="left", fontsize=12, color=INK, fontweight="bold")
    fig.subplots_adjust(left=0.05, right=0.99, top=0.84, bottom=0.08, hspace=0.3, wspace=0.08)
    fig.savefig(path, facecolor=SURFACE)
    plt.close(fig)


def plot_closure(path):
    """closure.csv per window: L - R and common foot pitch / roll per bag (filled = balance policy before the switch, hollow = walk)"""
    import matplotlib.pyplot as plt
    C = list(csv.DictReader(open(os.path.join(OUTD, "closure.csv"))))
    names = [n for n in BAGS if any(r["bag"] == n for r in C)]
    panels = [("foot pitch L - R [deg]\n(= ankle_pitch_d needed, x 17.45 mrad)", lambda r: float(r["Lp"]) - float(r["Rp"])),
              ("foot roll L - R [deg]", lambda r: float(r["Lr"]) - float(r["Rr"])),
              ("mean foot pitch [deg]\n(IMU p0 or a common pitch zero)", lambda r: (float(r["Lp"]) + float(r["Rp"])) / 2),
              ("mean foot roll [deg]\n(IMU r0 or a common roll zero)", lambda r: (float(r["Lr"]) + float(r["Rr"])) / 2)]
    fig, axs = plt.subplots(1, 4, figsize=(16, 5.2), dpi=120, facecolor=SURFACE)
    rng = np.random.default_rng(0)
    for ax, (lab, f) in zip(axs, panels):
        _axes(ax)
        ax.axhline(0.0, color=MUTED, lw=0.8)
        for i, n in enumerate(names):
            col, mk = bag_style(n)
            for g, fill in (("bal", True), ("walk", False)):
                v = [f(r) for r in C if r["bag"] == n and r["group"] == g]
                x = i + (-0.17 if g == "bal" else 0.17) + rng.uniform(-0.08, 0.08, len(v))
                ax.scatter(x, v, s=16, marker=mk, facecolors=col if fill else "none", edgecolors=col, linewidths=1.0)
            allv = [f(r) for r in C if r["bag"] == n]
            ax.plot([i - 0.35, i + 0.35], [np.mean(allv)] * 2, color=INK, lw=1.6)
        ax.set_xticks(range(len(names)))
        ax.set_xticklabels([n.replace("_", "\n") for n in names], fontsize=8, color=INK2)
        ax.set_title(lab, color=INK, fontsize=10, loc="left")
    fig.suptitle("Kinematic closure in the quiet stands: the robot's own FK of its feet (zero offsets, IMU attitude); flat soles read 0",
                 x=0.03, ha="left", fontsize=12, color=INK, fontweight="bold")
    fig.text(0.03, 0.885, "one dot per quiet window; filled = balance policy before the switch, hollow = walk policy; bar = the bag's mean",
             ha="left", fontsize=10, color=INK2)
    fig.subplots_adjust(left=0.04, right=0.99, top=0.74, bottom=0.12, wspace=0.28)
    fig.savefig(path, facecolor=SURFACE)
    plt.close(fig)


def plot2(px, py, names, path, key="J"):
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    cmap = LinearSegmentedColormap.from_list("seq", SEQ)
    xs = grid(APD_LO, SCAN1_HALF, 0.01) if px == "ankle_pitch_d" else grid(-SCAN1_HALF, SCAN1_HALF, 0.01)
    ys = grid(-SCAN1_HALF, SCAN1_HALF, 0.01)
    panels = names + ["pooled_train"]
    fig, axs = plt.subplots(2, 3, figsize=(16, 9.6), dpi=120, facecolor=SURFACE)
    for ax, n in zip(axs.ravel(), panels):
        Z = surface2(n, px, py, xs, ys, key)
        j0 = pooled(TRAIN, {}) if n == "pooled_train" else stats(n, {})["J"]
        R_ = Z / j0
        im = ax.imshow(R_, origin="lower", cmap=cmap, vmin=0.4, vmax=2.0, aspect="auto",
                       extent=(xs[0] * 1e3 - 5, xs[-1] * 1e3 + 5, ys[0] * 1e3 - 5, ys[-1] * 1e3 + 5))
        b = best2(n, px, py, key)
        ax.plot([b[0] * 1e3], [b[1] * 1e3], marker="o", ms=11, mfc="none", mec=INK, mew=2)
        ax.plot([0], [0], marker="+", ms=12, color=INK, mew=1.6)
        if px == "ankle_pitch_d":
            ax.plot([-61], [0], marker="x", ms=9, color=INK, mew=1.6)
        title = ("pooled 11-20 / 11-23 (train)" if n == "pooled_train" else n + (" (held out)" if n in HELD else ""))
        ax.set_title(f"{title}\nmin {b[2]:.2f} deg at {b[0] * 1e3:+.0f} / {b[1] * 1e3:+.0f} mrad (zero {j0:.2f})", color=INK, fontsize=10,
                     loc="left")
        ax.tick_params(colors=INK2, labelsize=9)
        ax.set_xlabel(f"{px} [mrad]", color=INK2, fontsize=9)
        ax.set_ylabel(f"{py} [mrad]", color=INK2, fontsize=9)
    for ax in axs.ravel()[len(panels):]:
        ax.axis("off")
    cb = fig.colorbar(im, ax=axs.ravel().tolist(), fraction=0.025, pad=0.02)
    cb.set_label(("J" if key == "J" else "J_c") + " / J at zero offsets (quiet stands, 1 s)", color=INK2)
    fig.suptitle(f"Open-loop quiet-stand {'J' if key == 'J' else 'J_c (best constant attitude shift removed)'} over {px} x {py}  (o = minimum, + = zero offsets" + (", x = P6)" if px == "ankle_pitch_d" else ")"),
                 x=0.04, ha="left", fontsize=12, color=INK, fontweight="bold")
    fig.subplots_adjust(left=0.05, right=0.88, top=0.9, bottom=0.07, hspace=0.38, wspace=0.25)
    fig.savefig(path, facecolor=SURFACE)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("cmd", choices=("quiet", "verify", "closure", "scan1", "scan2", "imu", "shiftcheck", "fit", "heldout", "report"))
    ap.add_argument("-j", type=int, default=8)
    ap.add_argument("--params", default="", help="scan1: a comma list of parameters (default all ten)")
    ap.add_argument("--bags", default="", help="quiet: a comma list of bag short names (default all)")
    a = ap.parse_args()
    os.makedirs(OUTD, exist_ok=True)
    return {"quiet": cmd_quiet, "verify": cmd_verify, "closure": cmd_closure, "scan1": cmd_scan1, "scan2": cmd_scan2, "imu": cmd_imu, "shiftcheck": cmd_shiftcheck, "fit": cmd_fit,
            "heldout": cmd_heldout, "report": cmd_report}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
