#!/usr/bin/env python3
"""replay_motor.py [variant ...] -- the MOTOR-MODEL check's analysis (real2sim, 2026-11-25; results/REPLAY_MOTOR_2026-11-25.md).

Every logs/replay/mot_<run>_<variant> dir (tools/replay_motor_runs.sh) against the same run's base replay (fit_<run>_zero = the rig's own
plant, perfect encoders) and against the robot, with the 11-24 check's own functions (tools/replay_fitted.py: the same blocks, baselines
and behaviours). Prints the markdown tables and writes logs/replay/motor/analysis.json.

Per variant V, the pre-registered rules:
  (a) moving-roll rmse (replay_gap: robot 1 Hz LEAN vs the sim's 1 s mean) below base on more than half of the runs
  (b) the 11-24 ranking: b1 right-vy roll cover > uni and > surg1; b2 surg1 <= uni; b3 right-turn rightward drift surg2 <= uni
  (c) lean into the step  L = (mean roll over right-vy blocks - mean roll over left-vy blocks) / 2 > 0  on uni, cover, surg1
      Worked (uni, robot): (+1.40 - (-0.04)) / 2 = +0.72 deg.
  disqualified if the sim falls on >= 2 runs more than base."""
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import replay_fitted as rf  # noqa: E402
import replay_gap as rg  # noqa: E402

SIM = os.path.normpath(os.path.join(HERE, ".."))
OUT = os.path.join(SIM, "logs", "replay", "motor")
MAIN = ["d6", "fr", "frd6"]
CAP = re.compile(r"TAU CAP binding: joints \[([^\]]*)\] \(ticks \[([^\]]*)\]")
f2 = rf.f2


def cap_ticks(d):
    """total TAU CAP binding ticks per joint index over the whole rig.log (2 ms each in the lock-step rig)"""
    tot = {}
    for line in open(os.path.join(d, "rig.log"), errors="replace"):
        m = CAP.search(line)
        if not m: continue
        for j, n in zip(m.group(1).replace(",", " ").split(), m.group(2).replace(",", " ").split()):
            tot[int(j)] = tot.get(int(j), 0) + int(n)
    return tot


def lean_into(beh):
    r, l = rf.blk(beh, "right"), rf.blk(beh, "left")
    if not r or not l: return None
    w = lambda B: float(np.average([b["roll"] for b in B], weights=[b["dur"] for b in B]))
    return 0.5 * (w(r) - w(l))


def one(d, rob):
    g = rg.load(d, 1.0)
    rep, beh = rf.sim_side(d)
    mv = g["moving"]["roll"]
    return {"moving_rmse": mv["rmse"] if mv else None, "moving_bias": mv["bias"] if mv else None,
            "standing": rf.standing_alive(rep, rob["t_end"]), "falls": g["falls"], "beh": beh, "lean": lean_into(beh),
            "fullrate": rf.fullrate_moving_rmse(rep, rob["roll1"])[0], "cap": cap_ticks(d),
            "plant": open(os.path.join(d, "plant.txt")).read().split("\n")[0] if os.path.exists(os.path.join(d, "plant.txt")) else "rig"}


def main():
    names = sys.argv[1:] or sorted({m.group(1) for f in os.listdir(os.path.join(SIM, "logs", "replay"))
                                    for m in [re.match(r"mot_\d+_[a-z0-9]+_(\w+)$", f)] if m}, key=lambda n: (n not in MAIN, n))
    A = {"runs": {}}
    for run, stamp, _ in rf.RUNS:
        rob = rf.robot_side(stamp)
        RA = {"robot": {"beh": rob["beh"], "lean": lean_into(rob["beh"])}, "sim": {}}
        for n in ["base"] + names:
            d = os.path.join(SIM, "logs", "replay", f"fit_{run}_zero" if n == "base" else f"mot_{run}_{n}")
            if os.path.exists(os.path.join(d, "rows.csv")) and os.path.exists(os.path.join(d, "record.json")):
                try:
                    RA["sim"][n] = one(d, rob)
                except StopIteration:                                       # rows.csv never left the balance settle: no walk to compare
                    print(f"[replay_motor] {os.path.basename(d)}: no replay segment (fell or failed before the switch) -- left out", file=sys.stderr)
        A["runs"][run] = RA
    os.makedirs(OUT, exist_ok=True)
    json.dump(A, open(os.path.join(OUT, "analysis.json"), "w"), indent=1, default=float)
    R = A["runs"]; runs = list(R)
    first = lambda B: B[0] if B else None
    def rv(S, ph, key):
        b = S and first(rf.blk(S["beh"], ph))
        return (b[key] if key != "right" else -b["left"]) if b else None
    print("### Verdict table\n")
    print("| variant | (a) moving roll below base | falls (base) | b1 cover worst | b2 surg <= uni | b3 turnR surg <= uni | (c) lean into step uni / cover / surg1 | PASS | median moving-roll rmse |")
    print("|" + "---|" * 9)
    rob_lean = [R[r]["robot"]["lean"] for r in ("1124_uni", "1124_cover", "1124_surg1")]
    print(f"| robot | — | — | yes | yes | yes | {' / '.join(f2(x) for x in rob_lean)} | — | — |")
    V = {}
    for n in ["base"] + names:
        wins = N = 0; falls = fb = 0
        for r in runs:
            S = R[r]["sim"]
            if n not in S or "base" not in S: continue
            falls += S[n]["falls"] > 0; fb += S["base"]["falls"] > 0
            if S[n]["moving_rmse"] is None or S["base"]["moving_rmse"] is None: continue
            N += 1; wins += S[n]["moving_rmse"] < S["base"]["moving_rmse"]
        g = lambda r: R[r]["sim"].get(n)
        u, c, s1 = rv(g("1124_uni"), "right", "roll"), rv(g("1124_cover"), "right", "roll"), rv(g("1124_surg1"), "right", "roll")
        tu, ts = rv(g("1124_uni"), "turnR", "right"), rv(g("1124_surg2"), "turnR", "right")
        ok = None not in (u, c, s1, tu, ts)
        b1, b2, b3 = ok and c > u and c > s1, ok and s1 <= u, ok and ts <= tu
        leans = [g(r)["lean"] if g(r) else None for r in ("1124_uni", "1124_cover", "1124_surg1")]
        cc = all(x is not None and x > 0 for x in leans)
        a = N > 0 and wins > N / 2
        med = [R[r]["sim"][n]["moving_rmse"] for r in runs if n in R[r]["sim"] and R[r]["sim"][n]["moving_rmse"] is not None]
        dq = falls - fb >= 2
        V[n] = {"a": a, "wins": wins, "N": N, "b": bool(b1 and b2 and b3), "c": cc, "pass": bool(a and b1 and b2 and b3 and cc and not dq), "dq": dq}
        yn = lambda x: "yes" if x else "no"
        print(f"| {'**' + n + '**' if n in MAIN else n} | {'(baseline)' if n == 'base' else f'{wins} / {N}'} | {falls} ({fb}) | {yn(b1)} | {yn(b2)} | {yn(b3)} | "
              f"{' / '.join(f2(x) for x in leans)} | {'—' if n == 'base' else ('DISQUALIFIED' if dq else yn(V[n]['pass']))} | {np.median(med):.2f} |" if med else f"| {n} | no data |")
    A["verdict"] = V
    json.dump(A, open(os.path.join(OUT, "analysis.json"), "w"), indent=1, default=float)
    print("\n### Per run: moving-roll rmse (deg), falls in brackets\n")
    print("| run | " + " | ".join(["base"] + names) + " |"); print("|" + "---|" * (2 + len(names)))
    for r in runs:
        S = R[r]["sim"]
        print(f"| {r} | " + " | ".join((f"{S[n]['moving_rmse']:.2f}" if S[n]["moving_rmse"] is not None else "—") + (f" [{S[n]['falls']}]" if S[n]["falls"] else "") if n in S else "—" for n in ["base"] + names) + " |")
    for title, ph, key, unit in (("right-vy roll", "right", "roll", "deg"), ("left-vy roll", "left", "roll", "deg"), ("right-turn rightward drift", "turnR", "right", "m/s"),
                                 ("left-turn rightward drift", "turnL", "right", "m/s"), ("forward heading change", "fwd", "dyaw", "deg")):
        print(f"\n### {title} ({unit}; first block of the run)\n")
        print("| run | robot | " + " | ".join(["base"] + names) + " |"); print("|" + "---|" * (3 + len(names)))
        for r in runs:
            if rv(R[r]["robot"], ph, key) is None: continue
            p = 3 if unit == "m/s" else 2
            print(f"| {r} | {f2(rv(R[r]['robot'], ph, key), p)} | " + " | ".join(f2(rv(R[r]["sim"].get(n), ph, key), p) for n in ["base"] + names) + " |")
    print("\n### TAU CAP binding in the sim, whole replay, s (ticks x 2 ms): L hip roll / R hip roll / ankle rolls\n")
    print("| run | " + " | ".join(["base"] + names) + " |"); print("|" + "---|" * (2 + len(names)))
    for r in runs:
        S = R[r]["sim"]
        cell = lambda n: "—" if n not in S else " / ".join(f"{0.002 * sum(S[n]['cap'].get(j, 0) for j in J):.2f}" for J in ((2,), (8,), (5, 11)))
        print(f"| {r} | " + " | ".join(cell(n) for n in ["base"] + names) + " |")


if __name__ == "__main__":
    main()
