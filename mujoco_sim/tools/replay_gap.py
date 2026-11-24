#!/usr/bin/env python3
"""replay_gap.py <logs/replay/<tag>> [<tag2> ...] [--json out.json] -- the sim2real GAP of a replay (real2sim phase 1, 2026-11-24).

Compares what the ROBOT did (the 1 Hz LEAN samples of its MovementModule log, in replay_plan.json) with what the SIM did under the same
policy and the same command timeline (tools/replay_run.sh: rows.csv, 10 Hz signed roll / pitch). Both in the robot's signs: roll + =
right side down, pitch + = forward (deg). Time 0 = the policy switch (robot: the POLICY SWITCH line; sim: the first replay segment).

Each side is read RELATIVE TO ITS OWN BALANCE STAND before the switch (robot: the balance policy's mean LEAN, ~+1 deg of roll = the
IMU's own level on this robot; sim: the rig's MovementModule LEAN lines before its switch; the median on both sides), so a mounting
offset of the IMU does not count as a gap. Caveat: a real lean of the balance policy on the robot is hidden by this too.
Per phase (stand = zero command; fwd / back / left / right / turnL / turnR = the command's dominant axis, from 1 s after the command
starts) the mean roll and pitch of both sides and the gap sim - robot; over the whole run the per-sample error
    rmse = sqrt(mean((sim(t_i) - robot(t_i))^2))   with sim(t_i) = the sim's mean over the second before the robot's sample
and Pearson r (scale-blind: it only says whether the two move together). Worked: robot walking roll +0.20, sim +0.05 -> gap -0.15 deg.
Several replay dirs of the same robot run (e.g. enc zero / P6 / P7) print side by side: the offset pattern with the smallest rmse is
the best explanation of that robot run among them -- the quantity the plant fit minimises.
Importable (2026-11-24): load(d, skip_s) -> the gap dict of one replay dir, report(R) -> these tables; tools/replay_fit.py uses both."""
import argparse, csv, json, math, os, re, sys

mean = lambda v: sum(v) / len(v) if v else float("nan")
LEAN = re.compile(r"\] LEAN pitch ([+-][\d.]+) deg \(\w+\)\s+roll ([+-][\d.]+) deg")


def phase(vx, vy, wz):
    if not (vx or vy or wz): return "stand"
    ax = max((abs(vx), "x"), (abs(vy), "y"), (abs(wz) * 0.5, "z"))[1]   # wz in rad/s weighs half a m/s
    return {"x": "fwd" if vx > 0 else "back", "y": "left" if vy > 0 else "right", "z": "turnL" if wz > 0 else "turnR"}[ax]


def load(d, skip_s=1.0):
    """one replay dir -> the gap dict (phases, all / moving / standing stats, balance baselines): the logic, importable (replay_fit.py)"""
    plan = json.load(open(os.path.join(d, "replay_plan.json")))
    rows = list(csv.DictReader(open(os.path.join(d, "rows.csv"))))
    rec = json.load(open(os.path.join(d, "record.json")))
    i0 = next(i for i, r in enumerate(rows) if r["seg"] != "bal_settle")          # the first replay segment = the switch
    t0 = float(rows[i0]["t"])
    # the balance baseline, the SAME instrument and statistic on both sides: the median of MovementModule's 1 Hz LEAN lines under the
    # balance policy before the POLICY SWITCH (robot: the tab log, via replay_plan.py; sim: the rig's own MovementModule in rig.log)
    bl = []
    for line in open(os.path.join(d, "rig.log"), errors="replace"):
        if "POLICY SWITCH:" in line: break
        m = LEAN.search(line)
        if m: bl.append((float(m.group(2)), float(m.group(1))))
    med = lambda v: sorted(v)[len(v) // 2]
    sb = (med([b[0] for b in bl]), med([b[1] for b in bl])) if bl else (0.0, 0.0)
    rb = (plan["balance_lean"]["roll_med"], plan["balance_lean"]["pitch_med"])
    sim = [(float(r["t"]) - t0, float(r["roll"]) - sb[0], float(r["pitch"]) - sb[1], float(r["ovy"]), float(r["owz"])) for r in rows[i0:]
           if r["roll"] != "nan"]
    rob = [(t, ro - rb[0], pi - rb[1]) for t, pi, ro in plan["lean"]]
    segs = plan["segments"]
    def ph_at(t):
        for s in segs:
            if s["t0"] <= t < s["t0"] + s["dur"]:
                return phase(s["vx"], s["vy"], s["wz"]), t - s["t0"]
        return None, 0.0
    # group consecutive commands of one phase (a click ramp vx 0.05 -> 0.20 is one "fwd" block): time since the block began
    blocks, cur = [], None
    for s in segs:
        p = phase(s["vx"], s["vy"], s["wz"])
        if cur and cur[0] == p: cur[2] = s["t0"] + s["dur"]
        else: cur = [p, s["t0"], s["t0"] + s["dur"]]; blocks.append(cur)
    def blk(t):
        for p, b0, b1 in blocks:
            if b0 <= t < b1: return p, t - b0
        return None, 0.0
    per = {}
    for side, data in (("robot", rob), ("sim", sim)):
        for row in data:
            p, dt = blk(row[0])
            if p is None or dt < skip_s: continue
            per.setdefault(p, {}).setdefault(side, []).append(row)
    out = {"tag": os.path.basename(os.path.normpath(d)), "walk": plan["walk"], "enc": open(os.path.join(d, "enc_label.txt" if os.path.exists(os.path.join(d, "enc_label.txt")) else "enc.txt")).read().strip()[:40],
           "falls": len(rec.get("falls") or []), "balance": {"robot": rb, "sim": [round(sb[0], 3), round(sb[1], 3)]}, "phases": {}}
    for p, sd in per.items():
        r_, s_ = sd.get("robot") or [], sd.get("sim") or []
        out["phases"][p] = {"n_robot": len(r_), "n_sim": len(s_),
                            "roll": [round(mean([x[1] for x in r_]), 3), round(mean([x[1] for x in s_]), 3)],
                            "pitch": [round(mean([x[2] for x in r_]), 3), round(mean([x[2] for x in s_]), 3)]}
    # per robot sample: the sim's mean over the second before it
    pairs = []
    j = 0
    for t, ro, pi in rob:
        w = [x for x in sim if t - 1.0 < x[0] <= t]
        if w: pairs.append((t, ro, pi, mean([x[1] for x in w]), mean([x[2] for x in w]), blk(t)[0]))
    def stats(ix, sel=lambda q: True):
        P = [q for q in pairs if sel(q)]
        if len(P) < 3: return None
        x, y = [q[ix] for q in P], [q[ix + 2] for q in P]
        mx, my = mean(x), mean(y)
        sx, sy = math.sqrt(mean([(v - mx) ** 2 for v in x])), math.sqrt(mean([(v - my) ** 2 for v in y]))
        r = mean([(u - mx) * (v - my) for u, v in zip(x, y)]) / (sx * sy) if sx > 0 and sy > 0 else float("nan")
        return {"n": len(P), "rmse": round(math.sqrt(mean([(v - u) ** 2 for u, v in zip(x, y)])), 3), "bias": round(my - mx, 3), "r": round(r, 3)}
    mv = lambda q: q[5] not in (None, "stand")
    out["all"] = {"roll": stats(1), "pitch": stats(2)}
    out["moving"] = {"roll": stats(1, mv), "pitch": stats(2, mv)}
    out["standing"] = {"roll": stats(1, lambda q: q[5] == "stand"), "pitch": stats(2, lambda q: q[5] == "stand")}
    return out


g = lambda x, p=2: "—" if x is None or x != x else f"{x:+.{p}f}"


def report(R):
    """the CLI's markdown tables for the gap dicts of one robot run's replay dirs (side by side)"""
    print(f"## replay gap: {R[0]['walk']} -- robot vs sim, deg, each relative to its own balance stand (robot balance roll {R[0]['balance']['robot'][0]:+.2f}, "
          f"pitch {R[0]['balance']['robot'][1]:+.2f}; sim balance " + ", ".join(f"[{r['enc'][:10]}] {r['balance']['sim'][0]:+.2f} / {r['balance']['sim'][1]:+.2f}" for r in R) + ")\n")
    ORDER = ["stand", "fwd", "back", "left", "right", "turnL", "turnR"]
    print("| phase | robot n s | robot roll / pitch | " + " | ".join(f"sim [{r['enc'][:14]}] roll / pitch (gap roll)" for r in R) + " |")
    print("|" + "---|" * (3 + len(R)))
    for p in ORDER:
        if p not in R[0]["phases"]: continue
        b = R[0]["phases"][p]
        cells = []
        for r in R:
            q = r["phases"].get(p)
            cells.append("—" if not q else f"{g(q['roll'][1])} / {g(q['pitch'][1])} ({g(q['roll'][1] - q['roll'][0])})")
        print(f"| {p} | {b['n_robot']} | {g(b['roll'][0])} / {g(b['pitch'][0])} | " + " | ".join(cells) + " |")
    print("\n| whole run, per robot sample | " + " | ".join(f"[{r['enc'][:14]}]" for r in R) + " |")
    print("|" + "---|" * (1 + len(R)))
    for scope in ("all", "moving", "standing"):
        for ax in ("roll", "pitch"):
            cells = []
            for r in R:
                s = r[scope][ax]
                cells.append("—" if not s else f"rmse {s['rmse']:.2f} · bias {g(s['bias'])} · r {g(s['r'])} (n {s['n']})")
            print(f"| {scope} {ax} | " + " | ".join(cells) + " |")
    print("\nfalls in the sim: " + ", ".join(f"{r['tag']} {r['falls']}" for r in R))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("dirs", nargs="+"); ap.add_argument("--json", default=""); ap.add_argument("--skip-s", type=float, default=1.0)
    a = ap.parse_args()
    R = [load(d, a.skip_s) for d in a.dirs]
    report(R)
    if a.json:
        json.dump(R, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
