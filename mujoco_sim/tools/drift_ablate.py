#!/usr/bin/env python3
"""drift_ablate.py make|table -- which ingredient of a fitted plant makes every walk policy drift sideways (2026-11-30).

  python3 tools/drift_ablate.py make results/plant_fit_cl_n3best.json logs/drift_abl_1130      # the variant vectors (one ingredient each)
  bash tools/exam.sh --exam 4 --plant logs/drift_abl_1130/<v>.json --no-pushes --no-homing --no-milestone --parallel 2 \\
       --first-instance 21 --tag dabl s6_seed_cover s6_t44                                     # EXAM_RESULTS_MD=0 in the env
  python3 tools/drift_ablate.py table logs/exam/dabl_*                                         # drift per variant and policy
  python3 tools/drift_ablate.py cand results/plant_fit_cl_n3best.json logs/drift_abl_1130 half all=0.5   # a candidate: one-sided part x 0.5

The measurement is the exam's own (tools/exam_score.py e4_drift): the n-weighted mean body-frame sideways velocity (sim truth) over the
ladder's vx +0.30 rung (2.5 s steady window) and the 10 s walk at 0.30 (8.5 s), + = left. Handover (Test 0) runs before the ladder as in the
exam, so with the unchanged plant the ladder repeats the full exam's ladder; pushes and homing are skipped (they run after it).

Mirror symmetry of an encoder offset pair (reported = true + offset, the PD closes on the reading). The H1-2 legs share their joint axes:
pitch joints (hip pitch, knee, ankle pitch) turn about +y on both legs, roll / yaw joints about +x / +z on both legs. Reflecting the robot in
its sagittal plane (y -> -y) keeps a pitch angle and flips a roll / yaw angle, so the part of a pair that biases the robot to ONE side is
    pitch:      a = (L - R) / 2       (the legs differ)          symmetric part  s = (L + R) / 2
    roll, yaw:  a = (L + R) / 2       (both turned the same way) symmetric part  s = (L - R) / 2
Worked (n3best hip yaw L +0.0433, R +0.0129): a = +0.0281 rad = both legs 1.6 deg the same way, s = +0.0152. "Removing a pair's gap" here
= setting its a to 0 and keeping s. The literal "both = the L-R mean" equals that only for the pitch joints (variant encmean keeps it for
comparison: for roll / yaw it removes s and KEEPS a).
"""
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

LEG = ["hy", "hp", "hr", "kn", "ap", "ar"]
PITCH = {"hp", "kn", "ap"}


def split(p, j):
    """-> (a, s): the one-sided and the mirror-symmetric part of joint pair j"""
    L, R = p[f"enc_{j}_l"], p[f"enc_{j}_r"]
    return ((L - R) / 2, (L + R) / 2) if j in PITCH else ((L + R) / 2, (L - R) / 2)


def join(j, a, s):
    """(a, s) -> (L, R)"""
    return (s + a, s - a) if j in PITCH else (s + a, a - s)


def no_gap(p, joints):
    q = dict(p)
    for j in joints:
        _, s = split(p, j)
        q[f"enc_{j}_l"], q[f"enc_{j}_r"] = join(j, 0.0, s)
    return q


def only_gap(p, joints):
    """the one-sided part of the pairs kept, their symmetric part removed"""
    q = dict(p)
    for j in joints:
        a, _ = split(p, j)
        q[f"enc_{j}_l"], q[f"enc_{j}_r"] = join(j, a, 0.0)
    return q


def scale_gap(p, scales):
    """{pair: s}: each named pair's one-sided part a multiplied by s (its symmetric part kept); "all" = every pair"""
    q = dict(p)
    for j in LEG:
        s_ = scales.get(j, scales.get("all"))
        if s_ is None:
            continue
        a, s = split(p, j)
        q[f"enc_{j}_l"], q[f"enc_{j}_r"] = join(j, a * s_, s)
    return q


def cand(base, out, name, spec):
    """a candidate value: spec = 'all=0.5' or 'ap=0.5,ar=0' (the one-sided part of those pairs scaled)"""
    J = json.load(open(base))
    p = dict(J.get("params", J))
    sc = {k: float(v) for k, v in (it.split("=") for it in spec.split(","))}
    os.makedirs(out, exist_ok=True)
    json.dump({"params": scale_gap(p, sc), "note": f"drift candidate 2026-11-30: one-sided encoder part x {spec} of {os.path.basename(base)}"},
              open(os.path.join(out, f"{name}.json"), "w"), indent=1)
    print(f"{name}: {spec} -> {os.path.join(out, name + '.json')}")


def make(base, out):
    import plant_fit_cl as F
    J = json.load(open(base))
    p = dict(J.get("params", J))
    assert set(F.STOCK) <= set(p) | set(F.HIPF), f"{base}: keys missing {sorted(set(F.STOCK) - set(p))}"   # load_params fills gaps from V1MOT
    stock = {**F.STOCK, **{k: F.STOCK["fric_hip"] for k in F.HIPF}}
    encs = {k: p[k] for k in F.ENC}
    V = {
        "enc0": {**p, **{k: 0.0 for k in F.ENC}},
        "encsym": no_gap(p, LEG),
        "encmean": {**p, **{f"enc_{j}_{s}": (p[f"enc_{j}_l"] + p[f"enc_{j}_r"]) / 2 for j in LEG for s in "lr"}},
        **{f"gap_{j}": no_gap(p, [j]) for j in LEG},
        "lr1": {**p, "lr_ratio": 1.0},
        "comy0": {**p, "com_y": 0.0},
        "imur0": {**p, "imu_roll": 0.0},
        "noasym": {**p, "lr_ratio": 1.0, "com_y": 0.0, "imu_roll": 0.0},
        "stockenc": {**stock, **encs},
        "stockgap": only_gap({**stock, **encs}, LEG),
    }
    os.makedirs(out, exist_ok=True)
    for name, q in V.items():
        json.dump({"params": q, "note": f"drift ablation 2026-11-30: {name} of {os.path.basename(base)}"}, open(os.path.join(out, f"{name}.json"), "w"), indent=1)
    print(f"{len(V)} variants -> {out}")
    print("pair   L        R        one-sided a   symmetric s")
    for j in LEG:
        a, s = split(p, j)
        print(f"{j}   {p[f'enc_{j}_l']:+.4f}  {p[f'enc_{j}_r']:+.4f}   {a:+.4f}        {s:+.4f}")


def table(dirs):
    import exam_score as es
    rows = []
    for d in dirs:
        fails = open(os.path.join(d, "failed.txt")).read().split("\n") if os.path.exists(os.path.join(d, "failed.txt")) else []
        for f in sorted(glob.glob(os.path.join(d, "exam_*.json"))):
            R = json.load(open(f))
            pol = os.path.basename(f)[5:-5]
            L = R.get("ladders") or {}
            v, det = es.e4_drift(L)
            seg = {s.get("name"): s for s in L.get("segments") or []}
            g = lambda n, i: seg[n]["v_true"][i] if n in seg and seg[n].get("v_true") and not seg[n].get("fell") else float("nan")
            ab = {}   # Test 7's clean references (B = 2.5 s from a stand): forward x 3 at 0.30, left / right at 0.20
            for s in (R.get("ab") or {}).get("segments") or []:
                n = s.get("name", "")
                if n.startswith("ab:r") and n.endswith(":B") and s.get("v_true") and not s.get("fell"):
                    ab.setdefault("fwd" if "rfwd" in n else n[4:-2], []).append(s["v_true"][1])
            plant = ((R.get("meta") or {}).get("plant") or {}).get("name", "stock")
            bad = [x for x in fails if x.startswith(pol + " ")]
            rows.append((plant, pol, det.get("vy_signed_mm_s") if det else None, 1000 * g("vx+0.30", 1), 1000 * g("walk_pre", 1),
                         1000 * g("vy+0.10", 1), 1000 * g("vy-0.10", 1), g("wz+0.15", 2), g("wz-0.15", 2),
                         [round(1000 * x, 1) for x in ab.get("fwd", [])], bad, [round(1000 * x) for x in ab.get("left", []) + ab.get("right", [])]))
    print("plant | policy | drift mm/s (+ = left) | rung vy | walk vy | vy+0.10 -> | vy-0.10 -> | wz+0.15 -> | wz-0.15 -> | Test 7 fwd refs vy | Test 7 left / right 0.20 | checks")
    for r in rows:
        print(f"{r[0]} | {r[1]} | {r[2]} | {r[3]:+.1f} | {r[4]:+.1f} | {r[5]:+.1f} | {r[6]:+.1f} | {r[7]:+.3f} | {r[8]:+.3f} | {r[9]} | {r[11]} | {'; '.join(r[10]) or 'ok'}")


if __name__ == "__main__":
    if sys.argv[1:2] == ["make"]:
        make(sys.argv[2], sys.argv[3])
    elif sys.argv[1:2] == ["table"]:
        table(sys.argv[2:])
    elif sys.argv[1:2] == ["cand"]:
        cand(*sys.argv[2:6])
    else:
        sys.exit(__doc__)
