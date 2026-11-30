#!/usr/bin/env python3
"""straight_drift.py <eval json> [<eval json> ...] [--label a,b,..] -- the straight blocks' lateral drift, robot vs sim, the same leg
odometry on both sides (2026-11-30 night).

Reads tools/plant_fit_cl.py eval / rescore records (o["straight"] per run = {key: [robot, sim]}, key = straight|<block>|fwd/back|left,
m/s, + = left; written since 2026-11-30 night) and prints per straight block the robot and each record's sim, then per run the split of
the straight pair into the part that keeps its sign when the walking direction flips and the part that flips:
    c = (v_fwd + v_back) / 2,     f = (v_fwd - v_back) / 2           (v_fwd / v_back = the mean over the run's forward / backward blocks)
Worked (robot 1130cov): fwd +8, back -128 mm/s -> c = -60, f = +68.
"""
import argparse
import json
import os

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("evals", nargs="+")
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    labels, E = [], []
    for e in a.evals:                       # an eval / rescore record, or a scan record {variant: {"runs": ...}} (one column per variant)
        J = json.load(open(e))
        if "runs" in J:
            E.append(J); labels.append(os.path.basename(e).replace("eval_", "").replace(".json", ""))
        else:
            for nm, v in J.items():
                E.append(v); labels.append(nm)
    if a.label:
        labels = a.label.split(",")
    runs = []
    for e in E:
        for r in e["runs"]:
            if r not in runs:
                runs.append(r)
    print(f"{'run':9s} {'block':14s} {'robot':>7s} " + " ".join(f"{l[:12]:>12s}" for l in labels) + "   (lateral mm/s, + = left; leg odometry both sides)")
    split = {}
    for r in runs:
        keys = []
        for e in E:
            for k in (e["runs"].get(r, {}).get("straight") or {}):
                if k not in keys:
                    keys.append(k)
        keys.sort(key=lambda k: int(k.split("|")[1]))
        for k in keys:
            rob = next(e["runs"][r]["straight"][k][0] for e in E if k in (e["runs"].get(r, {}).get("straight") or {}))
            sims = []
            for e in E:
                v = (e["runs"].get(r, {}).get("straight") or {}).get(k)
                sims.append(None if v is None or v[1] is None else v[1])
            print(f"{r:9s} {k.split('|')[2] + ' #' + k.split('|')[1]:14s} {1e3 * rob:+7.0f} " + " ".join(f"{1e3 * s:+12.0f}" if s is not None else f"{'-':>12s}" for s in sims))
            split.setdefault(r, []).append((k.split("|")[2], rob, sims))
    print(f"\n{'run':9s} {'':6s} {'robot':>7s} " + " ".join(f"{l[:12]:>12s}" for l in labels) + "   (c = (fwd + back) / 2 keeps its sign, f = (fwd - back) / 2 flips)")
    tot = {}
    for r, rows in split.items():
        F = [x for x in rows if x[0] == "fwd"]; B = [x for x in rows if x[0] == "back"]
        if not F or not B:
            continue
        def cf(i):
            vf = np.mean([x[1] if i < 0 else x[2][i] for x in F if (x[1] if i < 0 else x[2][i]) is not None] or [np.nan])
            vb = np.mean([x[1] if i < 0 else x[2][i] for x in B if (x[1] if i < 0 else x[2][i]) is not None] or [np.nan])
            return (vf + vb) / 2, (vf - vb) / 2
        R = cf(-1); S = [cf(i) for i in range(len(E))]
        print(f"{r:9s} {'c':6s} {1e3 * R[0]:+7.0f} " + " ".join(f"{1e3 * s[0]:+12.0f}" for s in S))
        print(f"{'':9s} {'f':6s} {1e3 * R[1]:+7.0f} " + " ".join(f"{1e3 * s[1]:+12.0f}" for s in S))
        tot[r] = (R, S)
    if tot:
        for nm, j in (("c", 0), ("f", 1)):
            err = [np.mean([abs(S[i][j] - R[j]) for R, S in tot.values()]) for i in range(len(E))]
            print(f"{'mean |sim - robot|':16s} {nm} " + " ".join(f"{1e3 * x:12.0f}" for x in err))


if __name__ == "__main__":
    main()
