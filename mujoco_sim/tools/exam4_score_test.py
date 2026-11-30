#!/usr/bin/env python3
"""exam4_score_test.py -- offline tests of tools/exam_score.py score_e4 (Exam #4, EXAM2_SPEC section 18) on SYNTHETIC records: no rig,
no stored record needed. Run: python3 tools/exam4_score_test.py  (exit 0 = every check passes).

1. the table: the new rows total N = 21.5, the base scale (100 - N) / 100 = 0.785, the eight quality totals sum to 100 and equal the sum of
   the row weights per quality of a scored record; score = the sum of the parts
2. the base rows = 0.785 x their Exam #2 v4 weight (score_v4 on the rev-3 ladder), the same ramp value s, pts = w x s; Exam #3's
   zero-weight rows are absent; the ladder-top stops row sits in "between"
3. a missing item scores 0, is named in e4.missing and makes the record incomplete ("rows")
4. the completeness checks fire: a Test 7 stop absent without a fall (stops), another Test 7 table (ab_table), an extra ladder rung
   (ladder), the plant world without / with wrong offsets and a stock record with offsets (plant_offsets); and do NOT fire on a stop
   that was never reached because its Test 7 item fell (scored as the worst value instead)
5. the worked numbers of section 18: the stance error against the policy's own clean stand, the drift, the upright lean rows, the
   forward reference = the median of its three runs, a Test 7 hard fail = a fall (ab_no_falls), the stands' roll from upright (rev 4) and a
   fallen stand = the worst; version 11 / e4 rev 4"""
import copy
import importlib.util
import json
import os
import sys

TOOLS = os.path.dirname(os.path.abspath(__file__))
_sp = importlib.util.spec_from_file_location("exam_score", os.environ.get("EXAM_SCORE_PY") or os.path.join(TOOLS, "exam_score.py"))
E = importlib.util.module_from_spec(_sp); _sp.loader.exec_module(E)
FAILS = []


def ok(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        FAILS.append(what)


def seg(name, cmd, dur, **kw):
    s = {"name": name, "cmd": list(cmd), "dur": dur, "n_steady": 125, "lifts": [0, 0], "lift_t": [], "tilt_mean": 1.5, "tilt_max": 3.0,
         "rate_rms": 0.05, "z_mean": 0.99, "z_min": 0.97, "z_run_min": 0.98, "self_contact": {"dur_s": 0.0, "hits": 0, "peak_N": 0.0, "pair": None}}
    s.update(kw)
    return s


BASE27 = [0.0433, 0.0195, 0.0219, -0.0457, -0.0348, -0.0140, 0.0129, 0.0094, -0.0298, -0.0244, 0.0494, 0.0513] + [0.0] * 15


def synth(plant=True):
    """a complete Exam #4 record on the rev-3 ladder: every rung walks at 0.9 x its command, a lean block on every rung, 6 stops + the 120 s
    stand, Test 7's table with every B measured, the plant's offsets in effect (plant=True) or the stock world"""
    tops = E.ladder_tops(3)
    stand = seg("stand", (0, 0, 0), 60.0, n_steady=2925, lifts=[1, 1], v_true=[0.0, 0.0, 0.0], v_true_std=[0.01, 0.015, 0.01], drift_xy=0.01,
                yaw_change_deg=0.5, lean={"roll_mean": 2.0, "pitch_mean": -1.0, "roll_abs": 2.0}, sep_mean=0.2272, stagger_mean=-0.010)
    L = [seg("bal_settle", (0, 0, 0), 5.0), stand]
    for ax, i in (("vx", 0), ("vy", 1), ("wz", 2)):
        for sg in (1, -1):
            for c in E.ladder_commands(ax, 0.0, tops):
                if (c > 0) != (sg > 0):
                    continue
                cmd = [0.0, 0.0, 0.0]; cmd[i] = c
                L.append(seg(f"{ax}{c:+.2f}", cmd, 4.0, v_true=[0.9 * v for v in cmd], lifts=[4, 4], lift_t=[0.3, 0.8, 1.3, 1.8],
                             lean={"roll_dev": 2.0 if ax == "vy" else 1.5, "pitch_dev": 1.2, "roll_mean": 0.0, "pitch_mean": -1.0,
                                   "roll_abs": 0.9 if ax == "vy" else 0.6, "pitch_abs": 1.1}))
            L.append(seg("stop", (0, 0, 0), 4.0, lifts=[1, 1], lift_t=[0.4, 0.9, 4.5], sep_end=0.2672, stag_end=-0.039, stop={"settle_s": 1.0, "steps": 2,
                         "resid_m": 0.01, "overshoot_m": 0.1, "overshoot_deg": 3.0}))
    L.append(seg("walk_pre", (0.3, 0, 0), 10.0, n_steady=425, v_true=[0.28, -0.0124, 0.0], lifts=[10, 10]))
    L.append(seg("walk_stand", (0, 0, 0), 120.0, n_steady=5925, lifts=[2, 2], lift_t=[0.5, 1.0, 30.0, 60.0], v_true=[0, 0, 0], v_true_std=[0.01, 0.02, 0.01],
                 lean={"roll_mean": 1.0, "roll_abs": 1.1}))
    for s in L:   # vx +0.30: the drift's worked example
        if s["name"] == "vx+0.30": s["v_true"] = [0.27, -0.0021, 0.0]
    rows = {"cols": ["t", "seg", "sep", "stag"], "rows": [[200.0 + 0.2 * k, "walk_stand", 0.31, 0.01] for k in range(30)]}
    lad = {"kind": "ladders", "result": "DONE", "segments": L, "falls": [], "rows": rows}
    if plant:
        lad["enc_base"] = list(BASE27)
        eo = [b + (0.004 if j in (2, 4, 5, 8, 10, 11) else 0.0) for j, b in enumerate(BASE27[:13])]   # flex / play on the load-carrying joints
        stand["plant_enc"] = {"n": 3000, "eo_n": 3000, "obs_minus_true": [v + 0.0002 for v in eo], "eo_mean": eo}
    A = [seg("bal_settle", (0, 0, 0), 5.0), seg("switch", (0, 0, 0), 0.0)]

    def B(cmd, lat, roll, along, yaw):
        return seg("B", cmd, 2.5, ab={"lat_max_m": lat, "lat_end_m": lat / 2, "along_m": along, "yaw_change_deg": yaw, "roll_peak_deg": roll})
    refs = {r: c for r, c, _s in E.E4_AB_REFS}
    lat = {"rfwd": 0.025, "rfwd2": 0.10, "rfwd3": 0.02}   # the forward reference's three runs: median 0.025 m
    for r, c, st_ in E.E4_AB_REFS:
        A += [seg(f"ab:{r}:reset", (0, 0, 0), st_ or 4.0), seg(f"ab:{r}:stand", (0, 0, 0), 4.0), seg(f"ab:{r}:hold", (0, 0, 0), 4.0)]
        A.append(dict(B(c, lat.get(r, 0.025), 1.0, 0.50, 1.0), name=f"ab:{r}:B"))
    for p, a, r in E.E4_AB_PAIRS:
        A += [seg(f"ab:{p}:reset", (0, 0, 0), 4.0), seg(f"ab:{p}:A", a, 4.0),
              seg(f"ab:{p}:stop", (0, 0, 0), 4.0, lift_t=[0.5, 1.0, 1.5], sep_end=0.30, stag_end=0.02)]
        A.append(dict(B(refs[r], 0.06, 2.5, 0.45, 4.0), name=f"ab:{p}:B"))
    ab = {"kind": "ab", "result": "DONE", "segments": A, "falls": [], "timing": dict(E.E4_AB_TIMING),
          "refs": [dict({"id": r, "B": list(c)}, **({"settle": st_} if st_ is not None else {})) for r, c, st_ in E.E4_AB_REFS], "pairs": [{"id": p, "A": list(a), "ref": r, "B": list(refs[r])} for p, a, r in E.E4_AB_PAIRS]}
    return {"handover": [], "ladders": lad, "pushes": None, "homing": [], "ab": ab, "plant": {"name": "n3best", "file": "x", "md5": "y"} if plant else None}


def score(r):
    return E.score_e4(r["handover"], r["ladders"], r["pushes"], r["homing"], ab=r["ab"], plant=r["plant"])


def row(sc, key):
    return next((m for m in sc["metrics"] if m["key"] == key), None)


def main():
    # 1. the table
    ok(abs(E.E4_NEW_POINTS - 21.5) < 1e-9 and abs(E.E4_BASE_SCALE - 0.785) < 1e-9, f"N = {E.E4_NEW_POINTS}, base scale {E.E4_BASE_SCALE}")
    ok(abs(sum(E.E4_QUALITIES.values()) - 100.0) < 1e-6, f"the quality totals sum to 100: {E.E4_QUALITIES}")
    want = {"survival": 7.85, "stability": 25.91, "tracking": 15.7, "gait": 15.85, "energy": 7.85, "pushes": 7.85, "homing": 7.85, "between": 11.14}
    ok(all(abs(E.E4_QUALITIES[q] - v) < 1e-6 for q, v in want.items()) and set(E.E4_QUALITIES) == set(want), f"the eight totals of the rev-4 table: {want}")
    r = synth()
    sc = score(r)
    ok(sc["version"] == 11 and sc["exam"] == 4 and sc["e4"]["rev"] == 4, f"version {sc['version']}, exam {sc['exam']}, e4.rev {sc['e4']['rev']}")
    for q, tot in E.E4_QUALITIES.items():
        wq = sum(m["w"] for m in sc["metrics"] if m["quality"] == q)
        ok(abs(wq - tot) < 1e-3, f"quality {q}: the row weights sum to {wq:.4f} = {tot}")
        ok(sc["parts"][q] <= tot + 1e-6, f"quality {q}: part {sc['parts'][q]} <= {tot}")
    ok(abs(sc["score"] - round(sum(sc["parts"].values()), 1)) < 1e-9, f"score {sc['score']} = the sum of the parts")
    ok(sc["complete"] and not sc["incomplete"], f"the complete synthetic record is complete ({sc['incomplete']})")
    # 2. the base rows = 0.80 x v4
    v4 = E.score_v4(r["handover"], r["ladders"], r["pushes"], r["homing"], tops=E.ladder_tops(3))
    v4r = {m["key"]: m for m in v4["metrics"]}
    base = [m for m in sc["metrics"] if "w_v4" in m]
    ok(len(base) == len(v4r) - len(E.E4_DROP), f"{len(base)} base rows = the {len(v4r)} v4 rows minus the {len(E.E4_DROP)} zero-weight rows")
    ok(all(k not in {m['key'] for m in sc['metrics']} for k in E.E4_DROP), f"Exam #3's zero-weight rows absent: {E.E4_DROP}")
    bad = [m["key"] for m in base if abs(m["w"] - round(0.785 * v4r[m["key"]]["w"], 4)) > 1e-9 or m["w_v4"] != v4r[m["key"]]["w"] or m["s"] != v4r[m["key"]]["s"]
           or abs(m["pts"] - round(m["w"] * m["s"], 3)) > 1e-9]
    ok(not bad, f"every base row: w = 0.785 x its v4 weight, the same s, pts = w x s ({bad or 'all'})")
    ok(abs(sum(m["w"] for m in base) - 78.5) < 1e-3, f"the base weights sum to {sum(m['w'] for m in base):.4f} = 78.5")
    ok(abs(sum(m["pts"] for m in base) - 0.785 * sum(m["pts"] for m in v4["metrics"])) < 0.01, "the base points = 0.785 x the v4 points")
    ok(row(sc, "stops")["quality"] == "between" and abs(row(sc, "stops")["w"] - 3.14) < 1e-9, "the ladder-top stops row: 3.14 points in 'between'")
    sr_ = row(sc, "stand_roll_deg")
    ok(sr_["value"] == 1.55 and sr_["quality"] == "stability" and sr_["w"] == 1.5 and abs(sr_["pts"] - round(1.5 * (3.0 - 1.55) / 2.5, 3)) < 1e-9,
       f"stand roll from upright: (2.0 + 1.1) / 2 = 1.55 deg -> 1.5 x (3.0 - 1.55) / 2.5 = {sr_['pts']} points")
    r6 = synth(); r6["ladders"]["segments"][-1]["fell"] = True
    ok(row(score(r6), "stand_roll_deg")["value"] == (2.0 + E.E4_FALL["dev_deg"]) / 2, "a 120 s stand that fell -> its roll counts as the worst (30 deg)")
    # 3. a missing item
    r3 = synth()
    for s in r3["ladders"]["segments"]:
        s.pop("lean", None)
    r3b = synth(); r3b["ladders"]["segments"][1].pop("sep_mean")
    s3b = score(r3b)
    ok("stop_stance_err_cm" in s3b["e4"]["missing"] and not s3b["complete"], "no clean-stand stance to compare with -> the stance row is not measured, the record incomplete")
    s3 = score(r3)
    ok(set(s3["e4"]["missing"]) == {"vy_roll_deg", "walk_roll_dev_deg", "walk_pitch_dev_deg", "stand_roll_deg"}, f"no lean block -> missing {s3['e4']['missing']}")
    ok(all(row(s3, k)["pts"] == 0.0 and row(s3, k)["value"] is None for k in s3["e4"]["missing"]), "each missing item scores 0 (value None)")
    ok(not s3["complete"] and any(x.startswith("rows:") for x in s3["incomplete"]), f"... and the record is incomplete: {s3['incomplete']}")
    # 4. the completeness checks
    r4 = synth(); r4["ab"]["segments"] = [s for s in r4["ab"]["segments"] if s["name"] != "ab:p05:stop"]
    s4 = score(r4)
    ok(not s4["checks"]["stops"]["ok"] and s4["checks"]["stops"]["missing"] == ["p05"] and not s4["complete"],
       f"a Test 7 stop absent without a fall -> stops check fails: {s4['checks']['stops']['read']}/{s4['checks']['stops']['expected']}, missing {s4['checks']['stops']['missing']}")
    r4b = synth(); r4b["ab"]["segments"] = [s for s in r4b["ab"]["segments"] if s["name"] not in ("ab:p05:stop", "ab:p05:B")]
    r4b["ab"]["segments"] = [dict(s, fell=True) if s["name"] == "ab:p05:A" else s for s in r4b["ab"]["segments"]]
    r4b["ab"]["falls"] = [{"seg": "ab:p05:A", "why": "z"}]
    s4b = score(r4b)
    p05 = next(x for x in s4b["e4"]["detail"]["stops"] if x["slot"] == "p05")
    ok(s4b["checks"]["stops"]["ok"] and p05["steps"] == E.E4_FALL["steps"] and p05["err_cm"] == E.E4_FALL["err_cm"],
       f"a stop not reached because its item fell: counted at the worst value ({p05}), the check passes")
    pr = next(x for x in s4b["e4"]["detail"]["pairs"] if x["id"] == "p05")
    ok(pr.get("fell") and pr["dev_cm"] == E.E4_FALL["dev_cm"], "... its pair scores the worst next-command values")
    ok(next(c for c in s4b["constraints"] if c["name"] == "ab_no_falls")["value"] == 1, "... and ab_no_falls = 1")
    r4k = synth(); r4k["ab"]["refs"][1].pop("settle")
    ok(not score(r4k)["checks"]["ab_table"]["ok"], "a forward reference run without its settle -> ab_table check fails")
    r4l = synth(); r4l["ab"]["segments"] = [dict(s, fell=True) if s["name"] == "ab:rfwd3:B" else s for s in r4l["ab"]["segments"]]
    s4l = score(r4l)
    ok(all(p.get("fell") for p in s4l["e4"]["detail"]["pairs"] if p["ref"] == "rfwd") and row(s4l, "next_cmd_dev_cm")["value"] == E.E4_FALL["dev_cm"],
       "one of the three forward reference runs fell -> the 7 pairs on it score the worst")
    r4c = synth(); r4c["ab"]["pairs"][0]["A"] = [0.0, 0.25, 0.0]
    s4c = score(r4c)
    ok(not s4c["checks"]["ab_table"]["ok"] and not s4c["complete"], "another Test 7 table -> ab_table check fails")
    r4d = synth(); r4d["ladders"]["segments"].insert(30, seg("vx+0.85", (0.85, 0, 0), 4.0, v_true=[0.7, 0, 0], lean={"roll_dev": 1.0, "pitch_dev": 1.0}))
    s4d = score(r4d)
    ok(not s4d["checks"]["ladder"]["ok"] and "vx+0.85" in s4d["checks"]["ladder"]["extra"], f"an extra ladder rung -> ladder check fails ({s4d['checks']['ladder']['why']})")
    r4e = synth(); fell_half = [s for s in r4e["ladders"]["segments"] if s["name"] in ("vx+0.55",)]
    i = r4e["ladders"]["segments"].index(fell_half[0]); fell_half[0]["fell"] = True
    j = next(k for k in range(i + 1, len(r4e["ladders"]["segments"])) if r4e["ladders"]["segments"][k - 1]["name"] == "stop")
    r4e["ladders"]["segments"] = r4e["ladders"]["segments"][:i + 1] + [{"name": "reset", "dur": 3.0}] + r4e["ladders"]["segments"][j:]
    r4e["ladders"]["falls"] = [{"seg": "vx+0.55", "why": "z"}]
    s4e = score(r4e)
    vxp = next(x for x in s4e["e4"]["detail"]["stops"] if x["slot"] == "vx+")
    ok(s4e["checks"]["ladder"]["ok"] and s4e["checks"]["stops"]["ok"] and vxp["steps"] == E.E4_FALL["steps"],
       f"a ladder fall at vx+0.55: the skipped rungs and stop are no gap (ladder + stops checks pass), the stop scores the worst ({vxp.get('fell')})")
    r4f = synth(); r4f["ladders"]["segments"][1].pop("plant_enc")
    s4f = score(r4f)
    ok(not s4f["checks"]["plant_offsets"]["ok"] and not s4f["complete"], f"plant world without the stand's check numbers -> plant_offsets fails ({s4f['checks']['plant_offsets']['why']})")
    r4g = synth(); pe = r4g["ladders"]["segments"][1]["plant_enc"]; pe["obs_minus_true"] = [v + 0.003 for v in pe["eo_mean"]]
    s4g = score(r4g)
    ok(not s4g["checks"]["plant_offsets"]["ok"], f"observed - true 3 mrad off the applied offsets -> plant_offsets fails ({s4g['checks']['plant_offsets']['why']})")
    r4h = synth(); r4h["ladders"]["segments"][1]["plant_enc"]["eo_mean"][1] += 0.001
    r4h["ladders"]["segments"][1]["plant_enc"]["obs_minus_true"][1] += 0.001
    s4h = score(r4h)
    ok(not s4h["checks"]["plant_offsets"]["ok"], "the sim applies 1 mrad off the base on a static joint (hip pitch L) -> plant_offsets fails")
    r4i = synth(plant=False); r4i["ladders"]["enc_base"] = list(BASE27)
    s4i = score(r4i)
    ok(not s4i["checks"]["plant_offsets"]["ok"], "a stock-world record that carries plant offsets -> plant_offsets fails")
    s4j = score(synth(plant=False))
    ok(s4j["checks"]["plant_offsets"]["ok"] and s4j["complete"] and s4j["e4"]["world"] == "stock", "the stock world without offsets: complete")
    # 5. worked numbers
    st0 = next(x for x in sc["e4"]["detail"]["stops"] if x["slot"] == "vx+")
    ok(st0["err_cm"] == 4.94 and st0["steps"] == 2, f"stance after a stop against the own clean stand (0.2272, -0.010): sep 0.2672, stag -0.039 -> "
       f"100 sqrt(0.040^2 + 0.029^2) = {st0['err_cm']} cm; 2 lift-offs in 4 s")
    ok(row(sc, "vy_roll_deg")["value"] == 0.9 and row(sc, "walk_roll_dev_deg")["value"] == 0.6 and row(sc, "walk_pitch_dev_deg")["value"] == 1.1,
       "the lean rows read the true-upright roll_abs / pitch_abs (0.9 / 0.6 / 1.1), not the stand-relative roll_dev / pitch_dev (2.0 / 1.5 / 1.2)")
    rr = sc["e4"]["detail"]["ref_runs"]["rfwd"]
    ok([x["lat_max_m"] for x in rr] == [0.025, 0.10, 0.02] and next(p for p in sc["e4"]["detail"]["pairs"] if p["id"] == "p01")["clean"]["lat_max_m"] == 0.025,
       "the forward reference = the median of its three runs (0.025, 0.10, 0.02 -> 0.025)")
    ok(row(sc, "walk_drift_mm_s")["value"] == 10.1, f"drift: (-0.0021 x 125 - 0.0124 x 425) / 550 -> {row(sc, 'walk_drift_mm_s')['value']} mm/s (worked: 10.1)")
    ok(row(sc, "next_cmd_dev_cm")["value"] == 3.5 and row(sc, "next_cmd_roll_deg")["value"] == 1.5 and row(sc, "next_cmd_along_cm")["value"] == 5.0
       and row(sc, "next_cmd_yaw_deg")["value"] == 3.0, "next command: 100 (0.06 - 0.025) = 3.5 cm, 2.5 - 1.0 = 1.5 deg, |0.45 - 0.50| = 5 cm, |4 - 1| = 3 deg")
    r5b = synth()
    for n_ in ("ab:rfwd:B", "ab:rfwd2:B", "ab:rfwd3:B"): next(s for s in r5b["ab"]["segments"] if s["name"] == n_)["ab"]["lat_max_m"] = 0.30
    s5b = score(r5b)
    ok(row(s5b, "next_cmd_dev_cm")["value"] == 24.0 and row(s5b, "next_cmd_dev_cm")["pts"] == 0.0,
       f"a clean forward B 30 cm off its line: the 7 pairs on it read |6 - 30| = 24 cm -> median {row(s5b, 'next_cmd_dev_cm')['value']} cm, 0 points (no reward for a bad ref)")
    ok(sc["checks"]["stops"]["read"] == E.E4_STOPS_EXPECTED == 17, f"17 stops read: {sc['checks']['stops']}")
    r5 = synth(); next(s for s in r5["ab"]["segments"] if s["name"] == "ab:p03:B")["tilt_max"] = 50.0
    s5 = score(r5)
    ok(next(x for x in s5["e4"]["detail"]["pairs"] if x["id"] == "p03").get("fell") and next(c for c in s5["constraints"] if c["name"] == "ab_no_falls")["value"] == 1,
       "a Test 7 B with tilt 50 deg (>= 45.8) = a hard fail: its pair scores the worst, ab_no_falls 1")
    ok({c["name"] for c in sc["constraints"]} == {"no_falls", "walks_vx", "walks_vy", "walks_wz", "track_floor_vx", "track_floor_vy", "track_floor_wz08", "tilt_floor",
                                                 "stand_quiet", "ab_no_falls", "arm_hits_walk"}, "the constraints: no enc_*, + ab_no_falls, arm_hits_walk")
    json.dumps(sc)
    print(f"\n{'ALL PASS' if not FAILS else str(len(FAILS)) + ' FAILED'}")
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
