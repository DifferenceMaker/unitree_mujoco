#!/usr/bin/env python3
"""exam_record.py <exam dir> <policy name> <milestone slug> [--exam 2 --tag T --seed S --n N --balance B --instance K]

The per-policy exam record that travels with the milestone (operator 2026-10-29: "save that data and visually reconstruct it in fleetdeck
in the specific policy page"): aspired-isaac-lab/milestone_checkpoints/<slug>/exam/<tag>_<stamp>.json =
  meta        tag, stamp, seed, n, balance, walk, rig (lock-step, sim build), score parts (tools/exam_report.py's formula), arm_ff (2026-11-03:
              1 = the arm gravity feedforward ran in the rig = the plant since 2026-11-03, 0 = PD-only arms; absent in older records)
  v4 (2026-11-09): meta.score = tools/exam_score.py score_v4 (version 4): v3 + the rung error floor 0.05, the 48-push test (8 directions),
              the v4 calibration, meta.score.constraints (feasibility: no_falls, walks_*, track_floor_*, tilt_floor; c <= 0 = feasible)
              + meta.score.feasible; meta.balance = the balance partner actually used (exam.sh: CURRENT_BALANCE of the rig worktree by default)
  v3 (2026-11-03): meta.score = tools/exam_score.py score_v3 (version 3): the hard fails (height / tilt / floor contact / arm envelope)
              applied as falls, the 60 s clean-engagement stand's separation / stagger departure, arm stance departure, self-contact, joint-limit
              dwell; every ladder / push / handover segment and homing trial carries the Watch numbers (z_run_min, tilt_peak, floor_contact,
              self_contact, joint_limit, arm_dev_deg, arm_up_s, arm_cross_s)
  EXAM #3 (--exam 3, 2026-11-13; EXAM2_SPEC sections 12 + 13): everything of an Exam #2 v4 record + "enc" = Test 6, the encoder-offset record
              (the fixed patterns as numbers, per pattern the stand / walk segments with their raw bias numbers "enc" and the injection
              check, the 8 offset pushes under the stress pattern, + 2 Hz rows); meta.exam_version 3, meta.score = exam_score.score_e3
              (version 5, exam 3): Test 6 scored inside the qualities, + walks_vx / vy / wz over EVERY rung + the constraints enc_no_falls / enc_stand_drift /
              enc_stand_lifts, + score_v4 / parts_v4 / feasible_v4 = the same run under the v4 rules. --exam 2 writes what it always wrote.
  EXAM #3 rev 2 (--exam 3 --rev 2 [--det 0/1 --test-reset 0/1 --p5-stands N --homing-fixed 0/1], 2026-11-13): + meta.exam_rev 2,
              meta.homing_starts (tools/homing_starts.py meta(), with --homing-fixed 1), meta.det {lockstep_det, test_reset, p5_stands};
              meta.score = score_e3(rev=2) (version 6, 'rev' 2: the P5 stand entered N times, the P5 rows read the worst). Without --rev
              the record is the rev-1 record, key for key.
  EXAM #3 rev 3 (--rev 3, 2026-11-14; exam.sh's default since then): the rev-2 record on the rev-3 ladder (vx -0.50..+0.80, wz +-0.60:
              exam_score.ladder_tops(3)); meta.exam_rev 3, meta.score = score_e3(rev=3) (version 7, 'rev' 3), meta.score.e3.ladder = {tops,
              expected / ran rung counts per axis, extra, missing, match} (match False = the rig did not run that ladder: printed below).
  EXAM #4 (--exam 4, 2026-11-30; EXAM2_SPEC section 18): Tests 0-5 as in an Exam #3 rev 3 record (NO "enc": Test 6 is not run) + "ab" =
              Test 7 (A -> stop -> B: the pairs / refs / timing it ran, per B segment the "ab" numbers, + 5 Hz rows); meta.exam_version 4
              (meta.exam_rev 3 = the tests' revision, the rev-3 ladder), meta.score = exam_score.score_e4 (version 9: the base rows x 0.80 + the
              new rows, eight qualities; meta.score.complete / checks / incomplete = the completeness checks; e4 = the table + the detail),
              meta.plant = {name, file, md5} (null = the stock world), meta.tau_cap_frac, meta.exam4 {rev 2, world_env}.
  stumble     (exam #2, 2026-11-02) Test 5: the rough-floor record (field seed + checksum, per rung the ground-corrected swing apexes,
              scuffs / catches / trips, tilt, falls) + its rows at 10 Hz; None in older records (the report prints "—")
  homing      the 10 trial records (homing_<name>.jsonl) + per trial a 2 Hz copy of its 10 Hz trajectory (t, phase, x, y, yaw, cmd, truth vel)
  stairs      the staircase record (stairs_<name>.jsonl) + its 10 Hz rows (STAIRS_COLS incl. the stance columns)
Sizes: ~150 KB per policy, ~3 MB per 19-row wave -- JSON in git, the PNG sheets are not stored (fleetdeck draws SVG from this file).
Also writes the same file next to the exam's own records (<exam dir>/exam_<name>.json).
Since 2026-11-02 evening every ladder segment carries "swing" (the Test 5 engine on the flat: swings, scuffed, catches, trips, apex max/mean/min,
trip_list) + the record z_rest / thresholds; the 5 Hz rows cannot reproduce it (the 50 Hz contact stream is not stored).
EXAM #2 (--exam 2, 2026-10-30): + ladders (Test 1: the ladder record + its rows at 5 Hz + the stance drawing = tools/stance_fk.py on the
20 s stand's joint state), pushes (Test 2: the push record + the rows around every push at 10 Hz), meta.exam_version 2 and the score by
quality (tools/exam_score.py score_v2: every metric with its value, g / b, ramp and points)."""
import argparse, csv, glob, json, os, time

ap = argparse.ArgumentParser()
ap.add_argument("exam_dir"); ap.add_argument("name"); ap.add_argument("slug")
ap.add_argument("--tag", default="exam"); ap.add_argument("--seed", default="1"); ap.add_argument("--n", default="10"); ap.add_argument("--balance", default="")
ap.add_argument("--stop-dist", default=None, help="homing: torso front -> desk edge [m] (exam.sh --stop-dist)")
ap.add_argument("--exam", default="1"); ap.add_argument("--instance", default="")
ap.add_argument("--arm-ff", default=None, help="1 = the arm gravity feedforward sender ran in the rig (exam.sh EXAM_FF, default since 2026-11-03); 0 = PD-only arms")
ap.add_argument("--tilt-fail-deg", default=None, help="Exam #2 v3 hard fail b (default exam_score.TILT_FAIL_DEG = 45.8, env EXAM_TILT_FAIL_DEG)"); ap.add_argument("--ail", default=os.path.expanduser("~/Projects/robot_projects/repos/aspired-isaac-lab"))
# Exam #3 rev 2 (2026-11-13): exam.sh passes these only for --exam 3 rev 2; without --rev the record is exactly the rev-1 / Exam #2 record
ap.add_argument("--rev", default=None, help="Exam #3 revision (2 = the repeated P5 stand, fixed homing starts, a reset per test; 3 = rev 2 on the "
                "rev-3 ladder, vx to 0.80 and wz +-0.60): meta.exam_rev, score_e3(rev=)")
ap.add_argument("--det", default=None, help="1 = the frame-stamped lock-step mode (meta.det.lockstep_det)")
ap.add_argument("--test-reset", default=None, help="1 = every test began with a reset to the standing snapshot (meta.det.test_reset)")
ap.add_argument("--p5-stands", default=None, help="how many times the stress pattern's stand was entered (meta.det.p5_stands; score_e3 default 3 for rev 2)")
ap.add_argument("--homing-fixed", default=None, help="1 = Test 3 used the fixed start table (tools/homing_starts.py) -> meta.homing_starts")
# the exam's WORLD (2026-11-30, exam.sh --plant / --cap): meta.plant, meta.tau_cap_frac; without them the record is what it was
ap.add_argument("--plant-name", default=None); ap.add_argument("--plant-file", default=None); ap.add_argument("--plant-md5", default=None)
ap.add_argument("--cap", default=None, help="BRIDGE_TAU_CAP_FRAC the rig ran (meta.tau_cap_frac; absent = the Bridge default 0.6)")
ap.add_argument("--world-env", default=None, help="the plant's rig variables, ';'-separated (meta.exam4.world_env)")
ap.add_argument("--quiet-dir", default=None, help="Exam #5: the quiet leg's dir (Test 9 in the stock world; exam.sh <EX>/quiet) -> rec p9")
a = ap.parse_args()
SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EX, name, slug = a.exam_dir, a.name, a.slug
SFX = f"_{a.instance}" if a.instance else ""
TRAJ = f"{SIM}/logs/homing_traj{SFX}"

def load(p):
    try: return [json.loads(l) for l in open(p) if l.strip()]
    except FileNotFoundError: return []

def traj_rows(fname, every=5, cols=None):
    """the CSV decimated (every k-th row) as a list of lists in the given column order"""
    p = os.path.join(TRAJ, fname) if fname else None
    if not p or not os.path.exists(p):   # the exam's instance is unknown when called by hand: search every traj dir
        cands = glob.glob(f"{SIM}/logs/homing_traj*/{fname}") if fname else []
        if not cands: return None, None
        p = cands[0]
    rows = list(csv.DictReader(open(p)))
    if not rows: return None, None
    cols = cols or list(rows[0].keys())
    out = []
    for i, r in enumerate(rows):
        if i % every: continue
        out.append([r[c] if c in ("phase", "seg") else (round(float(r[c]), 4) if r[c] not in ("", "nan") else None) for c in cols])
    return cols, out

homing = load(f"{EX}/homing_{name}.jsonl")
stairs = load(f"{EX}/stairs_{name}.jsonl"); stairs = stairs[-1] if stairs else None
handover = load(f"{EX}/handover_{name}.jsonl")   # exam Test 0 (2026-10-29): one record per arm pose
H_COLS = ["t", "phase", "x", "y", "yaw_deg", "fx", "fy", "fyaw_deg", "cmd_vx", "cmd_vy", "cmd_wz", "ovx", "ovy", "owz", "along", "lat", "head_deg"]
for r in homing:
    cols, rows = traj_rows(r.get("traj_file"), every=5, cols=H_COLS)   # 10 Hz -> 2 Hz
    r["traj"] = {"hz": 2, "cols": cols, "rows": rows} if rows else None
for r in handover:
    cols, rows = traj_rows(r.get("traj_file"), every=1)
    r["rows"] = {"hz": 10, "cols": cols, "rows": rows} if rows else None
if stairs:
    cols, rows = traj_rows(stairs.get("traj_file"), every=1)           # 10 Hz, every row (the stance sheet needs the lifts)
    stairs["rows"] = {"hz": 10, "cols": cols, "rows": rows} if rows else None

ladders = pushes = stumble = enc = None
E3 = a.exam in ("3", "4", "5")   # Exam #3 (2026-11-13) = the Exam #2 record + Test 6; Exam #4 (2026-11-30) = Tests 0-5 of Exam #3 rev 3 + Test 7
E4 = a.exam in ("4", "5")        # Exam #5 (2026-12-03) = Exam #4 + Test 8 (p8) + Test 9 (p9, the quiet leg)
E5 = a.exam == "5"
T6 = a.exam == "3"          # Test 6 (the "enc" record): Exam #3 only -- Exam #4 does not run it (decision 2026-11-30)
iv = lambda x: int(x) if x not in (None, "") else None
REV = iv(a.rev) if E3 else None   # rev 2 (2026-11-13): only an Exam #3 record carries a revision
if a.rev not in (None, "") and not E3:
    print(f"exam_record: --rev {a.rev} ignored (only Exam #3 has revisions; --exam {a.exam})")
if a.exam in ("2", "3", "4", "5"):
    import re, subprocess
    ladders = load(f"{EX}/ladders_{name}.jsonl"); ladders = ladders[-1] if ladders else None
    pushes = load(f"{EX}/pushes_{name}.jsonl"); pushes = pushes[-1] if pushes else None
    stumble = load(f"{EX}/stumble_{name}.jsonl"); stumble = stumble[-1] if stumble else None
    if stumble:
        cols, rows = traj_rows(stumble.get("traj_file"), every=1)       # 10 Hz, 36 s
        stumble["rows"] = {"hz": 10, "cols": cols, "rows": [[round(v, 3) if isinstance(v, float) else v for v in r] for r in rows]} if rows else None
    if ladders:
        cols, rows = traj_rows(ladders.get("traj_file"), every=2)       # 10 -> 5 Hz (340 s): the stance / tracking sheets
        ladders["rows"] = {"hz": 5, "cols": cols, "rows": [[round(v, 3) if isinstance(v, float) else v for v in r] for r in rows]} if rows else None
        # the stance drawing: forward kinematics of the 20 s stand's joint state on the exam body (needs a python with mujoco)
        sq = ladders.get("stance_q")
        scene = None
        try:
            for l in open(f"{EX}/rig_{name}.log"):
                if "[scene] robot_scene ->" in l: scene = l.split("->")[1].split()[0]; break
        except FileNotFoundError:
            pass
        scene = re.sub(r"_stumble\d+", "", scene) if scene else scene   # Test 5's generated sibling scene = the same body
        xml = os.path.join(SIM, "..", "unitree_robots", "h1_2", "h1_2_" + (scene or "scene_comx06_armature_hand790.xml")[len("scene_"):].replace("_desk.xml", ".xml"))
        if sq and os.path.exists(xml):
            fkpy = next((c for c in (os.environ.get("EXAM_FK_PY"), os.path.expanduser("~/miniconda3/envs/isaacsim/bin/python"), "python3")
                         if c and subprocess.run([c, "-c", "import mujoco"], capture_output=True).returncode == 0), None)
            if fkpy:
                src, dst = f"{EX}/stance_q_{name}.json", f"{EX}/stance_fk_{name}.json"
                json.dump(sq, open(src, "w"))
                rc = subprocess.run([fkpy, os.path.join(SIM, "tools", "stance_fk.py"), xml, src, dst], capture_output=True, text=True)
                if rc.returncode == 0:
                    ladders["stance_fk"] = json.load(open(dst)); ladders["stance_fk"]["mjcf"] = os.path.basename(xml)
                else:
                    print(f"stance_fk failed: {rc.stderr[-400:]}")
            else:
                print("stance_fk skipped: no python with mujoco (EXAM_FK_PY)")
        ladders.pop("stance_q", None)   # the drawing replaces the raw joint rows (size)
    if pushes:
        cols, rows = traj_rows(pushes.get("traj_file"), every=1)
        if rows:   # 10 Hz around every push: the push window + the last 1 s of its 'pre'
            ti, si = cols.index("t"), cols.index("seg")
            keep = []
            for i, r in enumerate(rows):
                if r[si].startswith("push:"):
                    keep.append(r)
                elif r[si] == "pre":
                    nxt = next((q for q in rows[i:] if q[si] != "pre"), None)
                    if nxt and nxt[si].startswith("push:") and nxt[ti] - r[ti] <= 1.0:
                        keep.append(r)
            pushes["rows"] = {"hz": 10, "cols": cols, "rows": [[round(v, 3) if isinstance(v, float) else v for v in r] for r in keep]}

ab = None
if E4:   # Test 7 (2026-11-30): the record + its rows at 5 Hz (the numbers live in the segments)
    ab = load(f"{EX}/ab_{name}.jsonl"); ab = ab[-1] if ab else None
    if ab:
        cols, rows = traj_rows(ab.get("traj_file"), every=2)
        ab["rows"] = {"hz": 5, "cols": cols, "rows": [[round(v, 3) if isinstance(v, float) else v for v in r] for r in rows]} if rows else None
PLANT = {"name": a.plant_name, "file": a.plant_file, "md5": a.plant_md5} if a.plant_name else None
p8 = p9 = None
if E5:   # Test 8 (this dir) + Test 9 (the quiet leg's dir): the records + their rows at 10 Hz (the starts / reversals / turns are read from them)
    def p8_load(d):
        r = load(f"{d}/p8_{name}.jsonl") if d else []
        r = r[-1] if r else None
        if r:
            cols, rows = traj_rows(r.get("traj_file"), every=1)
            r["rows"] = {"hz": 10, "cols": cols, "rows": [[round(v, 4) if isinstance(v, float) else v for v in x] for x in rows]} if rows else None
        return r
    p8, p9 = p8_load(EX), p8_load(a.quiet_dir)
if T6:   # Test 6 (2026-11-13): the record + its rows at 2 Hz (the numbers live in the segments; the rows are for a drawing)
    enc = load(f"{EX}/enc_{name}.jsonl"); enc = enc[-1] if enc else None
    if enc:
        E_COLS = ["t", "seg", "cmd_vx", "x", "y", "z", "yaw_deg", "ovx", "ovy", "owz", "tilt"]
        cols, rows = traj_rows(enc.get("traj_file"), every=5, cols=E_COLS)   # 10 -> 2 Hz
        enc["rows"] = {"hz": 2, "cols": cols, "rows": rows} if rows else None

# the score, same formula as exam_report.py (kept in one place there; here only the parts the sheet shows)
import importlib.util, sys
spec = importlib.util.spec_from_file_location("exam_report_lib", os.path.join(SIM, "tools", "exam_score.py"))
score = None
if spec and os.path.exists(spec.origin):
    lib = importlib.util.module_from_spec(spec); spec.loader.exec_module(lib)
    if E5:   # Exam #5 (2026-12-03): Exam #4 x E5_BASE_SCALE + the Test 8 / 9 rows + the quiet constraints
        score = lib.score_e5(handover, ladders, pushes, homing, ab=ab, p8=p8, p9=p9, n_homing=int(a.n), tilt_fail_deg=float(a.tilt_fail_deg) if a.tilt_fail_deg else None,
                             plant=PLANT)
        print(f"EXAM #5: score {score['score']} (" + ", ".join(f"{q} {v}" for q, v in score["parts"].items()) + f"), world {score['e4']['world']} + quiet leg {score['e5']['quiet_world']}, "
              + ("COMPLETE" if score["complete"] else "!! INCOMPLETE: " + " | ".join(score["incomplete"])))
        print("  Exam #5 rows: " + ", ".join(f"{m['key']} {m['value']}" for m in score["metrics"] if m.get("e5")))
        bad = [f"{c['name']} {c['value']}" for c in score["constraints"] if not c["pass"]]
        print(f"  feasible {score['feasible']}" + (f" (failing: {', '.join(bad)})" if bad else ""))
    elif E4:   # Exam #4 (2026-11-30, section 18): the base rows x 0.80 + the new rows; the completeness checks
        score = lib.score_e4(handover, ladders, pushes, homing, ab=ab, n_homing=int(a.n), tilt_fail_deg=float(a.tilt_fail_deg) if a.tilt_fail_deg else None,
                             plant=PLANT)
        print(f"EXAM #4: score {score['score']} (" + ", ".join(f"{q} {v}" for q, v in score["parts"].items()) + f"), world {score['e4']['world']}, "
              + ("COMPLETE" if score["complete"] else "!! INCOMPLETE: " + " | ".join(score["incomplete"])))
        pc = score["checks"]["plant_offsets"]
        print(f"  checks: " + ", ".join(f"{k} {'ok' if c.get('ok') else '!! FAIL'}" for k, c in score["checks"].items())
              + f" | stops {score['checks']['stops']['read']}/{score['checks']['stops']['expected']}"
              + (f" | plant offsets: observed - true vs applied {1000 * pc['inj_err']:.3f} mrad, echo {1000 * pc['echo_err']:.4f} mrad" if pc.get("inj_err") is not None else ""))
        print("  new rows: " + ", ".join(f"{m['key']} {m['value']}" for m in score["metrics"] if "w_v4" not in m))
        bad = [f"{c['name']} {c['value']}" for c in score["constraints"] if not c["pass"]]
        print(f"  feasible {score['feasible']}" + (f" (failing: {', '.join(bad)})" if bad else ""))
    elif E3 and REV is not None:   # Exam #3 rev 2 (2026-11-13): the P5 rows read the worst of the repeated P5 stands; version 6 (rev 3: + the rev-3 ladder, version 7)
        score = lib.score_e3(handover, ladders, pushes, homing, enc=enc, n_homing=int(a.n), tilt_fail_deg=float(a.tilt_fail_deg) if a.tilt_fail_deg else None,
                             rev=REV, p5_stands=iv(a.p5_stands))
        lc = (score.get("e3") or {}).get("ladder")
        if lc:   # rev 3: the ladder the record ran vs the rev-3 ladder (a stack that ignored HOMING_LADDER_TOPS runs the rev-2 ladder)
            print(f"ladder rev {REV}: tops " + ", ".join(f"{ax} +{t[0]:.2f}/-{t[1]:.2f}" for ax, t in lc["tops"].items()) + " | rungs ran / expected "
                  + ", ".join(f"{ax} {lc['ran'][ax]}/{lc['expected'][ax]}" for ax in lc["expected"]) + (" | MATCH" if lc["match"] else
                  f" | !! MISMATCH: extra {', '.join(lc['extra'][:8]) or '-'}; missing {', '.join(lc['missing'][:8]) or '-'}"))
    elif E3:   # Exam #3 (2026-11-13): the v4 rows re-weighted inside the qualities + the Test 6 rows + the Exam #3 constraints
        score = lib.score_e3(handover, ladders, pushes, homing, enc=enc, n_homing=int(a.n), tilt_fail_deg=float(a.tilt_fail_deg) if a.tilt_fail_deg else None)
    elif a.exam == "2":   # v4 (2026-11-09): v3 (hard fails, 60 s stand rows) + rung error floor 0.05 + 48 pushes + the constraints block;
        # score_v3 / score_v2 stay callable for the older records (their version is in meta.score.version)
        score = lib.score_v4(handover, ladders, pushes, homing, n_homing=int(a.n), tilt_fail_deg=float(a.tilt_fail_deg) if a.tilt_fail_deg else None)
    else:
        score = lib.score_policy(homing, stairs)

stamp = time.strftime("%Y-%m-%d_%H-%M-%S")
rig = {}
try:
    rig["sim_build"] = time.strftime("%Y-%m-%d %H:%M", time.localtime(os.path.getmtime(f"{SIM}/../simulate/build/unitree_mujoco")))
except OSError:
    pass
rec = {"meta": {"exam_version": int(a.exam), "tag": a.tag, "stamp": stamp, "seed": a.seed, "n": a.n, "balance": a.balance, "walk": name, "slug": slug, "mode": "lock-step headless",
                "stop_dist": float(a.stop_dist) if a.stop_dist is not None else None,
                "arm_ff": int(a.arm_ff) if a.arm_ff not in (None, "") else None,   # 2026-11-03: the plant (1 = arm gravity ff sender in the rig, 0 = PD-only arms, None = a record before the flag)
                "rig": rig, "score": score, "metrics_doc": "unitree_mujoco/mujoco_sim/results/EXAM_METRICS.md"},
       "homing": homing, "stairs": stairs, "handover": handover}
if REV is not None:   # Exam #3 rev 2 (2026-11-13): the revision, the fixed homing start table, the rig's determinism / reset flags
    rec["meta"]["exam_rev"] = REV
    if a.homing_fixed == "1":   # tools/homing_starts.py = THE table (imported by path, like exam_score)
        hs_spec = importlib.util.spec_from_file_location("homing_starts", os.path.join(SIM, "tools", "homing_starts.py"))
        hs = importlib.util.module_from_spec(hs_spec); hs_spec.loader.exec_module(hs)
        rec["meta"]["homing_starts"] = hs.meta(goal=(0.35, 0.0, 0.0), n=int(a.n))
    rec["meta"]["det"] = {"lockstep_det": iv(a.det), "test_reset": iv(a.test_reset), "p5_stands": iv(a.p5_stands)}
if a.cap not in (None, ""): rec["meta"]["tau_cap_frac"] = float(a.cap)   # the exam's world (2026-11-30)
if PLANT or E4: rec["meta"]["plant"] = PLANT                                # null = the stock world
if E4: rec["meta"]["exam4"] = {"rev": lib.E4_REV, "world_env": a.world_env.split(";") if a.world_env else None}   # rev 2 = the 2026-11-30 evening design
if E5: rec["meta"]["exam5"] = {"rev": lib.E5_REV, "quiet_world": lib.E5_Q_WORLD, "quiet_dir": a.quiet_dir}
if a.exam in ("2", "3", "4", "5"):
    rec["ladders"], rec["pushes"], rec["stumble"] = ladders, pushes, stumble
    if T6: rec["enc"] = enc   # only an Exam #3 record has the key (Exam #4 does not run Test 6)
    if E4: rec["ab"] = ab     # Test 7: only an Exam #4 record has the key (an Exam #2 record's structure is what it was)
    if E5: rec["p8"], rec["p9"] = p8, p9   # Exam #5: Test 8 (the exam's world) + Test 9 (the quiet leg, stock)
    rec["meta"]["metrics_doc"] = "unitree_mujoco/mujoco_sim/results/EXAM2_SPEC.md"
out_local = f"{EX}/exam_{name}.json"
json.dump(rec, open(out_local, "w"), separators=(",", ":"))
msd = os.path.join(a.ail, "milestone_checkpoints", slug)
if os.path.isdir(msd):
    os.makedirs(os.path.join(msd, "exam"), exist_ok=True)
    out_ms = os.path.join(msd, "exam", f"{a.tag}_{stamp}.json")
    json.dump(rec, open(out_ms, "w"), separators=(",", ":"))
    print(f"exam record -> {out_ms} ({os.path.getsize(out_ms) // 1024} KB)")
else:
    print(f"exam record -> {out_local} ({os.path.getsize(out_local) // 1024} KB); no milestone dir {msd}")


def sc_hits(o, acc, blk=None):   # arm-hit counter (2026-11-16): self_contact.hits summed per test (top-level block); printed only
    if isinstance(o, dict):
        for k, v in o.items():
            if k == "self_contact" and isinstance(v, dict):
                acc[blk] = acc.get(blk, 0) + (v.get("hits") or 0)
            else:
                sc_hits(v, acc, blk or k)
    elif isinstance(o, list):
        for v in o: sc_hits(v, acc, blk)
    return acc


try:
    hb = sc_hits(rec, {})
    if hb: print(f"arm hits (separate arm self-contacts > 20 N, self_contact.hits): {sum(hb.values())} = " + ", ".join(f"{k} {v}" for k, v in hb.items()))
except Exception as e:
    print(f"arm hits: not counted ({e!r})")
