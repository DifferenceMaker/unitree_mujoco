#!/usr/bin/env python3
"""replay_fit.py -- the PRE-BAG FIT (real2sim phase 1b, 2026-11-24): the encoder zero offsets that make the lock-step rig lean the way
the robot leaned in its recorded walks, found by a derivative-free search over a few left / right pair parameters.

    PY=~/Projects/robot_projects/venvs/optuna/bin/python
    $PY tools/replay_fit.py fit    [--study prebag] [--budget 72] [--slots 4]   # the search (Optuna TPE, ask / tell)
    $PY tools/replay_fit.py final  [--study prebag] [--jitter 4]                # zero / P6 / the best on all 4 runs -> prebag_<run>_<v>
    python3 tools/replay_fit.py report [--study prebag]                         # the markdown tables (no Optuna needed)

What is searched (PARAMS below; edit the list to change the set): per joint pair a COMMON part c and a LEFT-RIGHT difference d,
    o_L = c + d/2,   o_R = c - d/2          (rad, reported = true + offset, tools/enc_patterns.py; d = o_L - o_R)
so c tips both legs the same way and d one leg against the other. Worked: ankle pitch c 0, d -0.061 -> o_L -0.0305, o_R +0.0305 = P6.
Every joint not in PARAMS stays 0 (knees, hip yaw, torso, the arms). 7 parameters: the data (roll and pitch, 1 Hz) carry no more.

The objective, from tools/replay_gap.py load() (per robot LEAN sample, the sim's mean over the second before it; each side relative to
its own balance stand), over the FIT runs:
    J = mean over runs r in FIT and axes a in {roll, pitch} of rmse_all(r, a)          (deg)
Worked: rmse roll 0.95 / 1.09 / 1.32 and pitch 1.76 / 1.37 / 2.03 -> J = 8.52 / 6 = 1.42 deg (the zero vector, first pass).
The same mean over the moving / standing scopes is logged as J_moving / J_standing (reported, not optimised). A replay that falls,
gives no record, or whose sim [ENC] line does not carry the sent offsets scores PENALTY deg on both axes (an infrastructure miss --
no record / offsets missing / timeout -- is retried once first). FIT = three runs; HOLD = the fourth, never seen by the search.
The rig is deterministic (LOCKSTEP_DET): one evaluation per candidate.

Parallelism: --slots candidates in flight, each on its own block of len(FIT) numbered instances out of INSTANCES (20..31 only: 1..13
are the exam's, 40+ another agent's); launches >= STAGGER_S apart; a new candidate only while MemAvailable >= MIN_RAM_GB (else one
slot less). Replay dirs logs/replay/<study>_c<NNN>_<run> are deleted after scoring except the KEEP best candidates'. The study
(sqlite), trials.jsonl (one line per candidate: params, the 13 leg offsets, J, every run's gap stats) and the replay_run.sh stdout
live in logs/replay_fit/<study>/; `fit` resumes a study of the same name.
"""
import argparse, contextlib, io, json, math, os, random, shutil, signal, subprocess, sys, threading, time
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SIM, "tools"))
import enc_patterns as EP   # noqa: E402
import replay_gap           # noqa: E402

REC = os.path.expanduser("~/robot_recordings")
RUNS = {   # short name -> (robot recording dir with replay_plan.json, the rig's --walk when its folder name differs)
    "lm7s_enc02": ("tabs_2026-11-23_091854_balance_lm7s_enc02", ""),
    "s5_t58": ("tabs_2026-11-23_092509_balance_s5_t58", "s5_stillness_t58"),
    "s5_t94": ("tabs_2026-11-23_105404_balance_s5_t94", "s5_stillness_t94"),
    "lm7r_encup_t28w": ("tabs_2026-11-20_165257_balance_lm7r_encup_t28w", ""),
}
FIT = ["lm7s_enc02", "s5_t94", "lm7r_encup_t28w"]
HOLD = ["s5_t58"]
# the free parameters: (joint group = enc_patterns.JOINTS name without L_ / R_, part c | d, half-width of the box, rad)
PARAMS = [
    ("ankle_pitch", "c", 0.04), ("ankle_pitch", "d", 0.04),
    ("hip_roll", "c", 0.02), ("hip_roll", "d", 0.02),
    ("ankle_roll", "c", 0.02), ("ankle_roll", "d", 0.02),
    ("hip_pitch", "d", 0.03),
]
STEP = 0.0005          # rad grid of a parameter (0.03 deg): o = c +- d/2 lands on 0.25 mrad, exact in the wire's 5 decimals
REFS = ["P0", "P6"]    # enqueued first (enc_patterns keys): zero and the ankle-gap guess sit in the same table
INSTANCES = list(range(20, 32))
STAGGER_S = 4.0
MIN_RAM_GB = 6.0
PENALTY = 10.0         # deg per axis for a failed run (the healthy rmse is 0.4 .. 2.4)
KEEP = 3               # candidates whose replay dirs survive the fit
TIMEOUT_S = 900        # one replay_run.sh call (its own record wait is 120 s + 1.2 x the plan)
JITTER = 0.001         # rad, `final --jitter`: every parameter of the best +- this (random sign) = the J noise of a tiny change
SEED = 20261124

pname = lambda g, part: f"{g}_{part}"
NAMES = [pname(g, part) for g, part, _ in PARAMS]
FIXED_INFRA = ("no record", "no rows", "offsets not applied", "timeout", "gap:")
_launch_lock, _last_launch, _procs, _used = threading.Lock(), [0.0], set(), set()


# ── parameters <-> the 27-vector ─────────────────────────────────────────────────────────────────────────────────────────────────────
def _pair(g):
    return EP.JOINTS.index("L_" + g), EP.JOINTS.index("R_" + g)


def vector(p):
    """PARAMS values (dict name -> rad) -> the 27 offsets, SDK order: o_L = c + d/2, o_R = c - d/2 per pair, everything else 0"""
    v = [0.0] * EP.N_MOTOR
    for g, part, _ in PARAMS:
        x, (iL, iR) = p.get(pname(g, part), 0.0), _pair(g)
        v[iL] += x if part == "c" else x / 2.0
        v[iR] += x if part == "c" else -x / 2.0
    return [round(x, 6) + 0.0 for x in v]


def params_of(v):
    """the inverse (c = (o_L + o_R) / 2, d = o_L - o_R); raises if v carries anything PARAMS cannot express"""
    p = {}
    for g, part, _ in PARAMS:
        iL, iR = _pair(g)
        p[pname(g, part)] = round((v[iL] + v[iR]) / 2.0 if part == "c" else v[iL] - v[iR], 6) + 0.0
    if max(abs(a - b) for a, b in zip(vector(p), v)) > 1e-9:
        raise ValueError("this vector is not expressible in PARAMS")
    return p


def wire(v):
    return "zero" if not any(v) else " ".join(f"{x:.5f}" for x in v)


def ref_vec(key):
    return list(EP.BY_KEY[key][2])


# ── one replay, one candidate ───────────────────────────────────────────────────────────────────────────────────────────────────────
def plan_path(run):
    return os.path.join(REC, RUNS[run][0], "replay_plan.json")


def stop_instance(k):
    subprocess.run(["bash", os.path.join(SIM, "run_mujoco_homing.sh"), "stop"], cwd=SIM, env=dict(os.environ, LOCOSW_INSTANCE=str(k)),
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120)


def mem_avail_gb():
    for line in open("/proc/meminfo"):
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) / 1048576.0
    return float("nan")


def replay(run, enc, k, tag, outdir):
    """tools/replay_run.sh on instance k -> logs/replay/<tag> (a stale dir of the tag is removed first); returns the exit code"""
    d = os.path.join(SIM, "logs", "replay", tag)
    shutil.rmtree(d, ignore_errors=True)
    cmd = ["bash", os.path.join(SIM, "tools", "replay_run.sh"), plan_path(run), "--enc", enc, "--instance", str(k), "--tag", tag]
    if RUNS[run][1]:
        cmd += ["--walk", RUNS[run][1]]
    os.makedirs(os.path.join(outdir, "stdout"), exist_ok=True)
    with _launch_lock:   # launches >= STAGGER_S apart, whoever asks
        dt = _last_launch[0] + STAGGER_S - time.time()
        if dt > 0:
            time.sleep(dt)
        _last_launch[0] = time.time()
        log = open(os.path.join(outdir, "stdout", tag + ".txt"), "w")
        p = subprocess.Popen(cmd, cwd=SIM, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        _procs.add(p); _used.add(k)
    try:
        rc = p.wait(TIMEOUT_S)
    except subprocess.TimeoutExpired:
        with contextlib.suppress(ProcessLookupError):
            os.killpg(p.pid, signal.SIGTERM)   # our own child's process group only
        with contextlib.suppress(subprocess.TimeoutExpired):
            p.wait(30)
        stop_instance(k)
        rc = "timeout"
    finally:
        _procs.discard(p); log.close()
    return rc


def applied(d):
    """the 27 offsets the sim says it applied ([ENC] line of its log, copied by replay_run.sh), None when there is no line"""
    f = os.path.join(d, "enc_sim.log")
    if not os.path.exists(f):
        return None
    for line in open(f, errors="replace"):
        if "[" in line[5:] and line.rstrip().endswith("]"):
            return [float(x) for x in line[line.rindex("[") + 1:line.rindex("]")].split()]
    return None


def score_run(d, vec, rc):
    """one replay dir -> {ok, why, falls, gap (replay_gap.load)}"""
    out = {"ok": False, "why": "", "falls": 0, "rc": rc}
    if rc == "timeout":
        out["why"] = "timeout"; return out
    if not os.path.exists(os.path.join(d, "record.json")):
        out["why"] = "no record"; return out
    if not os.path.exists(os.path.join(d, "rows.csv")):
        out["why"] = "no rows"; return out
    rec = json.load(open(os.path.join(d, "record.json")))
    out["falls"] = len(rec.get("falls") or [])
    if out["falls"]:
        out["why"] = f"{out['falls']} falls ({rec.get('result')})"; return out
    got = applied(d)
    if any(vec) and (got is None or len(got) != len(vec) or max(abs(a - b) for a, b in zip(got, vec)) > 2e-5):
        out["why"] = "offsets not applied"; return out
    try:
        g = replay_gap.load(d)
    except Exception as e:   # noqa: BLE001 -- a broken replay is a penalty, not a crash
        out["why"] = f"gap: {e!r}"[:80]; return out
    if not (g["all"]["roll"] and g["all"]["pitch"]):
        out["why"] = "too few samples"; return out
    out.update(ok=True, gap=g)
    return out


def J_of(res, scope="all"):
    """mean over the runs and the two axes of the per-sample rmse in `scope`; a failed run counts PENALTY per axis"""
    v = []
    for r in res.values():
        for ax in ("roll", "pitch"):
            s = r["gap"][scope][ax] if r["ok"] else None
            v.append(s["rmse"] if s else (PENALTY if not r["ok"] else float("nan")))
    v = [x for x in v if x == x]
    return round(sum(v) / len(v), 4) if v else float("nan")


def evaluate(label, vec, runs, insts, outdir, prefix):
    """the replays of one candidate on `runs` (in parallel, one instance each); an infrastructure miss is retried once"""
    t0 = time.time()

    def one(run, k):
        tag, enc = f"{prefix}_{run}", wire(vec)
        for attempt in (1, 2):
            rc = replay(run, enc, k, tag, outdir)
            r = score_run(os.path.join(SIM, "logs", "replay", tag), vec, rc)
            if r["ok"] or not r["why"].startswith(FIXED_INFRA) or attempt == 2:
                break
            print(f"   [{label}] {run} on {k}: {r['why']} -> retry", flush=True)
        with contextlib.suppress(OSError):
            open(os.path.join(SIM, "logs", "replay", tag, "enc_label.txt"), "w").write(label + "\n")
        r["tag"], r["attempts"] = tag, attempt
        return run, r

    with ThreadPoolExecutor(len(runs)) as ex:
        res = dict(f.result() for f in [ex.submit(one, run, k) for run, k in zip(runs, insts)])
    return res, round(time.time() - t0, 1)


def slim(res):
    """the per-run record kept in trials.jsonl (no per-sample data)"""
    out = {}
    for run, r in res.items():
        q = {"ok": r["ok"], "why": r["why"], "falls": r["falls"], "tag": r.get("tag"), "attempts": r.get("attempts")}
        if r["ok"]:
            g = r["gap"]
            q.update({s: g[s] for s in ("all", "moving", "standing")}, balance=g["balance"], phases=g["phases"])
        out[run] = q
    return out


# ── fit ─────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def cleanup_all():
    for p in list(_procs):
        with contextlib.suppress(ProcessLookupError):
            os.killpg(p.pid, signal.SIGTERM)
    for k in sorted(_used):
        with contextlib.suppress(Exception):
            stop_instance(k)


def fitdir(study):
    d = os.path.join(SIM, "logs", "replay_fit", study)
    os.makedirs(d, exist_ok=True)
    return d


def cmd_fit(a):
    import warnings
    import optuna
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    warnings.filterwarnings("ignore", category=optuna.exceptions.ExperimentalWarning)
    warnings.filterwarnings("ignore", message="Fixed parameter")   # P6's ankle d -0.061 sits outside the +-0.04 box on purpose
    out = fitdir(a.study)
    sampler = optuna.samplers.TPESampler(n_startup_trials=a.startup, multivariate=True, constant_liar=True, seed=SEED)
    study = optuna.create_study(study_name=a.study, storage=f"sqlite:///{out}/study.db", sampler=sampler, load_if_exists=True)
    for t in study.get_trials(deepcopy=False, states=(optuna.trial.TrialState.RUNNING,)):
        study.tell(t.number, state=optuna.trial.TrialState.FAIL)   # an interrupted earlier session
    if not study.trials:
        for key in REFS:
            study.enqueue_trial(params_of(ref_vec(key)), user_attrs={"ref": key})
    nslot = min(a.slots, len(INSTANCES) // len(FIT))
    blocks = [INSTANCES[i * len(FIT):(i + 1) * len(FIT)] for i in range(nslot)]
    free, inflight, maxin = list(range(nslot)), {}, nslot
    jl = open(os.path.join(out, "trials.jsonl"), "a")
    done = lambda: [t for t in study.get_trials(deepcopy=False) if t.state == optuna.trial.TrialState.COMPLETE]
    dirs = {}   # trial number -> its replay tags (for KEEP)
    print(f">>> fit {a.study}: {len(NAMES)} params {NAMES}, FIT {FIT}, budget {a.budget}, {nslot} slots x {len(FIT)} instances "
          f"{blocks}, MemAvailable {mem_avail_gb():.1f} GB", flush=True)
    ex = ThreadPoolExecutor(nslot)
    try:
        while True:
            n_done = len(done())
            while free and len(inflight) < maxin and n_done + len(inflight) < a.budget:
                ram = mem_avail_gb()
                if ram < MIN_RAM_GB and maxin > 1 and inflight:
                    maxin -= 1
                    print(f"!! MemAvailable {ram:.1f} GB < {MIN_RAM_GB}: {maxin} slots from now", flush=True)
                    break
                t = study.ask()
                p = {n: t.suggest_float(n, -hw, hw, step=STEP) for n, (g, part, hw) in zip(NAMES, PARAMS)}
                p = {n: round(x, 6) + 0.0 for n, x in p.items()}
                s = free.pop(0)
                label = f"c{t.number:03d}"
                fut = ex.submit(evaluate, label, vector(p), FIT, blocks[s], out, f"{a.study}_{label}")
                inflight[fut] = (t, p, s, label)
            if not inflight:
                break
            fin, _ = wait(list(inflight), return_when=FIRST_COMPLETED)
            for f in fin:
                t, p, s, label = inflight.pop(f)
                free.append(s)
                res, wall = f.result()
                J = J_of(res)
                study.tell(t, J)
                ref = t.user_attrs.get("ref")
                rec = {"n": t.number, "label": label, "ref": ref, "params": p, "vec13": vector(p)[:13], "J": J,
                       "J_moving": J_of(res, "moving"), "J_standing": J_of(res, "standing"), "wall_s": wall, "runs": slim(res),
                       "time": time.strftime("%H:%M:%S")}
                jl.write(json.dumps(rec) + "\n"); jl.flush()
                dirs[t.number] = [r.get("tag") for r in res.values()]
                best = study.best_trial
                bad = ", ".join(f"{run} {r['why']}" for run, r in res.items() if not r["ok"])
                print(f"{rec['time']} {label}{' [' + ref + ']' if ref else ''} J {J:.3f} (mov {rec['J_moving']:.3f}, std {rec['J_standing']:.3f})"
                      f" {wall:.0f} s | " + " ".join(f"{n.replace('ankle_', 'a').replace('hip_', 'h')}={1000 * x:+.1f}" for n, x in p.items())
                      + (f" | FAILED: {bad}" if bad else "") + f" | best c{best.number:03d} {best.value:.3f} | done {len(done())}/{a.budget},"
                      f" RAM {mem_avail_gb():.1f} GB", flush=True)
                # disk: only the KEEP best candidates keep their replay dirs
                top = {x.number for x in sorted(done(), key=lambda x: x.value)[:KEEP]}
                for n in [n for n in dirs if n not in top]:
                    for tag in dirs.pop(n):
                        if tag and tag.startswith(a.study + "_c"):
                            shutil.rmtree(os.path.join(SIM, "logs", "replay", tag), ignore_errors=True)
    except KeyboardInterrupt:
        print("!! interrupted: stopping our instances", flush=True)
        cleanup_all()
        raise
    finally:
        ex.shutdown(wait=False, cancel_futures=True)
    b = study.best_trial
    print(f">>> best c{b.number:03d} J {b.value:.3f}: {wire(vector(b.params))}")


# ── final: the three variants on all four runs, + the jitter probe ─────────────────────────────────────────────────────────────────
def trials(study):
    f = os.path.join(SIM, "logs", "replay_fit", study, "trials.jsonl")
    return [json.loads(l) for l in open(f)] if os.path.exists(f) else []


def best_of(study):
    T = [t for t in trials(study) if t["J"] == t["J"]]
    return min(T, key=lambda t: t["J"]) if T else None


def cmd_final(a):
    out = fitdir(a.study)
    b = best_of(a.study)
    vfit = [float(x) for x in a.vec.split()] if a.vec else vector(b["params"])
    variants = [("zero", "zero", ref_vec("P0")), ("P6", "P6", ref_vec("P6")), ("fit", wire(vfit), vfit)]
    jobs = [(run, vn, enc, v) for run in FIT + HOLD for vn, enc, v in variants]
    assert len(jobs) <= len(INSTANCES)
    print(f">>> final {a.study}: best {b and b['label']} J {b and b['J']}; {len(jobs)} replays on {INSTANCES[:len(jobs)]}, "
          f"MemAvailable {mem_avail_gb():.1f} GB", flush=True)

    def one(job, k):
        run, vn, enc, v = job
        tag = f"prebag_{run}_{vn}"
        for attempt in (1, 2):
            rc = replay(run, enc, k, tag, out)
            r = score_run(os.path.join(SIM, "logs", "replay", tag), v, rc)
            if r["ok"] or not r["why"].startswith(FIXED_INFRA) or attempt == 2:
                break
        if vn == "fit":
            with contextlib.suppress(OSError):
                open(os.path.join(SIM, "logs", "replay", tag, "enc_label.txt"), "w").write("fit\n")
            if r["ok"]:
                r["gap"]["enc"] = "fit"
        r["tag"] = tag
        return (run, vn), r

    try:
        with ThreadPoolExecutor(len(jobs)) as ex:
            res = dict(f.result() for f in [ex.submit(one, j, k) for j, k in zip(jobs, INSTANCES)])
        fin = {"best": b, "vec_fit": vfit, "runs": {f"{run}|{vn}": slim({run: r})[run] for (run, vn), r in res.items()}}
        json.dump(fin, open(os.path.join(out, "final.json"), "w"), indent=1)
        for (run, vn), r in sorted(res.items()):
            print(f"   {run:16s} {vn:4s} " + (f"all roll {r['gap']['all']['roll']['rmse']:.3f} pitch {r['gap']['all']['pitch']['rmse']:.3f}"
                                             if r["ok"] else f"FAILED {r['why']}"), flush=True)
        if a.jitter:
            rng = random.Random(SEED)
            a.jitter = nslot = min(a.jitter, len(INSTANCES) // len(FIT))   # one instance block per jitter candidate, all at once
            cands = []
            for i in range(a.jitter):
                p = {n: round(x + rng.choice((-1, 1)) * JITTER, 6) + 0.0 for n, x in b["params"].items()}
                cands.append((f"j{i:02d}", p))
            jres = []
            with ThreadPoolExecutor(nslot) as ex:
                futs = [ex.submit(evaluate, lab, vector(p), FIT, INSTANCES[i * len(FIT):(i + 1) * len(FIT)], out,
                                  f"{a.study}_{lab}") for i, (lab, p) in enumerate(cands)]
                for (lab, p), f in zip(cands, futs):
                    r, wall = f.result()
                    jres.append({"label": lab, "params": p, "J": J_of(r), "J_moving": J_of(r, "moving"), "J_standing": J_of(r, "standing"),
                                 "runs": slim(r)})
                    print(f"   jitter {lab}: J {jres[-1]['J']:.3f} (best {b['J']:.3f})", flush=True)
                    for q in r.values():
                        shutil.rmtree(os.path.join(SIM, "logs", "replay", q["tag"]), ignore_errors=True)
            json.dump(jres, open(os.path.join(out, "jitter.json"), "w"), indent=1)
    except KeyboardInterrupt:
        cleanup_all()
        raise


# ── report ──────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def cmd_report(a):
    out = os.path.join(SIM, "logs", "replay_fit", a.study)
    T = [t for t in trials(a.study) if t["J"] == t["J"]]
    fin = json.load(open(os.path.join(out, "final.json")))
    b = fin["best"]
    vfit = fin["vec_fit"]
    P = print
    deg = lambda r: math.degrees(r)
    # 1. the vector
    P(f"### Fitted vector (best of {len(T)} candidates: {b['label']}, J {b['J']:.3f} deg on the fit runs)\n")
    P("| joint | offset rad | offset deg |\n|---|---|---|")
    for i in EP.ENC_JOINTS:
        P(f"| {EP.JOINTS[i]} | {vfit[i]:+.5f} | {deg(vfit[i]):+.2f} |")
    P("| arms (13..26) | 0 | 0 |\n")
    P("wire: `" + wire(vfit) + "`\n")
    # 2. the params + identifiability
    best = min(t["J"] for t in T)
    near = [t for t in T if t["J"] <= 1.05 * best]
    top10 = sorted(T, key=lambda t: t["J"])[:10]
    P(f"### Parameters and how flat the optimum is ({len(near)} of {len(T)} candidates within 5 % of the best J {best:.3f}, "
      f"i.e. J <= {1.05 * best:.3f})\n")
    P("| parameter | box rad | best rad (deg) | within-5 % set min .. max rad | top-10 min .. max rad |\n|---|---|---|---|---|")
    for n, (g, part, hw) in zip(NAMES, PARAMS):
        v = [t["params"][n] for t in near]; w = [t["params"][n] for t in top10]
        P(f"| {n} | +-{hw:.3f} | {b['params'][n]:+.4f} ({deg(b['params'][n]):+.2f}) | {min(v):+.4f} .. {max(v):+.4f} "
          f"(spread {100 * (max(v) - min(v)) / (2 * hw):.0f} % of the box) | {min(w):+.4f} .. {max(w):+.4f} |")
    P("\n| rank | cand | J all | J moving | J standing | " + " | ".join(NAMES) + " |\n|" + "---|" * (5 + len(NAMES)))
    for i, t in enumerate(sorted(T, key=lambda t: t["J"])[:12]):
        P(f"| {i + 1} | {t['label']}{' ' + t['ref'] if t.get('ref') else ''} | {t['J']:.3f} | {t['J_moving']:.3f} | {t['J_standing']:.3f} | "
          + " | ".join(f"{1000 * t['params'][n]:+.1f}" for n in NAMES) + " |")
    for t in T:
        if t.get("ref"):
            rk = 1 + sorted(x["J"] for x in T).index(t["J"])
            P(f"\n{t['ref']} ({t['label']}): J {t['J']:.3f}, rank {rk} of {len(T)}")
    fails = [t for t in T if any(not r["ok"] for r in t["runs"].values())]
    P(f"\ncandidates with a failed run (penalty {PENALTY}): {len(fails)}" + (": " + ", ".join(
        f"{t['label']} (" + "; ".join(f"{k} {r['why']}" for k, r in t['runs'].items() if not r['ok']) + ")" for t in fails) if fails else ""))
    near10 = [t for t in T if t["J"] <= 1.10 * best]
    P(f"\nwithin 10 % of the best: {len(near10)} of {len(T)}")
    jf = os.path.join(out, "jitter.json")
    if os.path.exists(jf):
        J = json.load(open(jf))
        js = [j["J"] for j in J]
        mj = sum(js) / len(js); sj = math.sqrt(sum((x - mj) ** 2 for x in js) / max(1, len(js) - 1))
        P(f"\njitter probe (every parameter of the best +- {JITTER} rad, random sign; the rig's chaos at fixed physics): J "
          + ", ".join(f"{x:.3f}" for x in js) + f" -> mean {mj:.3f}, sd {sj:.3f} ({100 * sj / mj:.1f} %), vs the best {b['J']:.3f}")
        P("\n| run | sim balance stand roll / pitch: best, then the jitter candidates |\n|---|---|")
        for run in FIT:
            P(f"| {run} | " + ", ".join(f"{q[0]:+.2f} / {q[1]:+.2f}" for q in [b["runs"][run]["balance"]["sim"]] + [j["runs"][run]["balance"]["sim"] for j in J]) + " |")
    try:   # a smooth look through the chaos: J ~ a + sum_i (b_i x_i + q_i x_i^2) over all candidates, least squares
        import numpy as np
        X = np.array([[1000 * t["params"][n] for n in NAMES] for t in T]); y = np.array([t["J"] for t in T])
        A = np.hstack([np.ones((len(y), 1)), X, X ** 2]); coef = np.linalg.lstsq(A, y, rcond=None)[0]
        res = y - A @ coef; s2 = (res ** 2).sum() / (len(y) - A.shape[1]); se = np.sqrt(np.diag(s2 * np.linalg.inv(A.T @ A)))
        k = len(NAMES)
        P(f"\nsurrogate J = a + sum (b_i x_i + q_i x_i^2), x in mrad, {len(y)} candidates: residual sd {math.sqrt(s2):.3f}, "
          f"R2 {1 - (res ** 2).sum() / ((y - y.mean()) ** 2).sum():.2f}\n")
        P("| parameter | b (per mrad) | q (per mrad^2) | t of q | vertex -b / 2q mrad |\n|---|---|---|---|---|")
        for i, n in enumerate(NAMES):
            bb, q, sq = coef[1 + i], coef[1 + k + i], se[1 + k + i]
            P(f"| {n} | {bb:+.4f} | {q:+.5f} | {q / sq:+.1f} | " + (f"{-bb / (2 * q):+.1f}" if q / sq > 2 else "— (no significant bowl)") + " |")
        f = lambda x: float(np.hstack([1, x, np.square(x)]) @ coef)
        P(f"\nsurrogate J at zero {f(np.zeros(k)):.3f}, P6 {f(np.array([1000 * params_of(ref_vec('P6'))[n] for n in NAMES])):.3f}, "
          f"the best {f(np.array([1000 * b['params'][n] for n in NAMES])):.3f}")
    except ImportError:
        P("\n(numpy missing: no surrogate)")
    # 3. the rmse table zero / P6 / fit
    P("\n### rmse per run, deg (per robot sample; each side relative to its own balance stand)\n")
    P("| run | set | variant | roll all | roll moving | roll standing | pitch all | pitch moving | pitch standing |\n|" + "---|" * 9)
    agg = {}
    for run in FIT + HOLD:
        for vn in ("zero", "P6", "fit"):
            r = fin["runs"][f"{run}|{vn}"]
            if not r["ok"]:
                P(f"| {run} | {'fit' if run in FIT else 'HELD-OUT'} | {vn} | FAILED {r['why']} |"); continue
            c = [r[s][ax]["rmse"] if r[s][ax] else float("nan") for ax in ("roll", "pitch") for s in ("all", "moving", "standing")]
            agg.setdefault((run in FIT, vn), []).append(c)
            P(f"| {run} | {'fit' if run in FIT else '**HELD-OUT**'} | {vn} | " + " | ".join(f"{x:.2f}" for x in c) + " |")
    P("\n| mean over | variant | roll all | roll moving | roll standing | pitch all | pitch moving | pitch standing | J (all) |\n|" + "---|" * 9)
    for isfit, nm in ((True, "the 3 fit runs"), (False, "the held-out run")):
        for vn in ("zero", "P6", "fit"):
            rows = agg.get((isfit, vn))
            if rows:
                m = [sum(x) / len(x) for x in zip(*rows)]
                P(f"| {nm} | {vn} | " + " | ".join(f"{x:.2f}" for x in m) + f" | {(m[0] + m[3]) / 2:.3f} |")
    # 4. balance stand: absolute lean before the switch
    P("\n### The balance stand before the switch, absolute (median of MovementModule's 1 Hz LEAN lines), deg roll / pitch\n")
    P("| run | robot | sim zero | sim P6 | sim fit |\n|---|---|---|---|---|")
    for run in FIT + HOLD:
        cells = []
        for vn in ("zero", "P6", "fit"):
            r = fin["runs"][f"{run}|{vn}"]
            cells.append(f"{r['balance']['sim'][0]:+.2f} / {r['balance']['sim'][1]:+.2f}" if r["ok"] else "—")
        rb = next(fin["runs"][f"{run}|{vn}"]["balance"]["robot"] for vn in ("zero", "P6", "fit") if fin["runs"][f"{run}|{vn}"]["ok"])
        P(f"| {run} | {rb[0]:+.2f} / {rb[1]:+.2f} | " + " | ".join(cells) + " |")
    # 5. per phase: replay_gap's own tables
    P("\n### Per phase (tools/replay_gap.py on logs/replay/prebag_<run>_{zero,P6,fit})\n")
    for run in FIT + HOLD:
        ds = [os.path.join(SIM, "logs", "replay", f"prebag_{run}_{vn}") for vn in ("zero", "P6", "fit")]
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            replay_gap.report([replay_gap.load(d) for d in ds])
        P(("**HELD-OUT run:**\n\n" if run in HOLD else "") + buf.getvalue())


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fit"); f.add_argument("--study", default="prebag"); f.add_argument("--budget", type=int, default=72)
    f.add_argument("--slots", type=int, default=4); f.add_argument("--startup", type=int, default=14)
    g = sub.add_parser("final"); g.add_argument("--study", default="prebag"); g.add_argument("--jitter", type=int, default=0)
    g.add_argument("--vec", default="", help="27 numbers instead of the study's best")
    r = sub.add_parser("report"); r.add_argument("--study", default="prebag")
    a = ap.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    {"fit": cmd_fit, "final": cmd_final, "report": cmd_report}[a.cmd](a)


if __name__ == "__main__":
    main()
