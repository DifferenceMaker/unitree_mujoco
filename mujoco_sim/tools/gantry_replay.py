#!/usr/bin/env python3
"""gantry_replay.py --plant <plant json | stock> [--hang weld|swing] [--recs DIR] [--only name,...] -- the HANGING-ROBOT check of a
plant (2026-12-07): replay the gantry identification's recorded commands on the plant's model, the robot hung as on the gantry, and
read the simulated recording with the SAME analysis as the robot's (MovementModule/Utils/joint_excite.py --analyse).

Why: tools/plant_fit_cl.py fits a plant on walking; there friction on one joint trades against another. On the gantry every joint
moved alone (2026-12-07: knee 1.97 / 2.39 Nm measured, n3best 0.79; hip roll 1.55 / 1.69, n3best 2.66). A plant that is right must
give back, joint by joint, what the robot gave: the friction of the slow triangle, the stick band, and on the joints with a clean
chirp (knee, hip yaw, torso) the natural frequency and damping.

The replay, per recording (joint_excite_<joint>_<stamp>.npz: 50 Hz commands of ONE joint, 474 Hz states of all 27):
  model    the plant's body through tools/plant_variant.py (frictionloss, damping, armature, masses: plant_fit_cl.rig_args, the
           exam's own mapping), contacts off (nothing touches a hanging robot).
  hang     weld  = the torso fixed in space (default): the legs and the pelvis hang from the torso joint, nothing swings.
           swing = the torso held at the two shoulders by ball joints: it can pitch (the fore-aft swing the hip pitch excites).
  start    every joint at the pose the robot had when its test began; the other 26 joints hold that pose, as the robot's did.
  motor    the simulator bridge's law at 500 Hz (simulate_r2s unitree_sdk2_bridge.h pd_from), on the reading the motor sees:
               T0 = kp (u(t - delay) - q_read) - kd dq            u = the recorded target, zero-order hold
               T  = gain * T0, less the play band (T - kp clip(T / kp, -b, b)), less the gear loss  mu |T| tanh(dq / 0.05)
               frictionloss = F0 + stiction |T|                   (MuJoCo's friction constraint: it holds a joint at rest)
               q_read = q + play offset + flex k * (T low-passed at 20 ms)
           Worked: n3best's knee, gain 1.23: a 0.05 rad step asks 300 * 0.05 = 15 Nm, the link gets 18.5 Nm.
  output   logs/gantry_replay/<plant>_<hang>/<recording>.npz in the robot's format, so joint_excite.analyse reads both.

Prints robot | sim per joint: friction (Nm), stick band (mrad), torque delay (ms), low-frequency gain, and the chirp fit where the
robot's own fit is clean. Nothing here runs a rig, a policy or the exam; it only steps MuJoCo in this process.

  PY=~/miniconda3/envs/isaacsim/bin/python
  $PY tools/gantry_replay.py --plant results/plant_fit_cl_n3best.json
  $PY tools/gantry_replay.py --plant logs/plant_fit_cl/base_g1_fric.json --only L_knee,R_knee
"""
import argparse
import glob
import json
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ROOT = os.path.abspath(os.path.join(HERE, ".."))
H12 = os.path.abspath(os.path.join(ROOT, "..", "unitree_robots", "h1_2"))
JE_DIR = os.path.expanduser("~/Projects/robot_projects/repos/Aspired_Robot_Project/MovementModule/Utils")
RECS = os.path.expanduser("~/robot_recordings/gantry_2026-12-07")
# the recording per joint that counts (arms clear of the hips where the run was repeated); 112046 = an aborted start
USE = {"L_ankle_pitch": "112630", "R_ankle_pitch": "113804", "L_ankle_roll": "113922", "R_ankle_roll": "114040", "L_knee": "114159",
       "R_knee": "114319", "L_hip_yaw": "121402", "R_hip_yaw": "121522", "L_hip_pitch": "122049", "R_hip_pitch": "122211",
       "L_hip_roll": "123202", "R_hip_roll": "123321", "torso": "122330"}
N = 27
ARM_KP, ARM_KD = 40.0, 3.0                                   # .global/configs/arm_gains_mapping.py DEFAULT_KP / DEFAULT_KD
GRP = [0, 0, 0, 1, 2, 2, 3, 3, 3, 4, 5, 5]                   # motor -> (hips, knees, ankles) x (left, right), as the bridge's grp[]
SHOULDER = ((0.0, 0.148, 0.423), (0.0, -0.148, 0.423))       # swing: the two strap points in the torso's frame (m) = the shoulder joints


def six(s, default):
    """'h,k,a' or six values -> 6 (hips, knees, ankles) x (L, R)"""
    if not s:
        return [default] * 6
    v = [float(x) for x in s.split(",")]
    return v + v if len(v) == 3 else v


def pairs(s):
    """'idx:value,...' -> {idx: value}"""
    return {int(a): float(b) for a, b in (it.split(":") for it in filter(None, (s or "").split(",")))}


def plant_model(plant, hang, tag, loop_ms=0.0):
    """-> (MjModel, the bridge-side numbers of the plant). stock = the rig's own model, no plant terms.
    loop_ms (2026-12-08): the plant's delay_ms is the WHOLE loop of a walk (control loop + motor path); the gantry recording has no
    policy in the loop, so the hanging replay holds the target for delay_ms - loop_ms (the motor path alone). 0 = the whole delay."""
    import mujoco
    import plant_fit_cl as F
    if plant == "stock":
        scene, a = os.path.join(H12, "scene_comx06_armature_hand790_desk.xml"), {}
    else:
        pv, rr = F.rig_args(F.load_params(plant), tag, 1.0)
        out = subprocess.run([sys.executable, os.path.join(HERE, "plant_variant.py")] + pv, capture_output=True, text=True, check=True)
        scene = os.path.join(H12, out.stdout.split()[0])
        a = dict(zip(rr[0::2], rr[1::2]))
        if loop_ms > 0:                                              # the motor path's share, in the rig's 2 ms frames
            a["--delay"] = str(max(int(math.floor((F.load_params(plant)["delay_ms"] - loop_ms) / 2.0 + 0.5)), 0))
    spec = mujoco.MjSpec.from_file(scene)
    if plant != "stock":                                             # the variant's two files: read, no longer needed
        for f in (scene, os.path.join(H12, os.path.basename(scene).replace("scene_", "h1_2_").replace("_desk.xml", ".xml"))):
            try:
                os.remove(f)
            except OSError:
                pass
    if hang == "weld":
        e = spec.add_equality(); e.type = mujoco.mjtEq.mjEQ_WELD; e.objtype = mujoco.mjtObj.mjOBJ_BODY
        e.name1, e.name2 = "torso_link", "world"
    else:
        for anchor in SHOULDER:
            e = spec.add_equality(); e.type = mujoco.mjtEq.mjEQ_CONNECT; e.objtype = mujoco.mjtObj.mjOBJ_BODY
            e.name1, e.name2 = "torso_link", "world"
            e.data[:3] = anchor
    m = spec.compile()
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    bridge = {"delay": int(a.get("--delay", 0)) * m.opt.timestep, "gain": six(a.get("--gain"), 1.0), "loss": six(a.get("--gear"), 0.0),
              "stic": six(a.get("--stiction"), 0.0), "flex": pairs(a.get("--flex")), "play": pairs(a.get("--play"))}
    return m, bridge


def replay(m, bridge, rec, je, hang):
    """one recording on the model -> (cmd rows, state rows) in the recording's format and clock"""
    import mujoco
    z = np.load(rec, allow_pickle=False)
    meta = json.loads(str(z["meta"]))
    j, c, s = meta["joint"], z["cmd"], z["state"]
    tc, target = c[:, 0], c[:, 1]
    q_init = s[np.searchsorted(s[:, 0], tc[0]), 2:2 + N].copy()      # the pose the robot had when the test began
    kp = np.r_[je.KP, [ARM_KP] * (N - 13)]
    kd = np.r_[je.KD, [ARM_KD] * (N - 13)]
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    b = m.body("torso_link").id                                      # the hang holds the torso at its pose of the model's default
    p_star, R_star = d.xpos[b].copy(), d.xmat[b].reshape(3, 3).copy()  # configuration (the equality's reference): put the base so
    d.qpos[7:7 + N] = q_init                                         # that, with the measured joints, the torso is exactly there
    mujoco.mj_forward(m, d)
    Rc = R_star @ d.xmat[b].reshape(3, 3).T
    pel = m.body("pelvis").id
    d.qpos[0:3] = p_star + Rc @ (d.xpos[pel] - d.xpos[b])
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, (Rc @ d.xmat[pel].reshape(3, 3)).flatten())
    d.qpos[3:7] = quat
    mujoco.mj_forward(m, d)
    assert np.abs(d.xpos[b] - p_star).max() < 1e-6, "the torso is not at the hang's reference pose"
    fl0 = m.dof_frictionloss.copy()
    dt, t0, t1 = m.opt.timestep, tc[0] - 0.5, tc[-1] + 0.5
    play_off, flex_tau = np.zeros(N), np.zeros(N)
    states, t, k = [], t0, 0
    gain = np.r_[[bridge["gain"][g] for g in GRP], np.ones(N - 12)]
    loss = np.r_[[bridge["loss"][g] for g in GRP], np.zeros(N - 12)]
    stic = np.r_[[bridge["stic"][g] for g in GRP], np.zeros(N - 12)]
    play = np.zeros(N); flex = np.zeros(N)
    for i, v in bridge["play"].items():
        play[i] = v
    for i, v in bridge["flex"].items():
        flex[i] = v
    u = q_init.copy()
    try:
        while t < t1:
            while k < len(tc) and tc[k] + bridge["delay"] <= t:      # zero-order hold of the recorded target, the plant's delay later
                u[j] = target[k]; k += 1
            q, dq = d.qpos[7:7 + N], d.qvel[6:6 + N]
            q_read = q + play_off + flex * flex_tau
            T = gain * (kp * (u - q_read) - kd * dq)
            T0 = T + kp * gain * play_off                            # the play: the PD closed on a reading that held the last offset
            po = np.where(play > 0, np.clip(T0 / np.maximum(kp * gain, 1e-9), -play, play), 0.0)
            T = np.where(play > 0, T0 - kp * gain * po, T)
            play_off = po
            T = T - loss * np.abs(T) * np.tanh(dq / 0.05)
            m.dof_frictionloss[6:6 + N] = fl0[6:6 + N] + stic * np.abs(T)
            flex_tau += 0.1 * (T - flex_tau)
            d.ctrl[:N] = np.clip(T, m.actuator_ctrlrange[:N, 0], m.actuator_ctrlrange[:N, 1])
            mujoco.mj_step(m, d)
            t += dt
            states.append(np.r_[t, (t % 100.0) * 1000.0, d.qpos[7:7 + N] + play_off + flex * flex_tau, d.qvel[6:6 + N], d.ctrl[:N], d.qvel[3:6]])
    finally:
        m.dof_frictionloss[:] = fl0
    return meta, c, np.asarray(states)


def row(r):
    """the comparable numbers of one analysed recording"""
    t, f, fr = r.get("triangle") or {}, r.get("fit") or {}, r.get("frf")
    return {"fric": t.get("tau_c_nm"), "stick": None if t.get("stick_rad") is None else 1e3 * t["stick_rad"], "delay": r.get("tau_ms"),
            "g0": None if not fr else fr["gain"][0], "fn": f.get("fn_hz"), "zeta": f.get("zeta"), "cost": f.get("cost"),
            "scale": r.get("scale_min")}


# ── the gantry term of the plant fit (2026-12-07): how far the hung simulated robot is from the hung real one ─────────────────────
# one entry per (joint, quantity) = ((sim - robot) / scale)^2, capped at 16 as the walk score's entries; JG = their mean.
#   friction, stick band   every joint, scale 15 % of the robot's value (two runs of one joint differ by 4 .. 10 %)
#   torque delay           ONE entry: the mean over the joints (one plant parameter), scale 1.5 ms
#   low-frequency gain     joints whose chirp ran at full amplitude (not hip pitch / roll: the body swings), scale 0.05
#   fn, damping ratio      joints whose own chirp fit is clean and under-damped (damping < 0.5: knees, hip yaws), scale 7 % / 0.05
# the torso keeps friction and stick only: no plant parameter moves its dynamics under a held torso.
# Worked: the left knee's fn 6.41 Hz in the plant vs 5.74 Hz measured -> ((6.41 - 5.74) / (0.07 x 5.74))^2 = 2.8.
SCALE = {"fric": ("rel", 0.15), "stick": ("rel", 0.15), "delay": ("abs", 1.5), "g0": ("abs", 0.05), "fn": ("rel", 0.07), "zeta": ("abs", 0.05)}
CAP_G = 16.0


def gantry_score(table):
    """-> (JG, {joint|quantity: entry})"""
    E = {}
    for jn, v in table.items():
        R, S = v["robot"], v["sim"]
        keys = ["fric", "stick"]
        if jn != "torso" and (R["scale"] or 0) >= 0.99:
            keys.append("g0")
            if v["chirp_clean"] and (R["zeta"] or 9) < 0.5:
                keys += ["fn", "zeta"]
        for k in keys:
            if R[k] is None:
                continue
            kind, sc = SCALE[k]
            den = sc * abs(R[k]) if kind == "rel" else sc
            E[f"{jn}|{k}"] = CAP_G if S[k] is None or not math.isfinite(S[k]) else float(min(((S[k] - R[k]) / den) ** 2, CAP_G))
    dl = [(v["sim"]["delay"], v["robot"]["delay"]) for v in table.values() if v["sim"]["delay"] is not None and v["robot"]["delay"] is not None]
    if dl:
        E["all|delay"] = float(min(((np.mean([a for a, _ in dl]) - np.mean([b for _, b in dl])) / SCALE["delay"][1]) ** 2, CAP_G))
    return (float(np.mean(list(E.values()))) if E else None), E


def robot_row(rec, je):
    """the robot's analysed numbers of a recording, kept beside the sim copies (the recording never changes)"""
    cache = os.path.join(ROOT, "logs", "gantry_replay", "robot_rows.json")
    key = f"{os.path.basename(rec)}:{os.path.getsize(rec)}"
    try:
        C = json.load(open(cache))
    except (OSError, ValueError):
        C = {}
    if key not in C:
        C[key] = row(je.analyse(rec))
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        tmp = f"{cache}.{os.getpid()}.tmp"
        json.dump(C, open(tmp, "w"), indent=1); os.replace(tmp, cache)
    return C[key]


FJ_OF = {"hip_yaw": "hy", "hip_pitch": "hp", "hip_roll": "hr", "knee": "kn", "ankle_pitch": "ap", "ankle_roll": "ar"}


def fj_key(jn):
    return "fj_torso" if jn == "torso" else f"fj_{FJ_OF[jn[2:]]}_{jn[0].lower()}"


def fmt(v, w=6, p=2):
    return " " * (w - 1) + "-" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:{w}.{p}f}"


def run_table(plant, hang, tag, recs, joints, je, keep=True, name="", loop_ms=0.0):
    """every joint's recording replayed on the plant -> ({joint: {robot, sim, chirp_clean}}, the bridge numbers)"""
    import tempfile
    m, bridge = plant_model(plant, hang, tag, loop_ms)
    out = os.path.join(ROOT, "logs", "gantry_replay", f"{name}_{hang}") if keep else tempfile.mkdtemp(prefix="gty_")
    os.makedirs(out, exist_ok=True)
    table = {}
    try:
        for jn in joints:
            rec = glob.glob(os.path.join(recs, f"joint_excite_{jn}_*_{USE[jn]}.npz"))
            if not rec:
                print(f"{jn:15s} | no recording {USE[jn]} in {recs}", file=sys.stderr); continue
            meta, c, st = replay(m, bridge, rec[0], je, hang)
            p = os.path.join(out, os.path.basename(rec[0]))
            (np.savez_compressed if keep else np.savez)(p, meta=json.dumps({**meta, "sim_plant": name, "sim_hang": hang}), cmd=c, state=st)
            R, S = robot_row(rec[0], je), row(je.analyse(p))
            clean = R["cost"] is not None and R["cost"] <= 0.01 and (R["scale"] or 0) >= 0.99      # the robot's own chirp fit is usable
            table[jn] = {"robot": R, "sim": S, "chirp_clean": bool(clean)}
            if not keep:
                os.remove(p)
    finally:
        if not keep:
            import shutil
            shutil.rmtree(out, ignore_errors=True)
    return table, bridge


def solve_friction(a):
    """the like-for-like friction pins: the slow-triangle analysis reads a joint's friction low when the stick band is a large part
    of the stroke (the ankle: 2 x 0.03 rad of a 0.10 rad stroke), on the robot and in the sim alike. So the pin is not the robot's
    analysed number but the model friction at which the SIM's analysed number equals it."""
    sys.path.insert(0, JE_DIR)
    import joint_excite as je
    J = json.load(open(a.plant))
    P = J["best"]["params"] if "best" in J else J.get("params", J)
    tmp = a.solve_friction + ".work.json"
    best = {}                                                # joint -> (|sim / robot - 1|, friction): the best round is kept, since
    for it in range(5):                                      # past the stroke's reach the reading FALLS as the friction rises
        json.dump({"params": P}, open(tmp, "w"), indent=1)   # (ankle roll: a band of 2 x 0.04 rad does not fit a 0.10 rad stroke)
        table, _ = run_table(tmp, a.hang, a.tag or "gtysolve", a.recs, list(USE), je, keep=False)
        for jn, v in table.items():
            r, s_, k = v["robot"]["fric"], v["sim"]["fric"], fj_key(jn)
            e = abs(s_ / r - 1.0)
            if jn not in best or e < best[jn][0]:
                best[jn] = (e, P[k])
            P[k] = float(min(max(best[jn][1] * (r / s_) ** 0.7 if e == best[jn][0] else 0.5 * (P[k] + best[jn][1]), 0.7 * r), 1.5 * r))
        print(f"round {it}: " + " ".join(f"{fj_key(jn)[3:]} {best[jn][1]:.2f} ({best[jn][0] * 100:.0f}%)" for jn in table), flush=True)
    for jn, (e, f) in best.items():
        P[fj_key(jn)] = float(f)
    os.remove(tmp)
    json.dump({"params": P}, open(a.solve_friction, "w"), indent=1)
    print(f"wrote {a.solve_friction}")


def main():
    ap = argparse.ArgumentParser(description="the hanging-robot check of a plant against the gantry recordings")
    ap.add_argument("--plant", required=True, help="a plant vector of tools/plant_fit_cl.py, or stock")
    ap.add_argument("--hang", default="weld", choices=("weld", "swing"))
    ap.add_argument("--recs", default=RECS)
    ap.add_argument("--only", default="", help="joint names, comma list (default: all 13)")
    ap.add_argument("--json", default="", help="also write the table as JSON here")
    ap.add_argument("--tag", default="", help="the variant files' tag (letters, digits; default from the plant's name): unique per caller")
    ap.add_argument("--score", default="", help="write {JG, entries, joints} here and print one line (the fit's gantry term); no sim copies kept")
    ap.add_argument("--loop-ms", type=float, default=0.0, help="the control loop's share of the plant's delay_ms: the replay runs at "
                    "delay_ms - loop-ms, the motor path alone (2026-12-08; pc4 loop 3.3-4.0 ms measured 2026-12-01; 0 = the whole delay)")
    ap.add_argument("--solve-friction", default="", help="write the plant with every joint's friction set so that the SIM's analysed "
                    "friction equals the robot's (3 rounds of f <- f x robot / sim): the like-for-like pin, the analysis' own bias cancels")
    a = ap.parse_args()
    if a.solve_friction:
        return solve_friction(a)
    sys.path.insert(0, JE_DIR)
    import joint_excite as je
    name = "stock" if a.plant == "stock" else os.path.basename(a.plant).replace("plant_fit_cl_", "").replace(".json", "")
    tag = a.tag or "gty" + "".join(ch for ch in name if ch.isalnum())
    table, bridge = run_table(a.plant, a.hang, tag, a.recs, a.only.split(",") if a.only else list(USE), je, keep=not a.score, name=name, loop_ms=a.loop_ms)
    if a.score:
        JG, E = gantry_score(table)
        json.dump({"JG": JG, "entries": E, "joints": table, "bridge": bridge}, open(a.score, "w"), indent=1)
        print(f"JG {JG:.3f} over {len(E)} entries")
        return
    print(f"## plant {name}, hang {a.hang}: delay {bridge['delay'] * 1000:.0f} ms, gain {bridge['gain'][:3]}, gear loss {bridge['loss'][:3]}, "
          f"stiction {bridge['stic'][:3]}, play {bridge['play']}, flex {bridge['flex']}")
    print("joint           | friction Nm   | stick mrad    | delay ms      | low-f gain    | fn Hz         | damping       | chirp scale")
    print("                | robot    sim  | robot    sim  | robot    sim  | robot    sim  | robot    sim  | robot    sim  | robot  sim")
    for jn, v in table.items():
        R, S, clean = v["robot"], v["sim"], v["chirp_clean"]
        print(f"{jn:15s} | {fmt(R['fric'])} {fmt(S['fric'])} | {fmt(R['stick'], p=1)} {fmt(S['stick'], p=1)} | {fmt(R['delay'], p=1)} {fmt(S['delay'], p=1)} | "
              f"{fmt(R['g0'])} {fmt(S['g0'])} | " + (f"{fmt(R['fn'])} {fmt(S['fn'])} | {fmt(R['zeta'])} {fmt(S['zeta'])}" if clean else "     -      - |      -      -")
              + f" | {fmt(R['scale'], 5)} {fmt(S['scale'], 5)}")
    if table:
        JG, E = gantry_score(table)
        print(f"gantry term JG = {JG:.3f} over {len(E)} entries; worst: " + ", ".join(f"{k} {v:.1f}" for k, v in sorted(E.items(), key=lambda kv: -kv[1])[:6]))
        e = [abs(v["sim"]["fric"] / v["robot"]["fric"] - 1.0) for v in table.values() if v["sim"]["fric"] is not None and v["robot"]["fric"]]
        print(f"friction: mean |sim / robot - 1| = {np.mean(e):.2f}, worst {np.max(e):.2f} over {len(e)} joints")
    if a.json:
        json.dump({"plant": name, "hang": a.hang, "bridge": bridge, "joints": table}, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
