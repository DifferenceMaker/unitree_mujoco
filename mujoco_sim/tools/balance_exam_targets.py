#!/usr/bin/env python3
"""balance_exam_targets.py -- the FIXED arm-motion list of the balance exam (2026-11-26; results/BALANCE_EXAM_SPEC.md).

The balance exam asks one thing above all: does the torso stay still while the arms move? For that the arms must do the same
thing in every run, so the motions are resolved ONCE, here, and stored as joint targets (results/balance_exam_targets_v1.json).
The rig only plays the file; no solver and no random number runs inside the exam ("random to the policy, not to us").

Hand targets are points of the wrist (wrist_yaw_link origin = the training command's end effector) in the TORSO frame
(x forward, y left, z up, origin = the torso joint; the shoulder sits at (0, +-0.148, 0.423)). Each is resolved by damped
least-squares IK on the rig's robot model, kinematics only:

    dq = W J^T (J W J^T + lam^2 I)^-1 e + (I - J^+ J) k (q_rest - q)

J = the wrist's position Jacobian over the arm's 7 joints, e = the position error, W = per-joint freedom (the three wrist joints
are 20x stiffer, so the shoulder and elbow do the reaching), the second term pulls the spare freedom toward the rest pose. A target
the arm cannot reach is pulled toward the shoulder until it can (as the robot's solver does with partial=True).

A motion between two poses is a straight line in joint space at a joint-speed cap v: duration = max_j |dq_j| / v. Worked: rest
-> overhead moves the shoulder pitch by 2.9 rad; at the trained cap 1.2 rad/s that is 2.4 s.

Every pose and every path sample (0.05 rad steps) is checked against the model's own collision geoms with a 3 cm margin (arm
against body / legs / the other arm) and against a keep-out column for the un-modelled hand: "the arms never hit" holds for the
exam's own motions before a policy is involved.

    ~/Projects/robot_projects/venvs/plantfit/bin/python tools/balance_exam_targets.py            # build + print + write the json
    ... tools/balance_exam_targets.py --check results/balance_exam_targets_v1.json                # re-verify a stored list
"""
import argparse
import json
import os

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT_XML = os.path.abspath(os.path.join(HERE, "..", "..", "unitree_robots", "h1_2", "h1_2_comx06_armature_hand790.xml"))
OUT = os.path.abspath(os.path.join(HERE, "..", "results", "balance_exam_targets_v{}.json"))

CHAIN = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
REST = [0.4, 0.0, 0.0, 0.3, 0.0, 0.0, 0.0]            # the balance policy's trained neutral, per arm (homing_commander HANDOVER_POSES default)
SPEEDS = {"slow": 0.4, "normal": 0.8, "fast": 1.2}    # joint-speed caps, rad/s; fast = the training command's max_joint_speed
SEED = 20261126
MARGIN = 0.03                                          # m, collision margin of the planned motions
# v2 (2026-11-27, the arm-hit audit): v1 skipped EVERY torso ~ shoulder pair ("the shoulder sits 0.5 cm off the torso by construction"),
# so the shoulder ROLL and YAW links could go INTO the torso unseen: centre_mid put them 1.2-1.3 cm inside it and every policy's B1 /
# B1w hit there (torso_link ~ shoulder_roll_link, 13.6 s of contact > 20 N in B1 = the holds). v2 keeps the torso ~ shoulder pairs at
# >= SHOULDER_TORSO_MIN (the rest pose sits at 0.54 cm, every other v1 pose at 0.54-1.83 cm); every other pair keeps MARGIN.
SHOULDER_TORSO_MIN = 0.004
VERSION = 1
LIMIT_MARGIN = 0.05                                    # rad kept from every joint limit
# the trained hand box = rest hand position + workspace_offset of IKArmPoseCommand (p16c_sw_enc01 env.yaml), left hand
BOX_OFFSET = ((-0.05, -0.15, -0.10), (0.55, 0.35, 0.85))

# left-hand targets (torso frame, m); the right hand uses the mirror (y -> -y)
POINTS = {
    "front_low": (0.30, 0.20, 0.05), "front_mid": (0.35, 0.20, 0.25), "front_high": (0.30, 0.20, 0.50), "front_far": (0.42, 0.18, 0.30),
    "centre_mid": (0.30, 0.06, 0.25), "diag_mid": (0.25, 0.38, 0.30),
    "side_low": (0.05, 0.42, 0.10), "side_mid": (0.05, 0.50, 0.35), "side_high": (0.05, 0.45, 0.60),
    "overhead": (0.10, 0.20, 0.80),
    "back_low": (-0.15, 0.27, 0.00), "back_side": (-0.10, 0.40, 0.20),
}
SINGLE = ["front_low", "front_mid", "front_high", "front_far", "centre_mid", "side_mid", "overhead", "back_low"]
BOTH = ["front_low", "front_mid", "front_high", "front_far", "side_mid", "overhead", "back_low", "diag_mid"]
ASYM = [("front_far", "back_low"), ("overhead", "front_low"), ("side_mid", "front_far"), ("centre_mid", "side_high"),
        ("back_low", "overhead"), ("front_high", "side_low"), ("back_side", "front_mid"), ("diag_mid", "centre_mid")]
# wild swings: (left, right) pose A <-> pose B, 3 cycles at the fast cap, 1 s at each end
SWINGS = [(("overhead", "overhead"), ("back_low", "back_low")), (("front_far", "front_far"), ("back_low", "back_low")),
          (("front_high", "front_high"), ("front_low", "front_low")), (("overhead", "back_low"), ("back_low", "overhead")),
          (("side_mid", "centre_mid"), ("centre_mid", "side_mid")), (("side_high", "side_high"), ("front_low", "front_low"))]
VIAS = ["front_low", "front_mid", "diag_mid", "side_low"]        # poses a blocked straight line may be routed through
PAYLOAD = ["both:front_far", "both:front_high", "both:overhead", "both:side_mid", "L:front_far", "R:side_mid",
           "asym:front_far|back_low", "asym:overhead|front_low"]      # the B1 items repeated under hand payload (B2)


class Arms:
    """the robot model for arm kinematics: IK per arm, FK of a 14-vector, the collision check"""

    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(ROBOT_XML)
        self.d = mujoco.MjData(self.m)
        self.m.geom_margin[:] = MARGIN                              # contacts are reported from MARGIN away -> a clearance check
        self.torso = self.m.body("torso_link").id
        self.ee = {s: self.m.body(f"{s}_wrist_yaw_link").id for s in ("left", "right")}
        j = {s: [self.m.joint(f"{s}_{n}_joint") for n in CHAIN] for s in ("left", "right")}
        self.qadr = {s: np.array([int(x.qposadr[0]) for x in j[s]]) for s in j}
        self.dadr = {s: np.array([int(x.dofadr[0]) for x in j[s]]) for s in j}
        self.lo = {s: np.array([float(x.range[0]) for x in j[s]]) + LIMIT_MARGIN for s in j}
        self.hi = {s: np.array([float(x.range[1]) for x in j[s]]) - LIMIT_MARGIN for s in j}
        self.arm_body = {b: s for s in ("left", "right") for b in range(self.m.nbody) if self.m.body(b).name.startswith(s + "_")
                         and any(k in self.m.body(b).name for k in ("shoulder", "elbow", "wrist"))}
        self.shoulder = {s: self._torso_frame(self.m.body(f"{s}_shoulder_pitch_link").id, np.array(REST * 2)) for s in ("left", "right")}

    def _set(self, q14):
        d = self.d
        d.qpos[:] = 0.0
        d.qpos[2], d.qpos[3] = 1.0, 1.0                             # pelvis 1 m up, upright; legs straight
        d.qpos[self.qadr["left"]] = q14[:7]
        d.qpos[self.qadr["right"]] = q14[7:]
        mujoco.mj_forward(self.m, d)

    def _torso_frame(self, body, q14):
        self._set(q14)
        R = self.d.xmat[self.torso].reshape(3, 3)
        return R.T @ (self.d.xpos[body] - self.d.xpos[self.torso])

    def hands(self, q14):
        """the two wrist points in the torso frame, [left xyz, right xyz]"""
        self._set(np.asarray(q14, float))
        R, o = self.d.xmat[self.torso].reshape(3, 3), self.d.xpos[self.torso]
        return np.array([R.T @ (self.d.xpos[self.ee[s]] - o) for s in ("left", "right")])

    def clear(self, q14):
        """None if the pose is clear, else a short reason: a joint limit, an arm geom within MARGIN of the body / the other arm,
        or the wrist inside the keep-out column around the trunk and thighs (the hand has no collision geom in this model)"""
        q14 = np.asarray(q14, float)
        for s, q in (("left", q14[:7]), ("right", q14[7:])):
            if np.any(q < self.lo[s] - 1e-9) or np.any(q > self.hi[s] + 1e-9):
                return f"{s} joint limit"
        self._set(q14)
        for c in self.d.contact[:self.d.ncon]:
            b1, b2 = int(self.m.geom_bodyid[c.geom1]), int(self.m.geom_bodyid[c.geom2])
            s1, s2 = self.arm_body.get(b1), self.arm_body.get(b2)
            n1, n2 = self.m.body(b1).name, self.m.body(b2).name
            if c.dist >= MARGIN or not (s1 or s2) or s1 == s2:       # only arm against body, or left arm against right arm
                continue
            if "torso_link" in (n1, n2) and "shoulder" in n1 + n2:   # the shoulder sits 0.5 cm off the torso by construction
                if VERSION < 2 or c.dist >= SHOULDER_TORSO_MIN:   # v2: ... but never closer than that (see SHOULDER_TORSO_MIN)
                    continue
            return f"{n1} ~ {n2} {c.dist * 100:+.1f} cm"
        for s, w in zip(("left", "right"), self.hands(q14)):
            if abs(w[1]) < 0.20 and w[0] < 0.14 and w[2] < 0.50:    # the column: trunk + thighs, 6 cm of hand around the wrist
                return f"{s} wrist in the body column {np.round(w, 2)}"
        return None

    def ik(self, side, p, seed):
        """wrist point p (torso frame) -> 7 joint angles from `seed`; returns (q, residual m)"""
        qa, da, lo, hi = self.qadr[side], self.dadr[side], self.lo[side], self.hi[side]
        W = np.diag([1.0, 1.0, 1.0, 1.0, 0.05, 0.05, 0.05])
        rest, q = np.array(REST), np.array(seed, float)
        jp, jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))
        err = np.zeros(3)
        for _ in range(400):
            self.d.qpos[qa] = q
            mujoco.mj_kinematics(self.m, self.d)
            mujoco.mj_comPos(self.m, self.d)
            R, o = self.d.xmat[self.torso].reshape(3, 3), self.d.xpos[self.torso]
            err = (o + R @ p) - self.d.xpos[self.ee[side]]
            if np.linalg.norm(err) < 5e-4:
                break
            mujoco.mj_jacBody(self.m, self.d, jp, jr, self.ee[side])
            J = jp[:, da]
            A = J @ W @ J.T + 1e-4 * np.eye(3)
            Jp = W @ J.T @ np.linalg.inv(A)                          # the weighted damped pseudo-inverse
            dq = Jp @ err + (np.eye(7) - Jp @ J) @ (0.05 * (rest - q))
            q = np.clip(q + 0.5 * dq, lo, hi)
        return q, float(np.linalg.norm(err))

    def solve(self, side, p, rng):
        """the reachable version of p: pulled toward the shoulder in 4 % steps until the IK closes within 3 mm and the arm is
        clear with the other arm at rest; the solution nearest the rest pose over a few seeds. Returns (q7, p_used, shrink)"""
        p = np.array(p, float) * (1.0 if side == "left" else np.array([1.0, -1.0, 1.0]))
        sh = self.shoulder[side]
        sg = 1.0 if side == "left" else -1.0                         # shoulder roll and yaw mirror between the arms
        seeds = [REST] + [np.clip([sp, sg * sr, 0.0, el, 0.0, 0.0, 0.0], self.lo[side], self.hi[side])
                          for sp in (-2.6, -1.6, -0.6, 0.9) for sr in (0.1, 0.9) for el in (0.3, 1.3)]
        for k in range(15):
            a = 1.0 - 0.04 * k
            pk = sh + a * (p - sh)
            best = None
            for sd in seeds:
                q, r = self.ik(side, pk, sd)
                q14 = np.concatenate([q, REST]) if side == "left" else np.concatenate([REST, q])
                if r < 3e-3 and self.clear(q14) is None:
                    cost = float(np.abs(q - np.array(REST)).sum())
                    if best is None or cost < best[0]:
                        best = (cost, q)
            if best is not None:
                return best[1], pk, a
        raise RuntimeError(f"no clear solution for {side} {p}")


def duration(q0, q1, v):
    return float(np.max(np.abs(np.asarray(q1) - np.asarray(q0))) / v)


def path_clear(A, q0, q1):
    """the straight joint-space line q0 -> q1 sampled every 0.05 rad of the fastest joint"""
    n = max(2, int(np.ceil(np.max(np.abs(np.asarray(q1) - np.asarray(q0))) / 0.05)))
    for a in np.linspace(0.0, 1.0, n + 1):
        why = A.clear((1 - a) * np.asarray(q0) + a * np.asarray(q1))
        if why:
            return f"at {a:.2f}: {why}"
    return None


def build():
    A, rng = Arms(), np.random.default_rng(SEED)
    rest14 = np.array(REST * 2)
    sol = {s: {n: A.solve(s, p, rng) for n, p in POINTS.items()} for s in ("left", "right")}
    q7 = lambda s, n: np.array(REST) if n is None else sol[s][n][0]
    pose = lambda l, r: np.concatenate([q7("left", l), q7("right", r)])
    box_lo = A.hands(rest14)[0] + np.array(BOX_OFFSET[0])
    box_hi = A.hands(rest14)[0] + np.array(BOX_OFFSET[1])
    in_box = lambda w: bool(np.all(w * np.array([1, 1, 1]) >= box_lo - 1e-6) and np.all(w <= box_hi + 1e-6))

    def route(prev, q14):
        """the knots of the motion prev -> q14: the straight line if it is clear, else through one via pose (both arms at a
        forward / sideways pose first), the shortest clear one; (knots, None) or (knots, why the straight line is blocked)"""
        why = A.clear(q14) or path_clear(A, prev, q14)
        if why is None:
            return [q14], None
        best = None
        for n in VIAS:
            v = np.concatenate([sol["left"][n][0] if not np.allclose(prev[:7], q14[:7]) else q14[:7],
                                sol["right"][n][0] if not np.allclose(prev[7:], q14[7:]) else q14[7:]])
            if path_clear(A, prev, v) is None and path_clear(A, v, q14) is None:
                cost = duration(prev, v, 1.0) + duration(v, q14, 1.0)
                if best is None or cost < best[0]:
                    best = (cost, v)
        return ([best[1], q14], None) if best else ([q14], why)

    def item(name, q14, speed, hold, prev):
        w = A.hands(q14)
        knots, why = route(prev, q14)
        move = sum(duration(a_, b_, SPEEDS[speed]) for a_, b_ in zip([prev] + knots[:-1], knots))
        return {"name": name, "q": [round(float(v), 4) for v in q14], "speed": speed, "v": SPEEDS[speed], "hold_s": hold,
                "via": [[round(float(v), 4) for v in k] for k in knots[:-1]],
                "move_s": round(move, 3), "hand_L": [round(float(v), 4) for v in w[0]],
                "hand_R": [round(float(v), 4) for v in w[1]],
                "in_trained_box": in_box(w[0]) and in_box(w[1] * np.array([1, -1, 1])), "blocked": why}

    # B1: out to the pose, hold 3 s, back to rest, hold 1.5 s; the speed class walks slow / normal / fast along the list
    b1, k, sp = [], 0, list(SPEEDS)
    plan = ([(f"L:{n}", n, None) for n in SINGLE] + [(f"R:{n}", None, n) for n in SINGLE] + [(f"both:{n}", n, n) for n in BOTH]
            + [(f"asym:{l}|{r}", l, r) for l, r in ASYM])
    for name, l, r in plan:
        s = sp[k % 3]; k += 1
        b1.append(item(name, pose(l, r), s, 3.0, rest14))
        b1.append(item(name + ">rest", rest14, s, 1.5, pose(l, r)))
    # B1w: wild swings between two extremes, fast, 3 cycles
    b1w = []
    for (al, ar), (bl, br) in SWINGS:
        qa, qb = pose(al, ar), pose(bl, br)
        tag = f"{al}|{ar}<>{bl}|{br}"
        b1w.append(item(f"swing:{tag}:in", qa, "fast", 1.0, rest14))
        for c in range(3):
            b1w.append(item(f"swing:{tag}:{c + 1}b", qb, "fast", 1.0, qa))
            b1w.append(item(f"swing:{tag}:{c + 1}a", qa, "fast", 1.0, qb))
        b1w.append(item(f"swing:{tag}:out", rest14, "fast", 1.5, qa))
    # B3: 30 seeded targets in the trained box, back to back (no return to rest), each arm at rest with probability 0.25
    b3, prev, tries, b3_q = [], rest14, 0, []
    while len(b3) < 30 and tries < 2000:
        tries += 1
        qs = []
        for s in ("left", "right"):
            if rng.random() < 0.25:
                qs.append(np.array(REST)); continue
            p = rng.uniform(box_lo, box_hi)
            try:
                q, _, a = A.solve(s, p, rng)
            except RuntimeError:
                qs = None; break
            if a < 0.999:                                            # only targets the arm reaches in full
                qs = None; break
            qs.append(q)
        if qs is None:
            continue
        q14 = np.concatenate(qs)
        it = item(f"seq:{len(b3) + 1:02d}", q14, sp[int(rng.integers(3))], 1.5, prev)
        if it["blocked"] is None:
            b3.append(it); prev = q14; b3_q.append(q14)
    b3.append(item("seq:rest", rest14, "normal", 1.5, prev))
    # B6 endurance: B3's targets again at the slow cap, back to back, until about 2 minutes are full, then home (no new random draw)
    b6, prev, tot = [], rest14, 0.0
    for n, q14 in enumerate(b3_q):
        it = item(f"slow:{n + 1:02d}", q14, "slow", 1.5, prev)
        if it["blocked"] is not None:
            continue
        if tot + it["move_s"] + it["hold_s"] > 112.0:
            break
        b6.append(it); prev = q14; tot += it["move_s"] + it["hold_s"]
    b6.append(item("slow:rest", rest14, "slow", 1.5, prev))
    points = {s: {n: {"asked": [round(float(v), 3) for v in (np.array(POINTS[n]) * (1 if s == "left" else np.array([1, -1, 1])))],
                      "used": [round(float(v), 4) for v in sol[s][n][1]], "shrink": round(sol[s][n][2], 2),
                      "q": [round(float(v), 4) for v in sol[s][n][0]]} for n in POINTS} for s in sol}
    if VERSION >= 2:   # B2 (payload): the payload items of B1, each out and back to rest, played in a payload scene (tools/scene_payload.py)
        by = {i["name"]: i for i in b1}
        tests_b2 = [dict(by[n]) for p_ in PAYLOAD for n in (p_, p_ + ">rest")]
    out = {"version": VERSION, "model": os.path.basename(ROBOT_XML), "frame": "torso_link", "hand_point": "wrist_yaw_link origin",
            "arm_order": "SDK: left [sh pitch, sh roll, sh yaw, elbow, wrist roll, wrist pitch, wrist yaw], then right",
            "rest": REST * 2, "speeds": SPEEDS, "seed": SEED, "margin_m": MARGIN,
            "trained_box_left": [[round(float(v), 3) for v in box_lo], [round(float(v), 3) for v in box_hi]],
            "points": points, "payload_items": PAYLOAD, "tests": {"B1": b1, "B1w": b1w, "B3": b3, "B6": b6}}
    if VERSION >= 2:
        out["tests"]["B2"] = tests_b2
        out["shoulder_torso_min_m"] = SHOULDER_TORSO_MIN
    return out


def report(T):
    for s in ("left",):
        print(f"{'point':12s} asked (torso frame)       used                     shrink")
        for n, v in T["points"][s].items():
            print(f"{n:12s} {str(v['asked']):24s} {str([round(x, 3) for x in v['used']]):26s} {v['shrink']:.2f}")
    for test, items in T["tests"].items():
        t = sum(i["move_s"] + i["hold_s"] for i in items)
        bad = [i for i in items if i["blocked"]]
        out = sum(1 for i in items if not i["in_trained_box"])
        print(f"{test}: {len(items)} motions ({sum(1 for i in items if i['via'])} routed through a via pose), {t:.0f} s, longest move {max(i['move_s'] for i in items):.2f} s, "
              f"{out} end outside the trained hand box, {len(bad)} blocked")
        for i in bad:
            print(f"   BLOCKED {i['name']}: {i['blocked']}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", help="re-verify a stored list instead of building one")
    ap.add_argument("--out", default="")
    ap.add_argument("--version", type=int, default=1, help="1 = the stored v1 list's rules, 2 = the torso ~ shoulder check (2026-11-27)")
    a = ap.parse_args()
    global VERSION
    VERSION = a.version
    a.out = a.out or OUT.format(VERSION)
    if a.check:
        T, A = json.load(open(a.check)), Arms()
        n = 0
        for test, items in T["tests"].items():
            prev = np.array(T["rest"])
            for i in items:
                for k in [np.array(v) for v in i.get("via", [])] + [np.array(i["q"])]:
                    why = A.clear(k) or path_clear(A, prev, k)
                    n += why is not None
                    if why:
                        print(f"{test} {i['name']}: {why}")
                    prev = k
        print(f"{a.check}: {n} blocked motions")
        return
    T = build()
    report(T)
    json.dump(T, open(a.out, "w"), indent=1)
    print(a.out)


if __name__ == "__main__":
    main()
