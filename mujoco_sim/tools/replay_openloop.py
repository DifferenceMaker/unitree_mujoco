#!/usr/bin/env python3
"""replay_openloop.py <bag dir> [--mode joints|commands] [--window 2.0] [--d 0.0] [--tag NAME] -- the OPEN-LOOP sim of a robot run:
the H1-2 with a FREE base under gravity and floor contact, its 27 joints following the ROBOT's recorded motion, so only the floor
contact and gravity decide what the body does (real2sim, 2026-11-24). MuJoCo python directly, the rig's scene model
(unitree_robots/h1_2/scene_comx06_armature_hand790_desk.xml: comx06 body, Unitree armature, rigid floor solref 0.02); no docker rig.

Modes
  joints    (default) the joints track the bag's MEASURED angles q and velocities dq (/BridgeModule/joints_imu_b, table-C corrected,
            resampled onto the physics grid) stiffly:
                tau_j = kp_j (q_ref - q) + kd_j (dq_ref - dq)       kd_j = 2 sqrt(kp_j M_jj) (critical at the stand pose)
            with kp = 6000 Nm/rad (legs, torso) / 1500 (arms) and dt = 1 ms: a 60 Nm stance torque costs 0.01 rad of tracking error.
            The -kd dq part rides on the joint damping (MuJoCo integrates it implicitly: stable at any kd), the rest is qfrc_applied
            (no actuator clamp: the joints follow whatever the floor demands; the peak torques are reported).
  commands  the joints get the robot's recorded COMMANDS: /BridgeModule/joint_set_body (MovementModule's 27 targets = default pose +
            0.25 x action, after its own clip) held between messages, through the Bridge's setter: per-joint slew (legs 4 x [23 23 23
            14 9 9], torso 92, arms 1 rad/s), the PD-error torque cap (target clamped into q +- 0.6 x limit / kp on legs + torso) and
            the arm gravity ff (/BridgeModule/arm_tau_ff, clip 25 Nm, 0.5 s lapse); the sim's PD at the policy's deploy.yaml gains
                tau = clip(kp (q_cmd - q) - kd dq + tau_ff, +-ctrlrange)       dt = 2 ms (the rig's)
            Not reproduced: the Bridge's encoder offset (the command is in corrected angles and the sim's encoders are perfect), the
            wire / setter latency (the rig adds a frame of delay), motor dynamics beyond armature + damping 1 + frictionloss 0.2.
RE-SYNC every --window s (a walking humanoid without feedback falls): the full sim state is set to the robot's
  qpos   joints = the bag's q (+ --d), pelvis attitude = the torso IMU x Rz(-q_torso), pelvis xy = the leg odometry, z = forward
         kinematics with the lowest sole point --pen below the floor (the static contact penetration of the standing sim)
  qvel   joints = the bag's dq, pelvis angular velocity (body frame) = Rz(q_torso) gyro - dq_torso z, pelvis linear velocity = the
         derivative of that kinematic pose (leg odometry xy, FK z; 40 ms central difference)
Per window: divergence = sim - robot of the IMU-equivalent roll / pitch (MovementModule's LEAN formula on the sim's torso attitude vs
the bag's IMU), the time until sqrt(d_roll^2 + d_pitch^2) passes 2 deg, a fall (pelvis z < 0.6 m or tilt > 30 deg), the drift of the
pelvis xy from the leg odometry at the window's end.
--d: an ankle-pitch left-right encoder offset difference on top of the bag's angles (true = reported - offset; o_L = +d/2, o_R = -d/2,
rad): the joints the sim follows become q_L - d/2, q_R + d/2.

Output logs/replay/openloop/<tag>/: state.npz (t, Q[n, 34] at 100 Hz on the replay clock, sync times, the divergence series; the
"label=ol:<dir>" panel of tools/replay_video.py), windows.csv (one row per window), phases.csv + printed (per command phase: median
time-to-2-deg, mean signed roll / pitch divergence at 1 s), meta.json.
  ~/miniconda3/envs/tv/bin/python tools/replay_openloop.py ~/robot_bags/bag_2026-11-24_114159_balance_lm7t_enc02_uni
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bag_read as br  # noqa: E402
import replay_align as ra  # noqa: E402
import replay_robot as rr  # noqa: E402

SCENE = os.path.abspath(os.path.join(HERE, "..", "..", "unitree_robots", "h1_2", "scene_comx06_armature_hand790_desk.xml"))
POLICY_DIR = os.path.expanduser("~/Projects/robot_projects/repos/Aspired_Robot_Project-homing/MovementModule/policy")
REC_HZ = 100.0
ANCHOR = (-8.0, 0.0, math.pi)          # the replay rig's start (replay_run.sh --start "-8 0 180"): far from the scene's desk
# the Bridge setter (BridgeModule/main/setter/joint_set.py)
SLEW = np.array([23, 23, 23, 14, 9, 9, 23, 23, 23, 14, 9, 9, 23] + [1.0] * 14, float)
SLEW[:13] *= 4.0
TAU_LIMIT_13 = np.array([200, 200, 200, 300, 60, 40, 200, 200, 200, 300, 60, 40, 200], float)
TAU_CAP_FRAC = 0.6
TAU_FF_CLIP, TAU_FF_LAPSE = 25.0, 0.5
PHASES = ["stand", "fwd", "back", "left", "right", "turnL", "turnR", "combined"]


def phase5(vx, vy, wz):
    """replay_gap.py's phase of a command, plus 'combined' when two axes are commanded at once (forward + turn)"""
    if sum(1 for v in (vx, vy, wz) if v) >= 2:
        return "combined"
    return ra.phase(vx, vy, wz)


def hold(t_src, V, t):
    """zero-order hold of rows V[t_src] at times t (the latest sample at or before t; the first before it)"""
    i = np.clip(np.searchsorted(t_src, t, side="right") - 1, 0, len(t_src) - 1)
    return V[i]


def deploy_gains(walk):
    import yaml

    class L(yaml.SafeLoader):
        pass
    L.add_multi_constructor("tag:yaml.org,2002:python/", lambda ldr, s, n: None)
    d = yaml.load(open(os.path.join(POLICY_DIR, walk, "deploy.yaml")), Loader=L)
    return np.array(d["stiffness"][:27], float), np.array(d["damping"][:27], float)


class OpenLoop:
    def __init__(self, R, mode="joints", window=2.0, d=0.0, kp_leg=6000.0, kp_arm=1500.0, pen=None, t0=0.0, t1=None, quiet=False,
                 q_off=None):
        """q_off[27] (rad, reported = true + offset, SDK order) replaces the ankle-pitch d when given (tools/openloop_mscan.py's
        any-joint vectors); q_off None = the d vector [.., +d/2 @ 4, .., -d/2 @ 10, ..] exactly as before"""
        import mujoco
        self.mj, self.R, self.mode, self.window, self.d = mujoco, R, mode, window, d
        self.m = mujoco.MjModel.from_xml_path(SCENE)
        self.m.opt.timestep = 0.001 if mode == "joints" else 0.002
        self.dt = self.m.opt.timestep
        self.data = mujoco.MjData(self.m)
        assert self.m.nq == 34 and self.m.nv == 33, (self.m.nq, self.m.nv)
        if q_off is None:
            self.q_off = np.zeros(27); self.q_off[4], self.q_off[10] = d / 2.0, -d / 2.0
        else:
            self.q_off = np.asarray(q_off, float).reshape(27).copy()
        B, tsw = R["B"], R["align"]["t_switch"]
        ts = B["ji_t"] - tsw
        keep = np.concatenate([[True], np.diff(ts) > 0])
        self.ts, self.q_src = ts[keep], B["ji_q"][keep].astype(float) - self.q_off
        self.dq_src, self.gyro_src = B["ji_dq"][keep].astype(float), B["ji_gyro"][keep].astype(float)
        self.roll_src, self.pitch_src = br.lean_of(B["ji_quat"][keep])
        # the robot's kinematic pose (pelvis xyz / quat from the IMU + FK + leg odometry) with the same joint offsets
        self.kin = rr.Kin()
        self.tk, self.Qk, _ = rr.robot_state(R, "legodo", hz=REC_HZ, anchor=ANCHOR, kin=self.kin, q_off=self.q_off)
        self.vk = np.gradient(self.Qk[:, 0:3], self.tk, axis=0)
        k = np.ones(5) / 5.0                                              # 40 ms central smoothing of the FK / odometry velocity
        self.vk = np.stack([np.convolve(np.pad(self.vk[:, i], 2, mode="edge"), k, mode="valid") for i in range(3)], axis=1)
        self.t0 = max(t0, float(self.tk[0]) + 0.1)
        self.t1 = min(t1 if t1 is not None else float(R["plan"]["duration"]), float(self.tk[-1]) - 0.05, float(self.ts[-1]) - 0.05)
        self.segs = R["plan"]["segments"]
        dofs = np.arange(6, 33)
        self.dofs = dofs
        if mode == "joints":
            self.kp = np.where(np.arange(27) < 13, kp_leg, kp_arm).astype(float)
            # critical damping on the mass-matrix diagonal at a standing pose (implicit: the joint damping)
            self._set_pose(self.t0)
            M = np.zeros((self.m.nv, self.m.nv)); mujoco.mj_fullM(self.m, M, self.data.qM)
            self.kd = 2.0 * np.sqrt(self.kp * np.diag(M)[dofs])
            self.damp0 = self.m.dof_damping[dofs].copy()
            self.m.dof_damping[dofs] = self.damp0 + self.kd
        else:
            self.kp, self.kd = deploy_gains(R["walk"])
            self.ctrlrange = np.abs(self.m.actuator_ctrlrange[:, 1]).copy()
            jsb = "f32/BridgeModule/joint_set_body"
            self.cmd_t, self.cmd_q = B[jsb + "_t"] - tsw, B[jsb][:, :27].astype(float)
            ff = "f32/BridgeModule/arm_tau_ff"
            self.ff_t, self.ff_v = (B[ff + "_t"] - tsw, np.clip(B[ff][:, :14].astype(float), -TAU_FF_CLIP, TAU_FF_CLIP)) if ff in B else (None, None)
            self.cap_win = TAU_CAP_FRAC * TAU_LIMIT_13 / self.kp[:13]
        self.pen = self.static_pen() if pen is None else pen
        if not quiet:
            print(f"[openloop] {R['bag']}: mode {mode}, dt {self.dt * 1e3:.0f} ms, window {window:g} s, d {d:+.3f} rad, t {self.t0:.1f} .. "
                  f"{self.t1:.1f} s, static penetration {self.pen * 1e3:.1f} mm")

    # ── state from the robot ──────────────────────────────────────────────────────────────────────────────────────────────────
    def _ref(self, t):
        q = np.array([np.interp(t, self.ts, self.q_src[:, j]) for j in range(27)])
        dq = np.array([np.interp(t, self.ts, self.dq_src[:, j]) for j in range(27)])
        return q, dq

    def _set_pose(self, t, pen=0.0):
        """qpos / qvel = the robot's at replay time t"""
        d = self.data
        i = int(np.clip(np.searchsorted(self.tk, t), 1, len(self.tk) - 1))
        f = (t - self.tk[i - 1]) / (self.tk[i] - self.tk[i - 1])
        Qa = ra.qpos_at(self.tk, self.Qk, t)
        q, dq = self._ref(t)
        d.qpos[:] = Qa
        d.qpos[2] -= pen
        d.qpos[7:34] = q
        v = (1 - f) * self.vk[i - 1] + f * self.vk[i]
        g = np.array([np.interp(t, self.ts, self.gyro_src[:, k]) for k in range(3)])
        c, s = math.cos(q[12]), math.sin(q[12])
        w = np.array([c * g[0] - s * g[1], s * g[0] + c * g[1], g[2] - dq[12]])   # torso gyro -> pelvis body rate
        d.qvel[:] = 0.0
        d.qvel[0:3], d.qvel[3:6], d.qvel[6:33] = v, w, dq
        d.qacc_warmstart[:] = 0.0
        self.mj.mj_forward(self.m, d)

    def static_pen(self):
        """the contact penetration of the standing sim: the stand pose before the switch held 1.5 s (joints mode tracking),
        mean depth of the lowest sole point at the end"""
        if self.mode != "joints":
            return 0.002
        t = min(-5.0, self.t0 + 1.0) if self.tk[0] < -6 else self.t0
        self._set_pose(t)
        q, dq = self._ref(t)
        d = self.data
        for _ in range(int(1.5 / self.dt)):
            d.qfrc_applied[self.dofs] = self.kp * (q - d.qpos[7:34]) + self.kd * dq * 0.0
            self.mj.mj_step(self.m, d)
        zmin = min(f[0] for f in self.kin.feet(d.qpos[3:7], d.qpos[7:34])) + d.qpos[2]
        return max(0.0, -float(zmin))

    # ── the run ───────────────────────────────────────────────────────────────────────────────────────────────────────────────
    def run(self, quiet=False):
        mj, m, d = self.mj, self.m, self.data
        dt = self.dt
        n_steps = int(round((self.t1 - self.t0) / dt))
        tg = self.t0 + dt * np.arange(n_steps + 1)
        # the joint reference on the physics grid
        if self.mode == "joints":
            Qr = np.stack([np.interp(tg, self.ts, self.q_src[:, j]) for j in range(27)], axis=1)
            DQr = np.stack([np.interp(tg, self.ts, self.dq_src[:, j]) for j in range(27)], axis=1)
        else:
            Cq = hold(self.cmd_t, self.cmd_q, tg)
            have_cmd = tg >= self.cmd_t[0]
            if self.ff_t is not None:
                FF = hold(self.ff_t, self.ff_v, tg)
                age = tg - self.ff_t[np.clip(np.searchsorted(self.ff_t, tg, side="right") - 1, 0, len(self.ff_t) - 1)]
                FF[age > TAU_FF_LAPSE] = 0.0
            else:
                FF = np.zeros((len(tg), 14))
        rec_every = int(round(1.0 / (REC_HZ * dt)))
        syncs = list(np.arange(self.t0, self.t1 - 1e-9, self.window))
        T, Q, S = [], [], []           # record: t, qpos, (sim roll, pitch, robot roll, pitch, window k, t since sync, fall)
        wins = []
        k_sync = -1
        cur_cmd = None
        tau_peak = np.zeros(27); trk_err = []
        wall = time.time()
        for n in range(n_steps + 1):
            t = tg[n]
            if k_sync + 1 < len(syncs) and t >= syncs[k_sync + 1] - 1e-9:
                k_sync += 1
                self._set_pose(t, self.pen)
                fell = None
                cur_cmd = d.qpos[7:34].copy() if self.mode == "commands" else None
                if self.mode == "commands" and have_cmd[n]:
                    cur_cmd = Cq[n].copy()
            q, dq = d.qpos[7:34], d.qvel[6:33]
            if self.mode == "joints":
                tau = self.kp * (Qr[n] - q) + self.kd * DQr[n]          # + (-kd dq) in the implicit joint damping
                d.qfrc_applied[self.dofs] = tau
                tau_eff = tau - self.kd * dq
            else:
                tgt = Cq[n] if have_cmd[n] else cur_cmd
                step = np.clip(tgt - cur_cmd, -SLEW * dt, SLEW * dt)
                cur_cmd = cur_cmd + step
                wire = cur_cmd.copy()
                wire[:13] = np.clip(wire[:13], q[:13] - self.cap_win, q[:13] + self.cap_win)
                tau = self.kp * (wire - q) - self.kd * dq
                tau[13:] += FF[n]
                tau_eff = np.clip(tau, -self.ctrlrange, self.ctrlrange)
                d.ctrl[:] = tau_eff
            np.maximum(tau_peak, np.abs(tau_eff), out=tau_peak)
            if n % rec_every == 0:
                ro, pi = self._lean_sim()
                rr_ = float(np.interp(t, self.ts, self.roll_src)); rp_ = float(np.interp(t, self.ts, self.pitch_src))
                T.append(t); Q.append(d.qpos.copy())
                z, tilt = float(d.qpos[2]), self._tilt()
                if fell is None and (z < 0.6 or tilt > 30.0):
                    fell = t - syncs[k_sync]
                S.append((ro, pi, rr_, rp_, k_sync, t - syncs[k_sync], 0.0 if fell is None else 1.0))
                if self.mode == "joints":
                    trk_err.append(np.abs(Qr[n] - q))
            # window end bookkeeping happens after the loop from the records
            mj.mj_step(m, d)
            if not quiet and n % int(30.0 / dt) == 0 and n:
                print(f"[run] t {t:6.1f} s ({time.time() - wall:.0f} s wall)", flush=True)
        T = np.array(T); Q = np.array(Q); S = np.array(S)
        self.T, self.Q, self.S, self.syncs = T, Q, S, np.array(syncs)
        self.tau_peak = tau_peak
        self.trk = np.array(trk_err) if trk_err else None
        return self.windows()

    def sync_time(self, k):
        """window k's re-sync time on run()'s grid t0 + k window (k < 0: before t0, i.e. before the switch with the default t0 0)"""
        if k >= 0:
            return float(np.arange(self.t0, self.t1 - 1e-9, self.window)[k])
        return self.t0 + k * self.window

    def run_windows(self, ks):
        """joints mode: run ONLY the windows k of run()'s re-sync grid (k may be negative: the balance stand before the switch). Each
        window starts from the robot's full state (qpos, qvel, qacc_warmstart = 0), so the windows are independent and a window's
        row is the one run() gives for the same k (bit-identical; checked against run() in tools/openloop_mscan.py verify).
        -> windows() rows, 'k' = the grid index"""
        assert self.mode == "joints", "run_windows: joints mode only"
        mj, m, d = self.mj, self.m, self.data
        dt = self.dt
        n_steps = int(round((self.t1 - self.t0) / dt))
        n_syncs = len(np.arange(self.t0, self.t1 - 1e-9, self.window))
        rec_every = int(round(1.0 / (REC_HZ * dt)))

        def first_n(ts):                     # the first physics step n with t0 + dt n >= ts - 1e-9 (run()'s re-sync test)
            n = int(round((ts - self.t0) / dt))
            while self.t0 + dt * n < ts - 1e-9:
                n += 1
            while self.t0 + dt * (n - 1) >= ts - 1e-9:
                n -= 1
            return n
        ks = sorted(int(k) for k in ks)
        T, Q, S, syncs = [], [], [], []
        tau_peak = np.zeros(27); trk_err = []
        for j, k in enumerate(ks):
            ts0 = self.sync_time(k)
            assert ts0 >= float(self.tk[0]) + 0.1 and k < n_syncs, (k, ts0)
            n_a = first_n(ts0)
            n_b = (first_n(self.sync_time(k + 1)) - 1) if k + 1 < n_syncs else n_steps
            tg = self.t0 + dt * np.arange(n_a, n_b + 1)
            Qr = np.stack([np.interp(tg, self.ts, self.q_src[:, i]) for i in range(27)], axis=1)
            DQr = np.stack([np.interp(tg, self.ts, self.dq_src[:, i]) for i in range(27)], axis=1)
            syncs.append(ts0)
            self._set_pose(tg[0], self.pen)
            fell = None
            for i, n in enumerate(range(n_a, n_b + 1)):
                t = tg[i]
                q, dq = d.qpos[7:34], d.qvel[6:33]
                tau = self.kp * (Qr[i] - q) + self.kd * DQr[i]
                d.qfrc_applied[self.dofs] = tau
                np.maximum(tau_peak, np.abs(tau - self.kd * dq), out=tau_peak)
                if n % rec_every == 0:
                    ro, pi = self._lean_sim()
                    rr_ = float(np.interp(t, self.ts, self.roll_src)); rp_ = float(np.interp(t, self.ts, self.pitch_src))
                    T.append(t); Q.append(d.qpos.copy())
                    if fell is None and (float(d.qpos[2]) < 0.6 or self._tilt() > 30.0):
                        fell = t - ts0
                    S.append((ro, pi, rr_, rp_, j, t - ts0, 0.0 if fell is None else 1.0))
                    trk_err.append(np.abs(Qr[i] - q))
                mj.mj_step(m, d)
        self.T, self.Q, self.S, self.syncs = np.array(T), np.array(Q), np.array(S), np.array(syncs)
        self.tau_peak = tau_peak
        self.trk = np.array(trk_err) if trk_err else None
        rows = self.windows()
        for r in rows:
            r["k"] = ks[r["k"]]
        return rows

    def run_starts(self, starts, length):
        """joints mode: windows at ARBITRARY start times (not run()'s grid), each re-synced to the robot's full state at its start and
        run for `length` s (tools/openloop_walk.py: walking windows). -> S[n_win, n_rec, 4] = (sim roll, sim pitch, robot roll,
        robot pitch) in deg (IMU-equivalent) every 10 ms from the start (record 0 = the sync instant), fall flags [n_win]"""
        assert self.mode == "joints", "run_starts: joints mode only"
        mj, m, d = self.mj, self.m, self.data
        dt = self.dt
        n = int(round(length / dt))
        rec_every = int(round(1.0 / (REC_HZ * dt)))
        out, falls = [], []
        for s in starts:
            assert float(self.tk[0]) + 0.1 <= s and s + length <= float(self.t1) + 1e-9, (s, length)
            tg = s + dt * np.arange(n + 1)
            Qr = np.stack([np.interp(tg, self.ts, self.q_src[:, i]) for i in range(27)], axis=1)
            DQr = np.stack([np.interp(tg, self.ts, self.dq_src[:, i]) for i in range(27)], axis=1)
            self._set_pose(tg[0], self.pen)
            rec, fell = [], False
            for i in range(n + 1):
                q = d.qpos[7:34]
                d.qfrc_applied[self.dofs] = self.kp * (Qr[i] - q) + self.kd * DQr[i]     # + (-kd dq) in the implicit joint damping
                if i % rec_every == 0:
                    ro, pi = self._lean_sim()
                    rec.append((ro, pi, float(np.interp(tg[i], self.ts, self.roll_src)), float(np.interp(tg[i], self.ts, self.pitch_src))))
                    fell = fell or float(d.qpos[2]) < 0.6 or self._tilt() > 30.0
                if i < n:
                    mj.mj_step(m, d)
            out.append(rec)
            falls.append(fell)
        return np.array(out), np.array(falls)

    def _lean_sim(self):
        """the sim's IMU-equivalent roll / pitch: the torso attitude = pelvis x Rz(q_torso), MovementModule's LEAN formula"""
        qp = self.data.qpos[3:7][None, :]
        qt = rr.qmul(qp, rr.qz(np.array([self.data.qpos[7 + 12]])))
        r, p = br.lean_of(qt)
        return float(r[0]), float(p[0])

    def _tilt(self):
        w, x, y, z = self.data.qpos[3:7]
        return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))

    def windows(self):
        """one row per window: phase, divergence at 0 / 0.5 / 1 / end s, time to 2 deg, fall, drift from the leg odometry"""
        T, Q, S = self.T, self.Q, self.S
        rows = []
        for k, ts0 in enumerate(self.syncs):
            sel = S[:, 4] == k
            if sel.sum() < 3:
                continue
            t, s = T[sel], S[sel]
            dr, dp = s[:, 0] - s[:, 2], s[:, 1] - s[:, 3]
            mag = np.hypot(dr, dp)
            ph = [phase5(*ra.cmd_at(self.segs, x)[:3]) if 0 <= x < self.R["plan"]["duration"] else "stand" for x in t]
            vals, cnt = np.unique(ph, return_counts=True)
            main_ph = str(vals[np.argmax(cnt)])
            def at(tau):
                i = int(np.searchsorted(s[:, 5], tau - 1e-6))
                return (float(dr[i]), float(dp[i])) if i < len(s) else (float("nan"), float("nan"))
            over = np.nonzero(mag > 2.0)[0]
            fall = np.nonzero(s[:, 6] > 0)[0]
            xy_sim = Q[sel][-1, 0:2]
            xy_rob = ra.qpos_at(self.tk, self.Qk, float(t[-1]))[0:2]
            rows.append({"k": k, "t0": round(float(ts0), 3), "t1": round(float(t[-1]), 3), "phase": main_ph,
                         "phase_frac": round(float(cnt.max() / len(ph)), 2),
                         "d0_roll": at(0.0)[0], "d0_pitch": at(0.0)[1], "d05_roll": at(0.5)[0], "d05_pitch": at(0.5)[1],
                         "d1_roll": at(1.0)[0], "d1_pitch": at(1.0)[1], "dend_roll": float(dr[-1]), "dend_pitch": float(dp[-1]),
                         "max_div": float(mag.max()), "t_2deg": float(s[over[0], 5]) if len(over) else float("nan"),
                         "t_fall": float(s[fall[0], 5]) if len(fall) else float("nan"),
                         "drift_m": float(np.hypot(*(xy_sim - xy_rob)))})
        self.rows = rows
        return rows

    def save(self, out):
        os.makedirs(out, exist_ok=True)
        np.savez_compressed(os.path.join(out, "state.npz"), t=self.T, Q=self.Q, S=self.S, syncs=self.syncs,
                            meta=json.dumps(self.meta()))
        with open(os.path.join(out, "windows.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(self.rows[0].keys()))
            w.writeheader()
            for r in self.rows:
                w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()})
        P = phase_table(self.rows, self.window)
        with open(os.path.join(out, "phases.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(P[0].keys()))
            w.writeheader()
            for r in P:
                w.writerow(r)
        json.dump(self.meta(), open(os.path.join(out, "meta.json"), "w"), indent=1)
        return P

    def meta(self):
        return {"bag": self.R["bag"], "walk": self.R["walk"], "mode": self.mode, "window": self.window, "d": self.d, "dt": self.dt,
                "pen_m": self.pen, "t0": self.t0, "t1": self.t1, "anchor": ANCHOR, "robot_base": list(self.R["base"]),
                "kp": self.kp.tolist(), "kd": self.kd.tolist(), "tau_peak": self.tau_peak.tolist(),
                "track_err_p95_deg": (np.degrees(np.percentile(self.trk, 95, axis=0)).tolist() if self.trk is not None else None),
                "scene": SCENE}


def phase_table(rows, window):
    out = []
    for p in PHASES + ["all"]:
        R_ = [r for r in rows if (p == "all" or r["phase"] == p)]
        if not R_:
            continue
        t2 = np.array([r["t_2deg"] for r in R_])
        reached = np.isfinite(t2)
        # median with the windows that never pass 2 deg counted as > window (censored): the median is a number only when more than
        # half of the windows pass
        srt = np.sort(np.where(reached, t2, np.inf))
        med = srt[(len(srt) - 1) // 2] if len(srt) % 2 else 0.5 * (srt[len(srt) // 2 - 1] + srt[len(srt) // 2])
        d1r = np.array([r["d1_roll"] for r in R_]); d1p = np.array([r["d1_pitch"] for r in R_])
        d5r = np.array([r["d05_roll"] for r in R_]); d5p = np.array([r["d05_pitch"] for r in R_])
        out.append({"phase": p, "windows": len(R_), "reach_2deg": int(reached.sum()),
                    "median_t_2deg": ("> %g" % window) if not np.isfinite(med) else f"{med:.2f}",
                    "d05_roll_mean": f"{np.nanmean(d5r):+.2f}", "d05_pitch_mean": f"{np.nanmean(d5p):+.2f}",
                    "d1_roll_mean": f"{np.nanmean(d1r):+.2f}", "d1_pitch_mean": f"{np.nanmean(d1p):+.2f}",
                    "d1_abs_mean": f"{np.nanmean(np.abs(d1r) + np.abs(d1p)):.2f}",
                    "falls": int(np.isfinite([r["t_fall"] for r in R_]).sum()),
                    "drift_m_median": f"{np.median([r['drift_m'] for r in R_]):.3f}"})
    return out


def print_table(P, title):
    print(f"## {title}")
    print("| phase | windows | reach 2 deg | median time to 2 deg (s) | mean div at 0.5 s roll / pitch | at 1 s roll / pitch (deg) | "
          "mean abs at 1 s | falls | drift m |")
    print("|---|---|---|---|---|---|---|---|---|")
    for r in P:
        print(f"| {r['phase']} | {r['windows']} | {r['reach_2deg']} | {r['median_t_2deg']} | {r['d05_roll_mean']} / {r['d05_pitch_mean']} | "
              f"{r['d1_roll_mean']} / {r['d1_pitch_mean']} | {r['d1_abs_mean']} | {r['falls']} | {r['drift_m_median']} |")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag")
    ap.add_argument("--mode", default="joints", choices=("joints", "commands"))
    ap.add_argument("--window", type=float, default=2.0)
    ap.add_argument("--d", type=float, default=0.0, help="ankle-pitch L-R encoder offset difference (rad): q_L - d/2, q_R + d/2")
    ap.add_argument("--t0", type=float, default=0.0)
    ap.add_argument("--t1", type=float, default=None)
    ap.add_argument("--kp-leg", type=float, default=6000.0)
    ap.add_argument("--kp-arm", type=float, default=1500.0)
    ap.add_argument("--tag", default="")
    a = ap.parse_args()
    R = rr.load_robot(a.bag)
    ol = OpenLoop(R, a.mode, a.window, a.d, a.kp_leg, a.kp_arm, t0=a.t0, t1=a.t1)
    wall = time.time()
    rows = ol.run()
    tag = a.tag or f"{R['walk']}_{a.mode}_w{a.window:g}" + (f"_d{a.d:+.3f}" if a.d else "")
    out = os.path.join(HERE, "..", "logs", "replay", "openloop", tag)
    P = ol.save(out)
    print(f"[done] {len(rows)} windows in {time.time() - wall:.0f} s wall -> {os.path.normpath(out)}")
    if ol.trk is not None:
        e = np.degrees(np.percentile(ol.trk, 95, axis=0))
        print(f"[track] joint tracking error p95 (deg): legs max {e[:12].max():.2f}, torso {e[12]:.2f}, arms max {e[13:].max():.2f}; "
              f"peak |tau| legs {ol.tau_peak[:12].max():.0f} Nm (ankles {ol.tau_peak[[4, 5, 10, 11]].max():.0f})")
    d0 = np.array([[r["d0_roll"], r["d0_pitch"]] for r in rows])
    print(f"[sync] divergence at the sync instant: |roll| max {np.abs(d0[:, 0]).max():.3f}, |pitch| max {np.abs(d0[:, 1]).max():.3f} deg")
    print_table(P, f"open loop {a.mode}, window {a.window:g} s, d {a.d:+.3f}: divergence = sim - robot (deg), IMU-equivalent")
    return 0


if __name__ == "__main__":
    sys.exit(main())
