#!/usr/bin/env python3
"""delay_path.py robot|rigcap|rig|figs|tables -- WHERE the H1-2 loop delay is measured, hop by hop, robot vs the lock-step rig
(2026-11-25). Regenerates every number and figure of results/DELAY_PATH_2026-11-25.md. Analysis only, plus one passive DDS capture
of a rig the operator launched (rigcap). Reuses tools/actuator_id.py (loaders, the one-clock mapping, the Bridge rebuild).

  robot   per walk bag (actuator_id.RUNS): hop timings from the bag stamps + the Bridge tab log; the PD-law lag scan with its full
          R^2(L) profile; the lag split's L2 profile; two INDEPENDENT lag estimates (event-aligned step responses around the 50 Hz
          target steps, cross-correlation of increments) -> logs/replay/delay_path/robot_<tag>.json (+ _curves.npz)
  rigcap  passive capture of ONE lock-step rig's per-frame wire (its SDK DDS domain, loopback, best-effort readers that never
          back-pressure the rig): rt/lockstep/state (tick + q), rt/lockstep/cmd (the tick it answers + wire q + tau),
          rt/lowstate (full, policy frames: q, dq, tau_est), rt/sim_base_pose (sim t + qpos, every 10th frame)
  rig     the capture + the sim / MovementModule traces of logs/replay/delaypath_rig -> logs/replay/delay_path/rig.json
  figs    logs/replay/delay_path/fig*.png
  tables  logs/replay/delay_path/tables.md (the report's tables)

  ~/miniconda3/envs/tv/bin/python tools/delay_path.py robot && ... rig && ... figs && ... tables

Clock conventions (all ms):
  ji_ts   Bridge getter stamp, get_joints_imu.py:212 (CLOCK_MONOTONIC mod 100 s on pc4; the sim tick in lock-step)
  mm_ts   MovementModule publish stamp, joint_set_body col 27 (main.py: now_ms = clock.ms100() right before publish)
  obs_age col 28 = mm_ts - ji_ts of the sample the policy used
  L       the PD-law lag: tau_est(at its ji_ts) = kp_eff (wire(ji_ts - L) - q(ji_ts)) - kd_eff v + F sign(v) + c; wire = the Bridge
          setter rebuilt at 1 kHz from mm_ts (actuator_id.bridge_wire) -> L runs from mm_ts to the ji_ts of the responding tau_est
"""
import argparse
import glob
import json
import os
import re
import signal
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ROOT = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(ROOT, "logs", "replay", "delay_path")
RIG = os.path.join(ROOT, "logs", "replay", "delaypath_rig")
SCENE = os.path.join(ROOT, "..", "unitree_robots", "h1_2", "scene_comx06_armature_hand790_desk.xml")
LAGS = np.arange(0.0, 25.01, 0.5)            # the lag grid of actuator_id.robot_cmd
L2S = np.arange(-10.0, 4.01, 1.0)            # the lag split's q / v shift
XL = np.arange(0.0, 20.01, 0.25)             # cross-correlation lags
EBINS = np.arange(-6.0, 18.01, 0.5)          # event-average bins (ms since the MM stamp)
LEGS = list(range(13))


def pct(x, p=(5, 50, 95)):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    return [float(v) for v in np.percentile(x, p)] if len(x) else [float("nan")] * len(p)


# ── robot: hops ────────────────────────────────────────────────────────────────────────────────────────────────────────────────
ACT_RE = re.compile(r"\[Bridge set\] action_age ms: min=([\d.]+) mean=([\d.]+) max=([\d.]+) \(n=(\d+)\)"
                    r"(?: \| obs_age ms: min=([\d.]+) mean=([\d.]+) max=([\d.]+) \| loop mean=([\d.]+))?")
GUARD_RE = re.compile(r"state stream OK: (\d+) Hz")


def bridge_log_stats(A, br, bag, t_a, t_b):
    """the robot Bridge's own 1 Hz action_age / obs_age lines (joint_set.py: action_age = setter tick time - mm_ts, at the tick
    that drains the command) inside the walk window, mapped through the POLICY SWITCH line of the MovementModule tab"""
    td = br.tab_dir_of(os.path.join(A.BAGS, bag))
    sw = br.tab_events(td)[0]
    rows, hz = [], []
    for line in open(os.path.join(td, "BridgeModule.log"), errors="replace"):
        m = A.TLOG.match(line)
        if not m:
            continue
        g = GUARD_RE.search(line)
        if g:
            hz.append(int(g.group(1)))
        c = ACT_RE.search(line)
        if c and sw and sw[0] + t_a + 1.0 <= br.tsec(m) <= sw[0] + t_b:
            rows.append([float(v) if v is not None else np.nan for v in c.groups()])
    r = np.array(rows) if rows else np.zeros((0, 8))
    return {"n_lines": int(len(r)), "act_mean_median": float(np.median(r[:, 1])) if len(r) else None,
            "act_mean_p5_p95": pct(r[:, 1], (5, 95)) if len(r) else None, "act_min_min": float(r[:, 0].min()) if len(r) else None,
            "act_max_median": float(np.median(r[:, 2])) if len(r) else None, "act_max_max": float(r[:, 2].max()) if len(r) else None,
            "obs_mean_median": float(np.nanmedian(r[:, 5])) if len(r) else None, "loop_mean_median": float(np.nanmedian(r[:, 7])) if len(r) else None,
            "stream_guard_hz": hz, "tab": os.path.basename(td),
            "per_s": {"act_min": r[:, 0].tolist(), "act_mean": r[:, 1].tolist(), "act_max": r[:, 2].tolist(), "obs_mean": r[:, 5].tolist()}}


def hop_stats(A, br, R, bag):
    B = R["B"]
    k = "f32/BridgeModule/joint_set_body"
    mb = A.unwrap_ms(B[k][:, 27])
    off = float(np.median(B[k + "_t"] * 1000.0 - mb))
    tj = (R["t"] + R["t_sw"]) * 1000.0                          # ji_ts on the one clock (ms)
    tu = (R["tu"] + R["t_sw"]) * 1000.0                         # mm_ts
    inw_j = (R["t"] > R["t_a"]) & (R["t"] < R["t_b"])
    inw_u = (R["tu"] > R["t_a"]) & (R["tu"] < R["t_b"])
    dtj = np.diff(tj[inw_j])
    # policy_io: stamp = clock.ms100() right after the ACTIVE policy's inference (main.py _publish_io), obs = what it saw
    pio, w = B["pio"], B["pio_w"]
    pm = (B["pio_t"] - R["t_sw"] > 0) & (w == w[-1])
    ps = A.unwrap_ms(pio[pm, 0]) + off
    ps += np.round((B["pio_t"][pm] * 1000.0 - ps) / 100000.0) * 100000.0
    obs = pio[pm, 1:1 + (w[-1] - 28)].astype(np.float64)
    D = A.deploy(R["walk"])
    O = D["observations"]
    osdk = np.array(D["joint_ids_map"])[np.array(O["joint_pos_rel"]["params"]["asset_cfg"]["joint_ids"])]
    o_v = 3 + 3 + 27                                             # base_ang_vel, projected_gravity, joint_pos_rel -> joint_vel_rel
    sc = np.float32(O["joint_vel_rel"].get("scale") or 0.05)
    dqo = (R["dq"][:, osdk].astype(np.float32) * sc).astype(np.float64)
    pw = np.nonzero((ps / 1000.0 - R["t_sw"] > R["t_a"]) & (ps / 1000.0 - R["t_sw"] < R["t_b"]))[0]
    used, err, newer = [], [], []
    for i in pw:                                                 # which ji record's dq is in this observation (exact float match)
        c = np.nonzero((tj > ps[i] - 40.0) & (tj <= ps[i] + 1.0))[0]
        e = np.abs(dqo[c] - obs[i, o_v:o_v + 27]).max(axis=1)
        j = c[np.argmin(e)]
        used.append(tj[j]); err.append(float(e.min())); newer.append(int(((tj > tj[j]) & (tj <= ps[i])).sum()))
    used, err = np.array(used), np.array(err)
    jb = np.clip(np.searchsorted(tu, ps[pw]), 0, len(tu) - 1)    # the joint_set_body row of the same step
    oa = R["obs_age_ms"]
    nb = np.bincount(newer, minlength=3)
    return {"ji_period_ms": pct(dtj), "ji_rate_hz": float(1000.0 / dtj.mean()), "ji_gap_gt3ms_pct": float(100 * (dtj > 3.0).mean()),
            "ji_lowstates_unpublished_per_s": float(500.0 - 1000.0 / dtj.mean()),
            "mm_period_ms": pct(np.diff(tu[inw_u])), "obs_age_col28_ms": pct(oa[inw_u]), "n_steps": int(inw_u.sum()),
            "obs_match_n": int(len(err)), "obs_match_exact_pct": float(100 * (err == 0).mean()),
            "obs_age_check_minus_col28_ms_maxabs": float(np.abs((tu[jb] - used) - oa[np.searchsorted(tu, tu[jb])]).max()),
            "pio_minus_used_ms": pct(ps[pw] - used), "mm_minus_pio_ms": pct(tu[jb] - ps[pw]),
            "newer_ji_before_mm_ts": nb[:3].tolist() + [int(nb[3:].sum())],
            "ji_bag_hop_ms": R["ji_hop_ms"]}, \
        {"hop_ji_dt": dtj, "hop_obs_age": oa[inw_u], "hop_pio_used": ps[pw] - used, "hop_mm_pio": tu[jb] - ps[pw], "hop_mm_dt": np.diff(tu[inw_u])}


# ── robot: the PD-law lag, three ways ───────────────────────────────────────────────────────────────────────────────────────────
def lstsq_profile(t, q, v, tau, tg, wire, sel):
    """actuator_id.fit_pd's model at EVERY lag of the grid: R^2(L), rms(L), coefficients(L)"""
    s = np.where(np.abs(v) > 0.05, np.sign(v), 0.0)
    y = tau[sel]
    sst = float(((y - y.mean()) ** 2).sum())
    r2, rms, co = [], [], []
    for L in LAGS:
        w = np.interp(t - L / 1000.0, tg, wire)
        X = np.stack([w - q, -v, s, np.ones_like(q)], axis=1)[sel]
        c, *_ = np.linalg.lstsq(X, y, rcond=None)
        r = y - X @ c
        sse = float(r @ r)
        r2.append(1.0 - sse / sst); rms.append(np.sqrt(sse / len(y))); co.append(c)
    return np.array(r2), np.array(rms), np.array(co), float(y.std()), int(sel.sum())


def l2_profile(t, q, v, tau, tg, wire, sel, L1, kp, kd):
    """the lag split at a fixed command lag L1: tau = a wire(t-L1) - a' q(t-L2) - b v(t-L2) + c over L2 (rms, a/kp, a'/kp, b/kd)"""
    y = tau[sel]
    w = np.interp(t[sel] - L1 / 1000.0, tg, wire)
    out = []
    for L2 in L2S:
        qq = np.interp(t[sel] - L2 / 1000.0, t, q)
        vv = np.interp(t[sel] - L2 / 1000.0, t, v)
        X = np.stack([w, -qq, -vv, np.ones_like(qq)], axis=1)
        c, *_ = np.linalg.lstsq(X, y, rcond=None)
        r = y - X @ c
        out.append([L2, float(np.sqrt(r @ r / len(y))), c[0] / kp, c[1] / kp, c[2] / kd])
    return np.array(out)


def xcorr_increments(t, sig, tg, wire, idx):
    """INDEPENDENT 1: Pearson correlation of the tau_est increments between consecutive getter samples with the rebuilt wire's
    increments over the same interval shifted by L; no gains, no least squares. Peak refined by a parabola."""
    dy = sig[idx + 1] - sig[idx]
    rho = np.array([np.corrcoef(np.interp(t[idx + 1] - L / 1000.0, tg, wire) - np.interp(t[idx] - L / 1000.0, tg, wire), dy)[0, 1]
                    for L in XL])
    k = int(np.argmax(rho))
    off = 0.0
    if 0 < k < len(XL) - 1:
        a, b, c = rho[k - 1], rho[k], rho[k + 1]
        off = 0.5 * (a - c) / (a - 2 * b + c) * (XL[1] - XL[0])
    return float(XL[k] + off), float(rho[k]), rho


def t50(xc, yc):
    for i in range(1, len(yc)):
        if np.isfinite(yc[i - 1]) and np.isfinite(yc[i]) and yc[i - 1] < 0.5 <= yc[i]:
            return float(xc[i - 1] + (0.5 - yc[i - 1]) / (yc[i] - yc[i - 1]) * (xc[i] - xc[i - 1]))
    return float("nan")


def event_average(A, R, j, kp, kd, v, tg, wire, bind, rng, nboot=200):
    """INDEPENDENT 2: the 50 Hz target steps that the 1 kHz slew passes in ONE tick (0.01 rad <= |du| <= rate x 1 ms), no cap
    binding within -10..+25 ms. Per event: sign(du) (tau_est - its mean over the 6 ms before mm_ts) / (kp |du|) at every getter
    sample from -6 to +18 ms; pooled, median per 0.5 ms bin -> a normalised step; t50 = its 0.5 crossing (ms after mm_ts).
    raw = tau_est itself; res = tau_est + kp q + kd v (nominal gains: the angle and rate terms removed, the command term left)."""
    t, tu, U = R["t"], R["tu"], R["U"]
    du = np.diff(U[:, j])
    te = tu[1:]
    ok = (np.abs(du) >= 0.01) & (np.abs(du) <= A.RATE[j] * 0.001) & (te > R["t_a"] + 0.05) & (te < R["t_b"] - 0.05)
    bi = np.searchsorted(tg, te)
    ok &= np.array([not bind[max(0, b - 10):b + 25, j].any() for b in bi])
    raw = R["tau"][:, j]
    res = raw + kp * R["q"][:, j] + kd * v
    wv = kp * np.interp(t, tg, wire)
    X, Y, E = [], {"raw": [], "res": [], "wire": []}, []
    for n, e in enumerate(np.nonzero(ok)[0]):
        i0, i1 = np.searchsorted(t, te[e] - 0.0065), np.searchsorted(t, te[e] + 0.0185)
        tt = (t[i0:i1] - te[e]) * 1000.0
        pre = tt < 0
        if pre.sum() < 2:
            continue
        for k, sig in (("raw", raw), ("res", res), ("wire", wv)):
            Y[k].append(np.sign(du[e]) * (sig[i0:i1] - sig[i0:i1][pre].mean()) / (kp * abs(du[e])))
        X.append(tt); E.append(np.full(len(tt), n))
    xc = 0.5 * (EBINS[:-1] + EBINS[1:])
    if not X:
        return {"n_events": 0}
    X, E = np.concatenate(X), np.concatenate(E)
    b = np.digitize(X, EBINS) - 1
    out = {"n_events": int(len(np.unique(E))), "x": xc.tolist()}
    for k in Y:
        y = np.concatenate(Y[k])
        cur = np.array([np.median(y[b == i]) if (b == i).sum() > 5 else np.nan for i in range(len(xc))])
        out[k] = cur.tolist()
        out["t50_" + k] = t50(xc, cur)
    ev = np.unique(E)                                             # bootstrap over events: the spread of t50 (raw)
    bs = []
    for _ in range(nboot):
        pick = rng.choice(ev, len(ev))
        cnt = np.bincount(pick, minlength=ev.max() + 1)
        wgt = cnt[E]
        y = np.concatenate(Y["raw"])
        cur = []
        for i in range(len(xc)):
            m = (b == i) & (wgt > 0)
            if m.sum() < 5:
                cur.append(np.nan); continue
            ys, ws = y[m], wgt[m]
            o = np.argsort(ys); cw = np.cumsum(ws[o])
            cur.append(ys[o][np.searchsorted(cw, 0.5 * cw[-1])])
        bs.append(t50(xc, np.array(cur)))
    out["t50_raw_ci90"] = pct(bs, (5, 95))
    return out


def robot_cmd(a):
    import actuator_id as A
    import bag_read as br
    os.makedirs(OUT, exist_ok=True)
    rng = np.random.default_rng(1)
    for tag in a.tags or list(A.RUNS):
        bag = A.RUNS[tag][0]
        R = A.load_run(bag)
        D = A.deploy(R["walk"])
        kp, kd = np.array(D["stiffness"][:13], float), np.array(D["damping"][:13], float)
        tg, cur, wire, bind, qg = A.bridge_wire(R, kp)
        t = R["t"]
        inwin = (t > R["t_a"] + 0.05) & (t < R["t_b"] - 0.05)
        dqdt = A.q_rate(t, R["q"][:, :13])
        out = {"tag": tag, "bag": bag, "walk": R["walk"], "walk_s": float(R["t_b"] - R["t_a"]), "kp": kp.tolist(), "kd": kd.tolist(),
               "bridge_log": bridge_log_stats(A, br, bag, R["t_a"], R["t_b"]), "joints": []}
        out["hops"], hop_raw = hop_stats(A, br, R, bag)
        print(f"[{tag}] hops {json.dumps(out['hops'])[:400]}", flush=True)
        curves = {"lags": LAGS, "l2s": L2S, "xl": XL, **hop_raw}
        idx = np.nonzero(inwin)[0][:-1]
        for j in LEGS:
            prof = {}
            for vn, V in (("dq", R["dq"][:, j]), ("dqdt", dqdt[:, j])):
                prof[vn] = lstsq_profile(t, R["q"][:, j], V, R["tau"][:, j], tg, wire[:, j], inwin)
            vbest = min(prof, key=lambda k: prof[k][1].min())        # actuator_id's rule: the velocity with the smaller residual
            r2, rms, co, sd, n = prof[vbest]
            V = R["dq"][:, j] if vbest == "dq" else dqdt[:, j]
            ib = int(np.argmin(rms))
            L1 = float(LAGS[ib])
            l2 = l2_profile(t, R["q"][:, j], V, R["tau"][:, j], tg, wire[:, j], inwin, L1, kp[j], kd[j])
            res_sig = R["tau"][:, j] + kp[j] * R["q"][:, j] + kd[j] * V
            xr = xcorr_increments(t, R["tau"][:, j], tg, wire[:, j], idx)
            xs = xcorr_increments(t, res_sig, tg, wire[:, j], idx)
            ev = event_average(A, R, j, kp[j], kd[j], V, tg, wire[:, j], bind, rng, nboot=(100 if j in (1, 2, 3, 5, 7, 8, 9, 11) else 0))
            il2 = int(np.argmin(l2[:, 1]))
            # what the R^2 rests on: (a) NO fitted parameter -- the gains as sent (kp, kd of deploy.yaml), only the lag;
            # (b) the fitted model with the raw 50 Hz MM target held (no slew, no cap) instead of the rebuilt wire
            y = R["tau"][inwin, j]
            sst = float(((y - y.mean()) ** 2).sum())
            wL = np.interp(t - L1 / 1000.0, tg, wire[:, j])
            r_nom = y - (kp[j] * (wL - R["q"][:, j]) - kd[j] * V)[inwin]
            ih = np.clip(np.searchsorted(R["tu"], t - L1 / 1000.0, side="right") - 1, 0, len(R["tu"]) - 1)
            sgn = np.where(np.abs(V) > 0.05, np.sign(V), 0.0)
            Xr = np.stack([R["U"][ih, j] - R["q"][:, j], -V, sgn, np.ones_like(V)], axis=1)[inwin]
            cr, *_ = np.linalg.lstsq(Xr, y, rcond=None)
            r_raw = y - Xr @ cr
            res = {"r2_nominal_gains": 1.0 - float(r_nom @ r_nom) / sst, "rms_nominal_gains": float(np.sqrt(np.mean(r_nom ** 2))),
                   "r2_raw_target": 1.0 - float(r_raw @ r_raw) / sst}
            res.update({"j": j, "name": A.NAMES[j], "vel": vbest, "n": n, "tau_std": sd, "lag_ms": L1, "r2": float(r2[ib]), "rms": float(rms[ib]),
                   "r2_lag0": float(r2[0]), "rms_lag0": float(rms[0]), "kp_ratio": float(co[ib][0] / kp[j]), "kd_ratio": float(co[ib][1] / kd[j]),
                   "kp_ratio_lag0": float(co[0][0] / kp[j]), "kd_ratio_lag0": float(co[0][1] / kd[j]),
                   "l2_best_ms": float(l2[il2, 0]), "l2_rms_best": float(l2[il2, 1]), "l2_rms_at0": float(l2[L2S == 0.0, 1][0]),
                   "l2_rms_at_plus4": float(l2[L2S == 4.0, 1][0]), "l2_bkd_best": float(l2[il2, 4]), "l2_bkd_at0": float(l2[L2S == 0.0, 4][0]),
                   "xcorr_raw_ms": xr[0], "xcorr_raw_rho": xr[1], "xcorr_res_ms": xs[0], "xcorr_res_rho": xs[1],
                   "ev_n": ev.get("n_events", 0), "ev_t50_raw": ev.get("t50_raw"), "ev_t50_res": ev.get("t50_res"), "ev_t50_wire": ev.get("t50_wire"),
                   "ev_t50_raw_ci90": ev.get("t50_raw_ci90")})
            out["joints"].append(res)
            curves[f"r2_{j}"] = r2; curves[f"l2_{j}"] = l2; curves[f"xr_{j}"] = xr[2]; curves[f"xs_{j}"] = xs[2]
            for k in ("raw", "res", "wire"):
                if k in ev:
                    curves[f"ev_{k}_{j}"] = np.array(ev[k])
            curves["ev_x"] = 0.5 * (EBINS[:-1] + EBINS[1:])
            print(f"[{tag}] {A.SHORT[j]:4s} {vbest:4s} L {L1:4.1f}  R2 {r2[ib]:.4f} (lag0 {r2[0]:.4f})  L2* {l2[il2, 0]:+.0f} (rms {l2[il2, 1]:.3f}"
                  f" vs {res['l2_rms_at0']:.3f} at 0)  xcorr {xr[0]:.2f}/{xs[0]:.2f}  t50 {res['ev_t50_raw']:.2f}/{res['ev_t50_res']:.2f}"
                  f" (n {res['ev_n']})", flush=True)
        if tag == a.zoom_tag:                                       # the zoom figure's raw material
            zs = (t > a.zoom_t0) & (t < a.zoom_t0 + 0.4)
            curves["zoom_t"] = t[zs]
            for j in (2, 8, 5, 11):
                jj = next(x for x in out["joints"] if x["j"] == j)
                V = R["dq"][:, j] if jj["vel"] == "dq" else dqdt[:, j]
                r2, rms, co, sd, n = lstsq_profile(t, R["q"][:, j], V, R["tau"][:, j], tg, wire[:, j], inwin)
                c = co[int(np.argmin(rms))]
                s = np.where(np.abs(V) > 0.05, np.sign(V), 0.0)
                pred = lambda L: c[0] * (np.interp(t[zs] - L / 1000.0, tg, wire[:, j]) - R["q"][zs, j]) - c[1] * V[zs] + c[2] * s[zs] + c[3]
                curves[f"zoom_tau_{j}"] = R["tau"][zs, j]
                curves[f"zoom_p0_{j}"] = pred(0.0)
                curves[f"zoom_pL_{j}"] = pred(jj["lag_ms"])
                curves[f"zoom_L_{j}"] = jj["lag_ms"]
                curves[f"zoom_u_{j}"] = np.interp(t[zs], tg, wire[:, j])
                # the residual series of the whole walk at the best lag (fig: residual)
                w = np.interp(t - jj["lag_ms"] / 1000.0, tg, wire[:, j])
                curves[f"resid_{j}"] = (R["tau"][:, j] - (c[0] * (w - R["q"][:, j]) - c[1] * V + c[2] * s + c[3]))[inwin]
                curves[f"resid_tau_{j}"] = R["tau"][inwin, j]
            curves["resid_t"] = t[inwin]
            curves["zoom_tu"] = R["tu"][(R["tu"] > a.zoom_t0) & (R["tu"] < a.zoom_t0 + 0.4)]
        json.dump(out, open(os.path.join(OUT, f"robot_{tag}.json"), "w"), indent=1)
        np.savez_compressed(os.path.join(OUT, f"robot_{tag}_curves.npz"), **curves)


# ── rigcap: the rig's own wire, frame by frame ─────────────────────────────────────────────────────────────────────────────────
def _hexf(s):
    b = bytes.fromhex(s)
    return int.from_bytes(b[:4], "little"), np.frombuffer(b[4:], dtype="<f4")


def rigcap_cmd(a):
    os.environ.setdefault("CYCLONEDDS_URI", "file://" + os.path.join(HERE, "cyclonedds_lo.xml"))
    out = os.path.abspath(a.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    os.chdir(os.path.dirname(out))
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.qos import Policy, Qos
    from cyclonedds.sub import DataReader
    from cyclonedds.topic import Topic
    from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    dp = DomainParticipant(a.domain)
    qos = Qos(Policy.Reliability.BestEffort, Policy.History.KeepLast(200000))
    rd = {k: DataReader(dp, Topic(dp, k, T), qos=qos) for k, T in
          (("rt/lockstep/state", String_), ("rt/lockstep/cmd", String_), ("rt/lowstate", LowState_), ("rt/sim_base_pose", String_))}
    stop = {"f": False}
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.__setitem__("f", True))
    st, cm, ls, po = [], [], [], []
    t0 = time.time(); tp = t0
    print(f"[rigcap] domain {a.domain} -> {out}.npz", flush=True)
    while not stop["f"] and not (a.max_s and time.time() - t0 > a.max_s):
        got = 0
        for k, r in rd.items():
            try:
                smp = r.take(N=8192)
            except Exception as e:  # noqa: BLE001
                print(f"[rigcap] take {k}: {e}", flush=True); continue
            wall = time.monotonic_ns()
            got += len(smp)
            for m in smp:
                try:
                    if k == "rt/lockstep/state":
                        tick, v = _hexf(m.data); st.append((tick, wall, v.copy()))
                    elif k == "rt/lockstep/cmd":
                        tick, v = _hexf(m.data); cm.append((tick, wall, v.copy()))
                    elif k == "rt/lowstate":
                        ms = m.motor_state
                        ls.append((int(m.tick), wall, np.array([[ms[i].q, ms[i].dq, ms[i].tau_est] for i in range(27)], np.float32)))
                    else:
                        js = json.loads(m.data)
                        if "qj" in js:
                            po.append((float(js["t"]), int(js.get("seq", -1)), wall, np.array(js["qj"], np.float64)))
                except Exception:  # noqa: BLE001  (an invalid sample)
                    continue
        if not got:
            time.sleep(0.002)
        if time.time() - tp > 10:
            tp = time.time()
            print(f"[rigcap] state {len(st)} cmd {len(cm)} lowstate {len(ls)} pose {len(po)}", flush=True)
    sv = {}
    if st:
        sv.update(st_tick=np.array([x[0] for x in st], np.int64), st_wall=np.array([x[1] for x in st], np.int64), st_q=np.stack([x[2] for x in st]))
    if cm:
        sv.update(cmd_tick=np.array([x[0] for x in cm], np.int64), cmd_wall=np.array([x[1] for x in cm], np.int64), cmd_v=np.stack([x[2] for x in cm]))
    if ls:
        sv.update(ls_tick=np.array([x[0] for x in ls], np.int64), ls_wall=np.array([x[1] for x in ls], np.int64), ls_v=np.stack([x[2] for x in ls]))
    if po:
        n = min(len(x[3]) for x in po)
        sv.update(po_t=np.array([x[0] for x in po]), po_seq=np.array([x[1] for x in po], np.int64), po_wall=np.array([x[2] for x in po], np.int64),
                  po_qj=np.stack([x[3][:n] for x in po]))
    np.savez_compressed(out + ".npz", **sv)
    print(f"[rigcap] saved: state {len(st)} cmd {len(cm)} lowstate {len(ls)} pose {len(po)}", flush=True)


# ── rig: the same questions on the lock-step rig, where the code gives the truth ───────────────────────────────────────────────
def fnv_zero(n):
    h = 1469598103934665603
    for _ in range(8 * n):
        h = (h * 1099511628211) & 0xFFFFFFFFFFFFFFFF          # h ^= 0 is a no-op
    return f"{h:016x}"


def rig_cmd(a):
    import mujoco
    import actuator_id as A
    os.makedirs(OUT, exist_ok=True)
    C = np.load(os.path.join(RIG, "cap.npz"))
    m = mujoco.MjModel.from_xml_path(SCENE)
    nm = 27
    names = [m.joint(m.actuator_trnid[i, 0]).name for i in range(nm)]
    qa = m.jnt_qposadr[m.joint("floating_base_joint").id]
    qadr = np.array([m.jnt_qposadr[m.joint(n).id] - (qa + 7) for n in names])
    frc = [m.joint(m.sensor_objid[2 * nm + i]).name for i in range(nm)]
    slot = np.array([frc.index(n) for n in names])                  # rt/lowstate tau_est slot that carries SDK joint i's torque
    out = {"scene": os.path.basename(SCENE), "mujoco": mujoco.__version__, "dt": float(m.opt.timestep), "integrator": int(m.opt.integrator),
           "tau_est_slot_mismatch": [[i, names[i], frc[i]] for i in range(nm) if frc[i] != names[i]]}

    def first(tick, arr):
        u, i = np.unique(tick, return_index=True)
        return u, arr[i]
    st_t, st_q = first(C["st_tick"], C["st_q"])
    cm_t, cm_v = first(C["cmd_tick"], C["cmd_v"])
    ls_t, ls_v = first(C["ls_tick"], C["ls_v"])
    out["capture"] = {"state_frames": int(len(st_t)), "state_dups": int(len(C["st_tick"]) - len(st_t)), "cmd_frames": int(len(cm_t)),
                      "cmd_dups": int(len(C["cmd_tick"]) - len(cm_t)), "lowstate_policy_frames": int(len(ls_t)), "pose_msgs": int(len(C["po_t"])),
                      "state_tick_steps_ms": np.unique(np.diff(st_t)).tolist(), "cmd_tick_steps_ms": np.unique(np.diff(cm_t)).tolist(),
                      "lowstate_ticks_mod20": np.unique(ls_t % 20).tolist(), "sim_s": float(st_t[-1] / 1000.0)}
    N = int(st_t[-1] // 2 + 1)
    Q = np.full((N, nm), np.nan); Q[st_t // 2] = st_q
    W = np.full((N, nm), np.nan); W[cm_t // 2] = cm_v[:, :nm]
    TFF = np.full((N, nm), np.nan); TFF[cm_t // 2] = cm_v[:, nm:2 * nm]
    # 1. which sim time does a lowstate stamped tick X carry? sim_base_pose (published BEFORE the step: t, qpos(t)) vs the state q
    pt = np.round(C["po_t"] * 1000).astype(int)
    pq = C["po_qj"][:, qadr]
    lab = {}
    for off in (-2, 0, 2, 4):
        k = (pt + off) // 2
        okk = (k >= 0) & (k < N)
        d = np.nanmax(np.abs(Q[k[okk], :13] - pq[okk, :13]), axis=1)
        lab[str(off)] = {"median_max_abs_rad": float(np.nanmedian(d)), "p99": float(np.nanpercentile(d, 99)), "n": int(okk.sum())}
    out["state_label"] = lab
    # 2. the exact PD test: tau_est(X) = kp (wire answering X - L1) - q of the state stamped X - Lq) - kd v(that state) + tau_ff
    D = A.deploy(a.walk)
    kp, kd = np.array(D["stiffness"][:nm], float), np.array(D["damping"][:nm], float)
    lim = np.array([abs(m.actuator_ctrlrange[i, 1]) for i in range(nm)])
    tau = ls_v[:, slot, 2]
    k = ls_t // 2
    sel = ls_t > a.rig_from_ms
    grid = {}
    for L1 in (0, 2, 4, 6, 8, 10):
        for Lq in (0, 2, 4):
            kq, kw = k - Lq // 2, k - L1 // 2
            okk = sel & (kq - 1 >= 0) & (kw >= 0)
            qq = Q[kq[okk]]
            vv = (Q[kq[okk]] - Q[kq[okk] - 1]) / 0.002               # MuJoCo Euler: qvel(t) = (q(t) - q(t - dt)) / dt exactly
            pd = np.clip(kp * (W[kw[okk]] - qq) - kd * vv + TFF[kw[okk]], -lim, lim)
            r = tau[okk][:, :13] - pd[:, :13]
            grid[f"{L1},{Lq}"] = {"rms_per_joint": np.sqrt(np.nanmean(r ** 2, axis=0)).tolist(), "max_rms": float(np.nanmax(np.sqrt(np.nanmean(r ** 2, axis=0)))),
                                 "n": int(okk.sum())}
    out["exact_pd"] = grid
    out["exact_pd_best"] = min(grid, key=lambda g: grid[g]["max_rms"])
    # the 50 Hz tau_est sits on policy frames, where the wire of the PREVIOUS period has usually been constant for 18 ms: only the
    # samples whose wire was still slewing between X-10 and X-2 can tell L1 = 4 / 6 / 8 apart. Pooled over the 13 leg + torso joints.
    disc = {}
    kq = k - 1
    okk = sel & (k - 5 >= 0)
    qq = Q[kq[okk]]
    vv = (Q[kq[okk]] - Q[kq[okk] - 1]) / 0.002
    mv = np.zeros((okk.sum(), 13), bool)
    for d_ in range(1, 5):
        mv |= W[k[okk] - d_, :13] != W[k[okk] - d_ - 1, :13]
    for L1 in (2, 4, 6, 8, 10):
        pd = np.clip(kp * (W[k[okk] - L1 // 2] - qq) - kd * vv + TFF[k[okk] - L1 // 2], -lim, lim)
        r = (tau[okk][:, :13] - pd[:, :13])[mv]
        disc[str(L1)] = {"rms_nm": float(np.sqrt(np.mean(r ** 2))), "max_abs_nm": float(np.abs(r).max()), "n": int(mv.sum())}
    out["exact_pd_slewing_samples_Lq2"] = disc
    # 3. the command of policy frame F lands in the answer to F: the wire moves at policy ticks and holds between them
    dW = np.abs(np.diff(W[:, :12], axis=0)) > 0
    tick_after = (np.arange(1, N) * 2)
    pol = (tick_after % 20) == 0
    okd = np.isfinite(W[1:, 0]) & np.isfinite(W[:-1, 0]) & (tick_after > a.rig_from_ms)
    out["wire_changes"] = {"policy_ticks_changed_pct": float(100 * dW[okd & pol].any(axis=1).mean()),
                           "other_ticks_changed_pct": float(100 * dW[okd & ~pol].any(axis=1).mean()),
                           "by_phase_ms": {str(ph): float(100 * dW[okd & (tick_after % 20 == ph)].any(axis=1).mean()) for ph in range(0, 20, 2)}}
    # 4. the ROBOT's method on the rig: single-lag LS (fit_pd's model) on the 50 Hz tau_est with q, dq of the same packet, and the
    #    lag split with per-frame q
    tsec = ls_t / 1000.0
    tgr = np.arange(N) * 0.002
    res4 = {}
    for j in (2, 8, 3, 5, 1, 9):
        q, dq, tj = ls_v[:, j, 0].astype(float), ls_v[:, j, 1].astype(float), tau[:, j].astype(float)
        wj = W[:, j].copy()
        good = np.isfinite(wj)
        wj = np.interp(tgr, tgr[good], wj[good])
        f = A.fit_pd(tsec, q, dq, tj, tgr, wj, sel, np.arange(0.0, 14.01, 0.5))
        # lag split on the per-frame state (q of the state stamped X - L2, v its exact rate)
        best = None
        y = tj[sel]
        for L1 in np.arange(0.0, 12.01, 2.0):
            w_ = np.interp(tsec[sel] - L1 / 1000.0, tgr, wj)
            for L2 in (-4, -2, 0, 2, 4):
                kk = k[sel] - L2 // 2
                X = np.stack([w_, -Q[kk, j], -(Q[kk, j] - Q[kk - 1, j]) / 0.002, np.ones(sel.sum())], axis=1)
                c, *_ = np.linalg.lstsq(X, y, rcond=None)
                r = y - X @ c
                sse = float(r @ r)
                if best is None or sse < best[0]:
                    best = (sse, L1, L2, c)
        res4[A.SHORT[j]] = {"single_lag_ms": f["lag_ms"], "single_r2": f["r2"], "single_kp_ratio": f["kp_eff"] / kp[j], "single_kd_ratio": f["kd_eff"] / kd[j],
                            "split_L1_ms": best[1], "split_L2_ms": best[2], "split_r2": 1.0 - best[0] / float(((y - y.mean()) ** 2).sum()),
                            "split_rms": float(np.sqrt(best[0] / len(y))), "split_kp_ratio": float(best[3][0] / kp[j]), "split_kd_ratio": float(best[3][2] / kd[j]),
                            "n": int(sel.sum())}
    out["robot_method_on_rig"] = res4
    # 5. the traces the launcher lets through
    tr = {}
    sp = os.path.join(RIG, "sim_trace.txt")
    if os.path.exists(sp):
        L = [ln.split() for ln in open(sp)]
        z = fnv_zero(m.nu)
        ctrl = [x[3] for x in L]
        first_nz = next(i for i, c in enumerate(ctrl) if c != z)
        tr["sim_trace"] = {"frames": len(L), "dt_s": float(L[1][1]) - float(L[0][1]), "ctrl_hash_zero": z,
                           "frames_with_zero_ctrl_at_start": first_nz, "first_pd_frame": first_nz, "first_pd_time_s": float(L[first_nz][1])}
    mp = os.path.join(RIG, "mm_trace.txt")
    if os.path.exists(mp):
        s = np.array([int(ln.split()[0]) for ln in open(mp)])
        tr["mm_trace"] = {"steps": int(len(s)), "stamps_mod20": np.unique(s % 20).tolist(), "stamp_steps_ms": np.unique(np.diff(s)).tolist()[:5]}
    tr["bridge_trace_exists"] = os.path.exists(os.path.join(RIG, "bridge_trace.txt"))
    ml = sorted(glob.glob(os.path.join(ROOT, "logs", "mujoco_locosw_*_60.log")), key=os.path.getmtime)
    if ml:
        hl = [ln.strip() for ln in open(ml[-1], errors="replace") if ln.startswith("[HEADLESS] sim_t") or "act delay" in ln]
        tr["sim_log"] = {"file": os.path.basename(ml[-1]), "lines": hl}
    out["traces"] = tr
    json.dump(out, open(os.path.join(OUT, "rig.json"), "w"), indent=1)
    print(json.dumps({k: out[k] for k in ("state_label", "exact_pd_best", "wire_changes", "robot_method_on_rig", "traces", "tau_est_slot_mismatch")}, indent=1)[:6000])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("robot")
    p.add_argument("tags", nargs="*")
    p.add_argument("--zoom-tag", default="uni")
    p.add_argument("--zoom-t0", type=float, default=60.0)
    p = sp.add_parser("rigcap")
    p.add_argument("--domain", type=int, required=True, help="the rig's SDK DDS domain (instance k -> 1 + k)")
    p.add_argument("--out", default=os.path.join(RIG, "cap"))
    p.add_argument("--max-s", type=float, default=0.0)
    p = sp.add_parser("rig")
    p.add_argument("--walk", default="lm7t_t58w_surg")
    p.add_argument("--rig-from-ms", type=float, default=45000.0, help="sim ms from which the walk runs (the plan starts at sim 40 s)")
    sp.add_parser("figs")
    sp.add_parser("tables")
    a = ap.parse_args()
    {"robot": robot_cmd, "rigcap": rigcap_cmd, "rig": rig_cmd, "figs": figs_cmd, "tables": tables_cmd}[a.cmd](a)


BLUE, ORANGE, AQUA, GRAY, INK, INK2, GRID, SURF = "#2a78d6", "#eb6834", "#1baf7a", "#9a9891", "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"


def _style(ax, title=None):
    ax.set_facecolor(SURF)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRAY)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    if title:
        ax.set_title(title, fontsize=9, color=INK, loc="left")


def _runs():
    import actuator_id as A
    return [(tag, json.load(open(os.path.join(OUT, f"robot_{tag}.json")))) for tag in A.RUNS if os.path.exists(os.path.join(OUT, f"robot_{tag}.json"))]


def figs_cmd(a):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 8, "axes.labelcolor": INK2, "figure.facecolor": "white"})
    runs = _runs()
    J = {t: {x["j"]: x for x in r["joints"]} for t, r in runs}
    H = {t: r for t, r in runs}
    med = lambda f: float(np.median([f(t) for t, _ in runs]))
    rig = json.load(open(os.path.join(OUT, "rig.json")))

    # fig1: the chain on one time axis (ms after the getter stamp of the state the policy used)
    pooled = lambda k: float(np.median(np.concatenate([np.load(os.path.join(OUT, f"robot_{t}_curves.npz"))[k] for t, _ in runs])))
    oa, pio = pooled("hop_obs_age"), pooled("hop_pio_used")          # pooled medians over every policy step of the 8 walks
    act = float(np.median(np.concatenate([H[t]["bridge_log"]["per_s"]["act_mean"] for t in H])))
    L = med(lambda t: J[t][2]["lag_ms"])
    fig, ax = plt.subplots(figsize=(10, 3.4))
    _style(ax, "Where the time goes: one policy step, robot vs lock-step rig (ms after the getter stamp of the observed state)")
    rows = [
        (2.0, [(-2.0, 2.0, GRAY, "? Unitree sample -> LowState\n-> getter read (0-2 ms, unstamped)", True, "b"),
               (0.0, pio, BLUE, f"getter -> ROS -> MM\nwait + obs + infer {pio:.1f}", False, "a"),
               (pio, oa - pio, AQUA, f"shadow policy\n+ transform {oa - pio:.1f}", False, "b"),
               (oa, act, ORANGE, f"MM -> setter\ntick {act:.1f}", False, "a"),
               (oa + act, L - act, GRAY, f"setter -> LowCmd -> board -> motor PD -> tau_est\n-> LowState -> getter: {L - act:.1f} ms as ONE sum", True, "a")]),
        (0.8, [(-2.0, 2.0, GRAY, "MuJoCo reports the\nstate one frame late", True, "b"),
               (0.0, 4.0, ORANGE, "wire FIFO 2 frames (4 ms)\nthe stack takes 0 sim-ms", False, "a"),
               (4.0, 2.0, BLUE, "PD torque held 1 frame\n(q of 1 frame before)", False, "b")])]
    for y, segs in rows:
        for x0, w, c, txt, hatch, pos in segs:
            ax.barh(y, w, left=x0, height=0.45, color=c if not hatch else "white", edgecolor=c, hatch="///" if hatch else None, lw=1.2)
            ax.text(x0 + w / 2, y + (0.3 if pos == "a" else -0.3), txt, ha="center", va="bottom" if pos == "a" else "top", fontsize=6.5, color=INK2)
    ax.axvline(0, color=INK, lw=0.8)
    ax.plot([oa + L], [2.0], marker="v", color=INK, ms=7)
    ax.text(oa + L + 0.25, 1.9, f"tau_est stamp {oa + L:.1f}\n= obs_age {oa:.1f} + L {L:.1f}", fontsize=7, color=INK)
    ax.plot([6.0], [0.8], marker="v", color=INK, ms=7)
    ax.text(6.25, 0.7, "tau_est stamp 6.0 = obs_age 0 + L1 6", fontsize=7, color=INK)
    ax.set_yticks([2.0, 0.8]); ax.set_yticklabels(["robot\n(8 walks, pooled\nmedians)", "rig\n(lock-step, exact)"], fontsize=8, color=INK)
    ax.set_xlim(-3.5, 16); ax.set_ylim(0.2, 2.9); ax.set_xlabel("ms")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig1_chain.png"), dpi=150); plt.close(fig)

    # fig2: the zoom -- tau_est vs the PD prediction at lag 0 and at the fitted lag
    Z = np.load(os.path.join(OUT, "robot_uni_curves.npz"))
    fig, axs = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for ax, j, nm in ((axs[0], 2, "L hip roll"), (axs[1], 5, "L ankle roll")):
        _style(ax, f"{nm} (uni): tau_est vs the PD law of the rebuilt wire command, same fitted gains, two lags")
        tz = (Z["zoom_t"] - Z["zoom_t"][0]) * 1000.0
        for tu in Z["zoom_tu"]:
            ax.axvline((tu - Z["zoom_t"][0]) * 1000.0, color=GRID, lw=0.8, zorder=0)
        ax.plot(tz, Z[f"zoom_p0_{j}"], color=ORANGE, lw=1.6, label="PD at lag 0")
        ax.plot(tz, Z[f"zoom_pL_{j}"], color=BLUE, lw=1.6, label=f"PD at lag {float(Z[f'zoom_L_{j}']):.1f} ms")
        ax.plot(tz, Z[f"zoom_tau_{j}"], "o", color=INK, ms=2.6, label="tau_est (getter samples)")
        ax.set_ylabel("Nm")
        ax.legend(fontsize=7, frameon=False, loc="upper right", ncol=3)
    axs[1].set_xlabel("ms (vertical lines = MovementModule publish stamps, 50 Hz)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig2_zoom.png"), dpi=150); plt.close(fig)

    # fig3: independent estimates -- event-aligned step responses (uni) + per-run comparison of the three estimators
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.8), gridspec_kw={"width_ratios": [1.15, 1]})
    ax = axs[0]
    _style(ax, "Step response around 50 Hz target steps (uni, raw tau_est)")
    x = Z["ev_x"]
    ax.plot(x, Z["ev_wire_2"], color=GRAY, lw=1.4, ls="--", label="rebuilt wire, L hip roll")
    for j, c, nm in ((2, BLUE, "L hip roll"), (5, ORANGE, "L ankle roll"), (3, AQUA, "L knee")):
        ax.plot(x, Z[f"ev_raw_{j}"], color=c, lw=1.8, marker="o", ms=2.5,
                label=f"{nm}: t50 {J['uni'][j]['ev_t50_raw']:.1f} ms (n {J['uni'][j]['ev_n']})")
    ax.axhline(0.5, color=GRAY, lw=0.6)
    ax.set_xlabel("ms after the MovementModule stamp"); ax.set_ylabel("normalised torque step")
    ax.set_ylim(-0.3, 1.15)
    ax.legend(fontsize=6.5, frameon=False, loc="upper left")
    ax = axs[1]
    _style(ax, "L hip roll lag per run: three estimators")
    tags = [t for t, _ in runs]
    for k, (f, c, mk, nm) in enumerate(((lambda t: J[t][2]["lag_ms"], BLUE, "s", "least-squares lag scan (0.5 ms grid)"),
                                        (lambda t: J[t][2]["xcorr_res_ms"], ORANGE, "o", "cross-correlation of increments"),
                                        (lambda t: J[t][2]["ev_t50_raw"], AQUA, "D", "event average t50 (raw tau_est)"))):
        ax.plot([f(t) for t in tags], np.arange(len(tags)) + (k - 1) * 0.2, mk, color=c, ms=5, label=nm)
    for i, t in enumerate(tags):
        ci = J[t][2]["ev_t50_raw_ci90"]
        if ci:
            ax.plot(ci, [i + 0.2] * 2, color=GRAY, lw=1.4, zorder=1)
    ax.set_yticks(range(len(tags))); ax.set_yticklabels(tags, fontsize=7)
    ax.set_xlim(6.0, 10.0); ax.set_xlabel("ms after the MovementModule stamp (grey: raw t50 bootstrap 90 %)")
    ax.legend(fontsize=6.5, frameon=False, loc="center left")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig3_independent.png"), dpi=150); plt.close(fig)

    # fig4: R^2 vs lag, and the lag split's L2 profile
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.6))
    ax = axs[0]
    _style(ax, "R^2 of the PD-law fit vs the command lag L (uni)")
    for j, c, nm in ((2, BLUE, "L hip roll"), (5, ORANGE, "L ankle roll"), (3, AQUA, "L knee")):
        ax.plot(Z["lags"], Z[f"r2_{j}"], color=c, lw=1.8, label=f"{nm}: {J['uni'][j]['r2_lag0']:.3f} at 0 -> {J['uni'][j]['r2']:.4f} at {J['uni'][j]['lag_ms']:.1f} ms")
    ax.set_xlabel("L (ms)"); ax.set_ylabel("R^2"); ax.set_ylim(0.85, 1.0)
    ax.legend(fontsize=6.5, frameon=False, loc="lower center")
    ax = axs[1]
    _style(ax, "Lag split: rms vs the q / rate shift L2 at the best L1 (uni)")
    for j, c, nm in ((2, BLUE, "L hip roll"), (5, ORANGE, "L ankle roll"), (3, AQUA, "L knee")):
        l2 = Z[f"l2_{j}"]
        ax.plot(l2[:, 0], l2[:, 1] / l2[:, 1].min(), color=c, lw=1.8, marker="o", ms=3, label=nm)
    ax.axvline(0, color=GRAY, lw=0.8)
    ax.set_xlabel("L2 (ms; < 0 = tau_est pairs with a LATER reported q)"); ax.set_ylabel("rms / best rms")
    ax.set_ylim(0.98, 1.6)
    ax.legend(fontsize=6.5, frameon=False, loc="upper left")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig4_r2_lag.png"), dpi=150); plt.close(fig)

    # fig5: residuals
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4), gridspec_kw={"width_ratios": [1.6, 1]})
    ax = axs[0]
    _style(ax, "L hip roll (uni): tau_est and the residual at the fitted lag, 3 s of walking")
    rt = Z["resid_t"]
    s = (rt > 60.0) & (rt < 63.0)
    ax.plot(rt[s] - 60.0, Z["resid_tau_2"][s], color=GRAY, lw=1.0, label="tau_est")
    ax.plot(rt[s] - 60.0, Z["resid_2"][s], color=BLUE, lw=1.0, label=f"residual (rms {J['uni'][2]['rms']:.2f} Nm over the walk)")
    ax.set_xlabel("s"); ax.set_ylabel("Nm"); ax.legend(fontsize=6.5, frameon=False, loc="upper right")
    ax = axs[1]
    _style(ax, "Residual distribution (uni, whole walk)")
    bins = np.linspace(-6, 6, 121)
    for j, c, nm in ((2, BLUE, "L hip roll"), (5, ORANGE, "L ankle roll"), (8, AQUA, "R hip roll")):
        ax.hist(Z[f"resid_{j}"], bins=bins, histtype="step", color=c, lw=1.4, density=True, label=f"{nm} (std of tau {J['uni'][j]['tau_std']:.0f} Nm)")
    ax.set_xlabel("Nm"); ax.set_yscale("log"); ax.legend(fontsize=6.5, frameon=False, loc="upper left")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig5_residual.png"), dpi=150); plt.close(fig)

    # fig6: the rig, measured
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    ax = axs[0]
    _style(ax, "Rig: which sim time does a state stamped tick X carry?")
    offs = ["-2", "0", "2", "4"]
    ax.bar(range(4), [rig["state_label"][o]["median_max_abs_rad"] for o in offs], color=[GRAY, GRAY, BLUE, GRAY], width=0.6)
    ax.set_xticks(range(4)); ax.set_xticklabels([f"t{int(o):+d}" for o in offs], fontsize=8)
    ax.set_xlabel("state stamped tick ... vs the true qpos(t) of sim_base_pose (floor = its 4-decimal print)")
    ax.set_yscale("log"); ax.set_ylabel("median max |difference| over 13 joints (rad)")
    ax = axs[1]
    _style(ax, "Rig: tau_est(X) = PD(wire answering X - L1, q of state X - Lq)")
    L1s, Lqs = [0, 2, 4, 6, 8, 10], [0, 2, 4]
    M = np.array([[rig["exact_pd"][f"{l1},{lq}"]["max_rms"] for l1 in L1s] for lq in Lqs])
    im = ax.imshow(np.log10(M), cmap="Blues_r", aspect="auto")
    for i in range(len(Lqs)):
        for k in range(len(L1s)):
            ax.text(k, i, f"{M[i, k]:.0e}" if M[i, k] < 0.1 else f"{M[i, k]:.2f}", ha="center", va="center", fontsize=6.5,
                    color="white" if np.log10(M[i, k]) < -2.5 else INK)
    ax.set_xticks(range(len(L1s))); ax.set_xticklabels([f"L1 {x}" for x in L1s])
    ax.set_yticks(range(len(Lqs))); ax.set_yticklabels([f"Lq {x}" for x in Lqs])
    ax.grid(False)
    ax.set_xlabel("max over 13 joints of the rms residual (Nm), policy-frame tau_est samples")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig6_rig.png"), dpi=150); plt.close(fig)
    print("figures ->", OUT)


def tables_cmd(a):
    import actuator_id as A
    runs = _runs()
    C = {t: np.load(os.path.join(OUT, f"robot_{t}_curves.npz")) for t, _ in runs}
    H = {t: r for t, r in runs}
    J = {t: {x["j"]: x for x in r["joints"]} for t, r in runs}
    f2 = lambda v: f"{v:.2f}"
    L = ["# delay_path tables (generated by tools/delay_path.py tables)", ""]
    # T1: per-run hops
    L += ["## T1 per run", "", "| run | walk s | ji period ms med (p5-p95) | ji Hz | obs_age ms med (p5-p95) | obs->ji exact match | ji_ts->pio ms med | pio->mm_ts ms med |"
          " MM period ms p5-p95 | Bridge action_age ms: median of 1 s means (min..max) | stream guard Hz | L hip roll L/R ms | obs_age + L ms |", "|" + "---|" * 13]
    for t, r in runs:
        h, b = r["hops"], r["bridge_log"]
        L.append(f"| {t} | {r['walk_s']:.0f} | {f2(h['ji_period_ms'][1])} ({f2(h['ji_period_ms'][0])}-{f2(h['ji_period_ms'][2])}) | {h['ji_rate_hz']:.0f} | "
                 f"{f2(h['obs_age_col28_ms'][1])} ({f2(h['obs_age_col28_ms'][0])}-{f2(h['obs_age_col28_ms'][2])}) | {h['obs_match_exact_pct']:.1f} % of {h['obs_match_n']} | "
                 f"{f2(h['pio_minus_used_ms'][1])} | {f2(h['mm_minus_pio_ms'][1])} | {h['mm_period_ms'][0]:.1f}-{h['mm_period_ms'][2]:.1f} | "
                 f"{f2(b['act_mean_median'])} ({b['act_min_min']:.1f}..{b['act_max_max']:.1f}) | {','.join(map(str, b['stream_guard_hz']))} | "
                 f"{J[t][2]['lag_ms']:.1f} / {J[t][8]['lag_ms']:.1f} | {h['obs_age_col28_ms'][1] + J[t][2]['lag_ms']:.1f} |")
    # T1b: pooled
    pool = lambda k: np.concatenate([C[t][k] for t in C])
    actm = np.concatenate([H[t]["bridge_log"]["per_s"]["act_mean"] for t in H])
    L += ["", "## T1b pooled over the runs (every sample of every walk window)", "", "| quantity | n | median | 5 % | 95 % | min | max |", "|---|---|---|---|---|---|---|"]
    for nm, x in (("ji period (getter publish) ms", pool("hop_ji_dt")), ("obs_age col 28 ms", pool("hop_obs_age")),
                  ("ji_ts -> policy_io stamp ms", pool("hop_pio_used")), ("policy_io stamp -> mm_ts ms", pool("hop_mm_pio")),
                  ("MM step period ms", pool("hop_mm_dt")), ("Bridge action_age, 1 s means, ms", actm)):
        p = np.percentile(x, [50, 5, 95])
        L.append(f"| {nm} | {len(x)} | {p[0]:.2f} | {p[1]:.2f} | {p[2]:.2f} | {x.min():.2f} | {x.max():.2f} |")
    L.append(f"| Bridge action_age per-second min / max, ms | {len(actm)} s | | | | {min(min(H[t]['bridge_log']['per_s']['act_min']) for t in H):.2f} | "
             f"{max(max(H[t]['bridge_log']['per_s']['act_max']) for t in H):.2f} |")
    # T2: per joint, pooled over runs
    L += ["", "## T2 per joint, 8 runs (range = min..max over runs; R2 = median)", "",
          "| joint | v | LS lag L ms | xcorr ms (raw / resid.) | event t50 ms raw (resid.) | events | R2 at L | R2 at L=0 | R2 nominal gains, no fit | R2 raw target held |"
          " n samples (8 runs) | tau std Nm (med) | rms Nm (med) | kd_eff/kd single lag | L2* ms (runs) | rms at L2=0 / best | b/kd at L2* .. at 0 |", "|" + "---|" * 17]
    rng_ = lambda xs, fmt="{:.1f}": (fmt.format(min(xs)) + ".." + fmt.format(max(xs))) if max(xs) != min(xs) else fmt.format(xs[0])
    for j in LEGS:
        g = lambda k: [J[t][j][k] for t in J]
        l2s = g("l2_best_ms")
        L.append(f"| {A.NAMES[j]} | {'/'.join(sorted(set(g('vel'))))} | {rng_(g('lag_ms'))} | {rng_(g('xcorr_raw_ms'))} / {rng_(g('xcorr_res_ms'))} | "
                 f"{rng_(g('ev_t50_raw'))} ({rng_(g('ev_t50_res'))}) | {sum(g('ev_n'))} | {np.median(g('r2')):.4f} | {np.median(g('r2_lag0')):.4f} | "
                 f"{np.median(g('r2_nominal_gains')):.4f} | {np.median(g('r2_raw_target')):.4f} | {sum(g('n'))} | {np.median(g('tau_std')):.1f} | {np.median(g('rms')):.2f} | "
                 f"{rng_(g('kd_ratio'), '{:.2f}')} | {','.join(f'{x:+.0f}' for x in l2s)} | {np.median(np.array(g('l2_rms_at0')) / np.array(g('l2_rms_best'))):.3f} | "
                 f"{np.median(g('l2_bkd_best')):.2f} .. {np.median(g('l2_bkd_at0')):.2f} |")
    # T2b: where the residual sits -- the share of the squared residual within +-2 ms of a predicted step (mm_ts + L), zoom run
    zt = "uni" if "uni" in C else list(C)[0]
    R = A.load_run(A.RUNS[zt][0])
    L += ["", f"## T2b residual near the steps ({zt}: samples within +-2 ms of mm_ts + L)", "", "| joint | share of samples | share of squared residual | rms near steps Nm | rms elsewhere Nm |", "|---|---|---|---|---|"]
    for j in (2, 8, 5, 11):
        if f"resid_{j}" not in C[zt]:
            continue
        rt, rr = C[zt]["resid_t"], C[zt][f"resid_{j}"]
        st = R["tu"] + J[zt][j]["lag_ms"] / 1000.0
        k = np.clip(np.searchsorted(st, rt), 1, len(st) - 1)
        near = np.minimum(np.abs(rt - st[k - 1]), np.abs(rt - st[k])) <= 0.002
        L.append(f"| {A.NAMES[j]} | {100 * near.mean():.0f} % | {100 * (rr[near] ** 2).sum() / (rr ** 2).sum():.0f} % | {np.sqrt(np.mean(rr[near] ** 2)):.2f} | {np.sqrt(np.mean(rr[~near] ** 2)):.2f} |")
    # T3: the rig
    rg = json.load(open(os.path.join(OUT, "rig.json")))
    L += ["", "## T3 rig", "", "```", json.dumps({k: rg[k] for k in ("capture", "state_label", "exact_pd_best", "exact_pd_slewing_samples_Lq2", "wire_changes",
                                                                    "robot_method_on_rig", "traces", "tau_est_slot_mismatch")}, indent=1), "```"]
    open(os.path.join(OUT, "tables.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L[:60]))


if __name__ == "__main__":
    main()
