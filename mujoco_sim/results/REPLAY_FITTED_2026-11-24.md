# Does the fitted pitch-chain offset predict the robot's WALKING? Closed-loop replays, 8 robot runs x 5 offset variants (2026-11-24)

## Pre-registered verdict (written 2026-11-24 17:32 EET, after the robot-side numbers, BEFORE any sim number of this check existed)

**Variants** (27 encoder offsets, `reported = true + offset`, tools/replay_fitted.py `vectors`): `zero`, `P6` (enc_patterns P6, ankle pitch
d -0.061), and three FITTED variants with the SAME pitch-chain sums (d -0.105, c -0.015; $o_L = c + d/2$, $o_R = c - d/2$) on different
joints: `F_ap` (ankle pitch), `F_hp` (hip pitch), `F_split` (d / 3 and c / 3 on each of hip pitch, knee, ankle pitch). Information only,
NOT in the verdict: `F_kn` (the same on the knee), `F_ap0` (ankle pitch d -0.105, c 0).

**PASS** if one fitted variant V in {F_ap, F_hp, F_split} meets BOTH:
- **(a) walking roll:** tools/replay_gap.py's moving-roll rmse (the robot's 1 Hz LEAN samples vs the sim's 1 s mean, from 1 s into each
  moving block) is lower under V than under zero AND lower than under P6 on a majority of the runs: more than half of the runs that
  completed under V, zero and P6 (8 planned -> at least 5).
- **(b) the 11-24 ranking under the same V** (three policies, same balance policy, same day). In the sim:
  - b1 right-vy roll of enc02_cover > that of enc02_uni AND > that of t58w_surg (cover worst);
  - b2 right-vy roll of t58w_surg <= that of enc02_uni (surg no worse than uni);
  - b3 right-turn rightward drift of t58w_surg <= that of enc02_uni (enc02_cover has no turn block: not testable for cover).
  Run used per policy: uni = 114159; cover = 160401; surg = 161335 for right vy (161813 has no right-vy block), 161813 for the right turn
  (161335 has no turn block).

**FAIL** otherwise. If several variants pass, the winner has the most (a) wins, then the lowest median moving-roll rmse. A pass of only
one of (a) / (b) is reported as such, not as a pass. Three variants are tried, so one passing by luck is more likely than for one test.

**Metric definitions** (both sides on the replay clock, t = 0 at the policy switch; roll + = right side down; each side minus its own
balance-stand median before the switch, as replay_gap.py does; blocks = replay_align.blocks_of over the plan's segments):
- right-vy roll = the mean roll over the whole right-vy block $[t_0, t_1]$ (blocks are 1.8-2.4 s, so no 1 s skip). Robot: the bag's IMU at
  full rate (bag_read.lean_of) minus the tab log's balance median; sim: rows.csv roll (10 Hz) minus the rig's balance median.
- right-turn drift = the mean body-frame lateral velocity over the turnR block, each position step rotated into the heading of that
  step, $v_{lat} = \frac{1}{T}\sum_k (-\sin\psi_k \Delta x_k + \cos\psi_k \Delta y_k)$; rightward drift $= -v_{lat}$ (m/s). Robot:
  replay_robot.py's leg odometry (100 Hz) + IMU yaw; sim: rows.csv x, y, yaw (ground truth).
- forward heading change = yaw(t_1) - yaw(t_0) over each straight forward block (wz 0 in every segment), deg, + = left. Reported, not in
  the verdict.

**The robot reference** (the operator's eye; on the definitions above from the bags): right-vy roll cover +2.43 > uni +1.40 > surg +0.74
deg; right-turn rightward drift uni 0.092 > surg 0.047 m/s. Both orderings agree with the operator's verdicts (cover leans right most;
surg turns right in place, uni drifts right).

## Verdict: FAIL

**No fitted variant passes.** On walking roll the best pre-registered one, F_hp, beats both zero and P6 on 4 of 8 runs; F_split does it on
3 and F_ap, the scan's own optimum, on 1. Under no fitted variant does the sim rank the three 11-24 policies' rightward tendency the way
the robot does.

The deeper reason: **no placement of the pitch-chain offset makes the sim lean INTO a sideways step the way the robot does.** The
quiet-stand fit does not carry over to walking. The only variant that met both criteria is `F_kn` (the same offset on the knee: 6 of 8,
full ranking). It was registered as information only, and the post-hoc robustness check shows that pass is a single point, not a region
(below).

| variant | (a) moving roll below zero AND P6 | b1 cover worst | b2 surg <= uni | b3 turnR surg <= uni | (b) | PASS | median moving-roll rmse (deg) |
|---|---|---|---|---|---|---|---|
| zero | (baseline) | yes | no | no | no | — | 1.83 |
| P6 | (baseline) | yes | yes | no (by 0.004 m/s) | no | — | 1.70 |
| **F_ap** | 1 / 8 | no | no | yes | no | **no** | 1.79 |
| **F_hp** | 4 / 8 | yes | no | yes | no | **no** | 1.63 |
| **F_split** | 3 / 8 | no | no | yes | no | **no** | 1.84 |
| F_kn (info) | 6 / 8 | yes | yes | yes | yes | (info: would pass) | 1.58 |
| F_ap0 (info) | 3 / 8 | yes | no | yes | no | (info) | 1.76 |
| F_kn0 (post hoc) | 4 / 8 | yes | no | yes | no | (post hoc) | 1.65 |
| F_kn08 (post hoc) | 5 / 8 | yes | no | yes | no | (post hoc) | 1.67 |

b3 is passed vacuously by every fitted variant: no sim drifts right while turning right ($|v_{lat}| \le 0.03$ m/s for every
pre-registered variant, and 0.017-0.071 m/s to the LEFT under the knee variants). The robot drifts 0.047-0.092 m/s to the right.

## What the numbers say
1. **The offsets move the walking-roll error a little; the error itself is much larger.**
   - Per run, the five pre-registered variants spread by 0.2-0.5 deg in moving-roll rmse (1.25 on 1124_surg1), while the sim-robot
     rmse is 1.1-2.8 deg.
   - The median over 8 runs is 1.58-1.84 deg for every variant, against 1.83 for perfect encoders.
   - The full-rate version (10 Hz, the bag's IMU) gives the same counts: F_ap 1, F_hp 4, F_split 3, F_kn 6 of 8.
2. **The robot leans INTO a sideways step. No variant does.** Over the three 11-24 runs with both directions, the lean-into-step part
   is $\frac{1}{2}(\bar\phi_{right} - \bar\phi_{left})$, where $\bar\phi$ is the mean roll over the right or left vy blocks.
   - The robot: +0.72 / +1.38 / +1.64 deg (uni / cover / surg).
   - Every variant: -0.70 .. +0.53 deg.
   - Worked (uni): robot right-vy roll +1.40, mean left-vy roll -0.04, so $\frac{1}{2}(1.40 + 0.04) = +0.72$ deg; the zero sim gives
     $\frac{1}{2}(-0.40 - 0.21) = -0.30$ deg.

   The fitted placements DO move the left-vy roll to the robot's side:
   - the robot rolls left in 10 of 11 left blocks (mean -0.76 deg);
   - F_hp and F_split do so in 11 of 11, F_ap in 9 of 11 (mean -0.64 .. -0.84);
   - zero does so in 1 of 11 (mean +0.61).

   They do it with a constant leftward roll bias (the moving-roll bias is negative on 6-7 of 8 runs, down to -1.8 deg). So they then
   roll left in the
   right-vy block too (uni -0.84 / -1.54 / -1.85), where the robot rolls +1.40. A constant offset shifts both directions the same way.
   The robot's gap is antisymmetric.
3. **The 11-24 ranking.**
   - zero, P6, F_hp, F_ap0 and all three knee variants put cover worst in right vy (b1).
   - Only P6 and F_kn also keep surg <= uni (b2). P6 orders right-vy roll exactly as the robot does: cover +0.56 > uni +0.27 >
     surg -0.27. It misses (b) only on b3, by 0.004 m/s of a drift that is 0 in every sim.
   - The magnitudes are far off. The sim's right-vy roll is -2.2 .. +0.9 deg, the robot's +0.7 .. +2.4. The mean gap is
     -1.3 .. -2.2 deg under every variant (P6 -1.33, the smallest).
4. **The ankle-pitch placement the scan used is the WORST in walking.** F_ap:
   - beats zero and P6 on 1 of 8 runs;
   - raises the standing roll rmse above zero's on 6 of 8 runs, with the robot stream alive (median 1.56 vs 1.15 deg; 1123_t94
     0.43 -> 1.38);
   - steers the 11-24 straight walks no better than zero (heading rmse 10.2 vs 8.4 deg over 5 blocks).

   The quiet-stand optimum is NOT a walking optimum.
5. **Heading while commanded straight forward (post hoc).** Over the 5 straight forward blocks of 11-24, the heading rmse (sim vs robot)
   is:
   - F_hp 6.9 deg (best);
   - zero 8.4, P6 12.3, F_ap 10.2, F_split 9.1, F_kn 8.0.

   Over all 9 straight blocks: F_hp 6.6, zero 7.3, and the knee variants are the worst (11.3-12.3). F_kn steers all 9 straight walks to
   the LEFT (+0.5 .. +14.9 deg), while the robot turns right (-1 .. -12 deg) in 8 of 9.

## Which joint the walking data point to
**Not identified. The walking data point AWAY from the ankle pitch and weakly toward the upper chain:**
- knee: F_kn 6 / 8, median 1.58 deg;
- hip pitch: F_hp 4 / 8, median 1.63 deg, the best heading;
- ankle pitch: F_ap 1 / 8, median 1.79 deg, the worst standing roll.

The knee lead does not hold up as a robot property:
- **It is a point.** Change c to 0 (F_kn0) and it gives 4 / 8 and loses b2. Change d to -0.08, the kinematic closure's value
  (F_kn08), and it still meets (a) with 5 / 8 but loses b2.
- **It reproduces the roll statistic, not the behaviour.** Under F_kn the sim drifts LEFT in 9 of 10 turns (up to +0.09 m/s), and all
  three knee variants drift left in both 11-24 right turns. The robot drifts right in 9 of 10 turns. F_kn also steers straight walks
  left.
- **It was chosen after the fact.** The knee is one of 5 placements tried on the same 8 runs. A real test needs a new pre-registration
  on new robot runs.

## Method
- **Replays:** tools/replay_fitted_runs.sh -> tools/replay_run.sh, one rig per (run, variant).
  - Rig: Exam #3's lock-step deterministic rig (LOCKSTEP_DET, arm gravity ff on, scene comx06_armature_hand790_desk).
  - Policies: the robot's walk policy and its balance policy p16c_sw_enc01. The vendored policy.onnx md5 = the robot repo's for all 8.
  - Commands: the robot's timeline after the switch (replay_plan.json from the tab log).
  - Offsets: sent at sim_t 0.000, so the balance policy already stands on them, as on the robot.
  - Rigs: instances 40-43, at most 4 at once, launches 30 s apart; no exam was running at any launch.
  - Volume: 72 replays in 17:32-18:11 (8 runs x 9 variants), 0 falls. Each sim's [ENC] line was checked against its 27 values.
- **Determinism:** fit_1124_uni_{zero,P6} and fit_1123_enc02_{zero,P6} rows.csv are byte-identical (md5) to today's earlier
  vid_lm7t_enc02_uni_* (12:01) and lm7s_enc02_* / vid_lm7s_enc02_* (10:12 / 10:36) dirs. The rig has not changed today. Zero and P6 were
  re-run anyway.
- **Sign convention:** checked in code, replay_fitted.py `check_convention`, run by `vectors`:
  - the scan's joint pairs are enc_patterns' joints;
  - openloop_mscan.vector(P6) equals enc_patterns P6, and both give $d = o_L - o_R = -0.061$;
  - every fitted vector equals openloop_mscan.vector() of its parameters;
  - the open loop subtracts the offset (sim follows `ji_q - q_off`), and the closed loop's sim publishes `sensordata + off`: both are
    `reported = true + offset`.
- **The IMU part of the fit:** the sim has no IMU-offset knob. It publishes the torso's true attitude, and its stdin takes enc / push /
  teleport, not an IMU offset.
  - F_ap is the scan's all-ENCODER 2-D optimum (ankle-pitch d -0.105, c -0.015). There, c -15 mrad (0.86 deg) stands in for the other
    fit's IMU p0 -0.97 deg.
  - Both comparisons subtract each side's balance-stand median, so a constant attitude offset cancels in the lean numbers.
  - Not modelled: the real policy's reaction to a tilted gravity reading.
  - F_ap0 (c = 0) shows that c changes little: 3 / 8 vs 1 / 8, and median 1.76 vs 1.79.
- **Runs:** every tab log with a policy switch and user commands (8).
  - 11-24 11:41:12 hung.
  - The 11-12 / 11-13 / 11-20 morning logs have a switch but no "(user)" command lines: replay_plan.py stops with "no command after the
    switch".
- **The robot side:** the bags (full-rate IMU, leg odometry) for the behaviours; the tab log's 1 Hz LEAN for replay_gap.py. On 4 runs the
  bag's joint stream ends before the plan does, and the tab log keeps printing the last IMU value:
  - cover at 172.8 s, frozen at roll +7.5 deg, after the right-vy step;
  - surg1 at 80.9 s, peak +14.5 deg, after the right-vy step;
  - surg2 at 42.2 s;
  - t28w at 160.5 s.

  Every moving block ends before that. The standing table below drops the frozen samples; replay_gap.py's own standing numbers keep them
  (logs/replay/fitted/report.md).

## Tables

### (a) Moving-roll rmse, deg (replay_gap.py; bold = below zero AND P6)
| run | n (1 Hz) | zero | P6 | F_ap | F_hp | F_split | F_kn | F_ap0 | F_kn0 | F_kn08 |
|---|---|---|---|---|---|---|---|---|---|---|
| 1124_uni (enc02_uni) | 63 | 1.58 | 1.45 | 1.64 | 1.97 | 1.93 | 1.51 | 1.56 | 1.60 | 1.89 |
| 1124_cover (enc02_cover) | 14 | 1.81 | 1.80 | 1.86 | **1.67** | 1.82 | **1.64** | **1.67** | 1.86 | **1.70** |
| 1124_surg1 (t58w_surg) | 11 | 2.26 | 2.78 | 2.44 | **1.53** | **1.72** | **1.92** | 2.38 | **2.00** | **1.54** |
| 1124_surg2 (t58w_surg) | 16 | 1.40 | 1.50 | **1.31** | **1.11** | **1.22** | **1.20** | **1.29** | **1.20** | **1.30** |
| 1123_enc02 (lm7s_enc02) | 40 | 1.72 | 1.59 | 1.73 | 1.59 | 1.85 | **1.52** | 2.12 | 1.61 | 1.64 |
| 1123_t58 (s5_t58) | 22 | 2.35 | 2.28 | 2.52 | **2.17** | **2.03** | **2.09** | 2.31 | **1.70** | **2.01** |
| 1123_t94 (s5_t94) | 18 | 2.12 | 1.97 | 2.09 | 2.11 | 2.26 | **1.74** | **1.84** | **1.71** | **1.78** |
| 1120_t28w (lm7r_encup_t28w) | 40 | 1.84 | 1.33 | 1.65 | 1.44 | 1.48 | 1.39 | 1.54 | 1.60 | 1.63 |

The rmse pairs each robot sample with the sim's mean over the second before it. Moving bias / Pearson r for every run and variant are in
logs/replay/fitted/report.md. Two examples: F_ap's bias is -0.60 .. -1.81 deg on 6 of 8 runs; r ranges -0.8 .. +0.6, and no variant
correlates well.

### Standing roll / pitch rmse, deg (robot stream alive)
| run | n | zero | P6 | F_ap | F_hp | F_split | F_kn |
|---|---|---|---|---|---|---|---|
| 1124_uni | 204 | 1.39 / 1.75 | 1.38 / 2.43 | 1.66 / 2.55 | 1.65 / 1.96 | 1.76 / 2.42 | 1.44 / 2.27 |
| 1124_cover | 157 | 0.78 / 1.77 | 0.68 / 1.72 | 1.04 / 2.18 | 0.77 / 2.86 | 0.97 / 4.23 | 0.87 / 1.74 |
| 1124_surg1 | 69 | 3.18 / 2.55 | 3.06 / 2.28 | 2.96 / 2.28 | 3.06 / 2.43 | 2.96 / 2.22 | 3.02 / 2.48 |
| 1124_surg2 | 26 | 2.90 / 1.95 | 2.91 / 1.94 | 2.87 / 1.89 | 2.67 / 1.96 | 2.65 / 2.24 | 2.62 / 2.34 |
| 1123_enc02 | 136 | 0.55 / 1.64 | 0.57 / 1.60 | 1.10 / 2.50 | 0.58 / 1.42 | 0.75 / 1.35 | 0.56 / 1.45 |
| 1123_t58 | 128 | 1.10 / 1.61 | 1.14 / 1.67 | 1.45 / 1.82 | 1.25 / 1.62 | 1.17 / 1.74 | 1.23 / 1.61 |
| 1123_t94 | 58 | 0.43 / 1.09 | 0.67 / 1.29 | 1.38 / 2.18 | 0.48 / 2.00 | 0.54 / 2.25 | 0.67 / 1.98 |
| 1120_t28w | 119 | 1.20 / 2.07 | 1.35 / 1.99 | 1.76 / 2.49 | 1.23 / 2.14 | 1.56 / 2.42 | 1.32 / 2.50 |

### The 11-24 ranking: robot vs each variant
| quantity | robot | zero | P6 | F_ap | F_hp | F_split | F_kn | F_kn0 | F_kn08 |
|---|---|---|---|---|---|---|---|---|---|
| right-vy roll, enc02_uni (deg) | +1.40 | -0.40 | +0.27 | -0.84 | -1.54 | -1.85 | +0.12 | -1.02 | -2.18 |
| right-vy roll, enc02_cover (deg) | **+2.43** | +0.34 | +0.56 | -0.98 | +0.45 | -0.10 | +0.76 | +0.93 | +0.20 |
| right-vy roll, t58w_surg (deg) | +0.74 | -0.08 | -0.27 | +0.19 | -0.56 | +0.56 | -0.34 | +0.23 | -0.14 |
| right-turn rightward drift, enc02_uni (m/s) | +0.092 | -0.003 | -0.012 | +0.002 | +0.005 | -0.022 | -0.028 | -0.030 | -0.017 |
| right-turn rightward drift, t58w_surg (m/s) | +0.047 | +0.000 | -0.008 | -0.007 | -0.023 | -0.028 | -0.071 | -0.067 | -0.070 |
| fwd heading change, enc02_uni @38 s (deg) | +1.9 | -5.7 | -1.3 | +2.6 | -0.8 | +5.5 | +6.7 | +1.3 | +3.5 |
| fwd heading change, enc02_cover @132 s | -6.8 | -2.1 | -6.0 | -10.7 | -2.2 | +0.9 | +0.7 | +4.0 | +4.5 |
| fwd heading change, enc02_cover @145 s | -9.8 | -10.5 | +2.9 | -6.9 | -2.8 | +4.2 | +0.5 | +6.2 | +7.8 |
| fwd heading change, t58w_surg 161335 @46 s | -1.4 | -15.9 | -17.6 | -15.1 | -1.3 | -9.5 | +2.2 | +6.6 | +4.3 |
| fwd heading change, t58w_surg 161813 @5 s | -1.1 | -9.2 | -19.1 | -18.7 | -13.7 | -10.3 | +9.9 | +7.7 | +6.2 |

The robot side on these definitions, next to the brief's numbers:
- **Heading:** the brief gives uni +2.0, cover -6.6 / -9.8, surg -1.4 / -1.1 deg; the bags give +1.9, -6.8 / -9.8, -1.4 / -1.1.
- **Right-vy roll:** the brief gives uni +0.77, cover +2.60, surg -0.01; the whole-block mean gives +1.40, +2.43, +0.74. The brief's
  window is unknown. The ORDER is the same.

### Turn-in-place lateral drift, all runs (m/s, body frame, + = left)
| run | block | robot (leg odometry) | zero | P6 | F_ap | F_hp | F_split | F_kn |
|---|---|---|---|---|---|---|---|---|
| 1124_uni | turnL @102 s (8.1 s, +192 deg) | -0.062 | +0.020 | +0.018 | +0.018 | -0.007 | +0.019 | +0.062 |
| 1124_uni | turnR @120 s (7.4 s, -154 deg) | -0.092 | +0.003 | +0.012 | -0.002 | -0.005 | +0.022 | +0.028 |
| 1124_uni | turnL @211 s (4.6 s, +51 deg) | +0.000 | +0.016 | +0.007 | +0.015 | -0.010 | +0.003 | +0.039 |
| 1124_surg2 | turnL @15 s (4.0 s, +61 deg) | -0.066 | +0.014 | +0.019 | +0.024 | +0.008 | +0.027 | +0.086 |
| 1124_surg2 | turnR @27 s (3.6 s, -59 deg) | -0.047 | -0.000 | +0.008 | +0.007 | +0.023 | +0.028 | +0.071 |
| 1123_enc02 | turnR @122 s (9.5 s, -172 deg) | -0.104 | -0.029 | -0.027 | -0.050 | +0.000 | -0.033 | -0.015 |
| 1123_enc02 | turnL @136 s (8.6 s, +205 deg) | -0.024 | +0.018 | +0.011 | -0.014 | -0.031 | -0.007 | +0.063 |
| 1123_t58 | turnR @122 s (3.5 s, -80 deg) | -0.172 | -0.020 | -0.004 | -0.034 | +0.032 | +0.012 | +0.008 |
| 1123_t58 | turnL @133 s (3.5 s, +78 deg) | -0.087 | +0.015 | +0.017 | +0.015 | -0.025 | +0.022 | +0.089 |
| 1123_t94 | turnR @72 s (4.4 s, -102 deg) | -0.112 | +0.008 | -0.017 | -0.028 | -0.008 | -0.015 | +0.026 |

The robot's leg odometry reads rightward in 9 of 10 turns, LEFT turns included. That may be partly an odometry bias, which is why only
its uni > surg order is used.

### Straight-forward heading change, all runs (deg, + = left)
| run | block | robot | zero | P6 | F_ap | F_hp | F_split | F_kn |
|---|---|---|---|---|---|---|---|---|
| 1124_uni | fwd @38 s (5.4 s, vx 0.2) | +1.9 | -5.7 | -1.3 | +2.6 | -0.8 | +5.5 | +6.7 |
| 1124_cover | fwd @132 s (2.8 s, vx 0.35) | -6.8 | -2.1 | -6.0 | -10.7 | -2.2 | +0.9 | +0.7 |
| 1124_cover | fwd @145 s (3.8 s, vx 0.3) | -9.8 | -10.5 | +2.9 | -6.9 | -2.8 | +4.2 | +0.5 |
| 1124_surg1 | fwd @46 s (5.7 s, vx 0.25) | -1.4 | -15.9 | -17.6 | -15.1 | -1.3 | -9.5 | +2.2 |
| 1124_surg2 | fwd @5 s (5.6 s, vx 0.35) | -1.1 | -9.2 | -19.1 | -18.7 | -13.7 | -10.3 | +9.9 |
| 1123_enc02 | fwd @69 s (7.8 s, vx 0.2) | -2.5 | +0.6 | -4.4 | -11.0 | -6.5 | -5.4 | +2.7 |
| 1123_t58 | fwd @53 s (6.1 s, vx 0.2) | -4.9 | -1.4 | -4.6 | -5.2 | +2.7 | +1.5 | +14.9 |
| 1123_t94 | fwd @38 s (5.1 s, vx 0.2) | -11.5 | -3.9 | -0.5 | +4.1 | -3.1 | +0.7 | +10.4 |
| 1120_t28w | fwd @16 s (6.6 s, vx 0.25) | -4.3 | +2.5 | -1.5 | -0.2 | -0.2 | -8.9 | +4.4 |

### Sideways-step roll, all runs (deg, whole-block mean)
| run | block | robot | zero | P6 | F_ap | F_hp | F_split | F_kn |
|---|---|---|---|---|---|---|---|---|
| 1124_uni | left @55 s (vy 0.25) | -0.20 | +0.32 | +0.15 | -0.85 | -1.76 | -0.82 | -0.02 |
| 1124_uni | left @62 s (vy 0.3) | +0.14 | +0.31 | +0.23 | -0.37 | -1.38 | -1.03 | +0.16 |
| 1124_uni | **right @72 s (vy -0.3)** | +1.40 | -0.40 | +0.27 | -0.84 | -1.54 | -1.85 | +0.12 |
| 1124_uni | left @144 s (vy 0.3) | -0.06 | -0.00 | +0.21 | -0.01 | -0.97 | -0.93 | -0.04 |
| 1124_cover | left @159 s (vy 0.25) | -0.32 | +0.95 | +0.37 | -0.83 | -0.02 | -0.42 | +0.29 |
| 1124_cover | **right @169 s (vy -0.15)** | +2.43 | +0.34 | +0.56 | -0.98 | +0.45 | -0.10 | +0.76 |
| 1124_surg1 | left @63 s (vy 0.25) | -2.54 | +0.49 | +1.13 | +0.53 | -0.84 | -0.51 | +0.00 |
| 1124_surg1 | **right @78 s (vy -0.2)** | +0.74 | -0.08 | -0.27 | +0.19 | -0.56 | +0.56 | -0.34 |
| 1124_surg2 | left @35 s (vy 0.3) | -1.76 | +0.60 | +1.11 | +0.45 | -1.10 | -0.12 | -0.02 |
| 1123_enc02 | left @86 s (vy 0.2) | -0.03 | +1.35 | +0.89 | -0.15 | -0.22 | -0.84 | +0.52 |
| 1123_t58 | left @92 s (vy 0.25) | -0.56 | +0.86 | +0.01 | -1.13 | -0.47 | -0.28 | +0.76 |
| 1123_t94 | left @59 s (vy 0.25) | -0.83 | +0.37 | -0.58 | -1.69 | -0.98 | -1.66 | -0.21 |
| 1120_t28w | left @40 s (vy 0.2) | -1.05 | +0.54 | -0.33 | -1.57 | -0.89 | -0.80 | +0.12 |
| 1120_t28w | left @79 s (vy 0.2) | -1.18 | +0.93 | -0.69 | -1.41 | -0.64 | -1.01 | +0.38 |

## Figure
![fitted offsets in walking](replay_fitted_2026-11-24.png)

`results/replay_fitted_2026-11-24.png` has three panels:
- **A:** the moving-roll rmse per run and variant (lower = closer to the robot).
- **B:** the right-vy roll of the three 11-24 policies. Grey bar = the robot; marks = the sims.
- **C:** the rightward drift while turning right.

The robot's bars in B and C stand where no sim mark reaches.

## The video
Not made. Step 5 was conditional on a pass.

## Caveats
- **Coarse samples.** The 1 Hz LEAN samples give only 11-16 moving samples on the three 11-24 afternoon runs. The full-rate rmse
  (77-111 samples there) gives the same (a) counts.
- **One block per policy.** The ranking rests on one right-vy block per policy (1.8-2.4 s) and one right turn each for uni and surg.
  Each of b1 / b2 / b3 is a single comparison.
- **Leg-odometry bias.** The robot's drift comes from leg odometry, which reads rightward in 9 of 10 turns (left turns included) and in
  most straight blocks. Its absolute value may carry a bias; only the uni > surg order was used, and it agrees with the operator's eye.
- **IMU offset not modelled.** The IMU-mounting part of the scan's fit is not in the sim (Method). If the real IMU is tilted, the real
  policy acts on that tilt, and no encoder offset can reproduce it.
- **Many tries.** 3 pre-registered placements, plus 2 information variants and 2 post-hoc ones, were all tried on the same 8 runs. The
  one variant that met both criteria (F_kn) was not pre-registered, and its neighbours fail.
- **Robot-side right-vy roll differs from the brief.** It is +1.40 / +2.43 / +0.74, against the brief's +0.77 / +2.60 / -0.01. The order
  is the same. The heading numbers reproduce the brief within 0.2 deg.

## Reproduce
```
python3 tools/replay_fitted.py vectors                     # variants + the sign-convention asserts -> logs/replay/fitted/variants.json
bash tools/replay_fitted_runs.sh main                      # 40 replays (then: extra, post; ~1-1.5 min each, 30 s apart, <= 4 rigs)
~/miniconda3/envs/tv/bin/python tools/replay_fitted.py analyze > logs/replay/fitted/report.md
~/miniconda3/envs/tv/bin/python tools/replay_fitted.py figure
```

## Files
- Tools:
  - `tools/replay_fitted.py`: vectors / analyze / figure;
  - `tools/replay_fitted_runs.sh`: the queue, with the exam and 22:00 guards.
- Outputs (gitignored):
  - `logs/replay/fit_<run>_<variant>/`: 72 replay dirs, the 1124_cover ones with state.bin;
  - `logs/replay/fitted/`: variants.json, analysis.json, report.md (every table, incl. the per-block behaviours and replay_gap.py's
    standing numbers), driver.log, launch_*.log.
