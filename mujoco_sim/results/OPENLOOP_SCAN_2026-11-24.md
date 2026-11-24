# Open-loop scan of constant joint zero offsets on quiet stands, every bag (2026-11-24)

## Question
Is there a small set of constant joint zero offsets that keeps the open-loop sim with the robot, and is it the SAME set on every bag
and policy (a robot property, worth putting into the sim)?

## Verdict
**One number is a robot property, the rest are not.** The left-minus-right pitch-chain offset (as ankle-pitch d) is about -0.08 rad on
all 8 bag-sessions and both policies. The robot's own kinematics give -0.069 .. -0.083 per bag. The open-loop sim, with a constant
attitude offset allowed, gives -0.070 .. -0.090.

Fitted on the 11-20 / 11-23 bags, ankle-pitch d -0.095 plus one common pitch shift brings the held-out 11-24 bags from J 1.50 to 0.72 deg
(mean of 4; better than zero AND than P6 on 4 of 4; P6 alone 1.24). The common pitch shift was fitted as an IMU offset of -0.97 deg;
an ankle-pitch c of -15 mrad does the same.

The roll offsets (hip / ankle roll, d and c) change sign between bags and are flat directions in the 2-D grid: not identified. The common
pitch modes cannot be told apart from the IMU mounting. Ankle pitch, knee and hip pitch rotate about the same axis, so WHICH joint
carries the -0.08 is not identified.

## Bags
| bag | walk policy | quiet windows: balance (p16c_sw_enc01, before the switch) / walk | J zero (balance / walk) | bias roll / pitch at zero |
|---|---|---|---|---|
| 1120_t28w | lm7r_encup_t28w | 28 / 47 | 1.358 (0.851 / 1.661) | +0.04 / -0.12 |
| 1123_enc02 | lm7s_enc02 | 19 / 57 | 1.344 (2.275 / 1.034) | -0.00 / -1.03 |
| 1123_t58 | s5_t58 | 17 / 49 | 2.109 (1.198 / 2.425) | -0.29 / +0.26 |
| 1123_t94 | s5_t94 | 36 / 26 | 1.374 (0.930 / 1.990) | -0.33 / +0.08 |
| 1124_114159 (held out, scanned) | lm7t_enc02_uni | 13 / 77 | 1.657 (0.440 / 1.862) | +0.30 / -1.16 |
| 1124_160401_cover (held out only) | lm7t_enc02_cover | 13 / 71 | 1.202 (0.604 / 1.312) | -0.49 / +0.58 |
| 1124_161335_surg (held out only) | lm7t_t58w_surg | 18 / 28 | 1.502 (1.424 / 1.552) | -0.68 / -0.16 |
| 1124_161813_surg (held out only) | lm7t_t58w_surg | 19 / 5 | 1.650 (1.643 / 1.675) | -0.22 / -0.57 |
| 1124_114112 | — | **0: not usable** | — | — |

**114112 cannot be used.** The robot was HANGING for the whole bag: knee tau_est 0.0 Nm, |tau| <= 4.9 Nm in all 15 windows. MovementModule
logged "engaging ... with feet UNLOADED". The policy never switched, there is no command and no replay plan, and the joint stream
ends at 34 s.

The three afternoon bags (160401, 161335, 161813) were added after the scans. They are used ONLY as held-out bags: quiet rule, closure,
and the sets fitted on 11-20 / 11-23. 161813 has no metadata.yaml; its .db3 decodes.

## Method
- **Sim:** tools/replay_openloop.py, joints mode. The 27 joints track the bag's corrected angles minus the offsets (q - o); the base is
  free; the sim re-syncs to the robot every 2 s. Only the quiet windows are run, with the new `OpenLoop.run_windows`.
- **Offsets** (rad; reported = true + offset): $o_L = c + d/2$, $o_R = c - d/2$ for ankle pitch, hip roll, ankle roll, hip pitch and
  knee. `ankle_pitch_d` is openloop_dscan's d. P6 = ankle_pitch_d -0.061.
- **Quiet stand** (2 s window, all five from the bag):
  - engaged: cmd_applied covers the window;
  - the USER command is 0 over the window and the 0.5 s before;
  - loaded: $|\tau_{knee,L}| + |\tau_{knee,R}| > 20$ Nm (hanging reads < 1 Nm; standing reads >= 34 Nm, even with the weight on one leg);
  - feet down: higher sole <= 10 mm;
  - still: p99 of the max leg $|\dot q|$ < 0.25 rad/s and of $|\omega|$ < 0.10 rad/s.
- **Objective:** $J = \frac{1}{N}\sum_w (|\Delta\phi_w| + |\Delta\theta_w|)$, the mean over the quiet windows of the roll + pitch divergence
  (sim - robot, deg) 1 s after the re-sync. Worked: 11-24 114159 at zero has 90 windows summing to 149 deg, so J = 1.66.
- **IMU offset** r0 / p0 (deg): the IMU reads that much MORE than the torso. The sim syncs to, and is compared with, $R_{imu} R_m^T$.
  $J_c$ is J after the best constant shift ($\Delta \to \Delta + r_0$):
  $J_c = \text{mean}|\Delta\phi - \text{med}\,\Delta\phi| + \text{mean}|\Delta\theta - \text{med}\,\Delta\theta|$.
  This model was checked against simulated IMU offsets at 30 points (5 bags x 6 ankle-pitch d): the real J is 1.17x J_c (median; range
  0.81 .. 2.00), so J_c is optimistic but ranks the same way.
- **Verified:**
  - run_windows rows equal run() rows in every field (2 offset vectors);
  - re-running the OLD d-scan (all 25 d) with the modified replay_openloop.py gives a byte-identical dscan.csv and quiet.json;
  - the windowed path reproduces the old quiet numbers at d 0 / -0.010 / -0.019 / -0.061 / +0.020 to 4 decimals.

## 1. Kinematic closure (no physics): the robot's own FK of its feet in the quiet stands
If both soles stand flat, the FK foot tilts (zero offsets, IMU attitude) must read 0. Since +0.01 rad of ankle pitch = +0.573 deg toe
down, the ankle-pitch d that flattens both feet is the L - R foot pitch in rad. Worked: -4.49 deg x pi / 180 = -0.078 rad.

| bag | windows | foot pitch L - R (deg) = ankle_pitch_d (mrad) | foot roll L - R (deg) | mean foot pitch (deg) | mean foot roll (deg) |
|---|---|---|---|---|---|
| 1120_t28w | 75 | -4.49 ± 0.34 = -78 | -1.52 ± 1.16 | -2.24 ± 0.69 | +1.73 ± 0.96 |
| 1123_enc02 | 76 | -4.78 ± 0.33 = -83 | +0.55 ± 1.01 | -0.83 ± 0.40 | +0.80 ± 0.46 |
| 1123_t58 | 66 | -4.34 ± 0.48 = -76 | +0.52 ± 1.30 | -1.53 ± 0.81 | +1.69 ± 1.01 |
| 1123_t94 | 62 | -3.93 ± 0.53 = -69 | +1.80 ± 1.27 | -1.23 ± 0.43 | +1.42 ± 0.53 |
| 1124_114159 | 90 | -4.68 ± 0.41 = -82 | -0.74 ± 2.33 | -1.14 ± 0.59 | +0.94 ± 2.21 |
| 1124_160401_cover | 84 | -4.26 ± 0.23 = -74 | +0.12 ± 0.60 | -1.19 ± 0.24 | +0.84 ± 0.68 |
| 1124_161335_surg | 46 | -4.25 ± 0.23 = -74 | -0.24 ± 1.02 | -1.03 ± 0.67 | +1.71 ± 0.66 |
| 1124_161813_surg | 24 | -4.13 ± 0.57 = -72 | +0.96 ± 1.67 | -1.07 ± 0.80 | +1.15 ± 0.60 |

Balance-policy windows alone: -79 / -90 / -75 / -63 / -76 / -71 / -73 / -68 mrad; walk-policy windows alone: -75 .. -86 mrad.
In the raw angles of one stand: (hip pitch + knee + ankle pitch) L - R = -0.074 rad (11-24) and -0.090 rad (11-23 enc02), although each
joint alone differs by up to 0.27 rad between the stances. The L - R ROLL changes sign between bags (-1.5 .. +1.8 deg): stance, not a
constant. Figure: `logs/replay/openloop/mscan/closure.png`.

## 2. 1-D scans, cross-bag (each parameter alone, the others 0; mrad; brackets = depth vs J at zero; * = at the scan edge)
| parameter | 1120_t28w | 1123_enc02 | 1123_t58 | 1123_t94 | 1124_114159 (held out) | spread | J_c minima (constant attitude removed) | J_c spread | robot property? |
|---|---|---|---|---|---|---|---|---|---|
| ankle_pitch_d | +1 (-3 %) | -107 (-55 %) | -51 (-45 %) | -80 (-27 %) | -112 (-30 %) | 113 | -110 / -96 / -74 / -70 / -51 (-51 .. -85 %) | 59 | **yes in J_c** (every bag -0.05 .. -0.11); raw J flat from -0.05 to -0.12, and 11-20 gains nothing without an attitude offset |
| ankle_pitch_c | +1 (-4 %) | +8 (-32 %) | +6 (-6 %) | -5 (-13 %) | +7 (-27 %) | 13 | -2 / -2 / +41 / +42 / +7 | 44 | ≈ 0 ± 8 in raw J, but degenerate with the IMU pitch |
| hip_roll_d | -52 (-31 %) | -12 (-2 %) | -49 (-5 %) | -35 (-20 %) | -33 (-6 %) | 40 | -29 / +31 / -60* / -35 / +44 | 104 | **no** (shallow; J_c flips sign) |
| hip_roll_c | -8 (-23 %) | -14 (-1 %) | +23 (-12 %) | +10 (-12 %) | +10 (-4 %) | 37 | -7 / +28 / +60* / +9 / -10 | 70 | **no** (sign flips) |
| ankle_roll_d | -35 (-29 %) | -9 (-2 %) | +64* (-8 %) | -18 (-20 %) | +22 (-3 %) | 99 | -20 / +30 / -60* / -16 / +22 | 90 | **no** |
| ankle_roll_c | -6 (-20 %) | -18 (-6 %) | +47 (-10 %) | +16 (-22 %) | -17 (-15 %) | 65 | -12 / +60* / +60* / +16 / +25 | 72 | **no** |
| hip_pitch_d | -124* (-16 %) | -100 (-46 %) | -85 (-44 %) | -75 (-32 %) | -124* (-39 %) | 49 | -95 / -96 / -75 / -120* / -105 | 45 | same lever as ankle_pitch_d (pitch chain); region consistent, not separable |
| hip_pitch_c | +3 (-9 %) | +10 (-38 %) | +9 (-7 %) | -7 (-6 %) | +11 (-23 %) | 18 | +3 / -3 / -2 / -50 / -33 | 53 | ≈ 0 .. +10 in raw J; degenerate with the IMU pitch |
| knee_d | +2 (-3 %) | -7 (-10 %) | -49 (-15 %) | +6 (-17 %) | -6 (-21 %) | 55 | +9 / -113 / -72 / -105 / -45 | 122 | **no** alone (4 of 5 negative in J_c; pitch-chain lever) |
| knee_c | +2 (-5 %) | +9 (-35 %) | +7 (-7 %) | -6 (-10 %) | +9 (-26 %) | 16 | -3 / -3 / -28 / +52 / +8 | 80 | ≈ 0 .. +9 in raw J; degenerate with the IMU pitch |

Raw-J minima are vertices of a parabola through the 1 mrad refinement; the scans cover ±60 mrad at 5 mrad, and the three pitch-chain d's
go down to -120. The curves are NOT unimodal: 1 mrad moves J by 1-5 %, but 10-30 mrad bumps of 0.1-0.5 deg (heel / toe contact
switching) make the location of a 1-D minimum unreliable to about ±20 mrad.

Signed-bias zero crossings of ankle_pitch_d, raw, in the table's bag order (11-20, 11-23 enc02, t58, t94, 11-24):
- pitch bias = 0 at -2 / -17 / +4 / +1 / -18 mrad;
- roll bias = 0 at -2 / 0 / +10 / +12 / -8 mrad, plus a second crossing at -100 .. -114 on enc02, t58 and t94.

The old single-bag scan's "-0.012 .. -0.019" is the 11-24 pair (-18 / -8). The full list is in `mscan/report.md`. Figures:
- `mscan/scan1_overview.png` (J) and `mscan/scan1_overview_Jc.png` (J_c), all ten parameters, the 5 bags overlaid;
- `mscan/scan1_<param>.png`: J, J_c, signed roll and signed pitch per parameter.

## 3. 2-D grids (10 mrad, 5 mrad around the minima; mrad)
| bag | apd x hrd: J min at | J_c min at | apd x apc: J min at (depth) | J_c min at (J_c min / zero) |
|---|---|---|---|---|
| 1120_t28w | +0 / -52 (-31 %) | -110 / +40 | -85 / -25 (-37 %) | -80 / -10 (0.59 / 1.32) |
| 1123_enc02 | -120 / +70 (-69 %) | -110 / +50 | -110 / -5 (-75 %) | -90 / +10 (0.17 / 0.74) |
| 1123_t58 | -140 / +65 (-57 %) | -80 / +50 | -115 / -15 (-75 %) | -75 / +0 (0.37 / 1.88) |
| 1123_t94 | -80 / -70 (-40 %) | -80 / +50 | -115 / -10 (-63 %) | -70 / +10 (0.19 / 1.25) |
| 1124_114159 held out | -15 / +45 (-40 %) | -100 / **-60** | -110 / -10 (-49 %) | -80 / +10 (0.57 / 1.26) |
| pooled train | -130 / +65 (-35 %) | -80 / +50 | -105 / -15 (-52 %) | -70 / +0 (0.46 / 1.30) |

- **ankle-pitch d x ankle-pitch c: the bags agree.** Raw J: d -85 .. -115, c -5 .. -25. J_c: d -70 .. -90, c -10 .. +10. Every bag shows
  the same broad low band (d -50 .. -125, c -20 .. +15); see `scan2_ankle_pitch_d__ankle_pitch_c.png` and `..._Jc.png`.
- **ankle-pitch d x hip-roll d: hip roll d is a FLAT direction.** The J_c maps are vertical stripes: J depends on ankle-pitch d and hardly
  on hip-roll d. Its "minimum" (+40 .. +50 on the training bags, -60 on the held-out bag) is not identified. See
  `scan2_ankle_pitch_d__hip_roll_d_Jc.png`.

## 4. The IMU-offset baseline (zero joint offsets; simulated)
| bag | per-bag IMU r0 / p0 (deg) | J zero -> per-bag IMU | common train IMU (+0.10 / +0.43) | share of the zero-offset mean square that is a per-bag constant |
|---|---|---|---|---|
| 1120_t28w | -0.39 / +0.11 | 1.358 -> 1.212 (-11 %) | 1.392 (+2 %) | 1 % |
| 1123_enc02 | +0.21 / +0.68 | 1.344 -> 0.764 (-43 %) | 0.938 (-30 %) | 62 % |
| 1123_t58 | -0.04 / +0.48 | 2.109 -> 1.973 (-6 %) | 2.049 (-3 %) | 3 % |
| 1123_t94 | +0.17 / -0.21 | 1.374 -> 1.228 (-11 %) | 1.331 (-3 %) | 6 % |
| 1124_114159 | +0.03 / +1.04 | 1.657 -> 1.252 (-24 %) | 1.428 (-14 %) | 54 % |

- **A constant attitude offset alone explains little.** Per bag it removes 6-43 % of J (median 11 %), and its sign is not stable
  across bags. One common offset gains 8 % pooled, and on the 4 held-out bags it makes J WORSE on average (+6 %; 1.20 -> 1.98 on
  160401). The pitch-chain d + one IMU offset gains 53 % on the training bags and 52 % on the held-out bags.
- **The constant is confounded, but it is consistent once the L-R pitch is corrected.** At ankle-pitch d -0.08 the best constant on
  each bag is r0 +0.20 .. +0.93 and p0 -0.68 .. -0.91 deg: the same sign on all 5 bags. The closure agrees (mean foot roll +0.8 .. +1.7,
  pitch -0.8 .. -2.2 deg, all 8 bags). This residual can be an IMU mounting offset or a common pitch / roll joint zero; quiet stands
  cannot tell them apart (ankle / hip pitch c, knee c ≡ p0; ankle / hip roll c ≈ r0). The fits show it: the same pitch shift appears as
  IMU p0 -0.97 deg in one fit and as ankle-pitch c -15 mrad (-0.86 deg) in the other.

## 5. Held out: the sets fitted on 11-20 / 11-23, on the four 11-24 bags (J, deg)
| set (fitted on the 4 training bags) | parameters (mrad; IMU deg) | pooled train | 114159 | 160401 cover | 161335 surg | 161813 surg | held-out mean |
|---|---|---|---|---|---|---|---|
| zero | 0 | 1.547 | 1.657 | 1.202 | 1.502 | 1.650 | 1.503 |
| P6 | ankle_pitch_d -61 | 1.417 | 1.241 | 1.294 | 1.357 | 1.053 | 1.236 (-18 %) |
| IMU only | IMU +0.10 / +0.43 | 1.428 | 1.428 | 1.975 | 1.563 | 1.429 | 1.599 (+6 %) |
| 2-D apd x hrd optimum | apd -130, hrd +65 | 1.000 | 1.220 | 1.003 | 0.986 | 1.312 | 1.130 (-25 %) |
| **2-D apd x apc optimum** | apd -105, apc -15 | 0.738 | 0.937 | 0.159 | 0.951 | 0.804 | **0.713 (-53 %)** |
| **ankle_pitch_d + one IMU offset** | apd -95; IMU +0.10 / -0.97 | 0.724 | 0.961 | 0.227 | 0.912 | 0.767 | **0.717 (-52 %)** |
| 10 joints | apd -130, hrd +65, hip_pitch_c -10, hip_roll_c +10, knee_d +10 | 0.704 | 0.835 | 0.424 | 0.717 | 0.909 | 0.721 (-52 %) |
| 10 joints + IMU | apd -120, hrd +55, hip_pitch_c -20, ankle_roll_c -10, knee_d +10; IMU +0.20 / +0.53 | 0.636 | 0.725 | 0.314 | 0.593 | 0.894 | 0.632 (-58 %) |

- **Every apd-based set beats zero and P6 on 4 of 4 held-out bags.** That holds for the 2-D apd x apc optimum, apd + IMU, 10 joints and
  10 joints + IMU.
- **The 8 extra parameters buy little and inconsistently.** 10 joints + IMU vs apd + IMU: -12 % on the held-out mean, but better on
  2 of 4 bags and worse on 2.
- **Balance stands of the held-out bags** (13-19 windows each; see `mscan/report.md`): on 114159 they are already best at zero (0.44;
  apd + IMU 0.66). On the three afternoon bags apd + IMU improves them: 0.60 / 1.42 / 1.64 -> 0.56 / 0.93 / 0.78.
- **Is the -0.095 a real minimum?** Yes: it lies inside the ankle-pitch d scan, which runs to -0.12 here, not ±0.06. With the attitude
  offset free, the basin is real but shallow:
  - pooled J_c is 0.455 / 0.459 / 0.480 at -70 / -80 / -90 mrad, and 0.57 at -100, 0.63 at -50 and -120;
  - at the fitted IMU offset, -0.090 / -0.095 / -0.100 give 0.788 / 0.724 / 0.778.
  So -0.095 is a local dip on the basin's edge, as precise as the landscape's bumps (±10-20 mrad), not ±5 mrad.
  WITHOUT the attitude offset the raw pooled J is a flat valley from -0.05 to -0.12 (1.29 .. 1.44): there the minimum location means nothing.
- **The 10-joint fits sit at or beyond the 2-D grid edge** (apd -130 / -120, hrd +65 / +55; the grid spans -120 .. +60): they started
  from the edge refinement. Locally they are minima (apd -120 / -140 around -130 give 0.749 / 0.861 vs 0.704), but in the flat raw valley.

## Caveats
- **Pitch-chain degeneracy.** Ankle pitch, knee and hip pitch all rotate about +y; quiet stands see their L - R sum (the foot pitch). The
  -0.08 belongs to the chain, not to the ankle encoder in particular.
- **Contact, not plant.** The open-loop quiet-stand divergence is set by how the feet meet the floor (heel / toe edges): rubber soles,
  floor flatness and foot compliance are outside the model. A 4.5 deg toe-up left foot is about 16 mm at the toe over a 0.2 m foot and
  would be visible on the robot; a look at the feet in a balance stand settles whether the -0.08 is the encoders or the stance.
- **The 2 s value** (J2) contains open-loop tip-overs after 1 s (e.g. 1120 k 26: -26 deg pitch at 2 s). The 1 s objective is the robust one.
- **Quiet stands only.** Nothing here tests walking. The roll parameters may still matter in motion; this measure cannot see them.

## Reproduce
```
~/miniconda3/envs/tv/bin/python tools/openloop_mscan.py quiet      # then: verify closure scan1 scan2 imu shiftcheck fit heldout report
```
Every command runs only the missing evaluations (8 processes); the cache is `logs/replay/openloop/mscan/cache/<bag>.jsonl`, one line per
evaluation with every window's divergence. The full run took about 3 h on this PC.

## Files
- Tools:
  - `tools/openloop_mscan.py`: quiet / verify / closure / scan1 / scan2 / imu / shiftcheck / fit / heldout / report;
  - `tools/replay_openloop.py`: `q_off`, `run_windows`;
  - `tools/openloop_dscan.py`: `--out`.
- Outputs, under `logs/replay/openloop/mscan/`:
  - `report.md` (all tables);
  - `scan1_<param>.{csv,png}`, `scan1_overview{,_Jc}.png`;
  - `scan2_<x>__<y>{.csv,.png,_Jc.png}`;
  - `closure.{csv,png}`, `quiet.csv`, `quiet/<bag>.json`;
  - `imu.json`, `shiftcheck.json`, `fit.json`;
  - `repro_dscan/` (the old scan re-run), `verify.log`.
