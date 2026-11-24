# Open-loop sim on WALKING windows: geometry or motors? (2026-11-24)

## Question
The closed-loop walking check of the fitted pitch-chain gap failed (results/REPLAY_FITTED_2026-11-24.md): no encoder variant makes the
closed-loop sim lean INTO a sideways step like the robot. Closed loop mixes three causes: geometry (offsets, mass, feet), the motors,
and the policy's reaction. Open loop keeps only the first, because the sim's joints are forced to the robot's measured joints. So:
during the sideways steps and turns, does the open-loop sim body lean like the robot's? If yes, geometry is fine and the gap is the
motors / control; if no, geometry contributes and the walking windows can fit offsets.

## Verdict
**Geometry is largely fine: the gap is mostly the motors / control.** With its joints forced to the robot's measured joints, the open-loop
sim body leans INTO the sideways step by +0.93 / +1.59 / +1.47 deg at zero offsets (uni / cover / surg). The robot leans +0.76 / +1.64 /
+2.01 deg over the same windows; every closed-loop variant gave -0.70 .. +0.53. The caveat: there are only 2-4 right-vy windows per bag
(standard error 0.4-1.3 deg).

The walking windows DO carry offset information, and it agrees with the stands:
- the pitch-chain gap is preferred on all 8 bags (1-D minima -0.08 .. -0.12);
- the walking fit keeps ankle-pitch d at -0.095;
- the stand fit cuts the held-out walking divergence by 44 %.

No single roll offset is identifiable in motion: each is flat within a few % and flips sign between bags. A combination of roll entries
gives a further 10 % on 3 of 4 held-out walks, which is a lead, not an estimate.

## Method (tools/openloop_walk.py; the sim and conventions of tools/openloop_mscan.py)
- **Sim:** tools/replay_openloop.py, joints mode: MuJoCo's python bindings in-process, no rig. The 27 joints track the bag's corrected
  angles minus the offsets; the base is free; only gravity and floor contact act. New: `OpenLoop.run_starts` for windows at any start time.
- **Walking window:**
  - blocks: consecutive plan segments of one phase (fwd, back, left vy, right vy, turnL, turnR; the dominant-axis rule of replay_align);
    a block with any segment that commands two axes at once is dropped;
  - windows: starts every 0.25 s from 1 s after the block starts, each 0.5 s long and inside the block; every window re-syncs the sim
    to the robot's full state at its start;
  - horizons: the divergence sim - robot (IMU-equivalent roll / pitch, deg) is read at 0.25 s and at 0.5 s.
- **Objective** of a bag: $J = \frac{1}{N}\sum_w (|\Delta\phi_w| + |\Delta\theta_w|)$ at 0.5 s; $J_c$ = the same after the best constant
  attitude shift (each axis minus its median).
- **Lean into a sideways step**, as in REPLAY_FITTED: $\frac{1}{2}(\bar\phi_{right} - \bar\phi_{left})$, the half-difference of the mean
  roll over the right-vy and left-vy windows. A constant attitude offset cancels in it. For the robot, $\phi$ is the bag's IMU roll minus
  its balance median. For the open-loop sim, $\phi$ = robot + divergence at 0.5 s.
- **Kinematic check (no physics):** the STANCE foot's FK roll per window (zero offsets, IMU attitude; stance = the lower foot). It is 0
  when the measured joints put a flat stance foot under the measured attitude.
- **Bags:**
  - train: 11-20 t28w, 11-23 enc02 / t58 / t94 (no right-vy in any of them);
  - held out: 11-24 114159 (uni), 160401 (cover), 161335 / 161813 (t58w_surg).

## 1. Does the open-loop body lean into a sideways step? (11-24 bags; the training bags have no right-vy)
The lean, per set (deg):

| | 114159 (uni) | 160401 (cover) | 161335 (surg) |
|---|---|---|---|
| robot, over the same windows | +0.76 | +1.64 | +2.01 |
| open loop, zero offsets | +0.93 | +1.59 | +1.47 |
| open loop, P6 | +0.93 | +1.10 | +1.39 |
| open loop, stand fit (apd -95, IMU +0.10 / -0.97) | +0.91 | +1.05 | +0.97 |
| open loop, walk fit apd + IMU | +0.72 | +0.84 | +1.09 |
| open loop, walk fit 10 joints + IMU | +0.94 | +0.99 | +1.17 |
| closed loop, every encoder variant (REPLAY_FITTED) | -0.70 .. +0.53 | | |

- **Robot lean = sim lean + the divergence part.** The divergence part at zero offsets is +0.17 ± 0.65 / -0.05 ± 1.27 / -0.54 ± 0.36
  (standard error). The right-vy windows number 4 / 2 / 2; the left-vy windows 49 / 22 / 11.
- **Worked (cover, zero):** right-vy divergence +0.34 (robot +2.93), left-vy +0.43 (robot -0.35). The robot's lean is
  $rac{1}{2}(2.93 + 0.35) = 1.64$; the divergence part is $rac{1}{2}(0.34 - 0.43) = -0.05$; so the sim leans +1.59.
- **The open-loop body is not frozen at its synced attitude.** Within 0.5 s its roll changes by sd 1.9-2.7 deg (the robot's by 0.9-1.7),
  and those changes correlate with the robot's: r +0.24 .. +0.55 over all windows, +0.35 .. +0.85 in the vy windows (161813: about 0,
  n 6). So it holds the lean while it moves.
- **Kinematic check:** the measured joints + IMU put the STANCE foot at +4.8 .. +7.7 deg roll in the FK in right-vy, +2.4 .. +6.9
  in turnR (fwd +0.4 .. +6.0, left -2.6 .. +2.3). The robot leans into the step partly on its stance-foot edge, and the open-loop sim, given the same joints,
  does the same. A closed-loop sim whose joints do not reproduce that ankle / hip roll motion cannot lean.
- Figure: `logs/replay/openloop/mscan/walk/walk_signed_roll.png` (robot vs open-loop roll per phase and bag: zero, P6, stand fit).

## 2. Signed roll divergence sim - robot per phase at 0.5 s (deg; + = the sim more right side down)
Each cell is the divergence under zero offsets / P6 / the stand fit; the robot's own roll per phase is in brackets.

| bag | fwd | back | left vy | right vy | turnL | turnR |
|---|---|---|---|---|---|---|
| 1120_t28w | -0.04 / -0.60 / -0.78 (+0.84) | — | +0.99 / -0.07 / -0.26 (-1.23) | — | — | — |
| 1123_enc02 | +0.33 / -0.21 / -0.03 (+1.20) | +0.36 / -0.10 / -0.30 (+0.59) | +0.87 / -0.27 / -0.69 (-0.13) | — | +1.65 / +1.62 / +1.61 (-1.67) | +0.19 / -1.03 / -1.19 (+1.13) |
| 1123_t58 | +0.07 / -0.53 / -0.92 (+2.11) | — | +1.56 / +0.52 / +0.23 (-0.70) | — | +1.99 / +0.89 / +0.21 (+1.13) | -1.65 / -2.92 / -3.31 (+3.30) |
| 1123_t94 | -1.25 / -1.34 / -1.04 (+2.23) | — | +1.17 / +0.29 / +0.43 (-0.99) | — | — | -0.62 / -0.98 / -0.64 (+0.92) |
| 1124_114159 | +0.66 / -0.14 / -0.08 (+0.45) | +0.79 / -0.11 / -0.70 (+1.12) | +1.45 / +0.62 / +0.68 (-0.31) | +1.79 / +0.95 / +0.98 (+1.22) | +1.88 / +1.41 / +1.13 (-0.29) | +0.15 / -0.84 / -1.10 (+0.84) |
| 1124_160401_cover | +0.04 / -0.60 / -1.01 (+1.08) | — | +0.43 / +0.14 / +0.36 (-0.35) | +0.34 / -0.93 / -0.82 (+2.93) | — | — |
| 1124_161335_surg | -1.05 / -0.86 / -0.50 (-1.00) | — | +1.15 / +0.44 / +0.99 (-2.98) | +0.06 / -0.80 / -1.09 (+1.04) | — | — |
| 1124_161813_surg | -1.93 / -1.73 / -1.10 (-0.14) | — | +1.45 / +0.37 / +0.13 (-2.01) | — | +0.73 / +0.76 / +0.26 (+0.41) | -0.31 / -0.56 / -0.82 (-0.42) |

- **Left vy at zero offsets:** the sim rolls right of the robot (+0.4 .. +1.6) on all 8 bags. P6 and the stand fit pull it to the robot
  (-0.7 .. +1.0), the same effect REPLAY_FITTED saw in closed loop.
- **turnR** (5 bags): the sim rolls left of the robot on 5 of 5 under the stand fit (-0.64 .. -3.31), and on 3 of 5 at zero. The
  open-loop body leans into a right turn less than the robot does; t58 is the largest at -3.3 of +3.3. Roll per phase is the only thing measured here
  (the turn drift is leg kinematics in both).
- The 0.25 s numbers have the same signs at about half the size; see `walk/report.md`.

## 3. Do the walking windows carry offset information? Yes, and they agree with the stands
| bag | walking J zero | P6 | stand fit (from quiet stands only) |
|---|---|---|---|
| 1120_t28w | 3.66 | 2.84 | 2.11 (-42 %) |
| 1123_enc02 | 3.39 | 3.13 | 2.36 (-31 %) |
| 1123_t58 | 3.74 | 3.61 | 2.82 (-25 %) |
| 1123_t94 | 3.79 | 2.97 | 2.14 (-43 %) |
| 1124_114159 | 4.11 | 2.84 | 2.34 (-43 %) |
| 1124_160401_cover | 4.26 | 3.80 | 2.73 (-36 %) |
| 1124_161335_surg | 4.01 | 3.12 | 2.11 (-47 %) |
| 1124_161813_surg | 4.87 | 3.35 | 2.54 (-48 %) |

## 4. Walking 1-D scans, cross-bag (10 mrad; minimum per bag in mrad, brackets = depth vs zero; * = scan edge)
Bag order: 1120_t28w, 1123_enc02, 1123_t58, 1123_t94 | held out: 114159, cover, 161335, 161813.

| parameter | J minima | J_c minima | consistent? |
|---|---|---|---|
| ankle_pitch_d | -100 -120* -100 -120* \| -120* -120* -120* -100 (-9 .. -40 %) | -100 -120* -100 -80 \| -110 -100 -90 -100 (-24 .. -56 %) | **yes**, -0.08 .. -0.12 (the stand fit's -0.08 / -0.095 direction) |
| hip_pitch_d | -120* on all 8 (-4 .. -42 %) | +60* -120* -110 -110 \| -100 -90 -100 -120* | yes (same pitch-chain lever) |
| knee_d | -30 -10 -20 -30 \| -30 -10 -20 -30 (-1 .. -23 %) | -30 -50 -40 -30 \| -40 -40 -40 -70 | V-shaped minimum on 7 of 8 (a partial substitute for the pitch-chain gap) |
| ankle_pitch_c / hip_pitch_c / knee_c | 0 .. +20 | 0 .. +50 | small positive, confounded with the IMU pitch |
| hip_roll_d | -30 +30 +50 +60* \| -60* +40 -40 +60* (-1 .. -6 %) | flips | **no** (flat) |
| hip_roll_c | +60* +10 +30 -10 \| +20 +10 -30 -40 (-0 .. -7 %) | flips | **no** |
| ankle_roll_d | 0 +60* +60* -40 \| +60* -40 -50 -60* (0 .. -10 %) | flips | **no** |
| ankle_roll_c | -30 -40 -40 -30 \| -60* -60* -50 -10 (-3 .. -14 %) | -20 -40 -40 -30 \| -60* +60* -50 -40 | sign consistent 7-8 of 8, but shallow and confounded with the IMU roll |

Figures:
- `walk/walk_scan1_overview.png` (J) and `walk/walk_scan1_overview_Jc.png` (J_c);
- in the J_c figure the roll parameters are flat lines (±60 mrad moves J by a few %), and the pitch-chain d's fall monotonically to about -0.1.

## 5. Walking fits (pooled 11-20 / 11-23) and the held-out 11-24 walks (J at 0.5 s)
| set | parameters (mrad; IMU deg) | pooled train | 114159 | cover | 161335 | 161813 | held-out mean |
|---|---|---|---|---|---|---|---|
| zero | 0 | 3.646 | 4.112 | 4.261 | 4.007 | 4.875 | 4.314 |
| P6 | apd -61 | 3.138 | 2.842 | 3.803 | 3.118 | 3.355 | 3.279 (-24 %) |
| stand fit (quiet stands) | apd -95; IMU +0.10 / -0.97 | 2.359 | 2.340 | 2.733 | 2.107 | 2.538 | 2.430 (-44 %) |
| walk fit: apd + IMU | apd -95; IMU +0.20 / -1.27 | 2.282 | 2.466 | 2.706 | 2.258 | 2.714 | 2.536 (-41 %) |
| walk fit: 10 joints + IMU | apd -95, ankle_roll_d -45, ankle_roll_c +20, hip_pitch_d -10, hip_roll_c +10, hip_roll_d -10; IMU +0.30 / -1.07 | 2.061 | 2.327 | 2.186 | 2.160 | 2.272 | 2.236 (-48 %) |
| the same without its roll entries | apd -95, hip_pitch_d -10; IMU +0.30 / -1.07 | 2.347 | 2.419 | 2.741 | 2.249 | 2.526 | 2.484 (-42 %) |
| stand fit + the walk fit's roll entries | apd -95, ankle_roll_d -45, ankle_roll_c +20, hip_roll_c +10, hip_roll_d -10; IMU +0.10 / -0.97 | 2.158 | 2.249 | 2.318 | 2.200 | 2.028 | 2.199 (-49 %) |

- **The pitch chain agrees.** Started from the stand fit, the walking fit does not move ankle-pitch d (±10 and ±5 mrad are worse): -0.095
  is the walking optimum too. The pitch IMU constant goes from -0.97 to -1.27 deg (the walking J_c minima of the common pitch modes are
  0 .. +50, the same confound).
- **Roll in motion is not identified alone, but jointly worth about 10 %.** The roll entries take the stand fit from 2.430 to 2.199 on the
  held-out walks (better on 3 of 4) and from 2.359 to 2.158 on the training bags (4 of 4). But each roll parameter alone is flat and
  flips sign across bags. So the combination (mostly ankle-roll d -0.045 with ankle-roll c +0.02) is a lead for a dedicated test, not a
  plant estimate. Its effect on the lean into the step is small (+0.94 / +0.99 / +1.17 vs +0.91 / +1.05 / +0.97 for the stand fit).

## Caveats
- **Right-vy is scarce.** 2-4 windows per bag after the 1 s skip; the right-vy blocks are 1.8-2.4 s. The lean-into-step numbers carry
  standard errors of 0.4-1.3 deg; on surg alone the stand fit removes half the lean (divergence part -1.04 ± 0.16).
- **Short horizons.** The open-loop body diverges by 2-4 deg (|roll| + |pitch|) within 0.5 s even at the best offsets. "Leans like the
  robot" means the mean signed roll over the windows, not a tracking match.
- **Leg odometry.** The open-loop xy follows the robot's leg odometry by construction, so the right-turn DRIFT cannot be tested here.
- **Stance-foot edges.** The FK stance foot is 5-8 deg off flat in right-vy and 2-7 deg in turnR. Either the robot really rolls onto its foot edges
  there, or the roll-chain joints read off in motion; the quiet-stand closure (L - R foot roll flips sign between bags) cannot tell which.

## Files
- Tools:
  - `tools/openloop_walk.py`: windows / signed / scan1 / fit / heldout / report;
  - `tools/replay_openloop.py`: `OpenLoop.run_starts`.
- Outputs, under `logs/replay/openloop/mscan/walk/`:
  - `report.md`, `windows/<bag>.json`, `fit.json`, `scan1_summary.json`, `cache/<bag>.jsonl`;
  - `walk_signed_roll.png`, `walk_scan1_overview.png`, `walk_scan1_overview_Jc.png`.
