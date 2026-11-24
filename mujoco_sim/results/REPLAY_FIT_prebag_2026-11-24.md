# PRE-BAG fit (2026-11-24): encoder zero offsets that make the rig lean like the robot -- a face-value first search

**PRE-BAG.** The robot side is the 1 Hz LEAN lines of MovementModule's tab log (4 free-driving runs of 11-20 / 11-23, 4-17 s per
walking phase, 77-176 samples per run). Nothing here is a plant measurement; it is the first pass of the search that the bag
recordings (real2sim phase 0: policy_io, joint states at policy rate) are meant to redo properly.

## Setup
- Tool: `tools/replay_fit.py` (fit / final / report), on top of `tools/replay_run.sh` (closed-loop lock-step replay, instances 20-31)
  and `tools/replay_gap.py` (now importable: `load(d, skip_s)`, `report(R)`; CLI output byte-identical to before, checked on 6 dirs).
- Parameters (7): per pair a common part c and a left-minus-right part d, with o_L = c + d/2 and o_R = c - d/2 (rad; reported =
  true + offset). Ankle pitch c, d in +-0.04; hip roll c, d in +-0.02; ankle roll c, d in +-0.02; hip pitch d in +-0.03; grid
  0.5 mrad; everything else 0. P6 (ankle pitch d = -0.061) lies OUTSIDE the +-0.04 box: it was enqueued anyway (Optuna uses an
  enqueued value as given).
- Objective over the FIT runs lm7s_enc02, s5_t94, lm7r_encup_t28w (s5_t58 HELD OUT): $J = (1/6) \sum_{r} \sum_{a \in \{roll, pitch\}} rmse_{all}(r, a)$,
  the per-sample rmse of replay_gap's "all" scope (each side relative to its own balance-stand median). Worked: zero gives
  rmse roll 0.95 / 1.09 / 1.32 and pitch 1.76 / 1.37 / 2.03, so J = 8.52 / 6 = 1.420 deg.
- Optimizer: Optuna 5.0 TPE (multivariate, constant liar, 14 start-up trials incl. zero and P6), ask / tell with up to 4 candidates
  x 3 runs in flight (12 rigs); 72 candidates, 0 failed replays, ~31 min. A RAM dip to 3.9 GB available (another agent's 4 video
  renders) cut it to 3 slots from candidate 16 on (the 6 GB rule); results unaffected.
- Determinism checks (all exact): the smoke replays of s5_t94 zero / P6 under parallel load gave bit-identical rows.csv to the first
  pass; candidate c000 (zero) reproduced J 1.420; the `final` replays of the fitted vector reproduced the search's per-run rmse to 3
  decimals.

## Verdict (pre-bag)
1. **The fit does not generalise.** Fit runs: J zero 1.420, P6 1.396, fitted 1.271 (-10.5 %). HELD-OUT s5_t58: zero 1.461,
   P6 1.489, fitted 1.494 -- the fitted vector is the worst of the three there (+2.3 % vs zero).
2. **Most of the fit's gain is selection on chaos.** The rig is deterministic, but the closed-loop walk is chaotic in the offsets:
   moving every parameter of the best by only +-1 mrad (0.06 deg) gives J 1.335 .. 1.473, mean 1.403, sd 0.059 (4.2 %). The best
   (1.271) sits 2.2 sd below its own neighbourhood; the neighbourhood (1.403) is at zero's level (1.420). A smooth quadratic
   surrogate through all 72 candidates puts zero at 1.461, P6 at 1.435, the best at 1.405: a smoothed gain of about one jitter sd.
3. **Identified:** only the COMMON ankle-pitch offset, c close to 0 (surrogate bowl $q = 0.00023$ deg per mrad^2, t = +5.4, vertex
   +3.6 +- 2.3 mrad; at |c| = 20 mrad the bowl adds $0.00023 \cdot 20^2 = 0.09$ deg of J, 1.5 jitter-sd). A P5-like common ankle
   offset is disfavoured.
4. **Not identified by J:** the ankle-pitch difference d (no bowl, t -0.8; the top 10 all have d -19.5 .. -61 mrad, but TPE sampled
   d < 0 in 46 of 58 trials because P6 led early, and the random start-up candidates show no sign trend: d +32 mrad scored 1.442),
   hip-pitch d (top 10 all <= 0, t -1.2), and the four roll parameters (both signs in the top 10, t <= 1.1).
5. **Where the ankle-gap direction DOES show (outside J):** (a) walking LEFT, the roll gap shrinks under P6 on all 4 runs incl. the
   held-out one (zero -> P6: +1.72 -> +1.16, +1.62 -> +0.59, +2.49 -> +0.63, held-out +1.73 -> +0.69; the fitted vector lands in
   between, +1.05 .. +1.19); (b) the absolute balance-stand roll, which J subtracts away: robot +0.77 .. +1.25, sim zero -0.13 ..
   -0.44 on all 4 runs, P6 +0.32 .. +0.85, fitted +0.25 .. +0.71. Both say "left ankle reads more negative" (d < 0); neither
   resolves its size between ~-0.02 and -0.06 rad. Walking FORWARD the robot rolls right (+1.0 .. +2.6) and no variant reproduces it
   (gap -0.9 .. -3.2 under all three): not an ankle-pitch or hip / ankle roll offset of this size.

**Use:** none of the three vectors is a plant estimate to train or score with. The pre-bag statement that survives: ankle pitch
c ~ 0, d < 0 (the P6 direction), magnitude open; the roll and hip-pitch parameters are free within the noise.

## Results (generated: `python3 tools/replay_fit.py report --study prebag`)

### Fitted vector (best of 72 candidates: c070, J 1.271 deg on the fit runs)

| joint | offset rad | offset deg |
|---|---|---|
| L_hip_yaw | +0.00000 | +0.00 |
| L_hip_pitch | -0.00675 | -0.39 |
| L_hip_roll | +0.00400 | +0.23 |
| L_knee | +0.00000 | +0.00 |
| L_ankle_pitch | -0.01400 | -0.80 |
| L_ankle_roll | +0.00100 | +0.06 |
| R_hip_yaw | +0.00000 | +0.00 |
| R_hip_pitch | +0.00675 | +0.39 |
| R_hip_roll | +0.00400 | +0.23 |
| R_knee | +0.00000 | +0.00 |
| R_ankle_pitch | +0.01200 | +0.69 |
| R_ankle_roll | +0.00800 | +0.46 |
| torso | +0.00000 | +0.00 |
| arms (13..26) | 0 | 0 |

wire: `0.00000 -0.00675 0.00400 0.00000 -0.01400 0.00100 0.00000 0.00675 0.00400 0.00000 0.01200 0.00800 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000`

### Parameters and how flat the optimum is (2 of 72 candidates within 5 % of the best J 1.271, i.e. J <= 1.334)

| parameter | box rad | best rad (deg) | within-5 % set min .. max rad | top-10 min .. max rad |
|---|---|---|---|---|
| ankle_pitch_c | +-0.040 | -0.0010 (-0.06) | -0.0020 .. -0.0010 (spread 1 % of the box) | -0.0095 .. +0.0025 |
| ankle_pitch_d | +-0.040 | -0.0260 (-1.49) | -0.0370 .. -0.0260 (spread 14 % of the box) | -0.0610 .. -0.0195 |
| hip_roll_c | +-0.020 | +0.0040 (+0.23) | +0.0030 .. +0.0040 (spread 2 % of the box) | -0.0045 .. +0.0045 |
| hip_roll_d | +-0.020 | +0.0000 (+0.00) | +0.0000 .. +0.0020 (spread 5 % of the box) | -0.0040 .. +0.0040 |
| ankle_roll_c | +-0.020 | +0.0045 (+0.26) | +0.0005 .. +0.0045 (spread 10 % of the box) | -0.0050 .. +0.0045 |
| ankle_roll_d | +-0.020 | -0.0070 (-0.40) | -0.0070 .. -0.0020 (spread 12 % of the box) | -0.0070 .. +0.0045 |
| hip_pitch_d | +-0.030 | -0.0135 (-0.77) | -0.0150 .. -0.0135 (spread 2 % of the box) | -0.0165 .. +0.0000 |

| rank | cand | J all | J moving | J standing | ankle_pitch_c | ankle_pitch_d | hip_roll_c | hip_roll_d | ankle_roll_c | ankle_roll_d | hip_pitch_d |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | c070 | 1.271 | 1.728 | 1.039 | -1.0 | -26.0 | +4.0 | +0.0 | +4.5 | -7.0 | -13.5 |
| 2 | c045 | 1.302 | 1.791 | 1.065 | -2.0 | -37.0 | +3.0 | +2.0 | +0.5 | -2.0 | -15.0 |
| 3 | c060 | 1.351 | 1.705 | 1.176 | -4.5 | -37.0 | +4.5 | +1.5 | +2.5 | -6.5 | -10.0 |
| 4 | c056 | 1.356 | 1.720 | 1.143 | +0.0 | -30.5 | -3.5 | +4.0 | -4.5 | -1.0 | -16.5 |
| 5 | c055 | 1.361 | 1.867 | 1.100 | +2.5 | -19.5 | -4.5 | +1.5 | -4.5 | +1.5 | -5.5 |
| 6 | c047 | 1.363 | 1.762 | 1.167 | -5.0 | -29.5 | +1.5 | -3.0 | -5.0 | -4.5 | -10.5 |
| 7 | c032 | 1.363 | 1.833 | 1.139 | +2.0 | -27.5 | -2.0 | +1.5 | +0.0 | -3.5 | -10.5 |
| 8 | c040 | 1.373 | 1.802 | 1.163 | -2.5 | -30.5 | -2.0 | -4.0 | -4.0 | -1.5 | -6.5 |
| 9 | c048 | 1.387 | 1.780 | 1.199 | -9.5 | -24.0 | -1.5 | +3.5 | +2.5 | +4.5 | -4.0 |
| 10 | c001 P6 | 1.396 | 1.732 | 1.230 | +0.0 | -61.0 | +0.0 | +0.0 | +0.0 | +0.0 | +0.0 |
| 11 | c046 | 1.399 | 1.901 | 1.157 | -3.5 | -7.5 | +0.5 | +4.0 | +1.5 | -4.0 | -9.5 |
| 12 | c069 | 1.411 | 1.766 | 1.235 | -2.5 | -26.5 | -2.0 | +8.0 | -4.5 | -3.0 | -14.5 |

P0 (c000): J 1.420, rank 15 of 72

P6 (c001): J 1.396, rank 10 of 72

candidates with a failed run (penalty 10.0): 0

within 10 % of the best: 10 of 72

jitter probe (every parameter of the best +- 0.001 rad, random sign; the rig's chaos at fixed physics): J 1.473, 1.379, 1.335, 1.426 -> mean 1.403, sd 0.059 (4.2 %), vs the best 1.271

| run | sim balance stand roll / pitch: best, then the jitter candidates |
|---|---|
| lm7s_enc02 | +0.25 / -0.59, +0.35 / -0.29, +0.21 / -0.25, +0.23 / -0.67, +0.19 / +0.38 |
| s5_t94 | +0.47 / +0.01, +0.59 / +0.26, +0.23 / +0.03, +1.09 / +0.01, +0.29 / -0.02 |
| lm7r_encup_t28w | +0.42 / -0.29, +0.09 / -1.14, +0.40 / -0.71, +0.35 / -0.28, +0.15 / -0.97 |

surrogate J = a + sum (b_i x_i + q_i x_i^2), x in mrad, 72 candidates: residual sd 0.085, R2 0.52

| parameter | b (per mrad) | q (per mrad^2) | t of q | vertex -b / 2q mrad |
|---|---|---|---|---|
| ankle_pitch_c | -0.0017 | +0.00023 | +5.4 | +3.6 |
| ankle_pitch_d | -0.0006 | -0.00002 | -0.8 | — (no significant bowl) |
| hip_roll_c | -0.0041 | +0.00013 | +0.9 | — (no significant bowl) |
| hip_roll_d | +0.0027 | +0.00003 | +0.2 | — (no significant bowl) |
| ankle_roll_c | -0.0025 | +0.00013 | +0.8 | — (no significant bowl) |
| ankle_roll_d | +0.0014 | -0.00020 | -1.1 | — (no significant bowl) |
| hip_pitch_d | +0.0006 | -0.00006 | -1.2 | — (no significant bowl) |

surrogate J at zero 1.461, P6 1.435, the best 1.405

### rmse per run, deg (per robot sample; each side relative to its own balance stand)

| run | set | variant | roll all | roll moving | roll standing | pitch all | pitch moving | pitch standing |
|---|---|---|---|---|---|---|---|---|
| lm7s_enc02 | fit | zero | 0.95 | 1.72 | 0.55 | 1.76 | 2.12 | 1.65 |
| lm7s_enc02 | fit | P6 | 0.91 | 1.59 | 0.57 | 1.67 | 1.91 | 1.60 |
| lm7s_enc02 | fit | fit | 0.94 | 1.64 | 0.58 | 1.47 | 1.69 | 1.41 |
| s5_t94 | fit | zero | 1.09 | 2.12 | 0.43 | 1.37 | 1.98 | 1.09 |
| s5_t94 | fit | P6 | 1.12 | 1.97 | 0.67 | 1.40 | 1.55 | 1.29 |
| s5_t94 | fit | fit | 0.99 | 1.92 | 0.41 | 1.29 | 1.71 | 1.08 |
| lm7r_encup_t28w | fit | zero | 1.32 | 1.98 | 1.02 | 2.03 | 2.10 | 2.00 |
| lm7r_encup_t28w | fit | P6 | 1.32 | 1.33 | 1.32 | 1.95 | 2.04 | 1.92 |
| lm7r_encup_t28w | fit | fit | 1.14 | 1.28 | 1.09 | 1.79 | 2.13 | 1.67 |
| s5_t58 | **HELD-OUT** | zero | 1.36 | 2.35 | 1.10 | 1.56 | 1.26 | 1.61 |
| s5_t58 | **HELD-OUT** | P6 | 1.37 | 2.28 | 1.15 | 1.61 | 1.15 | 1.67 |
| s5_t58 | **HELD-OUT** | fit | 1.39 | 2.31 | 1.16 | 1.60 | 1.21 | 1.66 |

| mean over | variant | roll all | roll moving | roll standing | pitch all | pitch moving | pitch standing | J (all) |
|---|---|---|---|---|---|---|---|---|
| the 3 fit runs | zero | 1.12 | 1.94 | 0.67 | 1.72 | 2.07 | 1.58 | 1.420 |
| the 3 fit runs | P6 | 1.12 | 1.63 | 0.85 | 1.68 | 1.83 | 1.60 | 1.396 |
| the 3 fit runs | fit | 1.02 | 1.61 | 0.70 | 1.52 | 1.84 | 1.38 | 1.271 |
| the held-out run | zero | 1.36 | 2.35 | 1.10 | 1.56 | 1.26 | 1.61 | 1.461 |
| the held-out run | P6 | 1.37 | 2.28 | 1.15 | 1.61 | 1.15 | 1.67 | 1.489 |
| the held-out run | fit | 1.39 | 2.31 | 1.16 | 1.60 | 1.21 | 1.66 | 1.494 |

### The balance stand before the switch, absolute (median of MovementModule's 1 Hz LEAN lines), deg roll / pitch

| run | robot | sim zero | sim P6 | sim fit |
|---|---|---|---|---|
| lm7s_enc02 | +0.90 / +0.05 | -0.44 / +0.10 | +0.32 / -0.19 | +0.25 / -0.59 |
| s5_t94 | +1.07 / -0.40 | -0.16 / +0.45 | +0.84 / +0.15 | +0.47 / +0.01 |
| lm7r_encup_t28w | +1.25 / -0.83 | -0.30 / -0.55 | +0.72 / -0.25 | +0.42 / -0.29 |
| s5_t58 | +0.77 / -0.17 | -0.13 / +1.26 | +0.85 / +0.51 | +0.71 / +0.72 |

### Per phase (tools/replay_gap.py on logs/replay/prebag_<run>_{zero,P6,fit})

#### replay gap: lm7s_enc02 -- robot vs sim, deg, each relative to its own balance stand (robot balance roll +0.90, pitch +0.05; sim balance [zero] -0.44 / +0.10, [P6] +0.32 / -0.19, [fit] +0.25 / -0.59)

| phase | robot n s | robot roll / pitch | sim [zero] roll / pitch (gap roll) | sim [P6] roll / pitch (gap roll) | sim [fit] roll / pitch (gap roll) |
|---|---|---|---|---|---|
| stand | 130 | +0.01 / +0.42 | +0.16 / -0.44 (+0.14) | -0.01 / -0.43 (-0.03) | -0.04 / -0.16 (-0.06) |
| fwd | 6 | +1.34 / -1.93 | -0.43 / -0.58 (-1.77) | -0.15 / -0.65 (-1.49) | -0.38 / -0.78 (-1.72) |
| back | 6 | +0.38 / +0.01 | +0.69 / -1.91 (+0.31) | -0.43 / -0.35 (-0.81) | +0.35 / -0.95 (-0.03) |
| left | 8 | -0.20 / -3.84 | +1.52 / -3.69 (+1.72) | +0.96 / -2.61 (+1.16) | +0.99 / -2.54 (+1.19) |
| turnL | 7 | -1.77 / +0.14 | -0.46 / -1.39 (+1.31) | -0.95 / -0.06 (+0.82) | -0.92 / -0.29 (+0.84) |
| turnR | 8 | +1.39 / -0.02 | +0.64 / -2.11 (-0.75) | -0.30 / -1.41 (-1.68) | +0.10 / -0.99 (-1.28) |

| whole run, per robot sample | [zero] | [P6] | [fit] |
|---|---|---|---|
| all roll | rmse 0.95 · bias +0.14 · r +0.09 (n 176) | rmse 0.91 · bias -0.12 · r +0.18 (n 176) | rmse 0.94 · bias -0.10 · r +0.09 (n 176) |
| all pitch | rmse 1.76 · bias -0.93 · r +0.34 (n 176) | rmse 1.67 · bias -0.70 · r +0.27 (n 176) | rmse 1.47 · bias -0.51 · r +0.43 (n 176) |
| moving roll | rmse 1.72 · bias +0.19 · r +0.04 (n 40) | rmse 1.59 · bias -0.31 · r +0.20 (n 40) | rmse 1.64 · bias -0.16 · r +0.09 (n 40) |
| moving pitch | rmse 2.12 · bias -0.85 · r +0.42 (n 40) | rmse 1.91 · bias -0.10 · r +0.44 (n 40) | rmse 1.69 · bias -0.07 · r +0.60 (n 40) |
| standing roll | rmse 0.55 · bias +0.12 · r +0.14 (n 136) | rmse 0.57 · bias -0.07 · r +0.19 (n 136) | rmse 0.58 · bias -0.08 · r +0.08 (n 136) |
| standing pitch | rmse 1.65 · bias -0.95 · r -0.08 (n 136) | rmse 1.60 · bias -0.88 · r -0.12 (n 136) | rmse 1.41 · bias -0.64 · r +0.13 (n 136) |

falls in the sim: prebag_lm7s_enc02_zero 0, prebag_lm7s_enc02_P6 0, prebag_lm7s_enc02_fit 0

#### replay gap: s5_t94 -- robot vs sim, deg, each relative to its own balance stand (robot balance roll +1.07, pitch -0.40; sim balance [zero] -0.16 / +0.45, [P6] +0.84 / +0.15, [fit] +0.47 / +0.01)

| phase | robot n s | robot roll / pitch | sim [zero] roll / pitch (gap roll) | sim [P6] roll / pitch (gap roll) | sim [fit] roll / pitch (gap roll) |
|---|---|---|---|---|---|
| stand | 55 | +0.14 / +1.05 | +0.26 / +0.37 (+0.12) | -0.39 / +0.10 (-0.52) | +0.29 / +0.30 (+0.15) |
| fwd | 4 | +2.38 / -1.17 | -0.09 / -0.42 (-2.48) | -0.09 / -0.75 (-2.47) | +0.11 / -0.29 (-2.27) |
| left | 7 | -1.18 / -0.25 | +0.44 / -2.52 (+1.62) | -0.59 / -1.70 (+0.59) | -0.13 / -1.80 (+1.05) |
| turnR | 4 | +1.58 / +0.88 | -0.16 / -1.04 (-1.75) | -0.62 / -0.40 (-2.21) | -0.01 / -0.46 (-1.59) |

| whole run, per robot sample | [zero] | [P6] | [fit] |
|---|---|---|---|
| all roll | rmse 1.09 · bias +0.03 · r -0.34 (n 77) | rmse 1.12 · bias -0.57 · r +0.25 (n 77) | rmse 0.99 · bias +0.03 · r +0.17 (n 77) |
| all pitch | rmse 1.37 · bias -0.77 · r +0.39 (n 77) | rmse 1.40 · bias -0.82 · r +0.24 (n 77) | rmse 1.29 · bias -0.71 · r +0.37 (n 77) |
| moving roll | rmse 2.12 · bias -0.33 · r -0.63 (n 18) | rmse 1.97 · bias -0.82 · r +0.33 (n 18) | rmse 1.92 · bias -0.43 · r +0.15 (n 18) |
| moving pitch | rmse 1.98 · bias -1.04 · r +0.15 (n 18) | rmse 1.55 · bias -0.68 · r +0.17 (n 18) | rmse 1.71 · bias -0.68 · r +0.12 (n 18) |
| standing roll | rmse 0.43 · bias +0.13 · r +0.20 (n 58) | rmse 0.67 · bias -0.52 · r +0.27 (n 58) | rmse 0.41 · bias +0.16 · r +0.47 (n 58) |
| standing pitch | rmse 1.09 · bias -0.73 · r +0.18 (n 58) | rmse 1.29 · bias -0.93 · r -0.06 (n 58) | rmse 1.08 · bias -0.79 · r +0.35 (n 58) |

falls in the sim: prebag_s5_t94_zero 0, prebag_s5_t94_P6 0, prebag_s5_t94_fit 0

#### replay gap: lm7r_encup_t28w -- robot vs sim, deg, each relative to its own balance stand (robot balance roll +1.25, pitch -0.83; sim balance [zero] -0.30 / -0.55, [P6] +0.72 / -0.25, [fit] +0.42 / -0.29)

| phase | robot n s | robot roll / pitch | sim [zero] roll / pitch (gap roll) | sim [P6] roll / pitch (gap roll) | sim [fit] roll / pitch (gap roll) |
|---|---|---|---|---|---|
| stand | 121 | +0.43 / -1.59 | +0.16 / -0.21 (-0.28) | -0.14 / -0.73 (-0.57) | -0.07 / -0.67 (-0.51) |
| fwd | 11 | +1.03 / -0.05 | -0.16 / -0.68 (-1.19) | +0.13 / -1.12 (-0.90) | -0.17 / -0.89 (-1.21) |
| back | 7 | +0.53 / +0.62 | +0.05 / +0.07 (-0.48) | -1.01 / +0.85 (-1.55) | -0.18 / +0.39 (-0.72) |
| left | 17 | -1.30 / -1.58 | +1.20 / -1.96 (+2.49) | -0.66 / -2.11 (+0.63) | -0.13 / -2.31 (+1.17) |

| whole run, per robot sample | [zero] | [P6] | [fit] |
|---|---|---|---|
| all roll | rmse 1.32 · bias -0.05 · r -0.12 (n 167) | rmse 1.32 · bias -0.51 · r +0.08 (n 167) | rmse 1.14 · bias -0.40 · r +0.39 (n 167) |
| all pitch | rmse 2.03 · bias +1.01 · r +0.17 (n 167) | rmse 1.95 · bias +0.57 · r +0.12 (n 167) | rmse 1.79 · bias +0.58 · r +0.26 (n 167) |
| moving roll | rmse 1.98 · bias +0.65 · r -0.60 (n 40) | rmse 1.33 · bias -0.25 · r +0.34 (n 40) | rmse 1.28 · bias -0.01 · r +0.38 (n 40) |
| moving pitch | rmse 2.10 · bias -0.04 · r +0.38 (n 40) | rmse 2.04 · bias -0.28 · r +0.45 (n 40) | rmse 2.13 · bias -0.36 · r +0.38 (n 40) |
| standing roll | rmse 1.02 · bias -0.27 · r +0.34 (n 127) | rmse 1.32 · bias -0.59 · r -0.11 (n 127) | rmse 1.09 · bias -0.52 · r +0.38 (n 127) |
| standing pitch | rmse 2.00 · bias +1.33 · r +0.10 (n 127) | rmse 1.92 · bias +0.83 · r -0.05 (n 127) | rmse 1.67 · bias +0.88 · r +0.28 (n 127) |

falls in the sim: prebag_lm7r_encup_t28w_zero 0, prebag_lm7r_encup_t28w_P6 0, prebag_lm7r_encup_t28w_fit 0

**HELD-OUT run:**

#### replay gap: s5_t58 -- robot vs sim, deg, each relative to its own balance stand (robot balance roll +0.77, pitch -0.17; sim balance [zero] -0.13 / +1.26, [P6] +0.85 / +0.51, [fit] +0.71 / +0.72)

| phase | robot n s | robot roll / pitch | sim [zero] roll / pitch (gap roll) | sim [P6] roll / pitch (gap roll) | sim [fit] roll / pitch (gap roll) |
|---|---|---|---|---|---|
| stand | 124 | +0.39 / -0.07 | +0.09 / +0.01 (-0.30) | +0.14 / +0.63 (-0.25) | +0.00 / +0.25 (-0.39) |
| fwd | 5 | +2.56 / -1.30 | -0.61 / -1.22 (-3.17) | -0.34 / -1.25 (-2.90) | -0.67 / -1.16 (-3.23) |
| left | 8 | -0.68 / -1.93 | +1.05 / -2.79 (+1.73) | +0.01 / -2.18 (+0.69) | +0.42 / -2.35 (+1.10) |
| turnL | 3 | +0.81 / -1.18 | -0.82 / -1.18 (-1.64) | -1.27 / -0.28 (-2.08) | -1.16 / -0.63 (-1.98) |
| turnR | 2 | +3.88 / -0.67 | +0.31 / -1.68 (-3.57) | -0.54 / -0.78 (-4.42) | -0.08 / -1.08 (-3.96) |

| whole run, per robot sample | [zero] | [P6] | [fit] |
|---|---|---|---|
| all roll | rmse 1.36 · bias -0.41 · r -0.11 (n 150) | rmse 1.37 · bias -0.45 · r -0.13 (n 150) | rmse 1.39 · bias -0.55 · r -0.08 (n 150) |
| all pitch | rmse 1.56 · bias -0.02 · r +0.32 (n 150) | rmse 1.61 · bias +0.56 · r +0.39 (n 150) | rmse 1.60 · bias +0.23 · r +0.27 (n 150) |
| moving roll | rmse 2.35 · bias -0.74 · r -0.43 (n 22) | rmse 2.28 · bias -1.13 · r -0.33 (n 22) | rmse 2.31 · bias -1.06 · r -0.34 (n 22) |
| moving pitch | rmse 1.26 · bias -0.19 · r +0.56 (n 22) | rmse 1.15 · bias +0.21 · r +0.60 (n 22) | rmse 1.21 · bias +0.06 · r +0.54 (n 22) |
| standing roll | rmse 1.10 · bias -0.35 · r +0.28 (n 128) | rmse 1.15 · bias -0.34 · r +0.05 (n 128) | rmse 1.16 · bias -0.46 · r +0.18 (n 128) |
| standing pitch | rmse 1.61 · bias +0.01 · r +0.12 (n 128) | rmse 1.67 · bias +0.63 · r +0.25 (n 128) | rmse 1.66 · bias +0.26 · r +0.03 (n 128) |

falls in the sim: prebag_s5_t58_zero 0, prebag_s5_t58_P6 0, prebag_s5_t58_fit 0

## How flat is the optimum (identifiability), in words
- 2 of 72 candidates lie within 5 % of the best (c070 1.271, c045 1.302), 10 within 10 %. But one jitter sd is 4.2 %: a 5 % band is
  about one sd of the rig's chaos, so these counts measure luck as much as flatness. The honest flatness measure is the surrogate:
  R² 0.52, residual sd 0.085 (close to the jitter sd 0.059), one significant bowl (ankle-pitch c), six flat directions.
- The two best candidates agree on ankle-pitch c (-1 / -2 mrad), hip-roll c (+4 / +3) and hip-pitch d (-13.5 / -15) but differ by
  11 mrad in ankle-pitch d (-26 / -37) and 4-5 mrad in the ankle-roll pair; the top 10 span both signs on every roll parameter.

## Caveats (pre-bag)
1. **1 Hz samples, free driving.** 77-176 robot samples per run, 4-17 s per walking phase, 18-40 moving samples per run; each
   compared with the sim's 1 s mean before it. Short phases (turnR 2 samples on s5_t58) carry little weight and much noise.
2. **The chaos floor.** +-1 mrad on every parameter moves a single run's pitch rmse by up to 0.6 deg (lm7s_enc02 1.43 .. 2.02;
   lm7r_encup_t28w 1.79 .. 2.29, best included). Any argmin over one evaluation per candidate is biased low (winner's curse); the fitted J 1.271 is not the
   J to expect from that vector on a new run.
3. **The baseline subtraction injects noise and hides signal.** The sim's balance stand is 36 LEAN samples of a DRIFTING balance
   policy (lm7s fit: pitch -0.3 -> -1.4 deg over the stand; s5_t94 fit: a +1 deg pitch step mid-stand). Its median moves by up to
   1 deg under the +-1 mrad jitter (lm7s pitch -0.67 .. +0.38, s5_t94 roll +0.23 .. +1.09) and that shift lands on every walking
   sample. The same subtraction removes the absolute balance roll, the one number where zero and the ankle-gap variants separate
   on all 4 runs (verdict 5b) -- usable only once the robot IMU's mounting level is known (a level on the pelvis / torso while the
   balance policy stands).
4. **The box.** P6's d = -0.061 lies outside the +-0.04 box (enqueued anyway); several top candidates sit at d -37 mrad, near the
   edge. The search could not have found a d below -0.04.
5. **Sampler bias.** TPE concentrates where it found good values early (P6), so "the top 10 agree" partly reflects where it looked.
6. **One rig, one plant.** Encoder offsets are the only knob here; mass / CoM, friction, actuator and latency differences are fixed
   at the rig's values and any of their effects is absorbed (or not) by the 7 offsets.

## What the bag fit should change (from this pass)
- Score each candidate as the mean over K tiny jitters (K = 4 halves the chaos sd: $0.059 / \sqrt{4} \approx 0.03$) or fit the
  smooth surrogate and take its optimum, not the argmin.
- Prefer phase means (walk-left / walk-right / forward roll, pitch) and the absolute balance-stand lean (with a levelled IMU) over
  per-sample rmse; the walking-phase roll means are steady under jitter (sd 0.06-0.13 deg on lm7s_enc02, 0.13-0.25 on lm7r_encup_t28w; 0.3-0.4 on the short s5_t94 phases).
- A steadier sim baseline: a longer balance stand, or the balance stand averaged over the jitter set.

## Reproduce / files
- `~/Projects/robot_projects/venvs/optuna/bin/python tools/replay_fit.py fit --study prebag --budget 72` (resumes the sqlite study),
  then `... final --study prebag --jitter 4`, then `python3 tools/replay_fit.py report --study prebag`.
- Kept replay dirs: `logs/replay/prebag_<run>_{zero,P6,fit}` for the 4 runs; the 3 best candidates' fit dirs
  `logs/replay/prebag_c{070,045,060}_<run>`. Study, trials.jsonl (every candidate's params and per-run stats), final.json,
  jitter.json, fit.log, final.log: `logs/replay_fit/prebag/` (gitignored).
