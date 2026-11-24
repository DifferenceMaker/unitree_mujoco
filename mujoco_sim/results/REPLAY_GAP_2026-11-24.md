# Replay gap, first pass (2026-11-24): 4 robot runs replayed closed-loop in the rig (tools/replay_plan.py -> replay_run.sh -> replay_gap.py)

Robot side = the 1 Hz LEAN lines of MovementModule's tab log (free driving, 11-20 / 11-23); sim side = the same policy, the same command timeline, Exam #3's rig (LOCKSTEP_DET, ff on), encoder offsets zero / P6 (ankle pitch L -0.0305 / R +0.0305) / P7 (mirror).

## replay gap: lm7s_enc02 -- robot vs sim, deg, each relative to its own balance stand (robot balance roll +0.90, pitch +0.05; sim balance [zero] -0.44 / +0.10, [P6] +0.32 / -0.19, [P7] -0.91 / -0.30)

| phase | robot n s | robot roll / pitch | sim [zero] roll / pitch (gap roll) | sim [P6] roll / pitch (gap roll) | sim [P7] roll / pitch (gap roll) |
|---|---|---|---|---|---|
| stand | 130 | +0.01 / +0.42 | +0.16 / -0.44 (+0.14) | -0.01 / -0.43 (-0.03) | +0.27 / -0.50 (+0.25) |
| fwd | 6 | +1.34 / -1.93 | -0.43 / -0.58 (-1.77) | -0.15 / -0.65 (-1.49) | -1.06 / -0.02 (-2.40) |
| back | 6 | +0.38 / +0.01 | +0.69 / -1.91 (+0.31) | -0.43 / -0.35 (-0.81) | +1.58 / -0.20 (+1.21) |
| left | 8 | -0.20 / -3.84 | +1.52 / -3.69 (+1.72) | +0.96 / -2.61 (+1.16) | +1.77 / -2.19 (+1.97) |
| turnL | 7 | -1.77 / +0.14 | -0.46 / -1.39 (+1.31) | -0.95 / -0.06 (+0.82) | +0.33 / -0.71 (+2.09) |
| turnR | 8 | +1.39 / -0.02 | +0.64 / -2.11 (-0.75) | -0.30 / -1.41 (-1.68) | +0.68 / -0.92 (-0.71) |

| whole run, per robot sample | [zero] | [P6] | [P7] |
|---|---|---|---|
| all roll | rmse 0.95 · bias +0.14 · r +0.09 (n 176) | rmse 0.91 · bias -0.12 · r +0.18 (n 176) | rmse 1.12 · bias +0.29 · r -0.00 (n 176) |
| all pitch | rmse 1.76 · bias -0.93 · r +0.34 (n 176) | rmse 1.67 · bias -0.70 · r +0.27 (n 176) | rmse 1.81 · bias -0.70 · r +0.15 (n 176) |
| moving roll | rmse 1.72 · bias +0.19 · r +0.04 (n 40) | rmse 1.59 · bias -0.31 · r +0.20 (n 40) | rmse 1.93 · bias +0.41 · r -0.10 (n 40) |
| moving pitch | rmse 2.12 · bias -0.85 · r +0.42 (n 40) | rmse 1.91 · bias -0.10 · r +0.44 (n 40) | rmse 2.05 · bias +0.18 · r +0.29 (n 40) |
| standing roll | rmse 0.55 · bias +0.12 · r +0.14 (n 136) | rmse 0.57 · bias -0.07 · r +0.19 (n 136) | rmse 0.72 · bias +0.26 · r +0.11 (n 136) |
| standing pitch | rmse 1.65 · bias -0.95 · r -0.08 (n 136) | rmse 1.60 · bias -0.88 · r -0.12 (n 136) | rmse 1.74 · bias -0.96 · r +0.01 (n 136) |

falls in the sim: lm7s_enc02_zero 0, lm7s_enc02_P6 0, lm7s_enc02_P7 0

## replay gap: s5_t58 -- robot vs sim, deg, each relative to its own balance stand (robot balance roll +0.77, pitch -0.17; sim balance [zero] -0.13 / +1.26, [P6] +0.85 / +0.51)

| phase | robot n s | robot roll / pitch | sim [zero] roll / pitch (gap roll) | sim [P6] roll / pitch (gap roll) |
|---|---|---|---|---|
| stand | 124 | +0.39 / -0.07 | +0.09 / +0.01 (-0.30) | +0.14 / +0.63 (-0.25) |
| fwd | 5 | +2.56 / -1.30 | -0.61 / -1.22 (-3.17) | -0.34 / -1.25 (-2.90) |
| left | 8 | -0.68 / -1.93 | +1.05 / -2.79 (+1.73) | +0.01 / -2.18 (+0.69) |
| turnL | 3 | +0.81 / -1.18 | -0.82 / -1.18 (-1.64) | -1.27 / -0.28 (-2.08) |
| turnR | 2 | +3.88 / -0.67 | +0.31 / -1.68 (-3.57) | -0.54 / -0.78 (-4.42) |

| whole run, per robot sample | [zero] | [P6] |
|---|---|---|
| all roll | rmse 1.36 · bias -0.41 · r -0.11 (n 150) | rmse 1.37 · bias -0.45 · r -0.13 (n 150) |
| all pitch | rmse 1.56 · bias -0.02 · r +0.32 (n 150) | rmse 1.61 · bias +0.56 · r +0.39 (n 150) |
| moving roll | rmse 2.35 · bias -0.74 · r -0.43 (n 22) | rmse 2.28 · bias -1.13 · r -0.33 (n 22) |
| moving pitch | rmse 1.26 · bias -0.19 · r +0.56 (n 22) | rmse 1.15 · bias +0.21 · r +0.60 (n 22) |
| standing roll | rmse 1.10 · bias -0.35 · r +0.28 (n 128) | rmse 1.15 · bias -0.34 · r +0.05 (n 128) |
| standing pitch | rmse 1.61 · bias +0.01 · r +0.12 (n 128) | rmse 1.67 · bias +0.63 · r +0.25 (n 128) |

falls in the sim: s5_stillness_t58_zero 0, s5_stillness_t58_P6 0

## replay gap: s5_t94 -- robot vs sim, deg, each relative to its own balance stand (robot balance roll +1.07, pitch -0.40; sim balance [zero] -0.16 / +0.45, [P6] +0.84 / +0.15)

| phase | robot n s | robot roll / pitch | sim [zero] roll / pitch (gap roll) | sim [P6] roll / pitch (gap roll) |
|---|---|---|---|---|
| stand | 55 | +0.14 / +1.05 | +0.26 / +0.37 (+0.12) | -0.39 / +0.10 (-0.52) |
| fwd | 4 | +2.38 / -1.17 | -0.09 / -0.42 (-2.48) | -0.09 / -0.75 (-2.47) |
| left | 7 | -1.18 / -0.25 | +0.44 / -2.52 (+1.62) | -0.59 / -1.70 (+0.59) |
| turnR | 4 | +1.58 / +0.88 | -0.16 / -1.04 (-1.75) | -0.62 / -0.40 (-2.21) |

| whole run, per robot sample | [zero] | [P6] |
|---|---|---|
| all roll | rmse 1.09 · bias +0.03 · r -0.34 (n 77) | rmse 1.12 · bias -0.57 · r +0.25 (n 77) |
| all pitch | rmse 1.37 · bias -0.77 · r +0.39 (n 77) | rmse 1.40 · bias -0.82 · r +0.24 (n 77) |
| moving roll | rmse 2.12 · bias -0.33 · r -0.63 (n 18) | rmse 1.97 · bias -0.82 · r +0.33 (n 18) |
| moving pitch | rmse 1.98 · bias -1.04 · r +0.15 (n 18) | rmse 1.55 · bias -0.68 · r +0.17 (n 18) |
| standing roll | rmse 0.43 · bias +0.13 · r +0.20 (n 58) | rmse 0.67 · bias -0.52 · r +0.27 (n 58) |
| standing pitch | rmse 1.09 · bias -0.73 · r +0.18 (n 58) | rmse 1.29 · bias -0.93 · r -0.06 (n 58) |

falls in the sim: s5_stillness_t94_zero 0, s5_stillness_t94_P6 0

## replay gap: lm7r_encup_t28w -- robot vs sim, deg, each relative to its own balance stand (robot balance roll +1.25, pitch -0.83; sim balance [zero] -0.30 / -0.55, [P6] +0.72 / -0.25)

| phase | robot n s | robot roll / pitch | sim [zero] roll / pitch (gap roll) | sim [P6] roll / pitch (gap roll) |
|---|---|---|---|---|
| stand | 121 | +0.43 / -1.59 | +0.16 / -0.21 (-0.28) | -0.14 / -0.73 (-0.57) |
| fwd | 11 | +1.03 / -0.05 | -0.16 / -0.68 (-1.19) | +0.13 / -1.12 (-0.90) |
| back | 7 | +0.53 / +0.62 | +0.05 / +0.07 (-0.48) | -1.01 / +0.85 (-1.55) |
| left | 17 | -1.30 / -1.58 | +1.20 / -1.96 (+2.49) | -0.66 / -2.11 (+0.63) |

| whole run, per robot sample | [zero] | [P6] |
|---|---|---|
| all roll | rmse 1.32 · bias -0.05 · r -0.12 (n 167) | rmse 1.32 · bias -0.51 · r +0.08 (n 167) |
| all pitch | rmse 2.03 · bias +1.01 · r +0.17 (n 167) | rmse 1.95 · bias +0.57 · r +0.12 (n 167) |
| moving roll | rmse 1.98 · bias +0.65 · r -0.60 (n 40) | rmse 1.33 · bias -0.25 · r +0.34 (n 40) |
| moving pitch | rmse 2.10 · bias -0.04 · r +0.38 (n 40) | rmse 2.04 · bias -0.28 · r +0.45 (n 40) |
| standing roll | rmse 1.02 · bias -0.27 · r +0.34 (n 127) | rmse 1.32 · bias -0.59 · r -0.11 (n 127) |
| standing pitch | rmse 2.00 · bias +1.33 · r +0.10 (n 127) | rmse 1.92 · bias +0.83 · r -0.05 (n 127) |

falls in the sim: lm7r_encup_t28w_zero 0, lm7r_encup_t28w_P6 0

## Read (4 runs; 1 Hz robot samples, 4-17 s per walking phase: coarse)
1. Walking roll, per-sample rmse zero -> P6: 1.72 -> 1.59, 2.35 -> 2.28, 2.12 -> 1.97, 1.98 -> 1.33 (P6 closer in 4 of 4; P7 worse, 1.93).
   Pearson r of the walking roll: zero +0.04 / -0.43 / -0.63 / -0.60 (the sim moves AGAINST the robot in 3 of 4), P6 +0.20 / -0.33 / +0.33 / +0.34.
2. Walking LEFT: the robot rolls left (-0.2 .. -1.3), the perfect-encoder sim rolls right (+0.4 .. +1.5): gap +1.6 .. +2.5; under P6 +0.6 .. +1.2.
3. Walking FORWARD: the robot rolls right +1.0 .. +2.6; the sim -0.6 .. +0.1 under zero AND P6 (gap -0.9 .. -3.2): the ankle gap does not
   explain the forward-walk right roll.
4. The balance stand before the switch: robot roll +0.77 .. +1.25; sim -0.13 .. -0.44 with perfect encoders, +0.32 .. +0.85 under P6. The
   robot's "+1 deg = the IMU's level" may be a REAL lean of the balance policy on the ankle gap; the tables subtract it on both sides, which
   hides exactly this. Needs a robot check (a level on the pelvis / torso while the balance policy stands).
