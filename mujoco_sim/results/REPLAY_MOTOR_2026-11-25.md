# Does a robot-like MOTOR model make the closed-loop sim walk like the robot? 8 robot runs x plant variants (2026-11-25)

## Pre-registered verdict (written 2026-11-25 01:40 EET, BEFORE any sim number of this check existed)

**Why.** results/ACTUATOR_ID_2026-11-24.md: the robot's leg motors give full torque, but the loop from the state the policy saw to the
torque is about 12 ms (rig: 4 ms), and the legs resist motion more than the model's (open loop: Coulomb friction of about 6 Nm on the
hips closes 22-24 % of the roll divergence). results/OPENLOOP_WALK_2026-11-24.md: with the robot's joints forced, the sim's body leans
into a sideways step like the robot's, so the walking gap is on the motor / control side. This check puts the measured delay and
friction into the CLOSED-LOOP rig and replays the 8 robot runs (the same runs, plans and metrics as results/REPLAY_FITTED_2026-11-24.md).

**Plant variants** (encoders perfect in all of them, so the effect is the motor model's alone; tools/replay_run.sh --scene / --delay,
tools/plant_variant.py). The rig's own plant is `base` = last night's `fit_<run>_zero` replays (frictionloss 0.2 Nm, damping 1 Nm s/rad,
wire delay 2 frames = 4 ms).

| variant | wire delay | joint Coulomb friction (Nm) | joint damping (Nm s/rad) | role |
|---|---|---|---|---|
| d6 | 6 frames = 12 ms | model (0.2) | model (1) | MAIN |
| fr | 2 frames = 4 ms | hips 6, knees 3, ankles 1.5 | model | MAIN |
| frd6 | 12 ms | hips 6, knees 3, ankles 1.5 | model | MAIN |
| d4 | 8 ms | model | model | information |
| d8 | 16 ms | model | model | information (12 ms + the 5-6 ms the hips' reported angle runs behind) |
| vis | 4 ms | model | swing-identified: hip roll L 3.9 / R 7.5, hip pitch L 2.7 / R 1.6 | information |
| frd6vis | 12 ms | hips 6, knees 3, ankles 1.5 | as vis | information |
| fr10d6 | 12 ms | hips 10, knees 6, ankles 2 | model | information |
| hr8d6 | 12 ms | hip roll 8 only | model | information |
| nocap | 4 ms | model | model | information: the Bridge's TAU CAP off (fraction 10), for the cap decision |

**PASS** if one MAIN variant V meets ALL of:
- **(a) walking roll:** replay_gap's moving-roll rmse (the robot's 1 Hz LEAN samples vs the sim's 1 s mean) is lower under V than under
  `base` on more than half of the runs that completed under both (8 planned -> at least 5).
- **(b) the 11-24 ranking under V**, exactly as registered on 11-24: b1 right-vy roll of enc02_cover above enc02_uni's and t58w_surg's;
  b2 right-vy roll of t58w_surg <= enc02_uni's; b3 right-turn rightward drift of t58w_surg <= enc02_uni's.
- **(c) the lean into the step, NEW:** $\frac{1}{2}(\bar\phi_{right} - \bar\phi_{left}) > 0$ on all three 11-24 runs that have both
  sideways directions (uni 114159, cover 160401, surg 161335). Robot: +0.72 / +1.38 / +1.64 deg. Every encoder variant of 11-24:
  -0.70 .. +0.53. Worked (uni, base): $\frac{1}{2}(-0.40 - 0.21) = -0.30$ deg.

**FAIL** otherwise. A variant under which the sim falls on two or more runs MORE than under `base` is disqualified whatever its numbers.
Partial passes are reported as partial. Three MAIN variants are tried, so one passing by luck is more likely than for one test.
Also reported, not in the verdict: the right-turn rightward drift itself (robot 0.092 uni / 0.047 surg m/s; no sim drifted right on
11-24), the standing rmse, and the TAU CAP binding totals of the sim under each variant against the robot's (ACTUATOR_ID table 3).

**The robot reference** (unchanged from 11-24): right-vy roll cover +2.43 > uni +1.40 > surg +0.74 deg; right-turn rightward drift
uni 0.092 > surg 0.047 m/s; lean into the step +0.72 / +1.38 / +1.64 deg.

(Clock note: the header's 01:40 is a typo; this pre-registration was committed at 01:00 EET as 02df059, before the first variant replay.)

## Verdict: FAIL (no MAIN variant passes)

- **d6 (the delay alone): worse.** Moving roll improves on 1 of 8 runs, the lean into the step stays negative. d4 / d5 / d8 say the same
  (d5 = 12 ms stamp to stamp, the like-for-like match to the robot per results/DELAY_PATH_2026-11-25.md, which also corrects the rig's
  own loop from 4 to 6 ms). **The robot's longer loop is not what makes it lean.** No policy fell with up to 16 ms.
- **fr (constant joint friction): the right direction, a third of the size.** Moving roll improves on 7 of 8 runs; the lean flips sign on
  2 of 3 runs (+0.35 / +0.23 / -0.04 against the robot's +0.71 / +1.38 / +1.64).
- **frd6:** 6 of 7, lean about zero; s5_stillness_t58 fell backwards at the rig's start-up engage (the walk policy engaging from the band,
  not a walking fall; the robot engages it from the balance policy).

## Post hoc (registered in logs/replay/motor/extra_variants.sh before each batch; information, not a verdict)

Variants: fr10 / fr15 / hr8 / hr15 = more constant friction (all leg joints / hip roll only), no extra delay. g20 / g30 / gL20 =
friction that GROWS WITH THE LOAD, $\tau_{link} = \tau - \mu |\tau| \tanh(\dot q / 0.05)$ with $\mu$ = 0.2 / 0.3 on the hips
(gL20: all leg joints), in a COPY of the sim (tools/r2s_sim_build.sh). flexL / flexR / flexLR = roll the encoders do not see, growing
with the load, reported $q$ = true $q + k\tau$ with $k$ = 0.00145 rad/Nm on the left / right / both hip rolls (flexLh: half).
Worked: 70 Nm of stance abduction torque -> 0.10 rad = 5.8 deg between the encoder and the link; $\mu$ 0.2 at 80 Nm -> 16 Nm lost.

### Verdict table

| variant | (a) moving roll below base | falls (base) | b1 cover worst | b2 surg <= uni | b3 turnR surg <= uni | (c) lean into step uni / cover / surg1 | PASS | median moving-roll rmse |
|---|---|---|---|---|---|---|---|---|
| robot | — | — | yes | yes | yes | +0.71 / +1.38 / +1.64 | — | — |
| base | (baseline) | 0 (0) | yes | no | no | -0.31 / -0.30 / -0.29 | — | 1.83 |
| **d6** | 1 / 8 | 0 (0) | no | yes | no | -0.10 / -0.49 / -0.12 | no | 2.01 |
| **fr** | 7 / 8 | 0 (0) | no | yes | no | +0.35 / +0.23 / -0.04 | no | 1.74 |
| **frd6** | 6 / 7 | 0 (0) | no | no | no | +0.19 / +0.02 / -0.03 | no | 1.77 |
| d4 | 2 / 8 | 0 (0) | yes | yes | no | -0.20 / +0.10 / -0.56 | no | 2.05 |
| d5 | 5 / 8 | 0 (0) | yes | yes | yes | -0.35 / -0.31 / -0.34 | no | 1.90 |
| d8 | 3 / 8 | 0 (0) | no | yes | yes | -0.05 / -0.48 / -0.64 | no | 2.01 |
| vis | 7 / 8 | 0 (0) | yes | yes | yes | +0.16 / +0.18 / -0.09 | no | 1.75 |
| frd6vis | 6 / 8 | 0 (0) | no | no | no | +0.31 / +0.16 / +0.17 | no | 1.72 |
| fr10 | 6 / 8 | 1 (0) | no | yes | no | +0.58 / +0.55 / +0.38 | no | 1.62 |
| fr15 | 7 / 7 | 0 (0) | no | no | no | — / +1.12 / +0.79 | no | 1.49 |
| fr10d5 | 7 / 8 | 0 (0) | no | yes | no | +0.96 / +0.34 / +0.37 | no | 1.50 |
| fr10d6 | 7 / 8 | 1 (0) | yes | no | yes | +0.54 / +0.79 / +0.42 | no | 1.64 |
| hr8 | 8 / 8 | 0 (0) | yes | yes | no | +0.48 / +0.63 / +0.39 | no | 1.50 |
| hr15 | 7 / 8 | 0 (0) | yes | no | no | +0.67 / +1.28 / +0.71 | no | 1.56 |
| hr8d6 | 8 / 8 | 0 (0) | yes | no | yes | +0.11 / +0.30 / +0.06 | no | 1.57 |
| nocap | 6 / 8 | 0 (0) | yes | yes | no | -0.07 / +0.07 / -0.39 | no | 1.80 |
| g20 | 8 / 8 | 0 (0) | yes | yes | no | +0.69 / +0.96 / +0.37 | no | 1.55 |
| g30 | 7 / 8 | 0 (0) | yes | yes | no | +1.15 / +1.61 / +0.68 | no | 1.65 |
| gL20 | 5 / 8 | 0 (0) | no | yes | yes | +1.16 / +1.42 / +0.31 | no | 1.71 |
| g20fr3 | 8 / 8 | 0 (0) | yes | yes | no | +0.76 / +0.86 / +0.51 | no | 1.48 |
| flexL | 8 / 8 | 0 (0) | no | yes | yes | +0.90 / +0.83 / +0.45 | no | 1.60 |
| flexLh | 6 / 8 | 0 (0) | no | yes | yes | +0.43 / +0.37 / +0.02 | no | 1.54 |
| flexR | 7 / 8 | 0 (0) | yes | no | yes | +0.60 / +0.51 / +0.69 | no | 1.55 |
| flexLR | 8 / 8 | 0 (0) | no | yes | yes | +1.74 / +1.22 / +1.48 | no | 1.50 |
| flexLg20 | 6 / 8 | 1 (0) | no | yes | yes | +1.77 / +1.13 / +1.00 | no | 1.54 |

### right-vy roll (deg; first block of the run)

| run | robot | base | d6 | fr | frd6 | d4 | d5 | d8 | vis | frd6vis | fr10 | fr15 | fr10d5 | fr10d6 | hr8 | hr15 | hr8d6 | nocap | g20 | g30 | gL20 | g20fr3 | flexL | flexLh | flexR | flexLR | flexLg20 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1124_uni | +1.40 | -0.40 | +0.26 | +0.63 | +0.20 | +0.13 | -0.28 | +0.50 | +0.48 | +0.10 | +0.75 | — | +1.54 | +0.52 | +0.81 | +0.39 | -0.24 | +0.26 | +0.77 | +1.20 | +1.49 | +0.73 | +1.62 | +0.50 | -0.14 | +1.86 | +1.91 |
| 1124_cover | +2.43 | +0.34 | -0.49 | -0.12 | +0.07 | +0.77 | -0.06 | -0.35 | +0.78 | -0.11 | +0.26 | +1.35 | -0.15 | +0.87 | +0.92 | +1.31 | +0.38 | +0.48 | +0.97 | +1.41 | +0.21 | +1.00 | +1.21 | +0.41 | +0.74 | +1.01 | +0.64 |
| 1124_surg1 | +0.74 | -0.08 | +0.01 | +0.11 | +0.22 | -0.53 | -0.55 | -0.77 | -0.03 | +0.67 | -0.33 | +0.44 | +0.01 | +0.59 | +0.33 | +0.61 | +0.03 | -0.67 | +0.26 | +1.18 | -0.08 | +0.46 | +0.90 | +0.46 | +0.31 | +1.68 | +1.56 |

### right-turn rightward drift (m/s; first block of the run)

| run | robot | base | d6 | fr | frd6 | d4 | d5 | d8 | vis | frd6vis | fr10 | fr15 | fr10d5 | fr10d6 | hr8 | hr15 | hr8d6 | nocap | g20 | g30 | gL20 | g20fr3 | flexL | flexLh | flexR | flexLR | flexLg20 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1124_uni | +0.092 | -0.003 | +0.000 | +0.004 | +0.015 | -0.003 | -0.006 | +0.004 | -0.001 | +0.013 | +0.020 | — | +0.023 | +0.026 | -0.003 | -0.005 | +0.000 | -0.009 | -0.013 | -0.017 | +0.011 | -0.007 | -0.023 | -0.021 | +0.050 | +0.013 | -0.032 |
| 1124_surg2 | +0.047 | +0.000 | +0.001 | +0.026 | +0.017 | +0.004 | -0.019 | -0.008 | -0.005 | +0.028 | +0.027 | +0.031 | +0.031 | +0.026 | -0.001 | +0.002 | -0.007 | -0.007 | -0.002 | +0.001 | -0.011 | +0.014 | -0.066 | -0.025 | +0.033 | -0.033 | -0.073 |
| 1123_enc02 | +0.104 | +0.029 | +0.028 | +0.014 | +0.023 | +0.037 | +0.031 | +0.031 | +0.023 | +0.021 | +0.021 | +0.033 | +0.027 | +0.026 | +0.022 | +0.014 | +0.024 | +0.021 | +0.011 | +0.001 | +0.017 | +0.006 | -0.003 | +0.020 | +0.079 | +0.041 | -0.022 |
| 1123_t58 | +0.172 | +0.020 | +0.020 | +0.022 | — | +0.023 | +0.022 | +0.015 | +0.016 | +0.035 | +0.035 | +0.102 | +0.054 | +0.043 | +0.016 | +0.013 | +0.025 | +0.020 | +0.017 | +0.011 | +0.012 | +0.008 | -0.002 | +0.005 | +0.067 | +0.049 | -0.030 |
| 1123_t94 | +0.112 | -0.008 | -0.005 | +0.018 | +0.021 | -0.011 | -0.000 | -0.001 | -0.004 | +0.018 | +0.037 | +0.037 | +0.032 | +0.034 | -0.002 | -0.002 | +0.010 | -0.006 | -0.012 | -0.010 | +0.000 | -0.000 | -0.071 | -0.037 | +0.071 | +0.012 | — |

### left-turn rightward drift (m/s; first block of the run)

| run | robot | base | d6 | fr | frd6 | d4 | d5 | d8 | vis | frd6vis | fr10 | fr15 | fr10d5 | fr10d6 | hr8 | hr15 | hr8d6 | nocap | g20 | g30 | gL20 | g20fr3 | flexL | flexLh | flexR | flexLR | flexLg20 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1124_uni | +0.062 | -0.020 | -0.010 | -0.028 | -0.020 | -0.015 | -0.020 | -0.010 | -0.020 | -0.020 | -0.030 | — | -0.034 | -0.030 | -0.006 | +0.000 | -0.008 | -0.017 | +0.003 | +0.009 | -0.008 | -0.000 | -0.081 | -0.047 | +0.029 | -0.028 | -0.068 |
| 1124_surg2 | +0.066 | -0.014 | -0.001 | -0.021 | -0.019 | -0.015 | -0.018 | -0.016 | -0.007 | -0.021 | -0.028 | -0.048 | -0.031 | -0.030 | -0.002 | +0.005 | -0.004 | -0.011 | +0.002 | +0.009 | +0.019 | -0.003 | -0.068 | -0.044 | +0.025 | -0.039 | -0.051 |
| 1123_enc02 | +0.024 | -0.018 | -0.011 | -0.006 | -0.010 | -0.011 | -0.011 | -0.018 | -0.010 | -0.009 | -0.018 | -0.040 | -0.028 | -0.029 | +0.001 | +0.007 | +0.000 | -0.012 | +0.004 | +0.009 | +0.002 | +0.000 | -0.085 | -0.046 | +0.035 | -0.027 | -0.082 |
| 1123_t58 | +0.087 | -0.015 | -0.013 | -0.017 | — | -0.015 | -0.010 | -0.020 | -0.006 | -0.023 | -0.048 | -0.030 | -0.024 | -0.024 | -0.003 | -0.003 | -0.011 | -0.016 | -0.005 | -0.001 | -0.003 | +0.004 | -0.073 | -0.042 | +0.038 | +0.003 | -0.062 |


**What it says**
1. **The lean into a sideways step comes with anything that weakens the stance hip's sideways support under load.** Load-dependent hip
   friction reproduces it in size: g20 +0.69 / +0.96 / +0.37, g30 +1.15 / +1.61 / +0.68 (robot +0.71 / +1.38 / +1.64), moving roll
   better on 8 / 8 and 7 / 8 runs, no falls, ranking b1 and b2 right. So does unseen hip-roll flex on both hips (flexLR +1.74 / +1.22 /
   +1.48, 8 / 8). Constant friction needs 10-15 Nm for the same effect, which the swing identification rules out (<= 2 Nm in swing):
   the loss has to grow with the load.
2. **The rightward drift while turning needs a LEFT-RIGHT ASYMMETRY.** Every symmetric variant stays within +-0.03 m/s. flexR (the
   right hip roll alone) is the first sim that drifts right in BOTH turn directions: right turns +0.03 .. +0.08 m/s (robot +0.05 ..
   +0.17), left turns +0.03 .. +0.04 (robot +0.02 .. +0.09), about half the robot's size. flexL drifts LEFT by the same amount.
3. **Not resolved: which leg.** tools/stance_compliance.py on the robot bags: the robot's LEFT stance foot reads +0.083 deg of roll per
   Nm of left hip-roll torque off flat (7 of 8 runs, about +5 deg at 70 Nm), the right stance foot shows no such slope. No sim variant
   really rides a foot edge (true stance-foot roll within about 2 deg in all of them, tools/replay_foot_edge.py). So the robot's
   kinematics point at the left leg and its drift at the right hip. One of the two readings is wrong, or two things are going on;
   a hands-on check of the legs' sideways play decides it.
4. **The cap.** nocap (the Bridge's TAU CAP off) changes little in the sim: 6 of 8 on moving roll, no falls, the lean unchanged.

Tables: logs/replay/motor/tables_all.md (all variants, all metrics), stance_compliance.md, foot_edge.md (local, logs/ is not tracked).

## Post hoc 4: both partial explanations together (the best current guess of a robot-like plant)

| variant | moving roll below base | falls | lean into step uni / cover / surg1 (robot +0.71 / +1.38 / +1.64) | right-turn rightward drift m/s (robot +0.05 .. +0.17) | left-turn rightward drift (robot +0.02 .. +0.09) | median moving-roll rmse (base 1.83) |
|---|---|---|---|---|---|---|
| g20flexR: hip gear loss 0.2 + right hip-roll flex 0.00145 rad/Nm | 7 / 8 | 0 | +1.70 / +1.33 / +0.91 | +0.05 .. +0.07 | +0.02 .. +0.03 | 1.43 |
| g20flexRFap: the same + the fitted pitch-chain offset (F_ap) | 7 / 8 | 0 | +1.07 / +1.17 / +0.24 | +0.05 .. +0.25 | +0.01 .. +0.09 | 1.72 |
| g20flexR2: the flex doubled | 0 / 4 | 5 runs fall, 3 never start | — | — | — | 3.79 |

g20flexR is the first sim that shows all three of the robot's habits at once (leans into a sideways step, drifts right in both turn
directions, lower walking-roll error) without falling. It still does not rank the three 11-24 policies like the robot (b1, b3 fail),
and it was tuned after seeing the earlier variants: a lead to test on new robot runs, not a validated model.

## The post hoc variant table (logs/replay/motor/extra_variants.sh, as sourced by tools/replay_motor_runs.sh)

```bash
# POST HOC (2026-11-25 01:50, after the registered variants were scored): the friction dose without the delay, and the delay that
# matches the robot stamp-to-stamp (DELAY_PATH_2026-11-25.md: the rig's loop is 6 ms at FIFO 2, the robot's 11.3 ms -> FIFO 5)
VAR[d5]="5|-|-|zero"
VAR[fr10]="2|--fric hips=10,knee=6,ankles=2|-|zero"
VAR[fr15]="2|--fric hips=15,knee=8,ankles=2|-|zero"
VAR[hr8]="2|--fric hip_roll=8|-|zero"
VAR[hr15]="2|--fric hip_roll=15|-|zero"
VAR[fr10d5]="5|--fric hips=10,knee=6,ankles=2|-|zero"
# POST HOC 2 (02:00): friction that grows with the load (gear loss, the sim COPY of tools/r2s_sim_build.sh), fractions hips,knees,ankles
VAR[g20]="2|-|-|zero|0.2,0,0"
VAR[g30]="2|-|-|zero|0.3,0,0"
VAR[gL20]="2|-|-|zero|0.2,0.2,0.2"
VAR[g20fr3]="2|--fric hips=3,knee=3|-|zero|0.2,0,0"
# POST HOC 3 (02:15): roll on the LEFT leg that the encoders do not see, growing with the load (tools/stance_compliance.py: the
# robot's left stance foot reads +0.083 deg per Nm of left hip-roll torque off flat on 7 of 8 runs, the right one does not).
# k 0.00145 rad/Nm = 0.083 deg/Nm on the left hip roll (motor index 2); LR = the same on both hips (the symmetric control)
VAR[flexL]="2|-|-|zero|-|2:0.00145"
VAR[flexLh]="2|-|-|zero|-|2:0.0007"
VAR[flexLR]="2|-|-|zero|-|2:0.00145,8:0.00145"
VAR[flexLg20]="2|-|-|zero|0.2,0,0|2:0.00145"
VAR[flexR]="2|-|-|zero|-|8:0.00145"
# POST HOC 4 (02:35): the two partial explanations together = the best current guess of a robot-like plant; with and without the
# fitted pitch-chain encoder offset (F_ap of REPLAY_FITTED_2026-11-24)
VAR[g20flexR]="2|-|-|zero|0.2,0,0|8:0.00145"
VAR[g20flexRFap]="2|-|-|0.00000 0.00000 0.00000 0.00000 -0.06750 0.00000 0.00000 0.00000 0.00000 0.00000 0.03750 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000 0.00000|0.2,0,0|8:0.00145"
VAR[g20flexR2]="2|-|-|zero|0.2,0,0|8:0.0029"
```
