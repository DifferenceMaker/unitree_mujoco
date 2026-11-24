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
