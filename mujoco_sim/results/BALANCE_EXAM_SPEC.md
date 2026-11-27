# Balance exam, version 1 (design 2026-11-26)

The exam of the BALANCE policy (the policy that stands while the arms work). Operator's aim: "i want the torso to be PERFECTLY
still while the arms move and reach for something at any type of movement ... Perfectly still is 10/10 ... I want to be really
brutal because i want the manipulation to be rock solid." Same layout as the walk exam (results/EXAM2_SPEC.md): tests are
instruments, the score is by quality, constraints are pass / fail, everything runs on the lock-step rig and is deterministic.

Status (2026-11-27): the offline half (tools/balance_exam_targets.py, tools/balance_exam_score.py,
results/balance_exam_targets_v1.json) and the rig side of the manipulation blocks B0, B1, B1w, B3, B6 are built: the commander's
`reach` plan line (Aspired worktree Aspired_Robot_Project-balexam, branch MM_rig_balexam; the walk exam's worktree is untouched)
and the driver tools/balance_exam.sh. NOT built: B2 (payload in the hands), B4 (pushes while reaching), B5 (handover into the
exam's score), B7, and the 100-point total. No study runs on this exam until the operator says so.

## 1. The stillness metric

The arm solver resolves a hand target in the torso frame and assumes the torso stays put. The metric is the distance the body
carries the commanded hand point away:

    d(t) = | T(t) h(t) - T(t0) h(t) |,   d_motion = max over both hands, over the motion and its hold   (mm)
    score = 10 * clip(1 - (d - 2) / 18, 0, 1)        10 / 10 up to 2 mm, 0 / 10 from 20 mm

T = the torso's pose in the world (base position, base attitude x torso yaw joint), h = the COMMANDED wrist point in the torso
frame (FK of the commanded arm joints), t0 = the frame the motion starts on. Lean, yaw and sliding all count with their own lever
arm. Arm sag (measured wrist against commanded wrist) is recorded separately; it belongs to the arm controller.

Worked numbers (tools/balance_exam_score.py --selftest): the 2026-09-10 hardware lean of p13e_calm, 1.03 deg backward about the
ankles with the hands at shoulder height, 1.39 m x sin(1.03 deg) = 25.0 mm -> 0 / 10. One degree of torso yaw with a hand 0.5 m
ahead = 8.7 mm -> 6.3 / 10.

Physics check (scene_comx06_grip.xml): arms + hands are 12.41 kg of 76.48 kg; both arms straight forward move the whole-body
centre of mass 1.87 cm forward = about 14 Nm across the two ankles. Standing still under arm motion is cheap; a policy that moves
chose to.

Per motion also: settle time (end of the arm motion until the body-caused hand speed stays under 5 mm/s over 0.2 s), and what the
worst frame was made of (base shift mm, tilt change deg, yaw change deg).

## 2. The arm motions (results/balance_exam_targets_v1.json)

Resolved once by tools/balance_exam_targets.py and stored as joint targets: the rig only plays the file ("random to the test but
not to us"). Hand point = the wrist_yaw_link origin (the training command's end effector), torso frame, damped least-squares IK on
h1_2_comx06_armature_hand790.xml. A motion is a straight line in joint space at a joint-speed cap: slow 0.4, normal 0.8,
fast 1.2 rad/s (1.2 = the training command's max_joint_speed). Every pose and path is checked for 3 cm clearance (arm against
body, legs, the other arm) and a keep-out column for the un-modelled hand; a blocked straight line is routed through one via pose.

| Block | Motions | Sim time | Content |
|---|---|---|---|
| B1 reach grid | 64 | 272 s | 8 left-only, 8 right-only, 8 both-arm and 8 asymmetric poses (front low / mid / high / far, across the centre, side, overhead, behind), each out (hold 3 s) and back to rest (hold 1.5 s); speeds cycle slow / normal / fast |
| B1w wild swings | 48 | 125 s | 6 pairs of extremes (overhead <-> behind, far front <-> behind, high <-> low, windmill left / right, side <-> centre crossing, side-high <-> front-low), 3 cycles each at the fast cap, 1 s at each end |
| B3 sequence | 31 | 120 s | 30 seeded targets inside the trained hand box (seed 20261126), back to back with no return to rest, each arm at rest with probability 0.25, random speed class, hold 1.5 s |
| B6 endurance | 20 | 113 s | B3's targets again, all at the slow cap, back to back, then home |

10 B1 motions and 20 B1w motions end outside the hand box the trunk trains on (behind the body, far to the side): flagged per
motion (`in_trained_box`), scored like the rest.

## 3. Tests

| Test | What runs | Read |
|---|---|---|
| B0 quiet stand | 60 s, arms at rest | drift, sway, foot lifts (steps), stance width / stagger, knee jitter, torso bounce (the walk exam's stand metrics) |
| B1 reach grid + B1w wild swings | section 2 | d and score per motion, settle time, foot lifts, arm hits, arm sag |
| B2 payload | 8 B1 poses (the target file's `payload_items`) with 0.5 and 1.0 kg in the hands, static mass | the same |
| B3 sequence | section 2 | worst d, mean score, foot lifts |
| B4 pushes | the walk exam's 48 pushes (0.5 / 1.0 / 1.5 m/s x 8 directions) standing, + 8 pushes at 1.0 m/s during a held both-arm far reach | held, steps needed, distance travelled, energy, torso lean while recovering, arm hits |
| B5 handover | walk -> balance after forward, sideways, turning and combined commands, and balance -> walk | steps after the switch (main), time to quiet, final stance |
| B6 endurance | 120 s of slow continuous manipulation (B3 at the slow cap, looped) | creep of the base, yaw drift, foot wander, d against the block's first frame |
| B7 robot-like sim | B1 in a fitted plant and under encoder offsets | d; RECORDED ONLY until a plant fit on balance bags exists |

### The rig side (tools/balance_exam.sh)

    bash tools/balance_exam.sh <balance policy> [--blocks "B0 B1 B1w B3"] [--instance 60] [--tag NAME]

One lock-step rig, deterministic (LOCKSTEP_DET, the plan queued at start-up). Plan line `reach X Y YAW BLOCK`: the commander
switches to the balance policy, resets to the standing snapshot, stands 4 s with the arms at rest, then plays the block: motion i
starts at t_run + sum of the earlier (move_s + hold_s), and every 20 ms step sends one zero velocity command and one 14-joint arm
target = `balance_exam_score.commanded_q(item, previous target, t - start)` -- the same function the scorer evaluates, so the
commanded hand point is identical on both sides. Recorded per step (logs/balance_exam/<tag>/reach_<block>.json): sim time, base
position and attitude, torso yaw joint, commanded and measured arm joints, foot loads and heights, arm-contact peak and the sim's
seconds-above-20 N counter, cumulative mechanical energy, the wrists; + the walk exam's stand metrics of the whole block (drift,
sway, stance, lifts, arm hits). The scorer adds per motion: foot lifts, arm hits, arm sag (measured against commanded wrist).
B0 is scored as the same hand-point distance with the arms at rest: over the whole 60 s against its first frame, and the worst
5 s window against that window's own first frame. A fall ends the block; the motions after it score 0.

## 4. Score (100) and constraints

| Quality | Points | From |
|---|---|---|
| Stillness under manipulation | 35 | mean motion score of B1 (15), B1w (8), B3 (7), B2 (5), each x points / 10 |
| Pushes | 15 | B4 |
| Handover | 10 | B5 |
| Stand quality | 10 | B0 |
| Endurance | 10 | B6 |
| Survival | 10 | falls anywhere |
| Energy | 5 | mechanical energy in B1 / B6 |
| Torque | 5 | share of the torque limit used (10 s I^2 t average, the Bridge load guard's quantity) |

Hard constraints: no fall in any test; no foot lift-off during manipulation without a push (B1, B1w, B2, B3, B6); the arms never
hit (0 arm contacts above 20 N in the whole exam); no step later than 10 s after a handover. No separate lean limit (the stillness
score is already 0 from 20 mm). No desk in version 1.

## 5. Open (operator)

- The split inside the 35 points, and energy 5 / torque 5 as two rows (the operator said "make torque 5, manipulation 35").
- Wild swings at the trained cap (1.2 rad/s) or faster; anything faster needs the training command's cap raised first.
- Motions outside the trained hand box: scored (now) or recorded only.
- B2's load appearing and being released mid-reach (needs a sim-side force event; version 1 uses static mass).
- The hand point: the wrist (now) or a grasp point further out along the hand.
- B7 needs a real2sim fit on balance bags.

## 6. First rig results (2026-11-27, logs/balance_exam/v1a_* stock rig, v1aH_* fitted plant H at cap 1.0)

Four balance policies, blocks B0 B1 B1w B3 B6, one rig each, no dropped lock-step frame. d in mm.

| policy | rig | B0: hand point after 60 s / worst 5 s | B0 steps > 1.5 cm | B1 median / p90 | B1w median / p90 | B3 median / p90 | B6 median / p90 | arm hits B1 / B1w |
|---|---|---|---|---|---|---|---|---|
| p13e_calm | stock | 344 / 118 | 0 | 77 / 191 | 159 / 438 | 97 / 273 | 81 / 442 | 8 / 14 |
| p14h_stancewide | stock | 188 / 53 | 0 | 46 / 67 | 89 / 148 | 70 / 104 | 60 / 161 | 8 / 14 |
| p16c_sw | stock | 155 / 37 | 0 | 50 / 85 | 87 / 179 | 54 / 100 | 56 / 106 | 9 / 15 |
| p16c_sw_enc01 | stock | 395 / 127 | 2 | 55 / 97 | 83 / 105 | 85 / 110 | 74 / 124 | 8 / 15 |
| p13e_calm | H | 71 / 26 | 0 | 50 / 241 | 165 / 449 | 117 / 322 | 249 / 504 | 8 / 14 |
| p14h_stancewide | H | 934 / 232 | 8 | 101 / 187 | 119 / 238 | 114 / 156 | 106 / 202 | 9 / 14 |
| p16c_sw | H | 149 / 104 | 4 | 82 / 120 | 119 / 189 | 89 / 161 | 76 / 178 | 8 / 16 |
| p16c_sw_enc01 | H | 212 / 74 | 0 | 48 / 76 | 89 / 148 | 54 / 148 | 73 / 144 | 9 / 14 |

Every block of every policy scores 0.0-0.45 of 10: no motion stays under 20 mm. What that is made of:

1. **The stand itself moves.** With the arms at rest (B0) the base turns 5-23 deg to the right and slides 12-37 cm in 60 s (stock rig),
   with the feet on the floor (no step above 1.5 cm for three of the four; the "foot lifts" there are 20 ms unloadings). The worst 5 s
   window of the quiet stand (37-127 mm) is as large as the median reach (46-77 mm): the manipulation score currently measures the
   rig's standing creep, not the reaction to the arms. The walk exam's handover stand shows the same rate (p16c_sw_enc01, arms at
   rest, 10 s: 65 mm, -4.1 deg).
2. The fitted plant H (fitted on walking) does not stand quieter: better for two policies, worse for two.
3. The robot: its bags cannot settle this. Leg odometry is blind to a sliding foot (14-101 mm per minute measured in 8 balance stands,
   no step in 7 of them); the IMU yaw moved 0.5-10 deg per minute in either direction (handling and gyro drift included).
4. Arm hits: 8-9 in B1 and 14-16 in B1w for every policy = the same motions hit regardless of the policy, i.e. the measured arm
   leaves the checked path (sag up to 26-33 cm during fast moves: the arm lags the 1.2 rad/s command). The list's 3 cm clearance is
   checked on the commanded path only.
5. Ordering by B1 median in the stock rig: p14h_stancewide 46, p16c_sw 50, p16c_sw_enc01 55, p13e_calm 77 (the September leaner last);
   in H the order changes. With everything at 0 the 2-20 mm score has no resolution yet.

Open before any score or study: (a) is the quiet-stand creep real? One robot check: balance policy, arms at rest, 60 s, tape marks
at the feet (or the localisation pose). (b) if it is a rig artefact, the floor contact / the stand must be fixed or fitted first
(B7 is then not optional); (c) the wild swings and the fast class against the arm's real tracking (hits, sag).
