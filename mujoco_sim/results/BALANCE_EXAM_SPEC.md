# Balance exam, version 1 (design 2026-11-26)

The exam of the BALANCE policy (the policy that stands while the arms work). Operator's aim: "i want the torso to be PERFECTLY
still while the arms move and reach for something at any type of movement ... Perfectly still is 10/10 ... I want to be really
brutal because i want the manipulation to be rock solid." Same layout as the walk exam (results/EXAM2_SPEC.md): tests are
instruments, the score is by quality, constraints are pass / fail, everything runs on the lock-step rig and is deterministic.

Status: sections 1-3 are built and self-tested without a rig (tools/balance_exam_targets.py, tools/balance_exam_score.py,
results/balance_exam_targets_v1.json). The rig side (the commander's reach player, the driver script, the report) is NOT built.
No study runs on this exam until the operator says so.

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
