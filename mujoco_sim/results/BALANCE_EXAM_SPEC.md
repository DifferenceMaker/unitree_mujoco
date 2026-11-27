# Balance exam, version 1 (design 2026-11-26, rig side complete 2026-11-27)

The exam of the BALANCE policy (the policy that stands while the arms work). Operator's aim: "i want the torso to be PERFECTLY
still while the arms move and reach for something at any type of movement ... Perfectly still is 10/10 ... I want to be really
brutal because i want the manipulation to be rock solid." Same layout as the walk exam (results/EXAM2_SPEC.md): tests are
instruments, the score is by quality, constraints are pass / fail, everything runs on the lock-step rig and is deterministic.

Status (2026-11-27 evening): every block of version 1 runs on the rig (B0 B1 B1w B2 B3 B4 B5 B6; B7 = `--plant`, recorded only), the
100-point record (tools/balance_exam_report.py, both scales) and the batch driver (tools/balance_exam_batch.sh) are built and tested on
p16c_sw_enc01 and p14h_stancewide (section 9). Defaults now: ELLIPTIC CONTACT (section 3), the motion list v2 (section 7: the v1 list's
arm hits were the list's own), the walk slot = CURRENT_LOCOMOTION (B5's walk; read at launch, section 3). Commander: Aspired worktree Aspired_Robot_Project-balexam,
branch MM_rig_balexam (the walk exam's worktree is untouched). OPEN choices are marked; nothing here has the operator's approval
beyond sections 1-4 of the 11-26 design. No study runs on this exam until the operator says so.

## 1. The stillness metric

The arm solver resolves a hand target in the torso frame and assumes the torso stays put. The metric is the distance the body
carries the commanded hand point away:

    d(t) = | T(t) h(t) - T(t0) h(t) |,   d_motion = max over both hands, over the motion and its hold   (mm)
    score     = 10 * clip(1 - (d - 2) / 18, 0, 1)                    the APPROVED linear scale: 10 / 10 up to 2 mm, 0 / 10 from 20 mm
    score_log = 10 * clip(1 - log10(d / 2) / log10(200 / 2), 0, 1)   the LOG scale beside it (OPEN): 2 mm = 10, 20 mm = 5, 200 mm = 0

T = the torso's pose in the world (base position, base attitude x torso yaw joint), h = the COMMANDED wrist point in the torso
frame (FK of the commanded arm joints), t0 = the frame the motion starts on. Lean, yaw and sliding all count with their own lever
arm. Arm sag (measured wrist against commanded wrist) is recorded separately; it belongs to the arm controller.

Worked numbers (tools/balance_exam_score.py --selftest): the 2026-09-10 hardware lean of p13e_calm, 1.03 deg backward about the
ankles with the hands at shoulder height, 1.39 m x sin(1.03 deg) = 25.0 mm -> 0 / 10. One degree of torso yaw with a hand 0.5 m
ahead = 8.7 mm -> 6.3 / 10.

Why the log scale (2026-11-27): today's policies move the hand point 35-85 mm (median per block, section 9): on the linear scale
every motion scores 0 and the 35 manipulation points cannot tell two policies apart. The log scale halves the score per decade:
d = 60 mm -> 10 (1 - log10(30) / 2) = 10 (1 - 1.477 / 2) = 2.6 / 10 (linear 0). Both scales are in every score file and record
(`score` / `score_log` per motion, `score_mean` / `score_log_mean` per block, `total_lin` / `total_log`); the linear numbers are
unchanged (re-scored v1a records give the same rows bit for bit).

Physics check (scene_comx06_grip.xml): arms + hands are 12.41 kg of 76.48 kg; both arms straight forward move the whole-body
centre of mass 1.87 cm forward = about 14 Nm across the two ankles. Standing still under arm motion is cheap; a policy that moves
chose to.

Per motion also: settle time (end of the arm motion until the body-caused hand speed stays under 5 mm/s over 0.2 s), and what the
worst frame was made of (base shift mm, tilt change deg, yaw change deg), foot lifts (a loaded foot unloading) and STEPS: a lift-off
whose foot rises more than 1.5 cm above its last loaded height (a 20 ms unloading of a rocking foot is not a step).

Recorded per motion, NOT scored (operator 2026-11-27: "the main thing is WHILE the motion of manipulating is happening"; "why only at
the hand? why not at the torso too?"):
- MOVE / HOLD: d_move_mm = max d while the arm moves (t - t0 < move_s), d_hold_mm = max d during the hold against t0 (it carries what
  the move left behind), d_hold_own_mm = the hold measured from its own first frame (what the body does while the arm is still).
- The TORSO: torso_mm = the torso_link origin's displacement against t0 (in this body that origin IS the pelvis origin, the waist
  joint sits there), chest_mm = the point 0.42 m up the torso between the shoulder joints (where a lean shows: 1 deg = 7.4 mm),
  torso_tilt_deg = the angle between the torso z axes (roll / pitch), torso_yaw_deg = the signed yaw change with the largest |.|.
  B0 carries the same over its 60 s. Block summaries: median and p90 of each; record metrics b<k>_torso_mm_median / _p90,
  _chest_mm_*, _tilt_deg_*, _yaw_deg_*, b<k>_d_move_median_mm, _d_hold_median_mm, _d_hold_own_median_mm.

## 2. The arm motions (results/balance_exam_targets_v2.json; v1 kept)

Resolved once by tools/balance_exam_targets.py (`--version 2`) and stored as joint targets: the rig only plays the file ("random to
the test but not to us"). Hand point = the wrist_yaw_link origin (the training command's end effector), torso frame, damped
least-squares IK on h1_2_comx06_armature_hand790.xml. A motion is a straight line in joint space at a joint-speed cap: slow 0.4,
normal 0.8, fast 1.2 rad/s (1.2 = the training command's max_joint_speed). Every pose and path is checked for 3 cm clearance (arm
against body, legs, the other arm), the torso ~ shoulder pairs for >= 0.4 cm (v2, section 7), and a keep-out column for the
un-modelled hand; a blocked straight line is routed through one via pose. The generator is deterministic: `--version 1` rebuilds
the stored v1 file byte for byte.

| Block | Motions | Sim time | Content |
|---|---|---|---|
| B1 reach grid | 64 | 273 s | 8 left-only, 8 right-only, 8 both-arm and 8 asymmetric poses (front low / mid / high / far, across the centre, side, overhead, behind), each out (hold 3 s) and back to rest (hold 1.5 s); speeds cycle slow / normal / fast |
| B1w wild swings | 48 | 126 s | 6 pairs of extremes (overhead <-> behind, far front <-> behind, high <-> low, windmill left / right, side <-> centre crossing, side-high <-> front-low), 3 cycles each at the fast cap, 1 s at each end |
| B2 payload | 16 | 81 s | the 8 `payload_items` of B1 (both arms far / high / overhead / side, left far, right side, two asymmetric), each out and back exactly as in B1; played in a payload scene (section 3) |
| B3 sequence | 31 | 120 s | 30 seeded targets inside the trained hand box (seed 20261126), back to back with no return to rest, each arm at rest with probability 0.25, random speed class, hold 1.5 s |
| B6 endurance | 20 | 113 s | B3's targets again, all at the slow cap, back to back, then home |

v2 against v1: the 15 motions through `centre_mid` (7 in B1, 8 in B1w) reach the same hand point (0.30, +-0.06, 0.25) with a
different arm (shoulder roll -0.06 instead of -0.25, shoulder yaw -0.45 instead of -0.22: the shoulder no longer goes into the
torso); every other motion, B3 and B6 are identical; B2 is new. 10 B1 motions and 20 B1w motions end outside the hand box the
trunk trains on (behind the body, far to the side): flagged per motion (`in_trained_box`), scored like the rest.

## 3. Tests

| Test | What runs | Read |
|---|---|---|
| B0 quiet stand | 60 s, arms at rest | hand-point distance over 60 s and in the worst 5 s window, base drift, yaw drift, steps, the walk exam's stand metrics |
| B1 reach grid + B1w wild swings | section 2 | d and score per motion (both scales), settle time, steps, arm hits, arm sag |
| B2 payload | B2 of the list with 0.25, 0.5, 0.75 and 1.0 kg static mass in each hand (0 = B1's own items), one rig launch per level | the same, per level (metrics b2_d_median_mm_<kg>) |
| B3 sequence | section 2 | worst d, mean score, steps |
| B4 pushes | the walk exam's standing pushes (0.5 / 1.0 / 1.5 m/s x 8 directions = 24) + 8 pushes at 1.0 m/s during a held both-arm far reach | held, steps, distance travelled, energy, torso lean while recovering, arm hits |
| B5 handover | walk -> balance after a 4 s walk forward, sideways, turning and combined, switched like the teleop 'p' key (4, scored) and like the homing commander's arrival (4, recorded); balance -> walk (1, scored) | steps after the switch (main), the old policy's steps while the gate waits, time of the last one, late steps, drift / yaw after, final stance |
| B6 endurance | 113 s of slow continuous manipulation (B3 at the slow cap) | d per motion, creep of the rest hand point over the block, base / yaw drift |
| B7 robot-like sim | any block with `--plant` (a fitted plant) | RECORDED ONLY until a plant fit on balance bags exists |

### The rig side (tools/balance_exam.sh)

    bash tools/balance_exam.sh <balance policy> [--blocks "B0 B1 B1w B2 B3 B4 B5 B6"] [--instance 60] [--tag NAME] [--out DIR]
         [--walk SLUG (default CURRENT_LOCOMOTION)] [--targets results/balance_exam_targets_v2.json] [--contact elliptic|none|noslip|both]
         [--payloads "0.5 1.0"] [--plant results/plant_fit_cl_H.json --cap 1.0] [--ff 1]

One lock-step rig per launch, deterministic (LOCKSTEP_DET, the whole plan queued at start-up, instance 60 and up only). Every
block starts from the standing snapshot (reset_at; TEST_RESET). The plan lines (the commander, homing_commander.py):

- `targets PATH` -- the motion list (before the first block; the commander's default is v1).
- `reach X Y YAW BLOCK` -- B0 B1 B1w B2 B3 B6: the balance policy, 4 s standing with the arms at rest, then the block: motion i
  starts at t_run + sum of the earlier (move_s + hold_s), every 20 ms step sends one zero velocity command and one 14-joint arm
  target = `balance_exam_score.commanded_q(item, previous target, t - start)` -- the same function the scorer evaluates.
- `bpush X Y YAW B4` -- the walk exam's segment engine with the BALANCE policy active: "settle" 3 s, then per push "pre" 2 s +
  "push:stand:<level>:<dir>" 5 s (the walk exam's push_at kick dv = level x (cos(yaw + a), sin(yaw + a)), its _push_metrics), then
  per direction "reach_out" (both arms to B1's both:front_far along commanded_q, 1.4 s + 1 s), "pre" 2 s held,
  "push:reach:1.0:<dir>" 5 s held, "reach_back" (1.4 s + 1.5 s). The arms are commanded every step (rest, or the reach). A fall:
  reset on the spot, the next push (a reach push restarts with its reach_out); more than 8 falls end the block. 291 s of sim.
  B4 starts at (-10, 0, 0), 10.35 m from the desk (`--b4-start`): the 32 pushes carry the robot up to 5.5 m from where it started
  (p16c_sw_enc01 ended at (0.33, -4.48) from (-3, 0); the closest it came to the desk was 2.9 m). Every score file carries
  block.desk_min_m (the base's closest approach to the desk top) and the record metrics.desk_min_m.
- `bho X Y YAW <variant>` -- B5, one variant per line, each from the standing snapshot. fwd (vx 0.3), side (vy 0.2), turn
  (wz 0.5), comb (vx 0.2, vy -0.1, wz -0.3): the WALK policy stands 2 s and walks 4 s; then, in the MAIN variants, the command drops
  to zero and the balance is requested ("switch_bal") in the same step -- the robot's teleop 'p' key (walk_teleop.py: "zero first,
  then ask", one key), the way the operator hands over on the robot. MovementModule switches on the first frame its standing gate
  has held for MM_SWITCH_HOLD_SEC 0.3 s: upright, gyro < MM_SWITCH_GYRO 0.3 rad/s, zero user command, both knees loaded (> 10 Nm)
  (main.py _switch_gate / _maybe_switch, hard cut) -- so the walk's own stopping steps happen during the wait and the balance can
  inherit a robot that is still settling. "<v>_hold" (recorded, not scored) = the homing commander's arrival: 1 s at zero (its
  HOLD_S), then the request. "after" = 15 s from the frame the balance became active. b2w: the balance stands 5 s, the walk is
  requested, "after" = 10 s at zero command. The arms are at rest throughout.

Recorded per step (reach_<block>.json; B4 / B5 also carry the segment name and the active policy): sim time, base position and
attitude, torso yaw joint, commanded and measured arm joints, foot loads and heights, arm-contact peak and the sim's
seconds-above-20 N counter, cumulative mechanical energy, the 27 motor torques (new), the wrists; + the walk exam's segment metrics
(drift, sway, stance, lifts, arm hits per segment, push recovery, swing apexes). tools/balance_exam_score.py scores each record
(score_<block>.json); every score file also carries the block's base / yaw drift, creep at the rest hand point, energy, power,
torque share and steps.

Scenes. Every variant is a NEW file next to the stock one, passed to the sim with -s by the launcher COPY (tools/r2s_launcher.py ->
.r2s_homing.sh; also for the stock scene: simulate/config.yaml is never written). Order: plant (tools/plant_variant.py) -> payload
(tools/scene_payload.py) -> contact (tools/scene_contact.py).
- CONTACT (default `elliptic`): the scene plus `<option cone="elliptic" impratio="10"/>`. MuJoCo's default soft pyramidal contact
  lets a foot under a steady sideways force creep (PhysX, the training sim, holds it): stock rig, p16c_sw_enc01 quiet stand 395 mm
  hand-point creep in 60 s, elliptic 129 mm (2026-11-27 diagnostics, logs/balance_exam/cx_*). `--contact none` = the stock scene.
- PAYLOAD: a body `<side>_payload` 0.15 m along each hand from the wrist yaw joint, the mass as given, a 3 cm sphere's inertia, no
  geom. The Bridge's arm gravity feed-forward does not know it: the arm sags under it. Worked: 1.0 kg with the arm straight forward
  (0.60 m from the shoulder) = 5.9 Nm more on the shoulder pitch (limit 40 Nm), and the whole-body centre of mass 1.5 cm forward.
- The WALK SLOT is part of the exam: the sim takes its standing snapshot (every block's start) at sim 10 s under the walk policy the
  rig starts on, and B5 hands over from / to it. It is $ASPIRED/MovementModule/policy/CURRENT_LOCOMOTION read at launch (operator
  2026-11-27: "the locomotion policies may change and the balance policies have to change with them"; `--walk` overrides), recorded
  as meta.walk (+ summary walk_source). On 2026-11-27 that pointer says lm7i_combo_soft in the balexam, homing and main checkouts (stale
  since 11-02; the robot walks lm7t picks): the exam uses lm7i_combo_soft until the operator moves the pointer (section 9 compares
  it with lm7t_t58w_surg). The v1a / v1aH / cx runs had lm7p_enc_best there, the 11-27 bx runs lm7t_t58w_surg.

Output: logs/balance_exam/<tag>/ (or --out) = plan.txt, rig.log, stack.log, reach_*.json, score_*.json / .txt, summary.json
(contact, targets, scene, walk, wall_s, dropped lock-step frames), wall_s; pay025/ pay050/ pay075/ pay100/ the same for B2. Wall time 279 s per
policy (main launch 221 s at ~5.7x real time, two B2 launches 29 s each; two rigs side by side).

## 4. Score (100) and constraints (tools/balance_exam_report.py)

Every part is computed on both motion scales (parts_lin / parts_log); parts without a hand distance are equal on both. s(d) = the
motion score of a distance on the scale in use. Formulas marked OPEN are exam-side choices (2026-11-27) awaiting the operator.

| Part | Max | Formula | Worked |
|---|---|---|---|
| manip | 35 | B1 15 + B1w 8 + B3 7 + B2 5, each x mean motion score / 10 (B2 = the mean over the four payload levels) | log, p16c_sw_enc01: 15 x 0.366 + 8 x 0.230 + 7 x 0.271 + 5 x 0.299 = 10.7 |
| push | 15 | 15 x mean over the 32 planned pushes of: 0 if it fell, else 1 - 0.5 min(1, steps / 4) - 0.5 min(1, dist / 0.5 m) (OPEN) | held, 2 steps, 0.2 m: 1 - 0.25 - 0.2 = 0.55 |
| handover | 10 | 10 x mean over the 5 scored variants (fwd side turn comb with the teleop trigger, b2w) of: 0 if it fell or the switch failed, else 0.7 clip(1 - steps / 6) + 0.3 clip(1 - (t_last - 2 s) / 8 s), t_last = the last step's touchdown after the switch (0 without a step) (OPEN) | 3 steps, the last ending 4 s after the switch: 0.35 + 0.225 = 0.575 |
| stand | 10 | B0: 0.5 s(worst 5 s window) + 0.5 s(whole 60 s), minus 2.5 per step, floor 0 (OPEN) | log, 75 mm / 129 mm: 0.5 x 2.12 + 0.5 x 0.96 = 1.54 |
| endurance | 10 | B6: 0.5 x mean motion score + 0.5 s(creep), creep = the rest hand point's distance first -> last frame of B6 (OPEN) | log, mean 2.99, creep 375 mm (s 0): 1.50 |
| survival | 10 | 10 x max(0, 1 - falls / 4); falls in every block but B4 (a push fall is scored in push: the walk exam's convention) (OPEN) | 1 fall: 7.5 |
| energy | 5 | 5 x clip(1 - (P - 10 W) / 40 W), P = mean mechanical power sum over the motors of abs(tau x qdot), in B1 + B6 (OPEN) | P = 26.9 W: 5 x (1 - 16.9 / 40) = 2.89 |
| torque | 5 | 5 x clip(1 - (share - 0.10) / 0.30), share = max over the 13 leg / torso motors and every 10 s window of rms(tau) / limit, over B0 B1 B1w B3 B6 (an I^2 t average; OPEN) | share 0.349 (left ankle pitch, 21 Nm rms of 60): 5 x (1 - 0.249 / 0.30) = 0.85 |

Hard constraints (c = value - limit, c <= 0 satisfied; the study's Optuna convention):

| Constraint | Value | Note |
|---|---|---|
| no_falls | falls outside B4 | the walk exam's Test 2 rule (EXAM2_SPEC 11.4; exam_score.py survival and no_falls): a push the policy does not hold is a PUSH FALL, scored in the push points (0 for that push), not in survival or no_falls. The record carries both: metrics.falls (outside the pushes), falls_push, falls_all, and constraints_detail.no_falls names the fallen pushes. (OPEN: count them) |
| no_lift_manip | steps (> 1.5 cm) in B1, B1w, B2, B3, B6 | |
| arm_hits | arm contacts > 20 N in every block, pushes included | the operator's rule (11-16); B4's share also in metrics.b4_arm_hits (section 7) |
| ho_late_step | steps later than 10 s after a handover switch (B5, all 5 variants) | |

No separate lean limit (the stillness score is already 0 from 20 mm / 200 mm). No desk in version 1.

## 5. Open (operator)

- The split inside the 35 points, and energy 5 / torque 5 as two rows (the operator said "make torque 5, manipulation 35").
- The LOG scale beside the approved linear one (section 1): which one the study optimises.
- Every formula marked OPEN in section 4 (push, handover, stand, endurance, survival, energy, torque) and the B4 / B5 protocol
  details: 24 standing pushes (the walk exam's standing half) + 8 reach pushes; B5's 4 s walk, 1 s hold, 15 s after; the B5
  command values.
- ARM HITS IN PUSHES (section 7): both reference policies hit (9 / 10 in bx3, torso ~ shoulder_roll_link at the REST pose, 1.0-1.5 m/s
  kicks, all in pushes they HELD) -> with the rule as written ("pushes included") neither is feasible. The model's torso is a convex hull 5.4 mm from the
  shoulder roll link at rest (contact after 0.1 rad of inward roll; the joint's own limit is -0.38 rad): keep, record B4's hits only,
  or push with the arms 0.1 rad more open?
- no_falls without the push falls (the walk exam's convention) or with them.
- B5 does not separate the two reference policies (0 steps after every switch, section 9): a harder handover (switch at the stop,
  no 1 s hold) if it should.
- Wild swings at the trained cap (1.2 rad/s) or faster; anything faster needs the training command's cap raised first.
- Motions outside the trained hand box: scored (now) or recorded only.
- B2's load appearing and being released mid-reach (needs a sim-side force event; version 1 uses static mass).
- The hand point: the wrist (now) or a grasp point further out along the hand.
- B7 needs a real2sim fit on balance bags; the quiet-stand creep (section 6, still 107 mm and 8-13 deg per minute with the elliptic
  contact, section 9) needs the robot check before the stillness scores mean anything absolute.

## 6. First rig results (2026-11-27, logs/balance_exam/v1a_* stock rig, v1aH_* fitted plant H at cap 1.0)

History (the v1 list, the stock contact, the walk slot lm7p_enc_best; the current numbers are in section 9). Four balance policies,
blocks B0 B1 B1w B3 B6, one rig each, no dropped lock-step frame. d in mm.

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

## 7. The arm-hit audit (2026-11-27; v1 -> v2)

Finding: every v1a / v1aH record (4 policies x 2 rigs) has its B1 / B1w arm hits on the SAME 16 motions -- all through `centre_mid`
(L:centre_mid, R:centre_mid, asym:centre_mid|side_high, asym:diag_mid|centre_mid, each out and >rest; the 8 B1w items of the
side_mid|centre_mid swing), 8 of 8 records each, nothing else. The pair is torso_link ~ shoulder_roll_link (13.6 s above 20 N in
B1 = the holds, peak 60-190 N), also at the SLOW speed class -> a static pose defect, not the arm lagging the fast command:

- the generator's clearance check skipped every torso ~ shoulder pair ("the shoulder sits 0.5 cm off the torso by construction");
  the centre_mid arm (shoulder roll -0.25, yaw -0.22) puts the shoulder roll and yaw links 1.2-1.3 cm INTO the torso. Every other
  v1 pose keeps 0.54-1.83 cm there (rest 0.54 cm).
- the model predicts the rig: replaying the MEASURED arm joints of v1a_p16c_sw_enc01's B1 / B1w through the clearance model, exactly
  the 16 motions with sim hits penetrate (-0.02..-0.06 cm), no other motion does (the closest 0.21-0.39 cm).

v2 (tools/balance_exam_targets.py --version 2 -> results/balance_exam_targets_v2.json): the torso ~ shoulder pairs must keep
>= 0.4 cm (SHOULDER_TORSO_MIN, under the rest pose's 0.54), every other pair 3 cm as before. Under the v2 rule the stored v1 list has
exactly those 16 blocked motions; v2 reaches the same centre_mid point with the shoulder roll at -0.06 (min 0.52 cm along every
centre_mid path); B3 / B6 unchanged; nothing dropped. Rig check (section 9): B1, B1w, B2, B3, B6 = 0 arm hits for both reference
policies (v1: 8-9 + 14-16).

What remains: B4's pushes. With the arms at REST a 1.0-1.5 m/s kick swings the shoulder roll link into the torso. The sim's counter
is ARM SELF-contact only (an arm body against torso / pelvis / legs / the other arm; the floor and the desk are not in it), and the
desk never came within 2.9 m (B4 now starts 10 m from it anyway). Per push (full1, identical in bx1 / bx2):

| push (standing) | p16c_sw_enc01 | p14h_stancewide |
|---|---|---|
| 0.5 m/s, all 8 directions | 0 | 0 |
| 1.0 front / left / right / front_right | 1 / 1 / 1 / 1 (held) | - / 1 / 1 / 1 (held) |
| 1.0 back | - (fell, no hit) | 1 (held, 1.56 s after the kick) |
| 1.5 front / front_left | - / - | 2 / 1 (held) |
| 1.5 left / right / front_right | 1 / 1 / 1 (held) | 1 / 1 / 1 (held) |
| 1.5 back_right | 2 (held) | 2 (FELL; the hits 1.7 s after the kick, in the fall) |
| reach pushes (8 at 1.0) | 0 | 0 |
| total | 9, all in held recoveries | 12: 10 in held recoveries, 2 in a fall |

Every one is torso_link ~ shoulder_roll_link (left arm for kicks toward the right / front-right, right arm for kicks toward the left),
78-447 N for 22-198 ms, 0.40-0.58 s after the kick (the first recovery step) in the sideways / diagonal pushes. bx3 (B4 moved to
(-10, 0)): 9 and 10 hits, every one in a held push (section 9). In the model that contact comes after 0.1 rad of inward shoulder roll (the joint's limit is -0.38 rad) and the
collision geoms are the meshes' convex hulls: the torso hull fills the concave flank next to the shoulder. Whether the robot's arm
touches there is a hardware question; the constraint counts them (section 5).

HULL vs TRUE MESH (2026-11-27, offline: the STL meshes as MuJoCo loads them, placed by FK at rest with the left shoulder roll swept
0 .. -0.40 rad; true = the triangle meshes, nearest-triangle distances; hull = MuJoCo's collision shape, its own contact distance):

| | at rest | first contact (inward shoulder roll) |
|---|---|---|
| shoulder_roll_link ~ torso, convex HULLS (what the rig collides) | 5.4 mm | -0.10 rad (5.7 deg) |
| shoulder_roll_link ~ torso, TRUE meshes | 17.3 mm (shrinks ~0.45 mm per 0.01 rad) | about -0.36 rad (0.9 mm at -0.34, 0.1 mm at -0.36; the joint limit is -0.38) |

The torso's hull fills the concave flank at the shoulder. In B4 the measured shoulder roll never got past -0.117 / +0.115 rad (bx3, both
policies, over every hit frame): the hull stops the arm there, the true parts would still be 12 mm apart. The push hits are hull
artefacts (how far the arm would swing without the hull is not measured; 0.36 rad is 3x what the kick produced). Not every arm hit is:
the v1 centre_mid pose touches on the TRUE meshes too (shoulder_yaw_link ~ torso 0.0 mm; v2's centre_mid 48 mm, shoulder_roll 19 mm).
Options for the operator (the frozen MJCF stays as it is): (a) a VARIANT body whose torso collision is a convex decomposition of the
STL (a new file like the plant variants, used by every launch); (b) an offline true-mesh check of every hit frame (the measured arm
joints are in the raw records) -> a metric arm_hits_true the constraint could read; (c) keep the hull count.

## 8. The record and the batch driver (the study interface: balance_record_contract.md)

    bash tools/balance_exam_batch.sh --parallel N --tag TAG [--contact elliptic|none] [--blocks "..."] [--walk SLUG] [--targets F]
                                     [--payloads "0.5 1.0"] <balance slug> ...

N rigs (1..4) on instances 60.. ; per policy tools/balance_exam.sh --out OUT/<slug>, then tools/balance_exam_report.py ->
OUT/record_<slug>.json, ALWAYS (a failed run: "complete": false, "error": why). OUT = logs/balance_exam/<TAG>_<stamp>/, the last line
`>>> RECORDS <OUT>`. Guards: refuses to start while tools/exam.sh runs and waits before each further launch while it runs; refuses an
instance that already has a container; /dev/shm above 70 % is cleaned only with no rig and no exam running.

record_<slug>.json = the contract's keys (kind, version, complete, error, balance, meta, score {total_lin, total_log, parts_lin,
parts_log, max, missing}, constraints, feasible, metrics, blocks) + ADDED keys: meta.payload_kg / run_dir / scene; metrics
b0_drift_rate_mm_min, b1_score_lin, b*_score_log, b4_falls / held_stand / held_reach / dist_m_median / energy_J, b5_late_steps /
drift_after_mm_max / yaw_after_deg_max, power_W, lifts_manip, falls_by_block, arm_hits_by_block, lifts_by_block, torque_share_by_block.
`complete` = every block scored (B0 B1 B1w B3 B4 B6, the 5 B5 variants, >= 1 B2 level); `feasible` = complete and all four c <= 0.
ADDED as well: `constraints_detail` (per constraint the text the value is made of: the fallen pushes, the arm hits per block and per
push), metrics.falls_push / falls_all (falls = outside the pushes, the walk exam's rule), metrics.desk_min_m, arm_hits_manip (every
block but B4) / arm_hits_push (B4) beside arm_hits_total, b2_d_median_mm_<kg> and b2_score_log_<kg> per payload level (kg as
"0.25" .. "1.00"), the torso and move / hold medians (section 1), b5_by_variant (steps, the old policy's steps while the gate waited,
switch wait, drift, yaw, points per variant), b5_hold_steps_after_switch / b5_hold_drift_after_mm_max (the recorded hold variants).
A launch whose stack log shows a dropped lock-step frame ("no MovementModule command for policy frame") is run once more
(balance_exam.sh launch_det; the first try's log kept as stack_try1.log): bx2 lost the very first policy frame of one B2 launch while a
second rig was starting, and that launch's standing snapshot -- and its B2 numbers -- differed (log total 42.23 vs 42.17).
meta.dropped_frames counts what is left.
metrics.arm_hits_list = hits on list-defect motions (the v1 centre_mid motions; 0 for v2). The torque part is no longer missing:
the commander records the sim's motor torques ("tq") since 2026-11-27 (older records list "torque" in score.missing).

## 9. Test results (2026-11-27, elliptic contact, list v2, walk slot lm7t_t58w_surg, all blocks, B4 at (-10, 0, 0))

Final = logs/balance_exam/bx3_2026-11-27_11-57-06 (tools/balance_exam_batch.sh --parallel 2 --tag bx3 p16c_sw_enc01
p14h_stancewide). Earlier runs of the same code with B4 at (-3, 0, 0): full1_<policy> (balance_exam.sh), bx1_* (batch of two), bx2_*
(three policies on two rigs: + p16c_sw, total 28.8 linear / 45.3 log, arm_hits 8). Wall time per policy 279 s on two rigs side by
side (main launch 221 s for ~1250 s of sim = 5.7x real time, two B2 launches 29 s each); the batch of two 308 s, three on two rigs
579 s. Four rigs at once: not measured (the CPU is shared: expect slower per rig).

| | p16c_sw_enc01 | p14h_stancewide |
|---|---|---|
| total, linear / log | 29.2 / 42.6 | 28.9 / 42.0 |
| manip lin / log (35) | 0.24 / 10.72 | 0.08 / 10.35 |
| push (15) | 4.77 | 4.55 |
| handover (10) | 10.0 | 10.0 |
| stand lin / log (10) | 0.0 / 1.54 | 0.0 / 1.18 |
| endurance lin / log (10) | 0.20 / 1.54 | 0.23 / 1.85 |
| survival (10) | 10.0 | 10.0 |
| energy (5) | 2.95 (26.4 W) | 3.01 (25.9 W) |
| torque (5) | 1.08 (share 0.336, left ankle pitch) | 1.03 (0.338, left ankle pitch) |
| constraints no_falls / no_lift_manip / arm_hits / ho_late_step | 0 / 0 / 9 / 0: INFEASIBLE | 0 / 2 / 10 / 0: INFEASIBLE |
| push falls (scored in push, not in no_falls) | 3: 1.5 back, 1.5 back_right, reach back_right | 2: 1.0 back_right, 1.5 back |
| B0 hand point 60 s / worst 5 s (mm); base drift, yaw in 60 s | 129 / 75; 107 mm, -8.2 deg | 155 / 87; 108 mm, -12.5 deg |
| d median (mm) B1 / B1w / B3 / B6 / B2 | 40 / 67 / 58 / 52 / 52 | 41 / 83 / 53 / 48 / 46 |
| B6 creep at the rest hand point (mm) | 284 | 172 |
| B4 held of 32; steps; median distance; max lean (held) | 29; 87; 0.35 m; 9.0 deg | 30; 102; 0.37 m; 9.2 deg |
| B4 points per push level 0.5 / 1.0 / 1.5 (standing) | 0.58 / 0.28 / 0.09 | 0.66 / 0.20 / 0.05 |
| B4 arm hits (all in held pushes, torso ~ shoulder_roll) | 9: 1.0 left / right / front_right, 1.5 front (2) / left / right / front_right / back_left | 10: 1.0 back / left / right / front_right, 1.5 front (2) / left / right / front_left / front_right |
| B5 steps after the switch (5 variants); drift after, max | 0; 110 mm | 0; 39 mm |
| base closest to the desk (m) | 2.46 | 2.31 |
| arm hits B1 / B1w / B2 / B3 / B6 (v1 list: 8-9 / 14-16 / - / 0 / 0) | 0 / 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 / 0 |

Reading:
1. The two policies do not separate on the total (42.6 vs 42.0 log, 29.2 vs 28.9 linear); the parts do, in both directions:
   p16c_sw_enc01 is stiller in the stand, the B1w swings and under 1.0-1.5 m/s pushes; p14h_stancewide holds one more push, creeps less
   in B6 (172 vs 284 mm) and lifted a foot twice in manipulation (B1w, B3: no_lift_manip). p16c_sw (bx2) is the only one to stand out
   (log 45.3: stand 4.42). On the linear scale every manipulation part is 0-0.3 of its points: the log scale is what gives the 35
   points resolution.
2. Both are infeasible on arm_hits, all of them hits in pushes the policy HELD (section 7). With the B4 hits recorded only,
   p16c_sw_enc01 would be feasible, p14h_stancewide not (no_lift_manip 2).
3. The elliptic contact cuts the quiet-stand creep (p16c_sw_enc01 395 -> 129 mm) but the stand still turns 8-13 deg a minute: the robot
   check of section 6 is still open.
4. B5 handover: 0 steps after every switch for both, so 10 / 10 each -- the lm7t walk stops within its 1 s hold and the balance
   takes over a standing robot. The drift after the switch differs (110 vs 39 mm).
5. Torque: the left ankle pitch carries 20 Nm rms over the worst 10 s (34 % of 60 Nm) in B3 / B6 for both.
6. The blocks are not independent: each starts from the standing snapshot, but the stack's internal state (the policies' observation
   history, filters, the timing of the plan) carries over. Moving B4 from (-3, 0) to (-10, 0) changed B4 and also the blocks after it
   (B5, B6: B6 creep 375 -> 284 mm for p16c_sw_enc01); B0 B1 B1w B3 B2 stayed identical frame for frame.

Determinism: the same policy and plan twice (full1 vs bx1, bx1 vs bx2) = identical records (score, constraints, metrics, blocks) and
13 raw records per policy identical frame for frame (pose, arms, feet, torques); 0 "no MovementModule command for policy frame".
Exception = the reason for balance_exam.sh's one relaunch: in bx2 one B2 launch of p14h_stancewide lost its first policy frame while a
second rig was starting, its snapshot differed and so did its B2 numbers (log total 42.23 vs 42.17). bx3 (with the relaunch rule):
0 dropped frames, nothing relaunched.
