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
