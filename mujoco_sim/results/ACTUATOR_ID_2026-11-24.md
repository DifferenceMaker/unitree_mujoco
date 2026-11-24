# Actuator identification of the H1-2 legs, robot vs MuJoCo rig, roll joints first (2026-11-24)

## Question
Commanded sideways, the robot leans INTO the step and barely moves sideways, while the closed-loop sim leans slightly away. The
Bridge's TAU CAP lines say the robot's hip-roll targets run past the 0.6 rad cap window much more often than in the sim. There are
three candidate causes:
- (a) the robot's roll actuators are weaker or slower than the sim's;
- (b) the policy asks for more because the robot leans more;
- (c) the 0.6 cap itself.

## Verdict
**The roll motors are not weak. They are slower than the rig's, and the robot's legs resist motion more. The extra demand and the
cap binding follow from that.**

1. **(a) Not weaker, but slower and with more resistance.** The robot's motors produce the nominal PD torque of the capped wire
   command. Hip roll gives $k_{p,eff}/k_p$ = 0.996-0.997 and ankle roll 1.03-1.04, with R² >= 0.997 and no friction term in
   tau_est. In swing, the hip roll needs 1.03 (L) / 1.04 (R) Nm of reported torque per Nm the rigid-body model asks for. Two
   things do differ from the rig:
   - **Delay.** The torque responds 8.0-9.0 ms after MovementModule publishes. That is about 12 ms after the state the policy
     saw. The rig takes 4 ms.
   - **Resistance.** Run open loop with the robot's own commands from the robot's own state, the rig's body rolls away from the
     robot within 0.2 s: roll rms 0.79 deg, and -1.6 deg in right steps. Only added joint friction closes that gap. Hip friction
     of 6-8 Nm cuts the roll error by 22 %. Leg friction of 6 Nm plus 8 ms of extra delay cuts roll by 24 % and pitch by 23 %. A
     20 % weaker hip-roll torque makes the roll error 44 % WORSE.
2. **(b) Partly, and not through the lean.** The policy asks for more hip-roll torque on the robot only in some phases. In right
   steps the left hip gets +31 Nm (uni) and +14 Nm (cover) more than in the sim, and both hips push apart in double support. In
   left steps it asks 9-21 Nm LESS on 3 of 4 runs. It does not react to the lean it sees: its direct response is at most
   0.003 rad (0.5 Nm) per degree of observed roll. That explains under 5 % of the differences.
3. **(c) The cap cuts off the robot's extra pushes; it does not cause them.** It binds only while the stance hip abducts, in
   1-33 episodes per joint and run, with medians of 20-80 ms. In those episodes the policy asks for up to 340 Nm against the 120 Nm cap. Over a run
   the cap removes 0.1-4 % of the hip-roll torque impulse. Taking the cap out of the open-loop sim moves it FURTHER from the
   robot (roll rms +10 %). The robot's Bridge ticks at 1 kHz and the rig at 500 Hz, so the tick counts overstate the gap by 2x.
   In walking time the hip roll binds 28x (L) and 6x (R) as long on the robot as in the sim, not 57x / 12x.

## Data
Eight walk runs (`~/robot_bags/bag_*/bag_read.npz`) and the tab logs of the same stamps. The walk window runs from 1 s after the
policy switch to 1 s after the last commanded segment of the replay plan. The closed-loop sim replays the same span. The plan's
15 s standing tail is left out because two runs end in an operator stop there. The window is cut 1 s before |roll| or |pitch|
passes 15 deg.

| tag | bag | walk policy | walk window s | closed-loop sim replay (its rig.log TAU CAP) | sim state.bin (demand) |
|---|---|---|---|---|---|
| uni | 2026-11-24_114159 | lm7t_enc02_uni | 255 | fit_1124_uni_zero | vid_lm7t_enc02_uni_zero |
| cover | 2026-11-24_160401 | lm7t_enc02_cover | 171 | fit_1124_cover_zero | fit_1124_cover_zero |
| surg1 | 2026-11-24_161335 | lm7t_t58w_surg | 78 (cut before the 80 s fall) | fit_1124_surg1_zero | - |
| surg2 | 2026-11-24_161813 | lm7t_t58w_surg | 38 | fit_1124_surg2_zero | - |
| enc02 | 2026-11-23_091854 | lm7s_enc02 | 163 | fit_1123_enc02_zero | vid_lm7s_enc02_zero |
| t58 | 2026-11-23_092509 | s5_t58 | 137 | fit_1123_t58_zero | - |
| t94 | 2026-11-23_105404 | s5_t94 | 76 | fit_1123_t94_zero | - |
| t28w | 2026-11-20_165257 | lm7r_encup_t28w | 154 | fit_1120_t28w_zero | vid_lm7r_encup_t28w_zero |

114112 (robot hanging) is not used. The sim columns use the zero-offset replays. The sim TAU CAP counts are taken over the same
walk window. Each 1 Hz line is placed at the newest sim time the homing driver printed before it. The task's earlier figure of
102 L-hip-roll ticks for uni included 39 ticks from the balance settle before the walk switch; the walk window alone has 63.

## Method
**One clock.** The bag's own timestamp is when the recorder received the message, 0-3 ms late and jittery. Two modules stamp their
messages with CLOCK_MONOTONIC (ms mod 100 s) on pc4:
- the Bridge getter, in `ji_ts` (column 91 of joints_imu_b);
- MovementModule, in column 27 of joint_set_body.

Both are mapped onto the bag clock with one offset; the joint_set_body hop is 0.03 ms. All timing below uses the module stamps.

**The Bridge, rebuilt.** Every tick, the setter turns the newest 50 Hz target $u$ into the wire command:
$$cur \leftarrow cur + \min(\max(u - cur, -r\,dt), r\,dt), \qquad wire = \min(\max(cur, q - w), q + w)$$
Here $r$ = 4 x (23, 23, 23, 14, 9, 9) rad/s and $w = 0.6\,\tau_{lim}/k_p$. For the hip roll, $w$ = 0.6 x 200 / 200 = 0.6 rad,
so the PD torque is capped at 200 x 0.6 = 120 Nm. On the robot the setter ticks at **1 kHz** (`BRIDGE_TICK_HZ` default
1000). The lock-step rig ticks once per 2 ms frame. Rebuilt at 1 kHz from the bag, the binding tick counts match the robot
Bridge's own TAU CAP totals. Over the whole uni run: hip roll L 1347 vs 1344, R 1848 vs 1826, ankle roll 1344 vs 1328 and 1261 vs
1261, knee L 351 vs 350. So the rebuilt wire command is the one the motors got.

**The PD law.** For each joint, least squares at every joint-state sample of the walk window, with the delay $L$ scanned on a
0.5 ms grid:
$$\tau_{est}(t) = k_{p,eff}\,(wire(t-L) - q(t)) - k_{d,eff}\,\dot q(t) + F\,sign(\dot q) + c$$
For $\dot q$ the fit uses the reported dq or d/dt of the reported q, whichever leaves the smaller residual. d/dt q is computed by
resampling at 1 kHz, a central difference and a 5 ms mean. The choice matters on the M107 hips and knees. Their reported dq lags
d/dt q by about 6 ms and is noisy (correlation 0.91-0.95), which biases $k_{d,eff}$ low: 0.53-0.76 instead of 0.78-0.89. The
ankles' dq is clean (1 ms lag, correlation 0.98).

A second fit gives the target and the angle separate delays:
$$\tau_{est} = a\,wire(t - L_1) - a'\,q(t - L_2) - b\,\dot q(t - L_2) + c$$
A delay in delivering the command gives $L_1 \approx L$ with $L_2 \approx 0$. A low-pass filter on the reported torque would
delay both terms alike.

**What tau_est is.** The H1-2 joints have no torque sensor, so tau_est is the driver's estimate from the motor current. It shows
the electromagnetic torque the driver produced: the PD law, its delay and its saturation. It does not show gearbox friction or the
torque that reaches the link.

**Swing-leg inverse dynamics (friction at the output).** The rig's MJCF computes the rigid-body joint torques along the measured
motion, with contacts, limits, damping and frictionloss off and armature on. Inputs:
- q, dq and ddq from a cubic Savitzky-Golay fit over 82 ms (a 30 ms fit leaves ddq noise 2-4x the torque signal);
- the pelvis attitude, rate and angular acceleration from the torso IMU and the waist angle;
- the pelvis linear acceleration: the IMU's specific force minus what the model's IMU site would read at zero pelvis acceleration.

tau_est goes through the same filter. The fit uses swing samples only: that sole at least 1.5 cm above the other, and at least
20 ms from lift-off and touch-down.
$$\tau_{est} = s\,\tau_{model} + F\,sign(\dot q) + b\,\dot q + c$$
A 200-fold bootstrap over 1 s blocks gives the spread of $s$ and $F$. Only the swing leg is exact, because its subtree touches
nothing. Stance would need the contact force, which is not recorded.

**Demand.** On the robot, policy_io (obs + action at 50 Hz) gives the targets. The sim replays did not record actions, so both
sides are rebuilt the same way, from what a state.bin holds (q and the base attitude at the policy frames):
- gyro: finite difference of the torso attitude;
- joint velocity: finite difference of q;
- last action: the previous rebuilt action;
- the user command.

The ONNX policy then gives the action. On the robot, the rebuild reproduces the logged actions with r = 0.90-0.99 and a std ratio
of 0.92-1.07 (hip roll L 0.91-0.99, R 0.94-0.99). The policy's direct response to the lean it sees is d target / d (observed
roll), by finite difference on the robot's own frames.

**Open loop.** The rig's MJCF runs in MuJoCo python, with no rig and no DDS. Each window starts from the robot's full state, using
the re-sync in `replay_openloop.py`. The robot's own 50 Hz targets then go through the Bridge's slew and cap and the rig's 2-frame
wire FIFO into the PD. After 0.05-0.3 s, the sim's joint angles and its IMU-equivalent roll and pitch are compared with the
robot's. There is one window per second of walk, plus one per 0.2 s while a sideways or combined command runs: 1 364 windows over
six runs. The same windows are re-run with modified sim actuators: extra delay, kd, torque scale, frictionloss, damping and cap.

## Results

### 1. Per joint, robot vs rig
Robot values are medians over 8 runs; swing values over 7.

| joint | robot: delay ms | kp_eff/kp | kd_eff/kd | swing: Coulomb F Nm (median, range) | swing: viscous b Nm s/rad | cap binding % of walk, median (range), total s | sim (rig): delay / kp / kd / F / cap total s |
|---|---|---|---|---|---|---|---|
| L hip yaw | 8.0-8.5 | 0.993 | 0.88 | +1.3 (+0.5..+1.8) | +0.8 (-0.7..+1.6) | 0.00 (0.00-0.00), 0.00 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 0.00 s |
| L hip pitch | 8.0-8.5 | 0.993 | 0.83 | -3.0 (-5.4..+0.1) | +2.7 (+1.5..+10.3) | 0.01 (0.00-0.05), 0.08 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 0.00 s |
| L hip roll | 8.0-8.5 | 0.996 | 0.81 | +0.2 (-2.4..+1.6) | +3.9 (+0.1..+10.9) | 0.54 (0.10-1.22), 5.78 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 0.21 s |
| L knee | 8.0-8.5 | 0.989 | 0.80 | -1.4 (-3.4..-0.3) | +1.1 (+0.2..+2.4) | 0.00 (0.00-0.14), 0.42 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 0.00 s |
| L ankle pitch | 8.0-8.5 | 1.056 | 1.26 | +0.7 (+0.4..+1.2) | +0.5 (-0.1..+0.8) | 0.29 (0.16-0.71), 3.56 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 1.45 s |
| L ankle roll | 8.0-8.5 | 1.037 | 0.75 | +0.2 (+0.1..+0.3) | +0.3 (+0.0..+0.3) | 0.25 (0.00-0.53), 3.22 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 1.89 s |
| R hip yaw | 8.0-9.0 | 0.992 | 0.89 | +1.7 (-0.5..+2.2) | +0.0 (-1.0..+0.7) | 0.00 (0.00-0.00), 0.00 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 0.00 s |
| R hip pitch | 8.0-8.5 | 0.990 | 0.78 | -1.0 (-2.3..+1.7) | +1.6 (-0.2..+3.9) | 0.00 (0.00-0.05), 0.19 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 0.00 s |
| R hip roll | 8.0-8.5 | 0.996 | 0.84 | +0.4 (-1.1..+1.8) | +7.5 (+3.7..+9.5) | 0.47 (0.02-1.71), 4.82 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 0.82 s |
| R knee | 8.0-8.5 | 0.992 | 0.81 | -0.6 (-2.9..+0.5) | +1.7 (+0.1..+3.4) | 0.01 (0.00-0.24), 0.58 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 0.00 s |
| R ankle pitch | 8.0-9.0 | 1.047 | 1.20 | +0.1 (-0.1..+1.7) | +0.3 (-1.4..+0.4) | 0.06 (0.00-0.22), 0.69 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 1.73 s |
| R ankle roll | 8.0-9.0 | 1.034 | 0.76 | +0.1 (-0.1..+0.2) | +0.1 (+0.1..+0.3) | 0.38 (0.04-0.91), 3.53 s | 4 / 1 / 1 (+1 Nm s/rad MJCF damping) / 0.2 / 1.25 s |

Full fit statistics:

| joint | lag ms (8 runs) | kp_eff/kp | kd_eff/kd (d/dt q) | kd_eff/kd (reported dq) | F in tau_est (Nm) | c (Nm) | R2 | rms (Nm) | cap: robot % of walk (8 runs) | cap: sim % | lag split L1 wire / L2 q (ms) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| L hip yaw | 8.0-8.5 | 0.993 (0.989-0.995) | 0.88 (0.87-0.92) | 0.76 | -0.03 (-0.06..-0.02) | +0.01 | 0.9934 | 0.40 | 0.00 (0.00-0.00) | 0.00 (0.00-0.00) | - |
| L hip pitch | 8.0-8.5 | 0.993 (0.990-0.994) | 0.83 (0.78-0.86) | 0.64 | -0.05 (-0.07..-0.02) | -0.02 | 0.9943 | 1.09 | 0.01 (0.00-0.05) | 0.00 (0.00-0.00) | - |
| L hip roll | 8.0-8.5 | 0.996 (0.996-0.997) | 0.81 (0.77-0.85) | 0.58 | -0.04 (-0.15..+0.01) | +0.01 | 0.9980 | 1.01 | 0.54 (0.10-1.22) | 0.00 (0.00-0.05) | 8.5 / -6 |
| L knee | 8.0-8.5 | 0.989 (0.986-0.991) | 0.80 (0.79-0.83) | 0.63 | -0.15 (-0.19..-0.10) | -0.28 | 0.9924 | 1.36 | 0.00 (0.00-0.14) | 0.00 (0.00-0.00) | 8.2 / -5 |
| L ankle pitch | 8.0-8.5 | 1.056 (1.049-1.065) | 1.26 (1.25-1.28) | 1.26 | +0.07 (+0.03..+0.10) | -0.85 | 0.9986 | 0.31 | 0.29 (0.16-0.71) | 0.00 (0.00-0.38) | - |
| L ankle roll | 8.0-8.5 | 1.037 (1.032-1.040) | 0.75 (0.73-0.75) | 0.75 | -0.00 (-0.02..+0.01) | -0.34 | 0.9981 | 0.20 | 0.25 (0.00-0.53) | 0.09 (0.00-0.40) | 8.2 / -1 |
| R hip yaw | 8.0-9.0 | 0.992 (0.987-0.994) | 0.89 (0.82-0.93) | 0.71 | -0.02 (-0.06..-0.00) | -0.00 | 0.9934 | 0.43 | 0.00 (0.00-0.00) | 0.00 (0.00-0.00) | - |
| R hip pitch | 8.0-8.5 | 0.990 (0.986-0.992) | 0.78 (0.71-0.85) | 0.53 | -0.01 (-0.06..+0.03) | +0.03 | 0.9930 | 0.98 | 0.00 (0.00-0.05) | 0.00 (0.00-0.00) | - |
| R hip roll | 8.0-8.5 | 0.996 (0.996-0.997) | 0.84 (0.80-0.89) | 0.58 | -0.01 (-0.07..+0.13) | -0.01 | 0.9978 | 1.11 | 0.47 (0.02-1.71) | 0.03 (0.00-0.19) | 8.2 / -6 |
| R knee | 8.0-8.5 | 0.992 (0.989-0.994) | 0.81 (0.80-0.83) | 0.67 | -0.15 (-0.25..-0.05) | -0.28 | 0.9951 | 1.26 | 0.01 (0.00-0.24) | 0.00 (0.00-0.00) | 8.0 / -5 |
| R ankle pitch | 8.0-9.0 | 1.047 (1.041-1.050) | 1.20 (1.18-1.22) | 1.20 | +0.04 (-0.01..+0.06) | -0.66 | 0.9988 | 0.32 | 0.06 (0.00-0.22) | 0.02 (0.00-0.55) | - |
| R ankle roll | 8.0-9.0 | 1.034 (1.030-1.041) | 0.76 (0.75-0.77) | 0.76 | +0.01 (-0.01..+0.02) | -0.38 | 0.9986 | 0.22 | 0.38 (0.04-0.91) | 0.08 (0.00-1.37) | 8.0 / -1 |
| torso | 8.0-8.5 | 0.988 (0.981-0.994) | 0.87 (0.81-0.91) | 0.90 | -0.04 (-0.10..-0.01) | -0.00 | 0.9823 | 0.29 | 0.00 (0.00-0.00) | 0.00 (0.00-0.00) | - |

![PD law](../logs/replay/actuator_id/fig1_pd_law.png)

- **kp is nominal.** $k_{p,eff}/k_p$ is 0.98-1.00 on hips, knees and torso. On the ankles it is 1.03-1.06, which comes from the
  PR-mode linkage conversion. On the ankles the target term is also 4 % stronger than the angle term ($a/a'$ = 1.03-1.05; 1.00 on
  hips and knees). At an ankle target of 0.2 rad that is 0.04 x 40 x 0.2 = 0.3 Nm.
- **The delay is on the command path: 8.0-9.0 ms on every joint and every run.** The lag split puts it on the target term
  ($L_1$ = 8.0-8.5 ms). The angle the torque reacts to is the reported q of about 5-6 ms LATER on the M107 joints ($L_2$ = -5
  to -6 ms), and 1 ms later on the ankles. So the reported q of the hips and knees runs about 5-6 ms behind the q the motor's PD
  uses, and their reported dq lags another ~6 ms.
- **Loop delay.** From the state the policy observed to the torque, the delay is the obs age (3.1-3.6 ms) plus $L$, about 12 ms
  (worked: 3.3 + 8.5 = 11.8 ms; surg2's obs-age column is unusable).
  The transport latency of the state stream cancels out of this sum. Counting the 5-6 ms of q staleness, the hip and knee loop
  is about 17 ms. The rig's is 4 ms: two physics frames, with exact state.
- **kd is 0.78-0.89 of nominal on hips and knees** (with d/dt q). It is 0.75 on the ankle roll and 1.20-1.26 on the ankle pitch.
- **tau_est contains no friction term:** |F| < 0.25 Nm, and c is under 0.4 Nm except ankle pitch (-0.7 to -0.85 Nm).

### 2. Swing-leg inverse dynamics: link torque per reported torque, and friction at the joint

| joint (swing) | runs | samples | s = tau_est / tau_model, median (range) | F Nm, median (range) | F 90% CI covers 0 in | b Nm s/rad, median (range) | R2 median |
|---|---|---|---|---|---|---|---|
| L hip yaw | 7 | 14677 | 0.86 (0.70..1.02) | +1.29 (+0.54..+1.79) | 1 of 7 | +0.8 (-0.7..+1.6) | 0.67 |
| L hip pitch | 7 | 14677 | 0.55 (0.13..0.90) | -3.05 (-5.42..+0.13) | 4 of 7 | +2.7 (+1.5..+10.3) | 0.39 |
| L hip roll | 7 | 14677 | 1.03 (0.58..1.24) | +0.24 (-2.43..+1.58) | 6 of 7 | +3.9 (+0.1..+10.9) | 0.70 |
| L knee | 7 | 14677 | 1.28 (0.79..1.33) | -1.43 (-3.38..-0.34) | 3 of 7 | +1.1 (+0.2..+2.4) | 0.85 |
| L ankle pitch | 7 | 14677 | 1.52 (0.15..1.85) | +0.75 (+0.40..+1.18) | 0 of 7 | +0.5 (-0.1..+0.8) | 0.52 |
| L ankle roll | 7 | 14677 | 1.64 (1.17..1.96) | +0.19 (+0.05..+0.34) | 1 of 7 | +0.3 (+0.0..+0.3) | 0.73 |
| R hip yaw | 7 | 12378 | 0.89 (0.34..0.97) | +1.68 (-0.45..+2.18) | 2 of 7 | +0.0 (-1.0..+0.7) | 0.71 |
| R hip pitch | 7 | 12378 | 0.71 (0.43..1.06) | -1.01 (-2.34..+1.74) | 6 of 7 | +1.6 (-0.2..+3.9) | 0.52 |
| R hip roll | 7 | 12378 | 1.04 (0.82..1.07) | +0.40 (-1.09..+1.79) | 6 of 7 | +7.5 (+3.7..+9.5) | 0.84 |
| R knee | 7 | 12378 | 1.24 (0.14..1.32) | -0.60 (-2.86..+0.47) | 5 of 7 | +1.7 (+0.1..+3.4) | 0.87 |
| R ankle pitch | 7 | 12378 | 1.72 (1.29..2.08) | +0.11 (-0.11..+1.70) | 4 of 7 | +0.3 (-1.4..+0.4) | 0.69 |
| R ankle roll | 7 | 12378 | 1.75 (1.54..2.34) | +0.08 (-0.07..+0.22) | 5 of 7 | +0.1 (+0.1..+0.3) | 0.81 |

- **Hip roll: the output matches tau_est within about 20 %.** The slope is s = 1.03 (L) / 1.04 (R), range 0.58-1.24. Swing
  Coulomb friction is +0.2 / +0.4 Nm, and its 90 % CI covers 0 in 6 of 7 runs. So hip-roll Coulomb friction in SWING is at
  most about 2 Nm.
- **Hip roll viscous term: +3.9 (L) and +7.5 (R) Nm s/rad.** The R value is consistent across runs (+3.7 to +9.5). The MJCF has
  damping 1. This is the only output-side friction quantity that comes out consistently, with a left/right difference.
- **Hip pitch is not identified** (R² 0.39-0.52). Knee (s 1.24-1.28) and ankle (s 1.5-1.75) slopes above 1 point to model
  inertia or the ankle linkage, not to the actuator. Their negative F values are model error, not friction.

### 3. The cap: how often, how far, where
Columns: % of walking time, robot (1 kHz ticks) / sim (2 ms ticks). In brackets, the raw tick counts of the robot Bridge log and
the rig log.

| run | walk s | LhR robot / sim % (ticks robot log, sim log) | RhR robot / sim % (ticks robot log, sim log) | LaR robot / sim % (ticks robot log, sim log) | RaR robot / sim % (ticks robot log, sim log) | Lkn robot / sim % (ticks robot log, sim log) | Rkn robot / sim % (ticks robot log, sim log) |
|---|---|---|---|---|---|---|---|
| uni | 255 | 0.53 / 0.05 (1344, 63) | 0.72 / 0.19 (1826, 243) | 0.53 / 0.21 (1328, 268) | 0.49 / 0.14 (1261, 181) | 0.14 / 0.00 (350, 0) | 0.02 / 0.00 (38, 0) |
| cover | 171 | 0.36 / 0.02 (671, 20) | 0.26 / 0.07 (454, 62) | 0.33 / 0.11 (544, 90) | 0.14 / 0.00 (235, 0) | 0.00 / 0.00 (0, 0) | 0.04 / 0.00 (62, 0) |
| surg1 | 78 | 0.10 / 0.00 (215, 1) | 0.50 / 0.05 (385, 20) | 0.00 / 0.08 (74, 33) | 0.30 / 0.15 (263, 57) | 0.00 / 0.00 (0, 0) | 0.00 / 0.00 (0, 0) |
| surg2 | 38 | 0.95 / 0.00 (360, 0) | 1.71 / 0.01 (865, 1) | 0.39 / 0.00 (183, 0) | 0.91 / 1.37 (427, 259) | 0.00 / 0.00 (0, 0) | 0.00 / 0.00 (0, 0) |
| enc02 | 163 | 0.55 / 0.02 (903, 20) | 0.02 / 0.00 (38, 1) | 0.08 / 0.30 (130, 244) | 0.04 / 0.07 (69, 58) | 0.00 / 0.00 (0, 0) | 0.00 / 0.00 (0, 0) |
| t58 | 137 | 0.89 / 0.00 (1202, 0) | 0.45 / 0.00 (611, 0) | 0.17 / 0.00 (234, 0) | 0.53 / 0.00 (725, 0) | 0.00 / 0.00 (1, 0) | 0.22 / 0.00 (292, 0) |
| t94 | 76 | 1.22 / 0.00 (926, 0) | 0.84 / 0.00 (635, 0) | 0.16 / 0.00 (127, 0) | 0.45 / 0.00 (344, 0) | 0.00 / 0.00 (0, 0) | 0.24 / 0.00 (187, 0) |
| t28w | 154 | 0.22 / 0.00 (328, 0) | 0.13 / 0.11 (195, 83) | 0.44 / 0.40 (665, 309) | 0.20 / 0.09 (300, 71) | 0.04 / 0.00 (61, 0) | 0.00 / 0.00 (0, 0) |

![cap share](../logs/replay/actuator_id/fig2_cap_share.png)

- **Totals over 1 072 s of walking:**

  | joint | robot binding | sim binding | ratio in time |
  |---|---|---|---|
  | L hip roll | 5.8 s | 0.21 s | 28x |
  | R hip roll | 4.8 s | 0.82 s | 6x |
  | ankle roll | 3.2 / 3.5 s | 1.9 / 1.3 s | 1.7x / 2.8x |
  | L knee | 0.4 s | 0 | - |
  | R knee | 0.6 s | 0 | - |
  | R ankle pitch | 0.7 s | 1.7 s | the sim binds MORE |

- **Hip-roll binding happens in stance abduction.** 92-100 % of binding ticks are in stance. Every L hip-roll episode has the
  target ABOVE q, and every R episode has it below: both mean abduction.
- **Episode size:** 1-33 episodes per joint and run, median 20-82 ms each. At the peak of an episode the policy asks for
  36-223 Nm (L) / 10-141 Nm (R) above the 120 Nm cap.
  Figure 1 shows the largest one: 340 Nm requested, 120 Nm on the wire.
- **Lost impulse.** The share of the hip roll's PD-torque impulse the cap removes is 0.1-4.0 % per run. L: 1.3 / 3.4 / 0.1 /
  0.7 / 1.6 / 4.0 / 3.3 / 0.3 %; R: 0.0-3.1 %.

### 4. Demand: does the policy ask for more on the robot?
Per command phase, pooled frames. Each cell gives the mean PD torque $k_p\,(u - q)$, robot logged / sim rebuilt. Roll is relative
to each side's own stand; + means right side down.

| run | phase | roll vs stand: robot / sim deg | LhR target-angle torque Nm robot / sim | RhR | LaR | RaR | LhR past cap % robot / sim | RhR past cap % |
|---|---|---|---|---|---|---|---|---|
| uni | left (n 820) | -0.52 / +0.52 | +15.0 / +17.6 | -37.3 / -26.4 | +0.7 / +0.6 | -4.4 / -1.1 | 0.0 / 0.0 | 6.3 / 3.2 |
| uni | right (n 119) | +0.87 / -0.29 | +44.4 / +13.5 | -30.2 / -7.5 | +8.5 / +0.7 | +8.3 / +3.5 | 11.8 / 2.5 | 0.0 / 0.0 |
| uni | turnL (n 602) | -0.96 / -0.48 | +24.4 / +20.9 | -29.7 / -36.8 | +1.3 / -3.0 | -6.1 / -7.5 | 0.0 / 0.0 | 0.0 / 0.0 |
| uni | turnR (n 368) | +0.38 / -0.13 | +24.0 / +36.0 | -33.0 / -20.4 | +6.4 / +9.1 | +4.7 / +3.2 | 2.2 / 0.0 | 0.0 / 0.0 |
| uni | fwd (n 323) | +0.00 / -0.06 | +19.9 / +16.4 | -28.7 / -16.4 | +3.3 / +1.5 | -3.6 / -0.7 | 0.0 / 0.0 | 0.0 / 0.0 |
| uni | combined (n 790) | -1.72 / -1.56 | +37.9 / +40.6 | -33.6 / -31.5 | +2.0 / +1.9 | -1.5 / -5.1 | 1.9 / 0.0 | 0.3 / 0.0 |
| cover | left (n 343) | -0.34 / +0.93 | +6.3 / +19.5 | -7.2 / -27.6 | +3.0 / +4.7 | -2.7 / -2.6 | 0.0 / 0.0 | 2.0 / 2.6 |
| cover | right (n 91) | +2.38 / +0.07 | +30.6 / +16.3 | -32.9 / -0.2 | +8.0 / +5.2 | +9.4 / +2.6 | 8.8 / 0.0 | 0.0 / 0.0 |
| cover | fwd (n 326) | +0.69 / +0.04 | +17.3 / +18.4 | -24.6 / -15.8 | +0.5 / -0.6 | +0.2 / -2.5 | 0.0 / 0.0 | 0.6 / 0.0 |
| enc02 | left (n 455) | -0.04 / +1.34 | -0.0 / +12.0 | -6.8 / -18.9 | +0.5 / +4.5 | +1.9 / -0.4 | 0.0 / 0.0 | 0.0 / 0.0 |
| enc02 | turnL (n 432) | -1.60 / -0.64 | +25.7 / +26.3 | -22.5 / -27.6 | +0.8 / -1.1 | -5.6 / -5.5 | 0.0 / 0.0 | 0.0 / 0.0 |
| enc02 | turnR (n 473) | +1.04 / +0.65 | +19.4 / +33.4 | -29.5 / -22.7 | +5.7 / +10.4 | +3.7 / +1.8 | 4.2 / 0.2 | 0.0 / 0.0 |
| enc02 | fwd (n 391) | +1.04 / -0.50 | +12.7 / +16.8 | -28.5 / -23.0 | +3.8 / -2.5 | -0.4 / -3.7 | 0.0 / 0.0 | 0.0 / 0.0 |
| t28w | left (n 969) | -1.56 / +0.94 | +10.0 / +18.8 | -11.8 / -28.1 | +0.6 / +2.6 | -0.4 / -1.1 | 0.0 / 0.0 | 0.6 / 1.4 |
| t28w | fwd (n 332) | +0.25 / -0.38 | +11.4 / +17.1 | -25.4 / -16.0 | +3.5 / +2.1 | +3.9 / -2.3 | 1.2 / 0.0 | 0.0 / 0.0 |
| t28w | combined (n 683) | +0.40 / -0.14 | +23.4 / +26.9 | -33.6 / -24.9 | +5.7 / +6.9 | +4.7 / -4.5 | 1.9 / 0.0 | 0.0 / 0.0 |

![demand](../logs/replay/actuator_id/fig3_demand_phase.png)

Where the torque goes: the same split by support state. L = left single support, D = double, R = right single support (the other
sole at least 1.5 cm higher).

| run | phase / support | n robot / sim | LhR torque Nm robot / sim | RhR robot / sim |
|---|---|---|---|---|
| uni | left/D | 570 / 565 | +13.1 / +17.4 | -28.9 / -23.9 |
| uni | left/L | 85 / 113 | +61.6 / +36.2 | +2.6 / -5.0 |
| uni | left/R | 165 / 143 | -2.6 / +3.5 | -87.0 / -52.9 |
| uni | right/D | 75 / 90 | +40.8 / +5.6 | -33.5 / -3.6 |
| uni | right/L | 23 / 16 | +96.7 / +72.5 | -5.3 / -12.1 |
| uni | right/R | 21 / 13 | +0.1 / -4.4 | -45.9 / -28.7 |
| cover | left/D | 279 / 235 | +1.9 / +16.4 | -2.0 / -24.7 |
| cover | left/L | 30 / 49 | +58.5 / +52.3 | +13.2 / -12.7 |
| cover | left/R | 34 / 59 | -3.3 / +4.9 | -67.8 / -51.7 |
| cover | right/D | 67 / 80 | +29.5 / +14.1 | -32.8 / +2.2 |
| enc02 | left/D | 418 / 342 | -2.8 / +8.8 | -6.1 / -15.3 |
| enc02 | left/L | 21 / 49 | +55.5 / +38.0 | +15.2 / +1.2 |
| enc02 | left/R | 16 / 64 | -0.7 / +9.3 | -51.5 / -53.1 |
| t28w | left/D | 803 / 717 | +8.5 / +18.5 | -10.0 / -27.5 |
| t28w | left/L | 76 / 108 | +41.7 / +43.0 | +15.9 / -1.6 |
| t28w | left/R | 90 / 142 | -3.4 / +1.7 | -50.9 / -51.2 |

The policy's direct response to the lean it observes:

| run | d target / d roll (rad per deg of observed right-side-down roll): LhR, RhR, LaR, RaR |
|---|---|
| uni | -0.0013, -0.0022, +0.0021, +0.0039 |
| cover | +0.0011, -0.0012, -0.0028, +0.0031 |
| enc02 | +0.0021, -0.0026, +0.0023, +0.0018 |
| t28w | -0.0003, -0.0014, +0.0030, +0.0028 |

- **Right steps (uni, cover): the robot asks for MORE abduction on both hips.** Left hip +44 vs +14 Nm and +31 vs +16 Nm; right
  hip -30 vs -8 Nm and -33 vs 0 Nm. Most of the excess is in double support: +41 / -34 Nm vs +6 / -4 Nm. The legs push apart
  against the floor. Meanwhile the robot rolls into the step (+0.9 / +2.4 deg) while the sim does not (-0.3 / +0.1 deg). This is
  where the L hip-roll cap binds (8.8-11.8 % of right-step frames vs 0-2.5 % in the sim).
- **Left steps: the robot asks for LESS** on 3 of 4 runs. Hip roll magnitudes are 9-21 Nm smaller, mostly in double support.
  Here too the robot rolls into the step (-0.04 to -1.56 deg) while the sim rolls away (+0.5 to +1.3 deg).
- **Single stance: the stance hip's abduction torque is equal or larger on the robot.** uni: +62 vs +36 Nm (L), -87 vs -53 Nm
  (R). enc02: +56 vs +38 Nm (L). t28w and enc02 R: equal.
- **The observed lean explains almost none of it.** The direct sensitivity is -0.0028 to +0.0039 rad of target per degree of
  observed roll, and at most 0.0026 rad on the hip roll. At kp 200 that is at most 0.5 Nm per degree. The robot-minus-sim lean is 1-2.5 deg, so this channel explains at
  most about 1 Nm of the 15-30 Nm differences. The rest is the closed loop answering a different plant state.

### 5. Open loop: the rig's body under the robot's own commands
Divergence sim - robot at 0.2 s after each re-sync, pooled over the 6 runs. The percentage is against the rig's actuator on the
same runs.

| sim actuator variant | runs | windows | roll rms deg | pitch rms deg | roll mean, left steps | roll mean, right steps | q rms LhR / RhR mrad | LaR / RaR | Lkn / Rkn | LhP / RhP |
|---|---|---|---|---|---|---|---|---|---|---|
| base | uni cover enc02 t58 t94 t28w | 1364 | 0.79 (+0%) | 1.30 (+0%) | +0.30 | -1.64 | 18 / 20 | 48 / 54 | 21 / 24 | 22 / 22 |
| delay+2 | uni cover enc02 t58 t94 t28w | 1364 | 0.79 (-1%) | 1.27 (-2%) | +0.30 | -1.59 | 18 / 20 | 48 / 54 | 21 / 24 | 22 / 22 |
| delay+4 | uni cover enc02 t58 t94 t28w | 1364 | 0.78 (-2%) | 1.25 (-3%) | +0.30 | -1.51 | 17 / 20 | 48 / 54 | 21 / 24 | 22 / 22 |
| kd0.8 | uni cover enc02 t58 t94 t28w | 1364 | 0.82 (+3%) | 1.29 (-1%) | +0.33 | -1.68 | 18 / 21 | 49 / 54 | 23 / 26 | 23 / 22 |
| hR0.8 | uni cover enc02 t58 t94 t28w | 1364 | 1.15 (+44%) | 1.30 (+1%) | -0.01 | -1.34 | 23 / 22 | 47 / 55 | 24 / 24 | 23 / 23 |
| aR0.8 | uni cover enc02 t58 t94 t28w | 1364 | 0.80 (+0%) | 1.28 (-1%) | +0.35 | -1.55 | 18 / 21 | 56 / 61 | 21 / 24 | 22 / 22 |
| legs0.9 | uni cover enc02 t58 t94 t28w | 1364 | 0.78 (-2%) | 1.73 (+33%) | +0.25 | -1.36 | 17 / 17 | 52 / 58 | 35 / 38 | 21 / 22 |
| hRfric3 | uni cover enc02 t58 t94 t28w | 1364 | 0.71 (-11%) | 1.30 (+0%) | +0.19 | -1.37 | 16 / 18 | 48 / 53 | 21 / 24 | 22 / 22 |
| hRfric8 | uni cover enc02 t58 t94 t28w | 1364 | 0.62 (-22%) | 1.30 (+0%) | +0.03 | -0.97 | 15 / 15 | 46 / 52 | 22 / 24 | 22 / 22 |
| hRfric15 | uni cover enc02 t58 t94 t28w | 1364 | 0.60 (-24%) | 1.30 (+1%) | -0.11 | -0.51 | 18 / 15 | 44 / 52 | 23 / 24 | 22 / 22 |
| hRdamp10 | uni cover enc02 t58 t94 t28w | 1364 | 0.70 (-12%) | 1.30 (+0%) | +0.20 | -1.31 | 16 / 17 | 47 / 53 | 21 / 24 | 22 / 22 |
| aRfric2 | uni cover enc02 t58 t94 t28w | 1364 | 0.79 (-0%) | 1.29 (-0%) | +0.27 | -1.63 | 17 / 19 | 48 / 53 | 21 / 24 | 23 / 22 |
| legsfric3 | uni cover enc02 t58 t94 t28w | 1364 | 0.68 (-14%) | 1.11 (-14%) | +0.17 | -1.25 | 15 / 16 | 47 / 53 | 18 / 20 | 18 / 16 |
| legsfric6 | uni cover enc02 t58 t94 t28w | 1364 | 0.62 (-22%) | 1.05 (-19%) | +0.07 | -0.93 | 14 / 14 | 46 / 52 | 19 / 18 | 17 / 16 |
| robotlike | uni cover enc02 t58 t94 t28w | 1364 | 0.67 (-15%) | 1.05 (-19%) | +0.19 | -1.16 | 15 / 18 | 47 / 53 | 20 / 21 | 17 / 17 |
| legsfric10 | uni cover enc02 t58 t94 t28w | 1364 | 0.62 (-22%) | 1.03 (-20%) | -0.02 | -0.67 | 15 / 13 | 46 / 51 | 22 / 18 | 19 / 17 |
| legsdamp5 | uni cover enc02 t58 t94 t28w | 1364 | 0.74 (-7%) | 1.30 (+1%) | +0.24 | -1.40 | 15 / 16 | 47 / 53 | 20 / 21 | 20 / 20 |
| fric6damp5 | uni cover enc02 t58 t94 t28w | 1364 | 0.63 (-20%) | 1.09 (-16%) | +0.03 | -0.86 | 14 / 13 | 46 / 52 | 23 / 19 | 18 / 17 |
| fric6delay4 | uni cover enc02 t58 t94 t28w | 1364 | 0.61 (-24%) | 1.00 (-23%) | +0.07 | -0.83 | 14 / 14 | 46 / 52 | 21 / 19 | 17 / 16 |
| hipsfric6 | uni cover enc02 t58 t94 t28w | 1364 | 0.62 (-22%) | 1.17 (-10%) | +0.07 | -0.97 | 15 / 16 | 46 / 52 | 22 / 24 | 17 / 17 |
| kneefric6 | uni cover enc02 t58 t94 t28w | 1364 | 0.80 (+0%) | 1.24 (-4%) | +0.30 | -1.58 | 17 / 18 | 48 / 53 | 18 / 19 | 22 / 21 |
| anklefric2 | uni cover enc02 t58 t94 t28w | 1364 | 0.79 (-1%) | 1.23 (-5%) | +0.27 | -1.63 | 17 / 19 | 47 / 53 | 20 / 23 | 22 / 20 |
| nocap | uni cover enc02 t58 t94 t28w | 1364 | 0.87 (+10%) | 1.30 (+0%) | +0.33 | -1.89 | 19 / 20 | 47 / 53 | 21 / 25 | 22 / 22 |
| cap1.0 | uni cover enc02 t58 t94 t28w | 1364 | 0.87 (+10%) | 1.30 (+0%) | +0.33 | -1.89 | 19 / 20 | 47 / 53 | 21 / 25 | 22 / 22 |

![open loop](../logs/replay/actuator_id/fig4_openloop_scan.png)

- **Base rig.** From the robot's own state with the robot's own commands, the rig diverges as follows:

  | horizon | roll rms | pitch rms |
  |---|---|---|
  | 0.05 s | 0.23 deg | 0.15 deg |
  | 0.1 s | 0.43 deg | 0.37 deg |
  | 0.2 s | 0.79 deg | 1.30 deg |
  | 0.3 s | 1.13 deg | 2.54 deg |

  In right steps the sim rolls 1.6 deg further left-side-down than the robot within 0.2 s; in left steps 0.3 deg further right.
  In both cases the sim's body gives way where the robot held its lean.
- **A weaker actuator is rejected.** Hip-roll torque x0.8: roll +44 %. Ankle roll x0.8: the ankle angles get 15 % worse. Legs
  x0.9: pitch +33 %.
- **Friction is what helps:**
  - Hip roll: 3 Nm gives roll -11 %, 8 Nm -22 %, 15 Nm -24 %.
  - All hip joints 6 Nm: roll -22 %, pitch -10 %. Knee only or ankle only: about 0 for roll.
  - Legs at 6 Nm (hips and knees) and 2 Nm (ankles): roll -22 %, pitch -19 %, hip roll angle error -21 % (L) / -29 % (R).
  - Adding 8 ms delay (fric6delay4) is the best set: roll -24 %, pitch -23 %. At 0.3 s, roll 0.86 vs 1.13 deg and pitch 1.93 vs
    2.54 deg.
  - Viscous damping alone helps less: hip roll 10 Nm s/rad -12 %, legs 5 Nm s/rad -7 %.
- **The other knobs are small.** Delay alone: -2 % roll, -3 % pitch. kd x0.8: +3 %.
- **The cap matters only in its episodes.** Without the cap (or at 1.0x limits) roll gets +10 % and the right-step divergence
  -1.89 vs -1.64 deg. In enc02 the L hip-roll angle error goes 15 -> 25 mrad. The robot's motion is consistent with the cap
  having acted in those episodes.

### 6. The sim side as it is recorded today
The closed-loop replays record no targets, torques, joint velocities or actions:
- state.bin holds the base pose and the 27 joint angles at 50 Hz;
- rows.csv holds base and gait summaries;
- rig.log holds the 1 Hz TAU CAP lines.

The rig's actuator is known by construction (unitree_sdk2_bridge.h `pd_from`, the lock-step FIFO in main.cc):
$$\tau = clip(k_p\,(q_{cmd}(t - 4\,ms) - q) - k_d\,\dot q,\ \pm actuatorfrcrange)$$
On top of that, the MJCF adds per joint: damping 1 Nm s/rad, frictionloss 0.2 Nm, and armature 0.160 kg m² (hips, knees) /
0.010 kg m² (ankles). The rig's tau_est is `ctrl`. So the sim column of the per-joint table is exact without a recording:
delay 4 ms, kp 1, kd 1 (+1 passive), F 0.2 Nm. Only the cap binding (rig.log) and the demand (state.bin rebuild) had to be
measured.

## Proposed sim changes (not applied)
1. **Joint Coulomb friction (MJCF `frictionloss`, now 0.2 Nm on every joint):**
   - hips (yaw, pitch, roll): **6 Nm** (plausible 3-15);
   - knees: **3-6 Nm**;
   - ankles: **1-2 Nm**.

   Evidence: open-loop roll error -22 %, pitch -19 % at 0.2 s on all 6 runs. For the hip roll, 8 and 15 Nm are about equal, and
   below 3 Nm half the gain is lost. Caveat: the swing-leg ID bounds hip-roll Coulomb friction in SWING to about 2 Nm. The
   resistance the open loop needs is therefore a stance / load-dependent one: gear friction grows with the transmitted torque,
   tens of Nm in stance. It could also be a stand-in for anything else that resists stance motion over 0.2 s (sole and floor
   compliance, the body's mass model). A constant frictionloss is the closest MJCF knob, and a closed-loop replay must confirm it
   before it goes into training. Since it would also be a training-plant change, the training model (`IdealPDActuatorCfg`,
   no friction) is the place it ultimately has to go, or into friction domain randomization.
2. **Wire delay (`SIM_LOCKSTEP_ACT_DELAY_FRAMES`): 2 -> 4-6 frames (8-12 ms).** The measured loop is 11.5-12 ms from the state
   the policy saw to the torque, against the rig's 4 ms. The open-loop effect at 0.2 s is small (-2 to -3 %); the closed-loop
   effect is untested. Uncertainty: +-1 frame.
3. **Observation delay on the M107 joints** (a rig change, propose only): the hip and knee reported q is about 5-6 ms (3 frames)
   behind the q the motor's PD uses, and their dq a further ~6 ms. The rig's lowstate is exact. A per-joint lowstate FIFO of 3
   frames on q and 6 on dq for joints 0-3 and 6-9 would match it. This is also a training randomization candidate.
4. **kp: no change.** Hips and knees are within 1.4 %. The ankles' +3.5-5.6 % is optional (40 -> 41.5, +-0.5) and worth
   under 0.5 Nm.
5. **kd: no change.** The motors apply 0.78-0.89x on hips and knees, but kd x0.8 made the open loop 3 % worse. An optional
   hip-roll MJCF damping of 1 -> 4 Nm s/rad (plausible 1-8) follows from the swing viscous term; open loop -12 % at 10.
6. **Cap: no change to the rule.** The rig and the robot log ticks of different length (2 ms vs 1 ms). Printing the binding in
   ms, or the tick rate, would stop the 2x misreading.

## What is not identified, and the recording that would fix it
- **Friction in stance and load-dependent friction.** There is no contact force, so there is no stance inverse dynamics. Swing
  gives |F| up to about 2 Nm with CIs of +-2-3 Nm. Fix: a fixed-base test with the robot hung on the gantry (as in bag 114112).
  Per leg joint, give target steps and chirps at 2-3 amplitudes, both directions, with and without a known added load (a weight
  on the shank). Record the same bag topics. This separates Coulomb, viscous, delay and output-torque gain per joint with known
  link inertia, with no contact model in the way.
- **What the open-loop "friction" physically is.** Joint friction, sole and floor compliance, and inertia errors all resist
  stance motion alike over 0.2 s. The gantry test isolates the joint part.
- **Output torque per tau_est, and the torque constant, in stance.** Swing gives 1.03-1.04 +- about 0.2 at low torque only.
- **How the 8.5 ms divides** between the Bridge tick, DDS to the robot, its internal bus and the state path back. Only the sum is
  seen, though the loop delay from observation to torque is identified. Fix: the robot-side lowcmd receive stamp, if the firmware
  exposes one.
- **The sim's actual actions.** They were rebuilt (r 0.90-0.99 against the robot's logged ones), not recorded. Fix, with no rig
  code change: record a rosbag of the same topics in the replay container and run `actuator_id.py robot` / `demand` on it
  unchanged. The topics are `/BridgeModule/joints_imu_b`, `/BridgeModule/joint_set_body`, `/MovementModule/policy_io`,
  `/MovementModule/cmd_applied` and `/MovementModule/policy_active`. bag_read reads it, and the tool runs on the module stamps,
  which are sim time in lock-step. That recording would also give the sim's own PD-law fit as a check of the method: it should
  return 4 ms, kp 1, kd 1.
- **Hip pitch in swing** (R² 0.39-0.52) and the knee / ankle slopes above 1 (model inertia or linkage). Not resolved.

## Files
- `tools/actuator_id.py` with subcommands `robot`, `demand` (isaacsim env, for onnxruntime), `openloop`, `invdyn` and `report`.
- `logs/replay/actuator_id/` (local only: `logs/` is gitignored, so the four figures above are not in git):
  - `robot_<tag>.json`, `demand_<tag>.json` (+ `.npz`), `openloop_<tag>.json`, `invdyn_<tag>.json`;
  - `summary.json`, `summary_tables.md`;
  - `fig1_pd_law.png`, `fig2_cap_share.png`, `fig3_demand_phase.png`, `fig4_openloop_scan.png`.
