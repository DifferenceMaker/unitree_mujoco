# Torque economy: what training does, what the policies use, what a "save torque" term would cost (2026-11-25)

## Question
The Bridge clamps each leg PD target to $q \pm 0.6\,\tau_{lim}/k_p$ ("TAU CAP"). The operator wants the cap gone and the policy
trained to use little torque instead. This page gives the facts for that design:
1. what training does today (actuators, timing, randomisation, every torque-related term and its income);
2. how much torque the walk policies actually use, robot vs the closed-loop sim;
3. what each candidate term would cost t58, next to the incomes of the existing terms.

Nothing was trained, launched or changed. Numbers come from `tools/torque_stats.py` (new) on the 8 walk runs of
`results/ACTUATOR_ID_2026-11-24.md`.

## Verdict
1. **Training has no delay, no cap and no torque-vs-limit term.** Legs are `IdealPDActuator`: the PD runs in Python every 5 ms
   physics step and is clipped at the FULL limit (200 / 300 / 60 / 40 Nm). The action acts from the first physics step after the
   observation (0 ms; the robot needs about 12 ms). Torque is priced today only by `knee_torque_cap` (linear above 100 Nm, knees,
   w −0.2, income −0.27/s), `lateral_torque_standing` (L2 at zero command, w −3, −0.21/s) and `energy` (gated power, w −0.01,
   −3.67/s).
2. **The policies run far below the limits almost all the time.** The demanded torque $k_p(u-q)$ has its p99 at or below 0.53
   of the limit on every leg joint (0.09 hip yaw ... 0.53 R ankle roll; robot, median over 8 runs). It passes 0.6 for 0.25-0.54 %
   of the walk window on the hip rolls, ankle rolls and L ankle pitch, and for at most 0.06 % on every other joint.
3. **The excursions are short and concentrated.** They are 20-200 ms episodes, mostly in the 2 s after a walk command ends ("stop":
   6 % of the time, L hip roll p99 0.95 x the limit) and in right turns and right steps. The longest stretch above 0.6 x the limit
   is 333 ms (L knee); above 1.0 it is 120 ms (t58, L hip roll). The largest demand is 1.71 x the limit (342 Nm, L hip roll).
4. **Far from the summer overload.** The 10 s I²t, $I_{10} = \max_t \frac{1}{10} \int_{t-10}^{t} (\tau/\tau_{lim})^2 dt$, peaks
   at 0.134 (t58 L hip roll, demanded). The 07-15 incident (250 Nm for 35 s) is $(250/200)^2 = 1.56$, 12x higher.
5. **The sim does not reproduce the robot's L hip-roll excursions.** The rig binds the L hip roll for 0.21 s (0.12 s with a 12 ms
   delay) in the same 1 072 s where the robot binds for 5.78 s. The R hip roll binds in the rig for 0.3-0.4x the robot's time, the
   ankles for 0.4-3.5x.
6. **Recommended term: a squared hinge at alpha = 0.6 on the DEMANDED torque $k_p(u-q)$, w ≈ 100 (grip range 50-300).** On
   today's t58 it reads 0.0018/s at w = 1 (0.0022/s with the training noise), so −0.2/s at w = 100: the size of `knee_torque_cap`.
   A hinge at 0.4 or 0.5 taxes the normal operating band; plain L2 and power are mostly a cost on standing and walking themselves.

## Part 1. What training does today

### 1.1 Lineage
- t58's task is `Unitree-H1_2-LM7U` plus the job edit `s5_env_cfg.study_s5(...)` with its nine levers (milestone `overrides.json`).
  LM7U = `balance_env_cfg.RobotEnvCfg` + `_lm7_stack` + `_make_lm7u` (`h1_2/lm7u_env_cfg.py:56-58`, `:133-138`). The resolved
  config is `milestone_checkpoints/s5_stillness_t58_2026-11-21/params/env.yaml` (below: ENV).
- s6 (`s6_env_cfg.py:114-132`, `scripts/study/space_s6.yaml`) changes four weights, the per-joint encoder band and the iteration
  count (4000). It changes **no** actuator, timing, push, mass, torque, energy, limit or contact term.
- The LM7U trunk itself has no energy term (assert at `lm7u_env_cfg.py:51`). t58's `energy_cmd_gated` −0.01, moving_scale 0.5
  (ENV:2372-2401) is the form of `gene_g2` (`lm7u_env_cfg.py:75-76`), added later in the lineage (the stage was not traced). Likewise
  `feet_clearance` is 12 in the trunk (`:50`) and 0.0 in ENV:1877 (`feet_swing` 12 carries the swing). The yaml is what trained.

### 1.2 Actuator model (ENV and `assets/robots/unitree.py`, identical)

| group | class | kp | kd | effort_limit Nm | velocity_limit rad/s | armature kg m² | ENV line / unitree.py |
|---|---|---|---|---|---|---|---|
| hip yaw | IdealPDActuator | 200 | 2.5 | 200 | 23 | 0.0633 | 186 / 777 |
| hip pitch + roll | IdealPDActuator | 200 | 2.5 | 200 | 23 | 0.1605 | 200 / 782 |
| knee | IdealPDActuator | 300 | 4.0 | 300 | 14 | 0.1605 | 215 / 787 |
| ankle pitch | IdealPDActuator | 40 | 2.0 | 60 | 9 | 0.0102 | 229 / 797 |
| ankle roll | IdealPDActuator | 40 | 2.0 | 40 | 9 | 0.0102 | 243 / 802 |
| torso | IdealPDActuator | 300 | 6.0 | 200 | 23 | 0.0633 | 257 / 807 |

- `effort_limit_sim`, `velocity_limit_sim`, `friction`, `dynamic_friction` and `viscous_friction` are all null. For an explicit
  actuator a null `effort_limit_sim` becomes 1e9 (`IsaacLab/.../actuators/actuator_base.py:106`, `:174-175`). Joint friction then
  comes from the USD; the URDF (`h1_2_comx06_hand790.urdf`) has no `<dynamics>` tag, so it is presumably 0 (not checked at runtime).
- Not randomised: kp, kd, joint friction, armature, centre of mass. `randomize_motor_strength` exists with scale (1, 1) = off
  (ENV:1009).
- Unused but present: `UnitreeActuator(DelayedPDActuator)` with a torque-speed curve and friction
  (`assets/robots/unitree_actuators.py:11-89`), Isaac Lab `DelayedPDActuator` (`actuator_pd.py:310`), `DCMotor` (`:203`).

**How Isaac Lab applies the limit** (installed `isaaclab` 0.54.3, commit 4df6560e; h200vm's copy not verified):
- `actuator_pd.py:193`: `computed_effort = stiffness * error_pos + damping * error_vel + joint_efforts`, i.e.
  $\tau = k_p (q^* - q) - k_d \dot q$ (the leg feed-forward is 0; the gravity feed-forward is on the arms only, `mdp/lm7j.py:215-222`).
- `actuator_pd.py:195` + `actuator_base.py:381`: `applied_effort = torch.clip(computed_effort, -effort_limit, effort_limit)`.
- `articulation.py:1767-1772`: PhysX drive gains are set to 0 and its effort limit to 1e9; the clipped torque goes in as a joint
  force. So the training clip is on the TOTAL torque at 1.0 x the limit; the Bridge clips the P term at 0.6 x.
- `data.computed_torque` is the unclipped PD torque, `data.applied_torque` the clipped one (`articulation.py:1900-1901`). For
  IdealPD both are exact (the "implicit actuator approximation" caveat does not apply). Every torque reward reads
  `applied_torque`. The policy does not observe torque; the critic does (`joint_effort`).

Worked: hip roll, target 0.75 rad past q. Training applies $\min(200 \cdot 0.75, 200) = 150$ Nm. The robot's Bridge sends
$q + 0.6$, so $200 \cdot 0.6 = 120$ Nm. Training allows 1/0.6 = 1.67x the robot's P-term torque.

### 1.3 Timing
- sim dt 0.005 s (ENV:21), decimation 4 (ENV:84): the policy runs at 50 Hz, the PD at 200 Hz. Episode 60 s (ENV:1332).
- **Delays: none.** No delay, latency or lag key in ENV; policy observation `history_length` null; IdealPD has no buffer. Unused
  delay code exists: `RobustJointPositionAction.max_lag_steps` (`mdp/dr.py:104-142`), `joint_pos/vel_rel_delayed`
  (`mdp/lm7e.py:283-312`).
- **Delay by construction:** `manager_based_rl_env.py:173` processes the action once; the decimation loop (`:182-189`) calls
  `apply_action`, `write_data_to_sim` (the PD from fresh state) and `sim.step` four times; the next observation is computed after
  the loop. So the action computed from the observation of step k acts from the FIRST physics step of step k+1: 0 physics steps,
  0 ms, held for 20 ms. The robot: obs age 3.3 ms + command delay 8.5 ms ≈ 12 ms (ACTUATOR_ID).
- The reward reads the torque of the 4th substep only (one sample per 20 ms). A torque episode shorter than 20 ms can be missed.
  The robot's median episode above 0.6 x the limit is 27-51 ms.

### 1.4 Randomisation that touches actuators or the body

| event | function | mode | range | ENV line |
|---|---|---|---|---|
| physics_material | randomize_rigid_body_material | startup | friction 0.8-1.2 | 901 |
| add_base_mass | randomize_rigid_body_mass (torso) | startup | (0, 0) = off | 941 |
| add_hand_payload | randomize_rigid_body_mass (wrists) | reset | +0..3 kg | 975 |
| randomize_motor_strength | randomize_actuator_gains | reset | (1, 1) = off | 1009 |
| push_robot | push_by_setting_velocity | every 8-12 s | ±1.5 m/s per axis (curriculum, ENV:2693) | 1096 |
| sustained_push_apply | apply_sustained_external_force (torso) | every 15-25 s | 0-50 N for 2-4 s (curriculum, ENV:2706) | 1112 |
| micro_push | push_by_setting_velocity | every 1-3 s | ±0.15 m/s | 1270 |
| encoder_offset | dr.randomize_encoder_offset | reset | U(±0.015) rad, 13 leg + torso joints | 1286 |

- s6 encoder genes: ankle pitch 0.020-0.038, hip roll 0.020-0.025, floor 0.010-0.020 rad (`space_s6.yaml:101-103`), other joints
  $b_j = \max(k\,r_j, floor)$ (`s6_bands.py:44-55`). The offset is added to the observation and subtracted from the target.
- Pushes start at the top of their curriculum under `--resume_curriculum` (`s5_env_cfg.py:31-32`). A ±1.5 m/s push needs large
  leg torque to recover; none of the robot runs below has pushes.

### 1.5 The ledger: every term near torque, and the scale they live on
Isaac adds $w\,f\,\Delta t$ per step ($\Delta t$ = 0.02 s) and logs the episode sum divided by 60 s
(`reward_manager.py:120`, `:150`). So the logged income is a rate per second: $E = w\,\bar f$, with $\bar f$ the mean of the term
per sample. Worked: `knee_torque_cap` $E = -0.2 \cdot 1.38 = -0.27$/s.

Source: `aspired-isaac-lab/studies/s5_stillness.json`, trial 58, `user_attrs.train_income`. These are the LAST iteration (181145),
not the pick 180950; the raw training log stays on h200vm (MILESTONE.md:7-8). Final train std 0.47.

| term | function (file:line) | params | weight | income /s | touches |
|---|---|---|---|---|---|
| knee_torque_cap | rewards.py:1237 joint_torque_over_limit: sum max(0, abs(applied) − limit_nm) | knees, 100 Nm | −0.2 | −0.272 | torque (linear hinge, Nm) |
| lateral_torque_standing | lm7j.py:346 lateral_torque_l2_standing: sum (applied/100)², zero command only | hip roll + yaw, ankle roll | −3.0 | −0.215 | torque (L2, standing) |
| energy | lm7u.py:33 energy_cmd_gated: sum abs(qd) abs(applied), x0.5 when moving | all 27 joints | −0.01 | −3.670 | power |
| action_rate | IL rewards.py:252 action_rate_l2 | 27 actions | −0.647 | −9.196 | action rate |
| action_cap | rewards.py:1018 action_magnitude_over: squared hinge on abs(a) above 1.5, excess ≤ 5 | | −0.05 | −0.134 | action size |
| joint_acc | IL rewards.py:168 joint_acc_l2 | legs + torso | −1.39e-7 | −0.027 | joint acceleration |
| joint_vel_reg | IL rewards.py:156 joint_vel_l2 | all joints | −0.01 | −1.847 | joint velocity |
| dof_pos_limits | IL rewards.py:189 joint_pos_limits | legs + torso, soft 0.9 | −100 | −0.035 | position limits |
| feet_force_cap | IL rewards.py:288 contact_forces | feet, 1000 N | −0.0162 | −0.496 | contact force |
| undesired_contacts | IL rewards.py:267 | torso, hips, knees, 1 N | −1.125 | −0.002 | contact |
| feet_slide | velocity mdp rewards.py:71 | contact > 1 N | −2.0 | −0.230 | feet slide |
| arm_motion_walking | lm7j.py:284 | 8 arm joints, walking | −0.886 | −2.759 | joint velocity |

For scale, the largest other terms: alive +29.56, feet_swing +4.06, track_lin_vel_xy +3.90, track_ang_vel_z +3.21, gait +2.15,
joint_deviation_arms −4.53, track_yaw_l1 −2.77, track_yaw −1.71. Positive sum +51.52/s, negative −29.27/s, net +22.25/s. The two
torque terms together are −0.49/s, 1.6 % of the negative sum.

What the incomes imply (mean per sample = income / (w x 0.985 episode completeness)):
- knee_torque_cap: 1.38 Nm of summed knee torque above 100 Nm, on average.
- lateral_torque_standing: 0.073 (one hip roll at 27 Nm gives 0.073).
- energy: $3.67 / (0.01 \cdot 0.985) = 372$ W of gated power. The robot's gated power for t58 is 29 W over its runs (61 W
  walking). Training power is about 13x the deployed gait: exploration noise and pushes, not the gait.
- action_rate: $\sum (\Delta a)^2 \approx 14.4$; exploration noise alone gives $2\sigma^2 N = 2 \cdot 0.47^2 \cdot 27 = 11.9$.

**Torque terms that exist but t58 does not use:**

| function | where | what it computes |
|---|---|---|
| joint_torques_l2 | IL envs/mdp/rewards.py:137 | sum applied_torque² |
| applied_torque_limits | IL rewards.py:233 | sum abs(applied − computed) = the torque the clip removed |
| joint_vel_limits | IL rewards.py:206 | hinge on abs(qd) above a soft velocity limit |
| action_l2 | IL rewards.py:257 | sum a² |
| energy (plain) | mdp/rewards.py:22 | sum abs(qd) abs(qfrc) |
| energy_per_distance | mdp/lm7u.py:48 | power x v_floor / commanded speed |
| action_smoothness_2nd | mdp/liedown.py:207 | sum (a − 2 a_prev + a_prev2)² |
| hiproll_over_cap (a use of joint_torque_over_limit) | h1_2/balance_env_cfg_desk5.py:69 | hip roll above 80 Nm, w −0.2 (desk line) |

Isaac Lab's mdp has no power term. **No existing term prices torque relative to the limit, and nothing reads `computed_torque`.**

### 1.6 Design laws that constrain a torque term
- **R2** (RL_BIBLE.md:60-85): "what does a perfectly-behaving robot pay per step? If the answer isn't ~zero, it's a cost." Reserve
  penalties for "joint burnout"; "a hinge below the legitimate operating load is a cost wearing a constraint's clothes".
  `hiproll_over_cap` (above 80 Nm) is cited as correctly shaped.
- **Link 3** (RL_BIBLE.md:385-388): "a clamp is a zero-gradient plateau. Once saturated, doing more of the bad thing is free." Rare
  huge penalties inflate std(A) and crush everyone else's advantage.
- **R14** (:295-301): every term bounded and NaN-safe.
- **R21** (:217-243): check whether torque saturates (the arms sat at exactly 60 Nm).
- **R22** (:245-258): compare the positive and negative sums.
- **R25** (:641-656): read the Episode_Reward ledger before modelling.
- **R26** (:666-679): on income-changing deltas σ drifts until a spike; hinge deltas (earn ~0) survive warmstart.
- **R32** (:726-732): gate only on the observed command, never on hidden state.
- **R33** (:734-741): judge a hinge by where the quantity settles, not by its income; an L2 paid at many times its weight is a fee.
- **R35** (:753-758): the plant outranks the reward.
- **R37** (:770-777): "a crouch costs continuous knee torque and straight legs do not, so scratch policies stand straight ... and
  FELL FORWARD on hardware."
- **R38** (:779-783): energy at −0.01 is visible on hardware and not over-dosed.
- Memory notes: `lever-grip-check` (the training income must move with an exam metric; action_rate is ~90 % a noise tax);
  `testable-lever-rule` (name the exam metric first); `never-judge-a-hinge-by-its-income`; `never-gate-a-reward-on-unobservable-state`;
  `the-lean-is-the-ledgers-optimum` (standing straight is worth ~2.5 % of income; the leg work to hold it costs more);
  `crouch-was-inherited-not-rewarded` (scratch: 5-8x the knee deviation at half the knee torque);
  `policy-commands-past-joint-limits-by-design` (set thresholds from the measured distribution, not from the limit).
- History in code: `joint_torque_over_limit` docstring (`mdp/rewards.py:1242-1248`): "blanket tau^2 (latloop) punished it and the
  policy could not stand"; the 35-70 Nm functional band must stay free. `lm7u.py:3-5`: "a flat power price stopped the walk three
  times."

## Part 2. How much torque the policies use

### 2.1 Definitions and data
- **Reported** $\tau_{est}$: the driver's current-based estimate (robot bag, 483 Hz, resampled to 1 kHz). It contains the cap: the
  P term never exceeds $0.6\,\tau_{lim}$; only the kd term pushes it past (hip roll max 0.65-0.66 x, ankle roll up to 1.25 x at
  impacts).
- **Demanded** $k_p(u - q)$: the P term BEFORE the cap. $u$ is the target the Bridge setter holds after its slew (rebuilt at 1 kHz
  by `actuator_id.bridge_wire`), $q$ the measured angle. The cap binds exactly when $|k_p(u-q)| > 0.6\,\tau_{lim}$. Worked: L hip
  roll $u - q = 1.71$ rad gives 342 Nm = 1.71 x the limit; the wire got 120 Nm.
- **Isaac-equivalent** $\min(\max(k_p(u-q) - k_d\dot q, -\tau_{lim}), \tau_{lim})$: what the training actuator would apply for the
  same target and state.
- **Sim:** the replays record no torque and no action. The demand is rebuilt at the 50 Hz policy frames (the same ONNX on the sim's
  own state.bin, `actuator_id.Policy.rollout`) as $k_p(u_k - q_k)$. The robot is given on the same 50 Hz frames too (logged
  action, observed q), so robot and sim sit on one definition. Two sim sets: **zero** = the rig as the exam runs it (4 ms wire
  delay; state.bin for uni, cover, enc02, t28w), **d6** = the same replay with a 12 ms wire delay, the robot's measured loop
  (state.bin for all 8). The sim's exact cap binding comes from its rig.log TAU CAP ticks (2 ms each).
- **Knee clip.** The action clip [0.45, 2.5] rad on the knee target (deploy.yaml and training) is applied in the rebuild. The
  walk policies hold the knee target ON the 0.45 floor in 81-97 % of walking frames (robot), 95 % in the sim (t58): the raw
  action asks for a straighter knee than allowed.
- **Phases:** the user command's dominant axis. "stop" = the first 2 s of a zero command after a moving one; "quiet" = the rest of
  the stand. Robot runs are 72 % quiet stand, 6 % stop, 22 % moving (775 / 68 / 229 s).
- Runs: uni, cover, surg1, surg2, enc02, t58, t94, t28w (1 072 s of walk window).

### 2.2 Per joint, robot, all 8 runs (median over runs; max = max over runs)

| joint | lim Nm | reported rms (x lim) | reported mean abs Nm | reported p99 | demanded p95 | demanded p99 | demanded max | % time > 0.6 | % > 0.8 | % > 1.0 | episodes > 0.6 (8 runs) | episode median ms | LONGEST ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| L hip yaw | 200 | 0.03 | 5.0 | 0.08 | 0.06 | 0.09 | 0.27 | 0.00 | 0.000 | 0.000 | 0 | - | 0 |
| L hip pitch | 200 | 0.08 | 10.5 | 0.31 | 0.18 | 0.32 | 0.69 | 0.01 | 0.000 | 0.000 | 5 | 17 | 30 |
| L hip roll | 200 | 0.11 | 12.6 | 0.51 | 0.29 | 0.51 | 1.71 | 0.54 | 0.162 | 0.088 | 98 | 46 | 198 |
| L knee | 300 | 0.13 | 35.2 | 0.28 | 0.22 | 0.30 | 1.00 | 0.00 | 0.000 | 0.000 | 5 | 23 | 333 |
| L ankle pitch | 60 | 0.25 | 12.6 | 0.53 | 0.35 | 0.51 | 0.85 | 0.29 | 0.000 | 0.000 | 54 | 51 | 279 |
| L ankle roll | 40 | 0.12 | 2.6 | 0.48 | 0.28 | 0.46 | 0.92 | 0.25 | 0.005 | 0.000 | 75 | 36 | 156 |
| R hip yaw | 200 | 0.03 | 4.9 | 0.08 | 0.06 | 0.09 | 0.26 | 0.00 | 0.000 | 0.000 | 0 | - | 0 |
| R hip pitch | 200 | 0.06 | 9.3 | 0.28 | 0.15 | 0.29 | 0.87 | 0.00 | 0.000 | 0.000 | 10 | 7 | 41 |
| R hip roll | 200 | 0.12 | 14.3 | 0.49 | 0.30 | 0.50 | 1.31 | 0.47 | 0.049 | 0.000 | 94 | 31 | 190 |
| R knee | 300 | 0.16 | 44.7 | 0.33 | 0.27 | 0.34 | 0.83 | 0.01 | 0.000 | 0.000 | 8 | 50 | 186 |
| R ankle pitch | 60 | 0.19 | 9.6 | 0.48 | 0.33 | 0.45 | 0.77 | 0.06 | 0.000 | 0.000 | 16 | 49 | 128 |
| R ankle roll | 40 | 0.16 | 3.8 | 0.52 | 0.36 | 0.53 | 1.01 | 0.38 | 0.000 | 0.000 | 79 | 27 | 203 |
| torso | 200 | 0.01 | 1.6 | 0.04 | 0.03 | 0.05 | 0.23 | 0.00 | 0.000 | 0.000 | 0 | - | 0 |

- **Every p99 is at or below 0.53 of the limit.** The excess is in the last 0.1-0.5 % of the time.
- **Above 1.0 x the limit:** L hip roll 0.088 % of walking (median), longest 120 ms (t58); R hip roll longest 93 ms (uni).
- **The largest episode** (uni, figure 3 right): 342 Nm demanded on the L hip roll 0.44 s after a right step (vy −0.3) ended; the
  motor gave 120 Nm.

Per run, demanded p99 / max (x lim), % of walking time above 0.6:

| run | walk s | LhR | RhR | Lkn | Rkn | LaP | RaP | LaR | RaR |
|---|---|---|---|---|---|---|---|---|---|
| uni | 255 | 0.51 / 1.71, 0.53% | 0.56 / 1.25, 0.72% | 0.32 / 1.00, 0.14% | 0.34 / 0.63, 0.02% | 0.51 / 0.71, 0.30% | 0.46 / 0.68, 0.03% | 0.55 / 0.90, 0.53% | 0.53 / 0.87, 0.49% |
| cover | 171 | 0.41 / 1.30, 0.36% | 0.44 / 1.01, 0.26% | 0.27 / 0.48, 0.00% | 0.30 / 0.66, 0.04% | 0.42 / 0.69, 0.21% | 0.40 / 0.59, 0.00% | 0.45 / 0.92, 0.33% | 0.46 / 0.72, 0.14% |
| surg1 | 78 | 0.50 / 0.78, 0.10% | 0.48 / 0.87, 0.50% | 0.27 / 0.37, 0.00% | 0.26 / 0.31, 0.00% | 0.57 / 0.65, 0.71% | 0.38 / 0.50, 0.00% | 0.42 / 0.58, 0.00% | 0.52 / 0.74, 0.30% |
| surg2 | 38 | 0.60 / 0.92, 0.95% | 0.77 / 1.31, 1.71% | 0.34 / 0.50, 0.00% | 0.31 / 0.43, 0.00% | 0.58 / 0.63, 0.28% | 0.49 / 0.73, 0.22% | 0.55 / 0.77, 0.39% | 0.59 / 0.81, 0.91% |
| enc02 | 163 | 0.51 / 1.19, 0.55% | 0.44 / 0.65, 0.02% | 0.29 / 0.52, 0.00% | 0.33 / 0.60, 0.00% | 0.53 / 0.71, 0.47% | 0.45 / 0.67, 0.03% | 0.46 / 0.76, 0.08% | 0.46 / 0.70, 0.04% |
| t58 | 137 | 0.56 / 1.54, 0.89% | 0.51 / 0.83, 0.45% | 0.31 / 0.60, 0.00% | 0.38 / 0.70, 0.22% | 0.41 / 0.67, 0.16% | 0.52 / 0.65, 0.08% | 0.47 / 0.83, 0.17% | 0.53 / 1.01, 0.53% |
| t94 | 76 | 0.63 / 1.20, 1.22% | 0.59 / 0.94, 0.84% | 0.28 / 0.48, 0.00% | 0.37 / 0.83, 0.24% | 0.51 / 0.62, 0.25% | 0.40 / 0.77, 0.22% | 0.50 / 0.70, 0.16% | 0.56 / 0.76, 0.45% |
| t28w | 154 | 0.41 / 0.78, 0.22% | 0.42 / 0.74, 0.13% | 0.34 / 0.81, 0.04% | 0.35 / 0.59, 0.00% | 0.50 / 0.85, 0.38% | 0.51 / 0.72, 0.14% | 0.46 / 0.81, 0.44% | 0.50 / 0.71, 0.20% |

![demand vs limit](../logs/replay/torque_stats/fig1_demand_vs_limit.png)

### 2.3 Robot vs sim
Seconds with the demand above 0.6 x the limit (= cap binding): robot 1 kHz rebuild / sim zero rig.log / sim d6 rig.log.

| run | LhR | RhR | LaR | RaR | LaP | RaP | Lkn | Rkn |
|---|---|---|---|---|---|---|---|---|
| uni | 1.35 / 0.13 / 0.10 | 1.85 / 0.49 / 0.57 | 1.34 / 0.54 / 1.30 | 1.26 / 0.36 / 0.76 | 0.77 / 0.97 / 2.29 | 0.07 / 1.40 / 1.52 | 0.35 / 0 / 0 | 0.04 / 0 / 0.09 |
| cover | 0.61 / 0.04 / 0 | 0.45 / 0.12 / 0.29 | 0.56 / 0.18 / 0.06 | 0.24 / 0 / 0.14 | 0.36 / 0 / 0.82 | 0 / 0.05 / 0.58 | 0 / 0 / 0 | 0.06 / 0 / 0 |
| surg1 | 0.08 / 0 / 0 | 0.39 / 0.04 / 0.12 | 0 / 0.07 / 0.12 | 0.23 / 0.11 / 0.14 | 0.55 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| surg2 | 0.36 / 0 / 0 | 0.65 / 0 / 0 | 0.15 / 0 / 0.06 | 0.34 / 0.52 / 0.32 | 0.11 / 0 / 0 | 0.08 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| enc02 | 0.90 / 0.04 / 0 | 0.04 / 0 / 0.05 | 0.13 / 0.49 / 1.21 | 0.07 / 0.12 / 0.10 | 0.76 / 0.38 / 0.38 | 0.04 / 0.10 / 0.28 | 0 / 0 / 0 | 0 / 0 / 0 |
| t58 | 1.21 / 0 / 0 | 0.61 / 0.15 / 0.23 | 0.23 / 0.47 / 0.37 | 0.73 / 0.07 / 0.13 | 0.23 / 0.04 / 0 | 0.12 / 0.05 / 0 | 0 / 0 / 0 | 0.30 / 0 / 0 |
| t94 | 0.93 / 0 / 0.02 | 0.64 / 0.41 / 0.53 | 0.13 / 0.03 / 0.21 | 0.35 / 0.20 / 1.32 | 0.19 / 0 / 0.04 | 0.16 / 0 / 0 | 0 / 0 / 0 | 0.19 / 0 / 0 |
| t28w | 0.34 / 0 / 0 | 0.19 / 0.17 / 0.14 | 0.68 / 0.62 / 0.43 | 0.31 / 0.14 / 0.23 | 0.59 / 0.11 / 0.30 | 0.22 / 0.17 / 0.06 | 0.06 / 0 / 0 | 0 / 0 / 0 |
| **total (1 072 s)** | **5.78 / 0.21 / 0.12** | **4.82 / 1.38 / 1.95** | 3.22 / 2.38 / 3.76 | 3.53 / 1.53 / 3.13 | 3.56 / 1.49 / 3.83 | 0.69 / 1.78 / 2.44 | 0.41 / 0 / 0 | 0.58 / 0 / 0.09 |

- **L hip roll: the robot binds 28x (zero) to 48x (d6) longer than the sim.** R hip roll 3.5x / 2.5x. The ankles: robot / sim
  0.9-2.4x, except R ankle pitch, which binds 2.6-3.5x MORE in the sim. Adding the robot's 12 ms delay does not create the L
  hip-roll excursions.
- Same definition on the 50 Hz frames (8 runs, d6): demanded p99 robot / sim LhR 0.52 / 0.39, RhR 0.50 / 0.45, knees 0.33-0.34 /
  0.32-0.34, ankle pitch 0.45-0.51 / 0.48-0.49, ankle roll 0.47-0.53 / 0.53-0.55. Only the hip rolls differ at p99. The robot's
  50 Hz frames give the same p99 as its 1 kHz series (within 0.03), so the sampling rate does not bias this comparison.

![time above the cap](../logs/replay/torque_stats/fig2_time_above_cap.png)

### 2.4 By command phase and by stance / swing
Robot 1 kHz, demanded p99 (x lim) / % of the phase's time above 0.6, median over runs:

| phase | runs | s | LhR | RhR | Lkn | Rkn | LaP | RaP | LaR | RaR |
|---|---|---|---|---|---|---|---|---|---|---|
| quiet stand | 8 | 775 | 0.07 / 0.00% | 0.08 / 0.00% | 0.16 / 0.00% | 0.18 / 0.00% | 0.34 / 0.00% | 0.25 / 0.00% | 0.13 / 0.00% | 0.19 / 0.00% |
| stop (2 s after a command) | 8 | 68 | 0.95 / 3.05% | 0.79 / 3.70% | 0.36 / 0.00% | 0.49 / 0.10% | 0.64 / 1.76% | 0.58 / 0.53% | 0.66 / 1.97% | 0.67 / 2.48% |
| fwd | 8 | 50 | 0.59 / 0.57% | 0.48 / 0.00% | 0.28 / 0.00% | 0.31 / 0.00% | 0.61 / 1.53% | 0.49 / 0.00% | 0.55 / 0.12% | 0.54 / 0.01% |
| back | 2 | 12 | 0.65 / 2.11% | 0.50 / 0.00% | 0.37 / 0.00% | 0.39 / 0.00% | 0.51 / 1.22% | 0.45 / 0.00% | 0.49 / 0.00% | 0.52 / 0.00% |
| left | 8 | 76 | 0.46 / 0.00% | 0.64 / 2.21% | 0.35 / 0.00% | 0.32 / 0.00% | 0.46 / 0.00% | 0.38 / 0.00% | 0.44 / 0.00% | 0.51 / 0.00% |
| right | 3 | 6 | 0.78 / 7.97% | 0.51 / 0.00% | 0.34 / 0.00% | 0.37 / 0.00% | 0.40 / 0.00% | 0.26 / 0.00% | 0.62 / 3.68% | 0.59 / 0.11% |
| turnL | 4 | 28 | 0.47 / 0.00% | 0.44 / 0.00% | 0.31 / 0.00% | 0.31 / 0.00% | 0.54 / 0.73% | 0.45 / 0.00% | 0.54 / 0.00% | 0.49 / 0.00% |
| turnR | 5 | 28 | 0.77 / 4.08% | 0.58 / 0.00% | 0.28 / 0.00% | 0.34 / 0.00% | 0.54 / 0.00% | 0.39 / 0.00% | 0.56 / 0.35% | 0.55 / 0.00% |
| combined | 2 | 29 | 0.63 / 1.55% | 0.48 / 0.12% | 0.33 / 0.00% | 0.35 / 0.00% | 0.51 / 0.00% | 0.42 / 0.00% | 0.69 / 3.14% | 0.67 / 3.30% |

- **Stops are the torque event.** In the 2 s after a command ends the hip-roll p99 is 0.95 / 0.79 x the limit, against 0.07 in a
  quiet stand. t58: L hip roll p99 1.46 and 11 % of stop time above 0.6. In the sim (d6 frames) the stop p99 is 0.41 / 0.43: the
  sim's stops are calm. This matches the 11-23 hardware note "t58 steps after the walk ends".
- **Right steps and right turns** load the L hip roll (p99 0.77-0.78, 4-8 % above 0.6). Left steps load the R hip roll less
  (0.64, 2.2 %). Forward walking loads the L ankle pitch (1.5 %).
- **Stance vs swing:** 97-100 % of the binding time is in stance for every joint except the L knee (83 %). Swing p99 is 0.19-0.26
  on the ankles. The legs are in stance (sole within 1.5 cm of the other) 96 % of the time in these runs.

### 2.5 The baseline: quiet standing
Robot, balance controller, the 10 s before the arm park ramp (t28w: −25..−12 s), mean |tau| in Nm:

| run | LhY | LhP | LhR | Lkn | LaP | LaR | RhY | RhP | RhR | Rkn | RaP | RaR | sum tau² (13 joints) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| median of 8 | 8 | 8 | 18 | 24 | 15 | 2 | 7 | 8 | 11 | 31 | 10 | 5 | 2 861 |
| t58 | 7 | 3 | 19 | 24 | 15 | 2 | 5 | 7 | 12 | 37 | 10 | 6 | 2 888 |
| range | 6-10 | 1-15 | 9-27 | 17-36 | 4-19 | 1-5 | 2-12 | 0-28 | 2-26 | 17-37 | 3-13 | 2-6 | 2 064-4 187 |

The walk policy's own quiet stand, robot reported / sim d6 demand (quasi-static, so demand = torque within the kd term), t58:
hip roll 9 / 9 and 8 / 2 Nm, knees 35 / 37 and 46 / 36 Nm, ankle pitch 11 / 6 and 10 / 5 Nm. Over the 8 runs the knees carry
26-49 Nm on the robot and 36-49 Nm in the sim; the ankle pitches 5-18 Nm vs 2-9 Nm.

- **Standing costs 0.04-0.25 of the limit per joint** (balance, medians). The knee is the largest absolute load (median 24 / 31 Nm
  = 0.08 / 0.10 x 300). In limit units the ankle pitch is the largest: 15 / 60 = 0.25. Of the plain L2 of a quiet stand, the ankle
  pitches carry 66 % and the knees 23 %.
- Power in a quiet stand: robot 0.2-0.6 W under the balance, 0-8 W under the walk policy. The sim's quiet stand reads 10-40 W
  (its record.json): contact and PD chatter that the robot does not have. Sum tau² of the quiet stand matches: t58 robot 2 839,
  sim 2 845 N²m² (27 motors).

### 2.6 Power and work
Mechanical power $P = \sum_j |\tau_j \dot q_j|$ (robot: reported tau and d/dt q; 13 = legs + torso, 27 = all motors). Median over runs:

| phase | robot P13 mean W | robot P13 p95 W | robot P27 W | sim zero P27 W | sim d6 P27 W | robot sum tau² 27 | sim zero | sim d6 | robot J per commanded m (13) | robot positive work J per commanded m |
|---|---|---|---|---|---|---|---|---|---|---|
| fwd | 113 | 295 | 115 | 136 | 138 | 11 692 | 9 856 | 10 267 | 483 | 314 |
| back | 149 | 371 | 152 | 238 | 223 | 13 698 | 14 292 | 13 734 | 744 | 460 |
| side | 109 | 311 | 111 | 217 | 211 | 10 561 | 13 087 | 13 415 | 490 | 301 |
| turn | 102 | 271 | 104 | 174 | 160 | 10 813 | 11 120 | 10 785 | - | - |
| all walking (J per m includes the turning energy) | 111 | 301 | 112 | 185 | 175 | 11 747 | 11 932 | 11 763 | 662 | 415 |
| stop | 127 | 534 | - | - | - | - | - | - | - | - |

- The robot has no odometry (`/dog_odom` is all zero), so the distance is the commanded one. Worked, forward: 113 W at 0.2-0.3
  m/s commanded is 483 J per commanded metre; per kg and g that is $483 / (77.3 \cdot 9.81) = 0.64$, close to the exam's cost of
  transport for t58 (0.80, sim).
- Sum tau² agrees robot vs sim within 1-24 % per phase, with no consistent sign (all walking: 11 747 vs 11 932). Sim power is
  18-95 % higher than the robot's in every walking phase (the chatter again).
- **Power during the cap episodes:** while any joint's demand is past 0.6, P13 is 170-540 W (walking mean 99-133 W) and the bound
  hip roll itself moves at 0.2-1.3 rad/s (walking 0.2). The episodes are 2.6-7 % of walking time and carry 6-12.5 % of the walking
  energy. A power price sees them, but 88-94 % of its gradient lands on ordinary walking.

### 2.7 The overload question
The summer incidents, from the notes: 07-15 hip-roll overload sag, about 250 Nm sustained 35 s, then a firmware fault and a
whole-body disable (memory `walk-hardware-2026-11-20-lm7q.md:24-25`); 07-25 an isometric hip-roll squeeze at 102 / 136 Nm for
about 4.5 min, 52 → 75 °C, then Unitree's safety damped the leg (`mdp/rewards.py:1242-1248`).

I²t-style load: $I_{10} = \max_t \frac{1}{10\,s}\int_{t-10}^{t} (\tau/\tau_{lim})^2\,dt$, per joint. Worked, the 07-15 incident:
$(250/200)^2 = 1.56$ held for 35 s, so $I_{10} = 1.56$.

| joint | longest demand > 0.6 ms (run) | longest demand > 1.0 ms | longest reported > 0.6 ms (whole bag) | I10 demanded, walk (run) | I10 reported, whole bag incl. balance (run) | max 10 s mean abs reported Nm |
|---|---|---|---|---|---|---|
| L hip roll | 198 (t58) | 120 | 94 | 0.134 (t58) | 0.074 (uni) | 43 |
| R hip roll | 190 (uni) | 93 | 162 | 0.092 (uni) | 0.088 (uni) | 45 |
| L knee | 333 (uni) | 0 | 37 | 0.053 (uni) | 0.045 (t28w) | 59 |
| R knee | 186 (t94) | 0 | 107 | 0.071 (t58) | 0.070 (t28w) | 67 |
| L ankle pitch | 279 (surg1) | 0 | 318 | 0.171 (uni) | 0.187 (enc02) | 25 |
| R ankle pitch | 128 (t94) | 0 | 262 | 0.147 (t28w) | 0.168 (t28w) | 24 |
| L ankle roll | 156 (uni) | 0 | 114 | 0.094 (uni) | 0.085 (uni) | 10 |
| R ankle roll | 203 (t58) | 7 | 153 | 0.143 (t58) | 0.129 (t58) | 14 |

- **The longest stretch above 0.6 x the limit is 0.33 s, against the incident's 35 s.** Above 1.0 it is 0.12 s.
- **Hip roll I10 peaks at 0.134, 12x below the incident.** In Nm, the hip rolls' 10 s mean is at most 43-45 Nm and the knees'
  59-67 Nm, against 250 Nm. The highest I10 in limit units is the ankle pitch (0.15-0.19): its limit is small (60 Nm), its load
  steady (balance torque).
- The I10 of the DEMAND (0.134) is what the motors would carry without the cap, if the robot moved the same way. These walking
  policies do not approach the overload regime; the cap acts only in 20-200 ms episodes.

![I2t and the largest episode](../logs/replay/torque_stats/fig3_i2t_and_peak.png)

## Part 3. Candidate terms (input for the design; nothing implemented)

### 3.1 How to read the numbers
- Each candidate is a per-sample $f \geq 0$. Its logged income is $E = w\,\bar f$ per second (section 1.5).
- Values are the robot's t58 run and the median over the 8 runs, per phase.
- **Training is noisier than deployment.** The policy samples $a \sim N(\mu, 0.47^2)$, so the target carries a noise of
  $0.25 \cdot 0.47 = 0.1175$ rad. The P term then carries $k_p \cdot 0.1175$: 23.5 Nm on hips (0.12 x the limit), 35 Nm on knees,
  4.7 Nm on the ankles.
- "Training-like" values are the expectation over this noise (closed form for a Gaussian). They are an upper estimate, because
  the reward samples the torque after 3 of 4 substeps, when the joint has partly followed the noisy target.
- Calibration against the logged training incomes (mean per sample over a whole run; median run ... t58):
  - `knee_torque_cap`: training 1.38 Nm; robot deterministic 0.23-0.66, noise model 2.7-3.1.
  - `lateral_torque_standing`: training 0.073; robot deterministic 0.034-0.073, noise model 0.23-0.26.

  **Training sits between the deterministic robot value and the noise model; for the lateral term it equals t58's deterministic
  value.** Training also has pushes and its own command mix, which the robot runs do not.

### 3.2 The candidates on t58 (mean per sample = income per second at w = 1)
Source: demand = $k_p(u-q)$, Isaac = the uncapped PD clipped at the limit, reported = the capped robot torque. Training-like = the
demand with the exploration noise.

| t58 phase | hinge alpha 0.4, demand | 0.5 | 0.6 | 0.7 | hinge 0.6, training-like | hinge 0.6 on reported (capped) | L2 (demand) | L2 training-like | power P13 W |
|---|---|---|---|---|---|---|---|---|---|
| quiet stand | 0.00069 | 0.00010 | 0.000008 | 0.0000004 | 0.000086 | 0.000013 | 0.157 | 0.338 | 8.3 |
| stop | 0.075 | 0.046 | 0.029 | 0.018 | 0.033 | 0.00069 | 0.73 | 0.91 | 238 |
| fwd | 0.0055 | 0.00077 | 0.000028 | 0 | 0.00083 | 0.000006 | 0.43 | 0.61 | 108 |
| sideways (left) | 0.0013 | 0.00022 | 0.000007 | 0 | 0.00024 | 0.000010 | 0.28 | 0.46 | 110 |
| turn | 0.020 | 0.011 | 0.0058 | 0.0033 | 0.0076 | 0.00019 | 0.45 | 0.63 | 140 |
| all walking | 0.0086 | 0.0037 | 0.0019 | 0.0010 | 0.0028 | 0.00007 | 0.38 | 0.56 | 119 |
| whole run | 0.0058 | 0.0030 | 0.0018 | 0.0011 | 0.0022 | 0.00006 | 0.22 | 0.40 | 38 |

Median over the 8 runs, hinge 0.6 on the demand: quiet stand 0 (deterministic) / 0.000003 (training-like), walking 0.00044 / 0.0016,
whole run 0.00072 / 0.0011.

![candidates on t58](../logs/replay/torque_stats/fig4_candidate_terms_t58.png)

### 3.3 (a) Squared hinge on normalised torque
$$f_H = \sum_{j} \max(0,\ |\tau_j|/\tau_{lim,j} - \alpha)^2$$
over the 12 leg joints and the torso. Worked: L hip roll at 342 Nm, $\alpha = 0.6$: $(1.71 - 0.6)^2 = 1.23$ in that sample.

**Where to put alpha.** The robot's demanded p99 is 0.45-0.53 on hip roll, ankle roll and ankle pitch (section 2.2).
- **alpha 0.4** sits inside the normal band. On t58's forward walk it reads 0.0055/s at w = 1, 200x the alpha 0.6 value (0.000028).
  At a gripping weight (100) that is −0.55/s paid by ordinary walking. That is R2's "cost wearing a constraint's clothes".
- **alpha 0.5** starts at the p99 of the operating band. It prices 1 % of normal walking samples on six joints: hip rolls 0.50-0.51,
  ankle roll 0.46-0.53, ankle pitch 0.45-0.51.
- **alpha 0.6** is exactly the deploy cap. A perfect robot pays about 0 (quiet stand 0.000008/s). It prices only what the cap
  would remove today: 98 L-hip-roll episodes in 1 072 s.
- **alpha 0.7** halves the priced L-hip-roll episodes (49) and leaves the 120-140 Nm band free. With the cap removed, the robot
  would then apply up to 0.7 x the limit without any pressure against it.

**Which joints pay** (alpha 0.6, Isaac torque, walking, median over runs): L hip roll 0.00014, R hip roll 0.000044, R ankle roll
0.000027, L ankle roll 0.000017, L ankle pitch 0.0000065; every other joint 0. At alpha 0.4 the ankle pitches and ankle rolls pay
as much as the hip rolls.

**Weight arithmetic, alpha 0.6 on the demand.** The income on today's behaviour is $E = w\,\bar f$ with $\bar f$ = 0.0007-0.0022
(median run deterministic ... t58 training-like). One episode costs $w \int (f - \alpha)^2 dt$. Pooled over the runs, the L hip
roll's episode integral is 0.00021 s (median), 0.021 s (p95) and 0.079 s (largest, uni). The steepest single step at the largest
demand costs $w \cdot 1.23 \cdot 0.02$.

| w | income on today's behaviour /s (median run ... t58 training-like) | the same income as | p95 episode costs | largest episode costs | one step at 1.71 x the limit |
|---|---|---|---|---|---|
| 30 | 0.02-0.07 | feet_too_near (0.02) | 0.6 | 2.4 | 0.74 |
| 100 | 0.07-0.22 | knee_torque_cap (0.27), lateral_torque_standing (0.21) | 2.1 | 7.9 | 2.5 |
| 300 | 0.2-0.7 | feet_force_cap (0.50) | 6.3 | 24 | 7.4 |
| 1000 | 0.7-2.2 | joint_vel_reg (1.85), track_yaw (1.71) | 21 | 79 | 25 |

Scale: alive pays 0.59 per step (29.6/s), linear tracking 3.9/s.
- **At w = 100** the largest episode costs 7.9, i.e. 0.27 s of alive or 2 s of linear tracking. The step at the peak costs 4x a
  step of alive. That is a steep local gradient on a term that earns about 0.2/s overall: a hinge delta of the "earns ~0" kind
  (R26).
- **Below w ≈ 50** the p95 episode costs under 1 unit, less than what holding a stop together plausibly earns.
- **Above w ≈ 300** today's behaviour pays like the largest contact terms, and the pushes in training add an unknown amount (none
  in these runs). A fall must stay more expensive than any recovery torque. At w = 300, four joints at 1.0 x the limit for 0.5 s
  cost $300 \cdot 4 \cdot 0.16 \cdot 0.5 = 96$, about 3 s of alive.
- **Bound it** (R14, Link 3): clip each joint's excess at about 1.2 (demand 1.8 x the limit, just above the observed 1.71). That
  keeps a fall's runaway demand from flooding std(A) and still leaves a gradient over the whole observed range.

### 3.4 (d) The hinge on the demanded torque vs on the applied torque
- **Demand** $k_p(u-q)$ is exactly what the deploy cap compares with 0.6 x the limit. In training it is
  `stiffness * (joint_pos_target - joint_pos)` (the target after the knee clip and the encoder offset). It is unbounded (no
  plateau) and built from the policy's own action and its observed angle.
- **Applied** torque in training is clipped at 1.0 x the limit. A hinge on it saturates at $(1 - 0.6)^2 = 0.16$ per joint. Every
  demand above the limit (L hip roll 0.088 % of walking, up to 1.71 x) is then priced as 1.0: Link 3's zero-gradient plateau. It
  also includes $-k_d \dot q$, which the policy controls only indirectly.
- **Reported (robot, capped)** torque would show almost nothing: 0.00007/s on t58 walking against 0.0019 for the demand. The cap
  has already removed what the term is meant to see.
- On t58 the demand version reads 1.3x the Isaac version in walking and 1.75x in stops (0.0286 vs 0.0163), because stops are
  where the demand passes the limit.
- **Observability:** the policy observes q (+ encoder offset), qd and its last action, so $k_p(u-q)$ is a known function of its
  inputs and output. It does not observe the applied torque or the clip. The hinge needs no gate (R32).

### 3.5 (b) Plain normalised L2
$$f_{L2} = \sum_j (\tau_j/\tau_{lim,j})^2$$
Worked: a quiet stand with the ankle pitch at 15 / 60 Nm and a knee at 40 / 300 Nm pays $0.0625 + 0.018 = 0.08$ from those two
joints.
- t58: quiet stand 0.157, walking 0.38, stop 0.73; training-like +0.18. The noise floor is
  $\sum_j (0.1175\,k_{p,j}/\tau_{lim,j})^2 = 0.181$, half of the training-like stand value.
- **It is a cost, not a constraint (R2).** A perfect quiet stand pays 0.10-0.24 per second at w = 1. At w = 0.7 (−0.27/s on t58's
  walking, like knee_torque_cap) the quiet stand pays 0.07-0.17/s forever.
- **What it buys:** in a quiet stand 66 % of the L2 is ankle pitch and 23 % knees. Lowering it means putting the centre of mass
  over the ankles (a lean) and straightening the knees. R37: straight-legged scratch policies "FELL FORWARD on hardware";
  `crouch-was-inherited-not-rewarded`: scratch policies stand at half the knee torque. The 2026-07 "blanket tau^2 (latloop)"
  version stopped the policy standing (`rewards.py:1245`).
- **Lever grip:** about a third of its training income (0.18 of 0.56 walking) is exploration noise. The exam already measures it:
  `stand_tau2` (t58 3 492 N²m²) and `en_all_tau2` (8 498), summed over all 27 motors, arms included.

### 3.6 (c) Mechanical power
$$f_P = \sum_j |\tau_j \dot q_j|$$
Worked: t58 forward walk 108 W (13 joints); at w = −0.01 that is −1.08/s, or −0.54/s with today's moving gate of 0.5.
- **It already exists:** `energy` −0.01 on 27 joints, halved while a command is given. Training pays −3.67/s = 372 W; t58 on the
  robot is 29 W gated over its run (61 W walking, 8.5 W quiet, 243 W in stops). **About 90 % of the training power is not the
  deployed gait:** exploration noise, pushes and the training command mix.
- It sees the cap episodes (6-12.5 % of the walking energy) but puts 88-94 % of its gradient on ordinary walking. It is blind to a
  static push (a 120 Nm hold at $\dot q = 0$ costs 0 W). `lm7u.py:3-5`: "a flat power price stopped the walk three times". R38:
  −0.01 is visible on hardware and not over-dosed.
- Exam metrics exist: `en_all_power` (t58 123.6 W), `cot` (0.80), `push_energy` (998 J).

### 3.7 (e) Lower the training effort limit to the deploy cap, or randomise it
$\tau = \min(\max(k_p(q^*-q) - k_d\dot q, -c\,\tau_{lim}), c\,\tau_{lim})$ with $c = 0.6$, or $c \sim U(0.6, 1.0)$ per episode.
Worked: hip roll at 0.75 rad error: 150 Nm becomes 120 Nm, the same as the Bridge today.
- It would bind about as often as the cap binds on the robot: 0.3-0.5 % of walking on hip and ankle roll, 3 % of stops, plus push
  recoveries.
- **No pressure to ask less** (Link 3): above the clip, more demand is free. The policy learns to live in saturation, as the arms
  did at exactly 60 Nm (R21). The demand distribution of section 2.2 would not shrink.
- **It contradicts removing the cap.** Trained at 0.6 and deployed without a cap, the robot applies MORE than the policy ever had,
  in exactly the episodes where it pushes hardest (up to 1.71 x the limit today). It is consistent only with keeping the cap (R35:
  plant parity).
- The training clip acts on the total torque (P + D); the Bridge acts on the P term only (the reported hip roll reaches 0.65 x the
  limit through kd).
- Randomising c teaches robustness to saturation, not economy.
- **The coherent pair for "cap gone":** keep the training limit at 1.0, remove the Bridge cap, and price the demand with the
  alpha-0.6 hinge. Then the train and deploy plants match (no cap anywhere), and the policy has a reason to stay under 0.6.

### 3.8 Testability: which exam metric measures the aim
- **The hinge's aim** (demand above 0.6 x the limit) is printed by the rig's Bridge as TAU CAP ticks per joint per second
  (`Aspired_Robot_Project-homing/BridgeModule/main/setter/joint_set.py:999-1023`). The line gives the worst excess in Nm, the
  max over all joints in that second. A 2 ms tick on the rig is 1 ms on the robot.
  - `exam_score.py` does not parse these lines, and the 65 exam metrics have no peak-torque or cap metric. A new metric would be
    "binding seconds per joint over the exam", with the walk name taken from record.json (see the parsing trap below).
  - Caveat: the rig binds the L hip roll 28-48x less than the robot (section 2.3). So the exam would see the ankles and the R hip
    roll but barely the L hip roll. **The robot bag (this tool) is the real test of the L hip roll.**
- **The robot test:** run `torque_stats.py robot` on the new policy's bags and compare section 2.2 (p99, % above 0.6, longest
  episode, stop phase) with these rows.
- L2 and power: `stand_tau2`, `en_all_tau2`, `en_all_power`, `cot`, `push_energy` (all exist).
- Push recovery must not regress under any torque price. Exam Test 2 push metrics and falls are the check, since the training
  pushes are where a hinge will earn most of its income.

### 3.9 Known failure modes, per candidate

| candidate | failure mode | evidence |
|---|---|---|
| hinge alpha ≤ 0.5 | taxes the normal band, makes standing and walking costly | p99 0.45-0.53 (section 2.2); R2 |
| hinge on applied torque | plateau above the limit; the worst demands are free | Link 3; demand up to 1.71 x |
| hinge, high w | prices push recovery, softer recovery, more falls | training pushes ±1.5 m/s; R9 (free exits) |
| plain L2 | buys straight knees and a centre of mass over the ankles; stand fails | R37, crouch note, rewards.py:1245 latloop |
| power | taxes walking itself; blind to static holds; mostly a noise tax in training | lm7u.py:3-5; 372 W vs 29 W |
| effort limit at 0.6 | no pressure to ask less; the plant mismatches once the cap is gone | Link 3, R21, R35 |
| any of them | the rig cannot see the L hip-roll excursions | section 2.3 |

## Findings outside the question
1. **actuator_id.py undercounts the sim's TAU CAP for t58 and t94.** The rig names those walks `s5_stillness_t58` /
   `s5_stillness_t94`, but `sim_cap_ticks` is passed the robot's policy dir name (`s5_t58`), so the "active at" line never
   matches and every count stays 0.
   - Corrected (zero replays): t58 binds RhR 0.15 s, LaR 0.47 s, RaR 0.07 s, LaP 0.04 s, RaP 0.05 s; t94 binds RhR 0.41 s,
     RaR 0.20 s, LaR 0.03 s.
   - ACTUATOR_ID's totals change: R hip roll sim 0.82 → 1.38 s (robot/sim 6x → 3.5x), L ankle roll 1.9 → 2.4 s, R ankle roll
     1.25 → 1.53 s. L hip roll (0.21 s, 28x) is unchanged.
   - `torque_stats.py` reads the walk name from record.json.
2. **actuator_id.py `demand` skips the knee action clip** [0.45, 2.5]. Its knee demand would be wrong; its published tables use
   only the roll joints, so they stand.
3. **The knee targets live on the clip floor.** The raw action asks for a knee straighter than 0.45 rad in 81-97 % of walking
   frames. The knee torque is then $k_p(0.45 - q)$: the clip, not the policy, sets the knee's extension torque.

## How to regenerate
```
~/miniconda3/envs/tv/bin/python tools/torque_stats.py robot        # 8 runs, ~3 s each
~/miniconda3/envs/isaacsim/bin/python tools/torque_stats.py sim    # needs onnxruntime; zero + d6 replays
~/miniconda3/envs/tv/bin/python tools/torque_stats.py report       # figures + summary_tables.md
```
Outputs go to `logs/replay/torque_stats/`: `robot_<run>.json`, `sim_<zero|d6>_<run>.json`, `summary_tables.md` (every table above
and more: stance / swing, H2-H4, power during binding, the per-episode costs) and `fig1`-`fig4`. `logs/` is gitignored, so the
figures are local only.
