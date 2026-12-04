#!/usr/bin/env bash
# exam.sh -- THE standardized walk-policy exam, N rigs in parallel (2026-10-28 evening).
#   bash mujoco_sim/tools/exam.sh [--exam 5|4|3|2|1, default 3 since 2026-11-13] [--plant <fit.json>|stock] [--cap 1.0] [--rev 3|2|1 (Exam #3; default 3 since 2026-11-14)] [--parallel 8] [--seed 1] [--n 10] [--balance SLUG] [--stop-dist 0.25] [--tag NAME] [--no-stairs] [--no-pushes] [--no-homing] [--stumble] <slug|name> ...
# EXAM #3 (2026-11-13, owner: "No flags. This is our new test"; results/EXAM2_SPEC.md sections 12 + 13) = --exam 3 = every test of Exam #2 v4,
#   unchanged and in the same order, THEN Test 6 ENCODER OFFSETS (tools/exam2_test.sh enc): the sim's robot gets the fixed zero-offset patterns of
#   tools/enc_patterns.py (reported joint angle = true + offset; P0 zero, P1..P4 inside the trained +-0.010 rad band, P5 = the measured
#   residuals unscaled = the stress pattern), per pattern a 15 s stand and a 15 s measured walk at vx 0.30, then Test 2's 1.0 m/s kick from
#   the 4 sides, standing and walking, under P5 (the offset pushes): 311 s of sim, ~1 min of wall. Scored by tools/exam_score.py score_e3:
#   the seven quality totals of v4, with Test 6 rows inside survival / stability / gait / energy / pushes, + the constraints walks_low,
#   enc_no_falls, enc_stand_drift, enc_stand_lifts. Records: meta.exam_version 3 (meta.score.version 5). Needs a sim built from 2026-11-13 on.
#   Exam #3 scores do NOT compare with Exam #2 scores (the weights inside the qualities moved); every Exam #3 record also carries
#   meta.score.score_v4 = the same run under the v4 rules.
# EXAM #3 REV 2 (2026-11-13 evening, operator-approved; results/EXAM2_SPEC.md section 14) = --exam 3 since then (--rev 1 = the rev-1 exam
#   above, kept to reproduce those records): the SAME tests, de-randomized so the same policy on the same seed gives the same record --
#   (1) LOCKSTEP_DET=1 in the rig: the arm targets, the arm gravity ff (one g(q) per policy frame, started with the stack), the policy
#   switch requests and the active-policy reads are joined to sim frames (Aspired branch MM_rig_derand); the whole exam is queued in the
#   commander at start-up (plan_<policy>.txt, HOMING_PLAN_FILE; the drivers only wait for the records, EXAM_PLAN_BASE); (2) the homing
#   starts = the fixed table of tools/homing_starts.py (homing_trials.sh --fixed); (3) a reset to the standing snapshot before every test
#   (HOMING_TEST_RESET); (4) Test 6 enters the P5 stand 3 times (HOMING_ENC_STRESS_STANDS, scored on the worst); records meta.exam_rev 2,
#   meta.score.version 6. EXAM_TRACE=1: per rig the sim's per-frame hashes (SIM_TRACE) + MovementModule's (MM_TRACE) in <exam dir>/trace/.
# EXAM #3 REV 3 (2026-11-14, operator: the training ranges trimmed to vx [-0.5, 0.8], wz +-0.6 -- "adjust the exam accordingly";
#   results/EXAM2_SPEC.md section 15) = THE DEFAULT since then (--rev 2 / --rev 1 reproduce those exams exactly): rev 2 with the Test 1
#   ladder cut to vx -0.50..+0.80 and wz +-0.60 (vy +-0.30 unchanged): 26 / 12 / 24 rungs. The tops = tools/exam_score.py
#   E3_REV3_LADDER_TOPS (ONE place; E3_REV3_WZ_TOP = the wz maximum), handed to the rig's commander as HOMING_LADDER_TOPS (read there only
#   under LOCKSTEP_DET); meta.exam_rev 3, meta.score.version 7, meta.score.e3.ladder = the ladder it was scored on + whether it ran exactly that.
# EXAM #4 (2026-11-30; results/EXAM2_SPEC.md section 18, the final design of the 2026-11-30 evening decisions) = --exam 4: Exam #3 rev 3's
#   Tests 0-5 unchanged and in the same order (handover, ladders, pushes, homing; Test 5 only with --stumble), Test 6 NOT run (the plant
#   world carries the robot's 27 fitted encoder offsets under every test), then TEST 7 "A -> stop -> B" LAST (the commander's "ab" plan
#   line = tools/exam_score.py ab_plan_line(): 4 clean refs + 10 pairs, ~210 s of sim) + the commander's "s7" plan line (a signed lean
#   block per segment: roll / pitch deviation from the 60 s stand); scored by tools/exam_score.py score_e4 (meta.score.version 9).
#   THE WORLD is a parameter (any DET exam; Exam #4's default = the plant named in results/EXAM4_PLANT, else --plant is required):
#   --plant <fit.json> = EVERY test in that fitted plant (tools/balance_exam_plant.py: the scene variant -- joint friction, damping, armature,
#     torso CoM, foot friction, contact softness, IMU mount -- + the rig variables delay / gear loss / stiction / flex / play / gain on the r2s
#     sim copy) through the PATCHED launcher copy (tools/r2s_launcher.py: config.yaml never written); its 27 encoder offsets go to the
#     commander ("enc_base") AND, written by this script into the rig's sim stdin FIFO while the sim still waits for its first command
#     (sim t = 0), as "enc_at 2.000 <27>": they land on sim frame 2.000 in every run (2026-11-30: the commander's own copies alone
#     arrived after sim 2.0 in 2 of 8 rigs -- 2.06 / 2.34 s -- and the run was not reproducible; a later identical copy is a no-op). After
#     the run the sim log's first [ENC] line must read sim_t=2.000, else failed.txt ENC_LATE. The 60 s stand checks that the stack
#     observes them (meta.score.checks.plant_offsets). With --exam 3 (Test 6
#     runs, a debugging combination) the patterns ride on them and P6 / P7 are dropped ("enc_info off": the plant carries the robot's ankle
#     gap). --plant stock = the stock world (debugging). The record's meta.plant = {name, file, md5}, the tag gets _plant<name>.
#   --dry-run = vendor, build the world, print the world and the first policy's plan, launch nothing (2026-11-30).
#   --cap F = the Bridge's BRIDGE_TAU_CAP_FRAC in the rig (meta.tau_cap_frac; the robot runs 1.0 since 11-25, the Bridge code default is
#     0.6): Exam #4's default 1.0; Exam #3 without --cap = the Bridge default as before.
#   Per rig after the run: the Bridge's cap line (CAP_MISMATCH), dropped lock-step frames (DROPPED_FRAMES: "no MovementModule command for
#     policy frame" in the stack log -> the run is not the policy's own, rerun it) -> failed.txt.
#   EXAM_RESULTS_MD=0 = the ranking block is NOT appended to results/EXAM.md (validation runs; the exam dir's EXAM.md is written anyway).
# --exam 2 = Exam #2 v4 EXACTLY as before 2026-11-13 (no Test 6, score_v4, exam_version 2): reproduces every v4 record; the running
#   Optuna study s1_pilot is scored with it.
# THE DEFAULT: the line "EXAM=..." below. Still 2 on 2026-11-13 (the s1_pilot watcher calls this script without --exam until its stored
#   flags say --exam 2); the owner's decision is 3 -- flip that one value, nothing else depends on it.
#   --balance: default (Exam #2 v4, 2026-11-09) = the rig worktree's MovementModule/policy/CURRENT_BALANCE, read at launch (p16c_sw_enc01 on
#   2026-11-09; was the fixed p14h_stancewide); the slug used goes into every record's meta.balance. HOMING_BALANCE in the env overrides too.
#   EXAM_FF=0 bash ... = no arm gravity feedforward (every exam before 2026-11-03; the default since then runs the robot's ff sender in every rig).
# EXAM #2 (default since 2026-10-30, results/EXAM2_SPEC.md): Test 0 handover -> Test 1 LADDERS (tools/exam2_test.sh ladders: 20 s stand,
#   then vx / vy / wz in 0.05 rungs up to the top, a stop, back down to the negative top, a stop) -> Test 2 PUSHES (tools/exam2_test.sh
#   pushes: 0.5 / 1.0 / 1.5 m/s kicks from 4 sides + (v4, 2026-11-09) the 4 diagonals = 48, standing and walking at 0.3) -> Test 3 HOMING (starts all around the desk, the
#   commander plans around it, turns by the heading error with counted rescue pulses, 120 s timeout) -> Test 5 STUMBLE (2026-11-02,
#   tools/exam2_test.sh stumble: vx 0.15 / 0.30 for 15 s each on a rough floor, 0.4-1 cm sphere bumps (2 cm until 2026-11-02 evening) deterministic
#   per --seed, far from the other tests; swing apex per foot, scuffs / catches = trips, tilt, falls; RECORDED, NOT SCORED yet -- EXAM2_SPEC Test 5).
#   Since 2026-11-02 evening the same swing engine runs on every LADDER segment: the key columns are the FLAT vx 0.15 / 0.30 rungs' scuffed swings
#   ("scuffs .15" = scuffed/swings) beside their swing heights -- the robot's toe drag happened on a flat floor. Scored by QUALITY
#   (tools/exam_score.py score_v4 since 2026-11-09 -- v3 + rung error floor 0.05 + 48 pushes + the constraints block; weights survival 10,
#   stability 30, tracking 20, gait 10, energy 10, pushes 10, homing 10). --exam 1 = the
#   2026-10-29 exam below (staircase, the bang-bang commander), kept to reproduce old records.
# Per policy (milestone slug in aspired-isaac-lab/milestone_checkpoints, or a name already vendored under MovementModule/policy):
#   vendor -> a LOCK-STEP headless rig on its own instance (LOCOSW_INSTANCE=k: own DDS domains, container, files) ->
#   Test 0 handover (tools/handover.sh: 3 arm poses, balance -> walk -> balance) ->
#   Test 1 staircase (tools/staircase.sh: stand, vx 0.05/0.10/0.15/-0.10, vy +-0.10, wz +-0.3/+-0.5/+-0.8; sim-truth gains, drifts,
#   lifts, pivot index) -> Test 2 homing (tools/homing_trials.sh --n N --seed S: teleport, goto the table edge, balance switch,
#   settle; placement, stand drift, command tracking) -> stop -> the next policy from the queue.
# Homing stop: torso front --stop-dist m from the desk edge (operator 2026-10-30: 0.25 m = the working distance; was the
# commander default 0.35 before). The value travels into the rig as HOMING_STOP_DIST and into the record's meta (stop_dist).
# Deterministic: the same seed gives the same starts and, on the lock-step rig, the same batch bit for bit (det11/det12).
# Output: mujoco_sim/logs/exam/<tag>_<stamp>/ (per policy: rig_/stairs_/homing_ logs + the records), EXAM.md there (the ranking,
# tools/exam_report.py) and the same table appended to mujoco_sim/results/EXAM.md. Instances 1..N (instance 0 = the manual rig).
set -uo pipefail
SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPOS="${REPOS:-$HOME/Projects/robot_projects/repos}"
AIL="${AIL:-$REPOS/aspired-isaac-lab}"; ASPIRED_W="${ASPIRED:-$REPOS/Aspired_Robot_Project-homing}"; MMP="$ASPIRED_W/MovementModule/policy"
EXAM=3; REV=3; PUSHES=1; STUMBLE=0; NOMS=0; PAR=8; PIN=1; FIRST=1; SEED=1; N=10; BALANCE="${HOMING_BALANCE:-}"; TAG="exam"; STAIRS=1; HOMING=1; HANDOVER=1; STOP_DIST=0.25
PLANT=""; CAP=""; DRY=0; QLEG=0; NOQ=0   # Exam #5: --quiet-leg = the internal Test 9 pass (exam.sh calls itself); --no-quiet-leg = skip it (debugging)
FF="${EXAM_FF:-1}"   # 2026-11-03: the robot's arm gravity feedforward runs in EVERY rig (ActionModule/Utils/arm_ff_only.py in the container, as the ActionModule on the robot); EXAM_FF=0 = the pre-11-03 plant (PD-only arms)
POLICIES=()
while [[ $# -gt 0 ]]; do case "$1" in
  --exam) EXAM="$2"; shift 2;; --rev) REV="$2"; shift 2;; --no-pushes) PUSHES=0; shift;; --no-stumble) STUMBLE=0; shift;; --stumble) STUMBLE=1; shift;; --no-milestone) NOMS=1; shift;; --parallel) PAR="$2"; shift 2;; --seed) SEED="$2"; shift 2;; --stop-dist) STOP_DIST="$2"; shift 2;; --n) N="$2"; shift 2;; --balance) BALANCE="$2"; shift 2;; --tag) TAG="$2"; shift 2;;
  --plant) PLANT="$2"; shift 2;; --cap) CAP="$2"; shift 2;; --dry-run) DRY=1; shift;;
  --no-stairs) STAIRS=0; shift;; --no-handover) HANDOVER=0; shift;; --no-homing) HOMING=0; shift;; --no-pin) PIN=0; shift;; --first-instance) FIRST="$2"; shift 2;;
  --quiet-leg) QLEG=1; shift;; --no-quiet-leg) NOQ=1; shift;; -*) echo "unknown arg: $1"; exit 1;; *) POLICIES+=("$1"); shift;; esac; done
[[ ${#POLICIES[@]} -gt 0 ]] || { sed -n '2,12p' "$0"; exit 1; }
# Exam #3 (2026-11-13) = Exam #2's tests (EXB = the test set this run drives: every "exam #2" branch below reads it) + Test 6 (ENC)
[[ "$EXAM" == 1 || "$EXAM" == 2 || "$EXAM" == 3 || "$EXAM" == 4 || "$EXAM" == 5 ]] || { echo "unknown --exam $EXAM (5 = Exam #5, 4 = Exam #4, 3 = Exam #3, 2 = Exam #2 v4, 1 = the 2026-10-29 exam)"; exit 1; }
ENC=0; EXB="$EXAM"; [[ "$EXAM" == 3 ]] && { ENC=1; EXB=2; }
AB=0; [[ "$EXAM" == 4 ]] && { ENC=0; EXB=2; AB=1; REV=3; }   # Exam #4 = Exam #3 rev 3's Tests 0-5 + Test 7, NO Test 6 (decision 2026-11-30; --rev does not apply)
E5=0; [[ "$EXAM" == 5 ]] && { ENC=0; EXB=2; AB=1; REV=3; E5=1; }   # Exam #5 (2026-12-03) = Exam #4 + the "s8" posture block + Test 8 (plant world) + Test 9 (the quiet leg, stock)
[[ $QLEG -eq 1 ]] && { HANDOVER=0; STAIRS=0; PUSHES=0; HOMING=0; STUMBLE=0; }   # the quiet leg runs Test 9 only
# Exam #3 rev 2 (2026-11-13): the de-randomized exam (DET = everything below that reads it); --exam 1 / 2 never see it
# Exam #3 rev 3 (2026-11-14) = rev 2 (DET) + the rev-3 ladder (LTOPS = the commander's HOMING_LADDER_TOPS; empty = the commander's own ladder)
DET=0; P5N=3; LTOPS=""; [[ ( "$EXAM" == 3 || "$EXAM" == 4 || "$EXAM" == 5 ) && ( "$REV" == 2 || "$REV" == 3 ) ]] && DET=1
[[ "$EXAM" != 3 || "$REV" == 1 || "$REV" == 2 || "$REV" == 3 ]] || { echo "unknown --rev $REV (Exam #3: 3 = the rev-3 ladder (vx to 0.8, wz +-0.6), 2 = de-randomized, 1 = the first Exam #3)"; exit 1; }
if [[ ( "$EXAM" == 3 || "$EXAM" == 4 || "$EXAM" == 5 ) && "$REV" == 3 ]]; then
  LTOPS="$(cd "$SIM/tools" && python3 -c 'import exam_score as e; print(e.ladder_tops_env(3))')" || { echo "FATAL: no rev-3 ladder tops from tools/exam_score.py"; exit 1; }
  # a stack whose commander does not read HOMING_LADDER_TOPS would run the rev-2 ladder silently: refuse
  grep -q 'HOMING_LADDER_TOPS' "$ASPIRED_W/MovementModule/Utils/homing_commander.py" 2>/dev/null || {
    echo "FATAL: Exam #3 rev 3 needs a rig worktree whose homing_commander reads HOMING_LADDER_TOPS (Aspired MM, 2026-11-14); $ASPIRED_W has none."
    echo "       --rev 2 (the rev-2 ladder) or ASPIRED=<worktree> bash $0 ..."; exit 1; }
fi
# rev 2 needs a rig worktree whose stack knows LOCKSTEP_DET (Aspired MM_rig_derand, 2026-11-13): an older stack ignores the plan file and the
# drivers (which only wait in rev 2) would wait for records that never come -- refuse instead
if [[ $DET -eq 1 ]] && ! grep -q 'HOMING_PLAN_FILE' "$ASPIRED_W/MovementModule/Utils/homing_commander.py" 2>/dev/null; then
  echo "FATAL: Exam #3 rev 2 needs a rig worktree with the LOCKSTEP_DET stack (Aspired branch MM_rig_derand); $ASPIRED_W has none."
  echo "       ASPIRED=<worktree with MM_rig_derand> bash $0 ...   or   --rev 1 (the first Exam #3)"; exit 1
fi
# Exam #4 needs a commander with Test 7 / the plan-line switches (Aspired MM_rig 2026-11-30)
if [[ $AB -eq 1 ]] && ! grep -q 'def ab_parse' "$ASPIRED_W/MovementModule/Utils/homing_commander.py" 2>/dev/null; then
  echo "FATAL: Exam #4 needs a rig worktree whose homing_commander has Test 7 (Aspired MM_rig, 2026-11-30); $ASPIRED_W has none."; exit 1
fi
if [[ $E5 -eq 1 ]] && ! grep -q 'X4\["s8"\]' "$ASPIRED_W/MovementModule/Utils/homing_commander.py" 2>/dev/null; then
  echo "FATAL: Exam #5 needs a rig worktree whose homing_commander has the \"s8\" switch (Aspired MM_rig, 2026-12-03); $ASPIRED_W has none."; exit 1
fi
# THE WORLD (2026-11-30): Exam #4's default plant = results/EXAM4_PLANT (one line: a fit file under mujoco_sim, or "stock"); the cap
if [[ $AB -eq 1 && -z "$PLANT" ]]; then
  PLANT="$(grep -v '^#' "$SIM/results/EXAM4_PLANT" 2>/dev/null | tr -d '[:space:]')"
  [[ -n "$PLANT" ]] || { echo "FATAL: Exam #4 runs in a world: --plant <fit.json> | --plant stock (the default world is named in $SIM/results/EXAM4_PLANT, absent)"; exit 1; }
  echo ">>> Exam #4 world = results/EXAM4_PLANT: $PLANT"
fi
[[ "$PLANT" == stock ]] && PLANT=""
[[ $AB -eq 1 && -z "$CAP" ]] && CAP=1.0
if [[ -n "$PLANT$CAP" && $DET -ne 1 ]]; then echo "FATAL: --plant / --cap need the de-randomized exam (--exam 4, or --exam 3 rev 2 / 3)"; exit 1; fi
if [[ -n "$PLANT" && $STUMBLE -eq 1 ]]; then echo "FATAL: --plant with --stumble (Test 5 makes its own scene) is not supported"; exit 1; fi
LAUNCH="run_mujoco_homing.sh"; WORLD_ENV=(); WORLD_PLAN=(); PNAME=""; PFILE=""; PMD5=""; ENCB=""
ENC_BASE_T_S="2.000"   # sim s: the frame the plant's encoder offsets land on (= homing_commander ENC_BASE_T)
if [[ -n "$PLANT$CAP" ]]; then   # the PATCHED launcher copy: the scene by -s (config.yaml never written), the cap forwarded to the Bridge
  python3 "$SIM/tools/r2s_launcher.py" || { echo "FATAL: tools/r2s_launcher.py"; exit 1; }
  LAUNCH=".r2s_homing.sh"; [[ -n "$CAP" ]] && WORLD_ENV+=(BRIDGE_TAU_CAP_FRAC="$CAP")
fi
if [[ -n "$PLANT" ]]; then
  PFILE="$(cd "$SIM" && realpath "$PLANT" 2>/dev/null)"; [[ -f "$PFILE" ]] || { echo "FATAL: plant file $PLANT not found"; exit 1; }
  PNAME="$(basename "$PFILE" .json)"; PNAME="${PNAME#plant_fit_cl_}"; PMD5="$(md5sum "$PFILE" | cut -c1-32)"
  PE="$(cd "$SIM" && "${PLANT_PY:-python3}" tools/balance_exam_plant.py "$PFILE" "ex$(tr -cd 'A-Za-z0-9' <<< "$PNAME")" "${CAP:-0.6}")" || { echo "FATAL: the plant variant ($PFILE)"; exit 1; }
  while IFS= read -r l; do case "$l" in ENC=*) ENCB="${l#ENC=}";; BRIDGE_TAU_CAP_FRAC=*) ;; ?*) WORLD_ENV+=("$l");; esac; done <<< "$PE"
  B="$SIM/../simulate_r2s/build/unitree_mujoco"; [[ -x "$B" ]] || { echo "FATAL: $B missing (tools/r2s_sim_build.sh)"; exit 1; }
  WORLD_ENV+=(R2S_MJ_BIN="$B")
  [[ $(wc -w <<< "$ENCB") -eq 27 ]] && WORLD_PLAN+=("enc_base $ENCB") || { echo "FATAL: the plant gave no 27 encoder offsets"; exit 1; }
  [[ $ENC -eq 1 ]] && WORLD_PLAN+=("enc_info off")   # --exam 3 in a plant: P6 / P7 on top of the plant would apply the robot's ankle gap twice
  [[ "$TAG" == *"_plant$PNAME"* ]] || TAG="${TAG}_plant$PNAME"
  echo ">>> WORLD = plant $PNAME ($PFILE, md5 ${PMD5:0:12}): ${WORLD_ENV[*]}; encoder base max |$(tr ' ' '\n' <<< "$ENCB" | sed 's/-//' | sort -g | tail -1)| rad under every test$([[ $ENC -eq 1 ]] && echo "; Test 6 rides on them, P6 / P7 off")"
fi
[[ -n "$CAP" ]] && echo ">>> BRIDGE_TAU_CAP_FRAC = $CAP in every rig (meta.tau_cap_frac)"
P8_LINE=""; [[ $E5 -eq 1 ]] && { P8_LINE="$(cd "$SIM/tools" && python3 -c 'import exam_score as e, sys; print(e.p9_plan_line() if sys.argv[1] == "1" else e.p8_plan_line())' "$QLEG")" || { echo "FATAL: no Test 8 / 9 plan line from tools/exam_score.py"; exit 1; }; }
AB_LINE=""; [[ $AB -eq 1 ]] && { AB_LINE="$(cd "$SIM/tools" && python3 -c 'import exam_score as e; print(e.ab_plan_line())')" || { echo "FATAL: no Test 7 plan line from tools/exam_score.py"; exit 1; }; }
# v4 (2026-11-09): the balance partner = the line's CURRENT balance policy of the rig worktree, read now (one value for the whole run)
if [[ -z "$BALANCE" ]]; then
  BALANCE="$(tr -d '[:space:]' < "$MMP/CURRENT_BALANCE" 2>/dev/null)"
  [[ -n "$BALANCE" ]] || { echo "FATAL: no --balance and no $MMP/CURRENT_BALANCE"; exit 1; }
  echo ">>> balance partner = CURRENT_BALANCE of $ASPIRED_W: $BALANCE"
fi
[[ -f "$MMP/$BALANCE/policy.onnx" ]] || { echo "FATAL: balance policy $BALANCE not vendored in $MMP"; exit 1; }
STAMP="$(date +%Y-%m-%d_%H-%M-%S)"; EX="${EXAM_EX_DIR:-$SIM/logs/exam/${TAG}_$STAMP}"; mkdir -p "$EX"   # EXAM_EX_DIR: Exam #5's quiet leg writes into the main run's dir
vendor() {  # vendor <slug> -> prints the vendored policy name
  local slug="$1" name src
  name="$(echo "$slug" | sed -E 's/_20[0-9]{2}-[0-9]{2}-[0-9]{2}$//')"
  if [[ -f "$MMP/$name/policy.onnx" ]]; then echo "$name"; return 0; fi
  src="$AIL/milestone_checkpoints/$slug"
  [[ -f "$src/exported/policy.onnx" && -f "$src/params/deploy.yaml" ]] || { echo "!! $slug: no exported/policy.onnx or params/deploy.yaml" >&2; return 1; }
  mkdir -p "$MMP/$name" && cp "$src/exported/policy.onnx" "$MMP/$name/policy.onnx" && cp "$src/params/deploy.yaml" "$MMP/$name/deploy.yaml" \
    && cp "$src/overrides.json" "$MMP/$name/overrides.json" 2>/dev/null; cp "$src/MILESTONE.md" "$MMP/$name/" 2>/dev/null
  echo ">>> vendored $slug -> $MMP/$name (onnx md5 $(md5sum "$MMP/$name/policy.onnx" | cut -c1-12))" >&2
  echo "$name"
}
Q="$EX/queue.txt"; : > "$Q"
for slug in "${POLICIES[@]}"; do name="$(vendor "$slug")" && echo "$name $slug" >> "$Q" || echo "$slug NOT VENDORED" >> "$EX/not_vendored.txt"; done
NP=$(wc -l < "$Q"); [[ $NP -gt 0 ]] || { echo "nothing to examine"; exit 2; }
[[ $PAR -gt $NP ]] && PAR=$NP
[[ "$EXB" == 2 ]] || STUMBLE=0
echo "##### $(date +%T) EXAM #$EXAM$([[ $DET -eq 1 ]] && echo " rev $REV (de-randomized)")${LTOPS:+ ladder $LTOPS} $TAG: $NP policies, $PAR instances (pin $PIN), seed $SEED, n $N, balance $BALANCE, stop $STOP_DIST m, stairs/ladders $STAIRS pushes $PUSHES homing $HOMING stumble $STUMBLE arm ff $FF -> $EX"
if [[ "$EXB" == 2 ]]; then   # the commander knobs of exam #2 (forwarded into the rig by run_mujoco_loco_switch.sh)
  export HOMING_TURN_LAW=p HOMING_DESK="0.8 1.2" HOMING_TIMEOUT_S=120   # the desk scene: top 0.80 deep x 1.20 wide behind the edge (0.35, 0)
  export HOMING_TRIAL_T0="${HOMING_TRIAL_T0:-15}"   # 2026-11-01: the first item at sim 15 s (was 40; the walk engages at ~4.6 s)
  [[ $STUMBLE -eq 1 && "${EXAM_STUMBLE_FIELD:-1}" == 1 ]] && export LOCOSW_STUMBLE_SEED="$SEED"   # Test 5: the launcher generates <scene>_stumble$SEED.xml (the field exists only at x 50..64 m); EXAM_STUMBLE_FIELD=0 = the same script on the flat (control)
fi
T_START=$(date +%s)
if [[ $E5 -eq 1 && $QLEG -eq 0 && $NOQ -eq 0 && $DRY -eq 0 ]]; then   # Exam #5 Test 9 FIRST: the quiet leg in the stock world (its p8 records land in $EX/quiet; exam_record attaches them)
  echo ">>> Exam #5 Test 9 (the quiet leg, world stock, cap ${CAP:-1.0}) -> $EX/quiet"
  EXAM_EX_DIR="$EX/quiet" bash "$0" --exam 5 --quiet-leg --plant stock --cap "${CAP:-1.0}" --parallel "$PAR" --first-instance "$FIRST" --balance "$BALANCE" \
    --seed "$SEED" --tag "${TAG}_quiet" $([[ $PIN -eq 0 ]] && echo --no-pin) $(cut -d' ' -f2 "$Q") 2>&1 | sed 's/^/[quiet] /'
fi
plan_lines() {  # Exam #3 rev 2: the whole exam as the commander's command lines, in the drivers' order (handover.sh / exam2_test.sh / homing_trials.sh)
  if [[ $QLEG -eq 1 ]]; then echo "s7"; echo "s8"; echo "$P8_LINE"; return; fi   # Exam #5 Test 9: the quiet leg alone
  if [[ $AB -eq 1 ]]; then echo "s7"; fi                      # Exam #4: settings first (the commander reads the whole plan before its first step)
  if [[ $E5 -eq 1 ]]; then echo "s8"; fi                      # Exam #5: the posture block in every segment + Test 8 to its own log
  local wl; for wl in "${WORLD_PLAN[@]}"; do echo "$wl"; done   # the plant world: enc_base (+ enc_info off with Test 6)
  if [[ $HANDOVER -eq 1 ]]; then for p in default right_up_left_side both_forward; do echo "handover -3 0 0 $p"; done; fi
  if [[ $STAIRS -eq 1 ]]; then echo "ladders -3 0 180"; fi
  if [[ $PUSHES -eq 1 ]]; then echo "pushes -3 0 180"; fi
  if [[ $HOMING -eq 1 ]]; then python3 "$SIM/tools/homing_starts.py" --goal "0.35 0 0" --n "$N" | sed 's/^/trial /; s/$/ 0.35 0 0/'; fi
  if [[ $STUMBLE -eq 1 ]]; then echo "stumble"; fi
  if [[ $ENC -eq 1 ]]; then echo "enc"; fi
  if [[ $AB -eq 1 ]]; then echo "$AB_LINE"; fi                 # Exam #4 Test 7: LAST (every test before it keeps its frames)
  if [[ $E5 -eq 1 ]]; then echo "$P8_LINE"; fi                 # Exam #5 Test 8: after Test 7 (Tests 0-7 keep their frames)
}
if [[ $DRY -eq 1 ]]; then   # 2026-11-30: the world + the plan, nothing launched
  echo ">>> DRY RUN (nothing launched): launcher $LAUNCH; world env: ${WORLD_ENV[*]:-(stock, Bridge default cap)}"
  echo ">>> the plan every rig would queue ($(plan_lines | wc -l) lines):"; plan_lines | cut -c1-200
  exit 0
fi
pop() { ( flock 9; local l; l=$(head -1 "$Q"); [[ -n "$l" ]] && { tail -n +2 "$Q" > "$Q.tmp" && mv "$Q.tmp" "$Q"; echo "$l"; } ) 9>"$Q.lock"; }

worker() {  # worker <instance k>
  local k="$1" name t0 t1 link0 i
  export LOCOSW_INSTANCE="$k"
  # CPU pinning (7950X: CPU i and i+16 share core i): <= 8 instances -> 2 cores (4 threads) each, else 1 core (2 threads) each
  if [[ $PIN -eq 1 ]]; then
    if [[ $PAR -le 8 ]]; then local a=$(( (2 * (k - 1)) % 16 )); export LOCOSW_CPUS="$a,$((a + 1)),$((a + 16)),$((a + 17))"
    else local a=$(( (k - 1) % 16 )); export LOCOSW_CPUS="$a,$((a + 16))"; fi
  fi
  while item="$(pop)"; [[ -n "$item" ]]; do
    name="${item%% *}"; slug="${item##* }"; [[ "$slug" == "$name" ]] && slug="$(ls "$AIL/milestone_checkpoints" | grep -E "^${name}_20[0-9-]+$" | tail -1)"
    t0=$(date +%s)
    echo "[$k] $(date +%T) $name: launch${LOCOSW_CPUS:+ on cpus $LOCOSW_CPUS}"
    bash "$SIM/run_mujoco_homing.sh" stop >/dev/null 2>&1; sleep 1
    link0="$(readlink "$SIM/logs/stack_locosw_latest_$k.log" 2>/dev/null)"
    local DETENV=() b_ho="" b_st="" b_pu="" b_hm="" b_su="" b_en="" b_ab=""
    if [[ $DET -eq 1 ]]; then   # rev 2: the plan + every record file's line count BEFORE the rig starts (the commander runs the tests back to back)
      plan_lines > "$EX/plan_$name.txt"
      for f in handover staircase pushes homing_trials stumble enc ab; do touch "$SIM/logs/${f}_$k.jsonl"; done
      local b_p8=""; [[ $E5 -eq 1 ]] && { touch "$SIM/logs/p8_$k.jsonl"; b_p8=$(wc -l < "$SIM/logs/p8_$k.jsonl"); }
      b_ho=$(wc -l < "$SIM/logs/handover_$k.jsonl"); b_st=$(wc -l < "$SIM/logs/staircase_$k.jsonl"); b_pu=$(wc -l < "$SIM/logs/pushes_$k.jsonl")
      b_hm=$(wc -l < "$SIM/logs/homing_trials_$k.jsonl"); b_su=$(wc -l < "$SIM/logs/stumble_$k.jsonl"); b_en=$(wc -l < "$SIM/logs/enc_$k.jsonl"); b_ab=$(wc -l < "$SIM/logs/ab_$k.jsonl")
      DETENV=(LOCKSTEP_DET=1 LOCKSTEP_DET_FF="$FF" HOMING_PLAN_FILE="/unitree_mujoco/mujoco_sim/logs/exam/${EX#$SIM/logs/exam/}/plan_$name.txt" HOMING_TEST_RESET=1 HOMING_ENC_STRESS_STANDS="$P5N")
      [[ -n "$LTOPS" ]] && DETENV+=(HOMING_LADDER_TOPS="$LTOPS")   # rev 3: the rev-3 ladder (rev 2: unset = the commander's LADDER_AXES)
      if [[ "${EXAM_TRACE:-0}" == 1 ]]; then mkdir -p "$EX/trace"; DETENV+=(SIM_TRACE="$EX/trace/sim_$name.txt" MM_TRACE="/unitree_mujoco/mujoco_sim/logs/exam/${EX#$SIM/logs/exam/}/trace/mm_$name.txt"); fi
      echo "[$k] $(date +%T) $name: rev $REV plan $(wc -l < "$EX/plan_$name.txt") lines (de-randomized: frame-stamped streams, reset before each test, P5 x $P5N, fixed homing starts)${LTOPS:+; ladder $LTOPS}"
    fi
    local SFIFO="$SIM/logs/.sim_stdin_$k"
    [[ -n "$ENCB" ]] && rm -f "$SFIFO"   # the launcher makes a fresh FIFO; waiting for it below must not find the previous rig's
    if [[ $DET -eq 1 ]]; then
      (cd "$SIM" && env "${DETENV[@]}" "${WORLD_ENV[@]}" HOMING_WALK="$name" HOMING_BALANCE="$BALANCE" HOMING_STOP_DIST="$STOP_DIST" LOCOSW_LOCKSTEP=1 HOMING_SEED="$SEED" METRICS=0 bash "$LAUNCH" > "$EX/rig_$name.log" 2>&1 &)
    else
    (cd "$SIM" && HOMING_WALK="$name" HOMING_BALANCE="$BALANCE" HOMING_STOP_DIST="$STOP_DIST" LOCOSW_LOCKSTEP=1 HOMING_SEED="$SEED" METRICS=0 bash run_mujoco_homing.sh > "$EX/rig_$name.log" 2>&1 &)
    fi
    if [[ -n "$ENCB" ]]; then   # the plant's offsets into the sim's stdin at sim t = 0, queued for frame ENC_BASE_T_S (see the header)
      for i in $(seq 1 300); do [[ -p "$SFIFO" ]] && break; sleep 0.1; done
      if [[ -p "$SFIFO" ]]; then (timeout 120 bash -c 'printf "enc_at %s %s\n" "$1" "$2" > "$3"' _ "$ENC_BASE_T_S" "$ENCB" "$SFIFO" &)
      else echo "[$k]    !! no sim stdin FIFO $SFIFO: the plant offsets rely on the commander's copies"; fi
    fi
    for i in $(seq 1 60); do [[ "$(readlink "$SIM/logs/stack_locosw_latest_$k.log" 2>/dev/null)" != "$link0" ]] && break; sleep 1; done
    local L="$SIM/logs/stack_locosw_latest_$k.log"; local ok=0
    grep -o 'robot_scene -> [^ ]*' "$EX/rig_$name.log" 2>/dev/null | head -1 | sed "s/^/[$k]    scene= /"   # the scene THIS rig loaded (a stale MJ_SCENE once leaked a scene)
    # ready = the homing commander is up. The first queued item (the staircase) is then sent BEFORE the walk policy engages, so the
    # commander's scheduler starts it on the fixed sim frame TRIAL_T0 = 40 s (it waits for the policy itself, on the sim clock) -- a
    # wall-clock send after sim 40 s made the start frame depend on the host load and two same-seed exams differed (tp5 vs lm7f19).
    for i in $(seq 1 300); do
      grep -q "\[homing\] pose=" "$L" 2>/dev/null && { ok=1; break; }
      grep -q "Traceback\|refused\|sim died" "$L" 2>/dev/null && [[ $i -gt 30 ]] && break; sleep 1; done
    if [[ $ok -ne 1 ]]; then
      echo "[$k] $(date +%T) $name: !! rig / commander did not come up"; grep -E 'Traceback|refused|sim died|ENGAGED' "$L" | tail -3 | sed "s/^/[$k]    /"
      echo "$name NO_COMMANDER" >> "$EX/failed.txt"; bash "$SIM/run_mujoco_homing.sh" stop >/dev/null 2>&1; continue
    fi
    if [[ -n "$CAP" ]]; then   # the world: the Bridge must say the cap it runs (its own start-up line)
      local capx=""; for i in $(seq 1 30); do capx="$(grep -a -m1 -o 'tau cap [0-9.]*x' "$L" 2>/dev/null)"; [[ -n "$capx" ]] && break; sleep 1; done
      [[ "$capx" == "tau cap $(printf '%.2f' "$CAP")x" ]] && echo "[$k]    Bridge: $capx" || { echo "[$k]    !! Bridge cap '$capx' != $CAP"; echo "$name CAP_MISMATCH $capx" >> "$EX/failed.txt"; }
    fi
    local balx; balx="$(grep -a -m1 -o 'SHADOW POLICY[^:]*: [^:]*' "$L" | sed 's/.*: //')"   # v4: the balance MovementModule actually loaded
    [[ "$balx" == "$BALANCE" ]] && echo "[$k]    balance in the rig: $balx" || { echo "[$k]    !! balance in the rig '$balx' != $BALANCE"; echo "$name BALANCE_MISMATCH $balx" >> "$EX/failed.txt"; }
    # ARM GRAVITY FEEDFORWARD (2026-11-03, operator: the ff is on in every policy on the robot, walk and balance): the robot's
    # ActionModule streams pinocchio g(q_measured) for both arms to /BridgeModule/arm_tau_ff; the rig runs the same sender
    # (ActionModule/Utils/arm_ff_only.py = robot/gravity_ff.GravityFF, as tools/ff_handover.sh did) inside the container for the whole
    # policy, so the exam tests the plant the robot will run (the lm7j walk rows train with it). The Bridge conductor keeps the ff
    # while the walk owns the arm targets (Aspired af7e173 on MM_loco_switch, cherry-picked to MM_loco_switch_homing). EXAM_FF=0 skips it. The sender is wall-clock (30 Hz) like the arm stream.
    if [[ "$FF" == 1 ]]; then
      [[ $DET -eq 1 ]] || docker exec -d "archb_locosw_$k" bash -c 'source /opt/ros/humble/setup.bash; cd /workspace; PYTHONPATH=/workspace/.global:/workspace/ActionModule/main:${PYTHONPATH:-} /workspace/.venv/ActionModule/bin/python3 ActionModule/Utils/arm_ff_only.py > /tmp/arm_ff_only.log 2>&1'
      for i in $(seq 1 20); do docker exec "archb_locosw_$k" grep -q "tau_ff first sample" /tmp/arm_ff_only.log 2>/dev/null && break; sleep 1; done
      if docker exec "archb_locosw_$k" grep -q "tau_ff first sample" /tmp/arm_ff_only.log 2>/dev/null; then
        echo "[$k] $(date +%T) $name: arm ff ON -- $(docker exec "archb_locosw_$k" grep -o "first sample.*" /tmp/arm_ff_only.log | cut -c1-120)"
      else echo "[$k] $(date +%T) $name: !! arm ff requested but no first sample after 20 s (see ff_$name.log)"; echo "$name NO_ARM_FF" >> "$EX/failed.txt"; fi
    else echo "[$k] $(date +%T) $name: arm ff OFF (EXAM_FF=0: PD-only arms, the pre-2026-11-03 plant)"; fi
    if [[ $HANDOVER -eq 1 ]]; then   # Test 0 (2026-10-29): balance -> walk -> balance from three arm poses, FIRST (the hardware failure)
      local o0; o0=$(wc -l < "$SIM/logs/handover_$k.jsonl" 2>/dev/null || echo 0); [[ $DET -eq 1 ]] && o0="$b_ho"
      EXAM_PLAN_BASE="$b_ho" bash "$SIM/tools/handover.sh" --timeout 600 > "$EX/handover_$name.log" 2>&1; tail -n +"$((o0 + 1))" "$SIM/logs/handover_$k.jsonl" > "$EX/handover_$name.jsonl"
      echo "[$k] $(date +%T) $name: handover $(grep -c '^HANDOVER' "$EX/handover_$name.log") records $(grep -o 'FAIL[a-z_]*' "$EX/handover_$name.log" | sort | uniq -c | tr '\n' ' ')"
    fi
    if [[ $STAIRS -eq 1 && "$EXB" == 2 ]]; then   # exam #2 Test 1: the ladders (record in the staircase jsonl, kind "ladders")
      local s0; s0=$(wc -l < "$SIM/logs/staircase_$k.jsonl" 2>/dev/null || echo 0); [[ $DET -eq 1 ]] && s0="$b_st"
      EXAM_PLAN_BASE="$b_st" bash "$SIM/tools/exam2_test.sh" ladders --timeout 900 > "$EX/ladders_$name.log" 2>&1; tail -n +"$((s0 + 1))" "$SIM/logs/staircase_$k.jsonl" > "$EX/ladders_$name.jsonl"
      echo "[$k] $(date +%T) $name: ladders $(head -1 "$EX/ladders_$name.log" | cut -c1-90)"
      grep -E '^  vx\+0\.(15|30) ' "$EX/ladders_$name.log" | sed -E "s/^  (vx[^ ]+) .*  sw /[$k]    \1 sw /" | cut -c1-160   # the toe-drag key rungs (2026-11-02)
    fi
    if [[ $PUSHES -eq 1 && "$EXB" == 2 ]]; then   # exam #2 Test 2: the pushes
      local p0; p0=$(wc -l < "$SIM/logs/pushes_$k.jsonl" 2>/dev/null || echo 0); [[ $DET -eq 1 ]] && p0="$b_pu"
      EXAM_PLAN_BASE="$b_pu" bash "$SIM/tools/exam2_test.sh" pushes --timeout 900 > "$EX/pushes_$name.log" 2>&1; tail -n +"$((p0 + 1))" "$SIM/logs/pushes_$k.jsonl" > "$EX/pushes_$name.jsonl"   # v4: 48 pushes = 363 s of sim (v3: 24, 183 s)
      echo "[$k] $(date +%T) $name: pushes $(head -1 "$EX/pushes_$name.log" | cut -c1-90) | held $(grep -c 'held True' "$EX/pushes_$name.log")/$(grep -c ' held ' "$EX/pushes_$name.log")"
    fi
    if [[ $STAIRS -eq 1 && "$EXB" == 1 ]]; then
      local s0; s0=$(wc -l < "$SIM/logs/staircase_$k.jsonl" 2>/dev/null || echo 0)
      bash "$SIM/tools/staircase.sh" --timeout 900 > "$EX/stairs_$name.log" 2>&1; tail -n +"$((s0 + 1))" "$SIM/logs/staircase_$k.jsonl" > "$EX/stairs_$name.jsonl"   # only THIS run's record (never a previous policy's)
      echo "[$k] $(date +%T) $name: staircase $(head -1 "$EX/stairs_$name.log" | cut -c1-80)"
    fi
    if [[ $HOMING -eq 1 ]]; then
      local h0; h0=$(wc -l < "$SIM/logs/homing_trials_$k.jsonl" 2>/dev/null || echo 0); [[ $DET -eq 1 ]] && h0="$b_hm"
      EXAM_PLAN_BASE="$b_hm" HOMING_BENCH_FILE="$EX/bench.md" bash "$SIM/tools/homing_trials.sh" --n "$N" --seed "$SEED" --tag "${TAG}_$name" --no-plot $([[ "$EXB" == 2 ]] && echo --ring) $([[ $DET -eq 1 ]] && echo --fixed) > "$EX/homing_$name.log" 2>&1
      tail -n +"$((h0 + 1))" "$SIM/logs/homing_trials_$k.jsonl" > "$EX/homing_$name.jsonl"   # only THIS batch's records (a missing trial never pulls in an older one)
      echo "[$k] $(date +%T) $name: homing $(grep -E '^trials' "$EX/homing_$name.log" | tail -1 | cut -c1-60) | $(grep -E '^settled' "$EX/homing_$name.log" | tail -1 | cut -c21-110)"
    fi
    if [[ $STUMBLE -eq 1 ]]; then   # exam #2 Test 5 (2026-11-02): LAST, so Tests 0-3 keep their planned frames (their records stay comparable with older runs)
      local u0; u0=$(wc -l < "$SIM/logs/stumble_$k.jsonl" 2>/dev/null || echo 0); local tu0; tu0=$(date +%s); [[ $DET -eq 1 ]] && u0="$b_su"
      EXAM_PLAN_BASE="$b_su" bash "$SIM/tools/exam2_test.sh" stumble --timeout 300 > "$EX/stumble_$name.log" 2>&1; tail -n +"$((u0 + 1))" "$SIM/logs/stumble_$k.jsonl" > "$EX/stumble_$name.jsonl"
      echo "[$k] $(date +%T) $name: stumble $(head -1 "$EX/stumble_$name.log" | cut -c1-120) | wall $(( $(date +%s) - tu0 )) s"
      grep -E '^  vx' "$EX/stumble_$name.log" | sed "s/^/[$k]    /" | cut -c1-200
    fi
    if [[ $ENC -eq 1 ]]; then   # EXAM #3 Test 6 (2026-11-13): encoder offsets + the offset pushes, AFTER everything else -- Tests 0-5 keep their
      # frames and their records, and the offsets (zero again at the test's end; the rig stops right after anyway) can never reach another test
      touch "$SIM/logs/enc_$k.jsonl"   # host-owned before the container appends to it (run_mujoco_homing.sh does this for the other tests' files)
      local c0; c0=$(wc -l < "$SIM/logs/enc_$k.jsonl" 2>/dev/null || echo 0); local tc0; tc0=$(date +%s); [[ $DET -eq 1 ]] && c0="$b_en"
      EXAM_PLAN_BASE="$b_en" bash "$SIM/tools/exam2_test.sh" enc --timeout 500 > "$EX/enc_$name.log" 2>&1; tail -n +"$((c0 + 1))" "$SIM/logs/enc_$k.jsonl" > "$EX/enc_$name.jsonl"
      echo "[$k] $(date +%T) $name: enc $(head -1 "$EX/enc_$name.log" | cut -c1-120) | offset pushes held $(grep -c 'held True' "$EX/enc_$name.log")/$(grep -c ' held ' "$EX/enc_$name.log") | wall $(( $(date +%s) - tc0 )) s"
      grep -E '^  enc:P[0-9]+:(stand|walk)' "$EX/enc_$name.log" | sed -E "s/^  (enc:[^ ]+) .*  ENC [a-z]+: /[$k]    \1  /" | cut -c1-200
      # the sim's own account of the offsets it applied (frame + values) travels with the exam: the injection's first witness
      local ME; ME=$(ls -t "$SIM"/logs/mujoco_locosw_*_"$k".log 2>/dev/null | head -1); [[ -n "$ME" ]] && grep -a '^\[ENC\]' "$ME" > "$EX/enc_sim_$name.log"
      echo "[$k]    sim [ENC] lines: $(wc -l < "$EX/enc_sim_$name.log" 2>/dev/null || echo 0) (ON $(grep -c 'offsets ON' "$EX/enc_sim_$name.log" 2>/dev/null))"
    fi
    if [[ $AB -eq 1 && $QLEG -eq 0 ]]; then   # EXAM #4 Test 7 (2026-11-30): A -> stop -> B, LAST
      local a0; a0=$(wc -l < "$SIM/logs/ab_$k.jsonl" 2>/dev/null || echo 0); [[ $DET -eq 1 ]] && a0="$b_ab"; local ta0; ta0=$(date +%s)
      EXAM_PLAN_BASE="$b_ab" bash "$SIM/tools/exam2_test.sh" ab --timeout 600 > "$EX/ab_$name.log" 2>&1; tail -n +"$((a0 + 1))" "$SIM/logs/ab_$k.jsonl" > "$EX/ab_$name.jsonl"
      echo "[$k] $(date +%T) $name: Test 7 $(head -1 "$EX/ab_$name.log" | cut -c1-120) | wall $(( $(date +%s) - ta0 )) s"
      grep -a "EXAM #4" "$L" | head -6 | sed "s/^/[$k]    /" | cut -c1-200   # the commander's world lines (s7 lean ON, plant offsets sent / ECHOED)
    fi
    if [[ $E5 -eq 1 ]]; then   # EXAM #5 Test 8 (the plant world) / Test 9 (the quiet leg): one "script" item each, record in p8_<k>.jsonl
      local ta8; ta8=$(date +%s)
      EXAM_PLAN_BASE="$b_p8" bash "$SIM/tools/exam2_test.sh" p8 --timeout 1200 > "$EX/p8_$name.log" 2>&1; tail -n +"$((b_p8 + 1))" "$SIM/logs/p8_$k.jsonl" > "$EX/p8_$name.jsonl"
      echo "[$k] $(date +%T) $name: Test $([[ $QLEG -eq 1 ]] && echo 9 || echo 8) $(head -1 "$EX/p8_$name.log" | cut -c1-120) | wall $(( $(date +%s) - ta8 )) s"
    fi
    M=$(ls -t "$SIM"/logs/mujoco_locosw_*_"$k".log 2>/dev/null | head -1); [[ -n "$M" ]] && grep -E 'HEADLESS\] sim_t' "$M" | tail -1 | sed "s/^/[$k]    /"
    if [[ -n "$ENCB" && -n "$M" ]]; then   # 2026-11-30: the plant's offsets must land on the planned frame (else the run is not reproducible)
      local encl; encl="$(grep -a -m1 -o '^\[ENC\] sim_t=[0-9.]*' "$M" | sed 's/.*=//')"
      echo "[$k]    plant offsets landed at sim ${encl:-NEVER} s (planned $ENC_BASE_T_S)"
      [[ "$encl" == "$ENC_BASE_T_S" ]] || echo "$name ENC_LATE ${encl:-never}" >> "$EX/failed.txt"
    fi
    # the exam record that travels with the milestone (fleetdeck draws the sheets from it) -- JSON in git, no PNG
    [[ $QLEG -eq 1 ]] || python3 "$SIM/tools/exam_record.py" "$EX" "$name" "${slug:-$name}" --tag "$TAG" --seed "$SEED" --n "$N" --balance "$BALANCE" --stop-dist "$STOP_DIST" --exam "$EXAM" --instance "$k" --arm-ff "$FF" $([[ $NOMS -eq 1 ]] && echo "--ail /nonexistent") $([[ $DET -eq 1 ]] && echo "--rev $REV --det 1 --test-reset 1 --p5-stands $P5N --homing-fixed 1") \
      ${CAP:+--cap "$CAP"} $([[ $E5 -eq 1 ]] && echo "--quiet-dir $EX/quiet") ${PNAME:+--plant-name "$PNAME" --plant-file "${PFILE#$REPOS/}" --plant-md5 "$PMD5" --world-env "$(IFS=';'; echo "${WORLD_ENV[*]}")"} 2>&1 | sed "s/^/[$k]    /"
    grep -c "POSE GAP" "$L" 2>/dev/null | sed "s/^/[$k]    pose gaps: /"
    if [[ $DET -eq 1 ]]; then   # 2026-11-30: a dropped lock-step frame = the sim stepped without this policy's command -> not the policy's own run
      local drop; drop=$(grep -ac "no MovementModule command for policy frame" "$L" 2>/dev/null); drop=${drop:-0}
      echo "[$k]    dropped lock-step frames: $drop; commander DET misses: $(grep -a 'LOCK-STEP DET MISS' "$L" 2>/dev/null | tail -1 | grep -o '([0-9]* misses)' || echo 0)"
      [[ "$drop" -gt 0 ]] && echo "$name DROPPED_FRAMES $drop" >> "$EX/failed.txt"
    fi
    if [[ "$FF" == 1 ]]; then   # the ff sender's log + the Bridge's ff events (APPLIED / reverted / MUTED / LIVE) travel with the exam
      docker exec "archb_locosw_$k" cat /tmp/arm_ff_only.log > "$EX/ff_$name.log" 2>/dev/null
      grep -a "tau_ff\|arms: MUTED\|arms: LIVE" "$L" >> "$EX/ff_$name.log" 2>/dev/null
      echo "[$k]    arm ff: applied $(grep -c 'tau_ff APPLIED' "$EX/ff_$name.log") reverted $(grep -c 'reverted to 0' "$EX/ff_$name.log") (a revert = the sender lapsed; expected 0)"
    fi
    bash "$SIM/run_mujoco_homing.sh" stop >/dev/null 2>&1
    t1=$(date +%s); echo "$name $((t1 - t0))" >> "$EX/times.txt"
    echo "[$k] $(date +%T) $name: done in $((t1 - t0)) s"
  done
}
for k in $(seq "$FIRST" "$((FIRST + PAR - 1))"); do worker "$k" & sleep "${EXAM_STAGGER_S:-3}"; done   # --first-instance: leave lower instances to other work
wait
T_END=$(date +%s)
echo "##### $(date +%T) EXAM DONE: $NP policies on $PAR instances in $(( (T_END - T_START) / 60 )) min $(( (T_END - T_START) % 60 )) s"
PYX="${EXAM_PY:-python3}"
[[ $QLEG -eq 1 ]] && exit 0   # Exam #5's quiet leg: the records are attached by the main pass (exam_record.py --quiet-dir)
"$PYX" "$SIM/tools/exam_report.py" "$EX" --exam "$EXAM" --seed "$SEED" --n "$N" --balance "$BALANCE" --tag "$TAG" --wall "$((T_END - T_START))" --parallel "$PAR" $([[ $DET -eq 1 ]] && echo "--rev $REV") | tee "$EX/report.txt"
