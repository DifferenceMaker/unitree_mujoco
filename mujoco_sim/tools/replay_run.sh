#!/usr/bin/env bash
# replay_run.sh -- replay a robot run's command timeline CLOSED-LOOP in a lock-step rig (real2sim phase 1, 2026-11-24).
#   bash tools/replay_run.sh <replay_plan.json> [--enc zero|P1..P7|"<27 rad>"] [--walk NAME] [--instance 20] [--tag NAME] [--start "-8 0 180"] [--record]
#                            [--scene <variant scene>] [--delay <frames>] [--cap <frac>] [--gear h,k,a] [--flex i:k,..] [--r2s]
# PLANT VARIANTS (2026-11-25, the motor-model check): --scene = a scene written by tools/plant_variant.py (joint friction / damping),
#   --delay = the sim's wire delay in 2 ms frames (rig default 2 = 4 ms; the robot's measured state -> torque loop is ~12 ms = 6),
#   --cap = the Bridge's TAU CAP fraction (default 0.6; 10 = off), --gear = load-dependent gear loss, fractions for hips,knees,ankles
#   (tau_link = tau - mu |tau| tanh(dq / 0.05); runs the sim COPY built by tools/r2s_sim_build.sh, not the exam's binary),
#   --stiction = load-dependent dry friction in the gears, fractions like --gear (frictionloss = F0 + s |tau|: it also holds a joint at rest),
#   --play = joint play, a free band between the motor's encoder and the link: "<motor index>:<rad>,..." (T = dz(T0, kp b)); --gain = motor
#   gain error, fractions like --gear (tau x g),
#   --sea = a DAMPED series compliance between motor and link, "<motor index>:<rad per Nm>:<damper Nm s/rad>:<stop rad>,..." (2026-11-30
#   night; the sim copy tools/r2s_sea_build.sh builds: simulate_r2s_sea, the r2s copy + this one addition),
#   --tspeed = a motor TORQUE-SPEED limit, "<motor index>:<tau_peak Nm>:<w_k>:<w_0 rad/s>,..." (+ --tspeed-v V, a factor on both speeds;
#   2026-12-01 night; the sim copy tools/r2s_ts_build.sh builds: simulate_r2s_ts),
#   --yawhold 0 = MovementModule's own yaw-hold OFF in the rig (ARCHB_YAW_HOLD=0; for a plan that carries the robot's SENT wz, 2026-11-30 night),
#   --flex = roll the encoders do not see, growing with the load: "<motor index>:<rad per Nm>,..." (reported q = true q + k tau; same copy). Any of them (or --r2s alone) runs the rig through a PATCHED COPY of
#   the launchers (.r2s_homing.sh / .r2s_loco_switch.sh, rebuilt from the originals on every call): the copy hands the scene to the sim
#   with -s and never writes simulate/config.yaml, so a variant can not leak into an exam rig launching at the same time; the exam's
#   own launchers are not edited. All three are per-run arguments, never exported (memory: sim-rig-plant-variant-leak).
# --record: also the sim's full state at 50 Hz (tools/sim_state_recorder.py on this instance's DDS domain -> state.bin / state.json:
#   t, seq, base xyz, base quat wxyz, 27 joints) for a kinematic render (tools/replay_video.py).
# <replay_plan.json> = tools/replay_plan.py's output (the robot's commands after the policy switch + its 1 Hz LEAN samples).
# The rig runs the SAME walk policy (--walk overrides the vendored folder name, e.g. the robot's s5_t58 = the rig's s5_stillness_t58)
# after the exam's engagement (balance settle -> switch), deterministic like Exam #3 rev 2+ (LOCKSTEP_DET, the plan queued at start-up,
# arm gravity ff on), on a NUMBERED instance (default 20: never touches the exam's 1..13 or a manual sim).
# --enc: encoder zero offsets in the sim for the whole run (reported = true + offset; tools/enc_patterns.py key or 27 numbers), sent to
#   the sim's stdin before the test starts -- the plant knob the gap fit will search. Default zero = perfect encoders.
# Output: logs/replay/<tag>/ = plan.txt, rig.log, record.json (the commander's record), rows.csv (10 Hz: t, seg, cmd, x, y, yaw, body
#   velocity, tilt + the SIGNED roll / pitch, HOMING_ROWS_LEAN) -> tools/replay_gap.py compares it with the robot's LEAN samples.
set -uo pipefail
SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPOS="${REPOS:-$HOME/Projects/robot_projects/repos}"; ASPIRED_W="${ASPIRED:-$REPOS/Aspired_Robot_Project-homing}"
PLAN="${1:-}"; [[ -f "$PLAN" ]] || { sed -n '2,13p' "$0"; exit 1; }; shift
ENC="zero"; WALK=""; K=20; TAG=""; START="-8 0 180"; RECORD=0; SCENE=""; DELAY=""; CAP=""; GEAR=""; FLEX=""; STIC=""; PLAY=""; GAIN=""; R2S=0; SEA=""; YAWHOLD=""; TSPEED=""; TSPEED_V=""
while [[ $# -gt 0 ]]; do case "$1" in --enc) ENC="$2"; shift 2;; --walk) WALK="$2"; shift 2;; --instance) K="$2"; shift 2;; --tag) TAG="$2"; shift 2;;
  --start) START="$2"; shift 2;; --record) RECORD=1; shift;; --scene) SCENE="$2"; R2S=1; shift 2;; --delay) DELAY="$2"; R2S=1; shift 2;;
  --cap) CAP="$2"; R2S=1; shift 2;; --gear) GEAR="$2"; R2S=1; shift 2;; --flex) FLEX="$2"; R2S=1; shift 2;; --stiction) STIC="$2"; R2S=1; shift 2;; --play) PLAY="$2"; R2S=1; shift 2;; --gain) GAIN="$2"; R2S=1; shift 2;; --sea) SEA="$2"; R2S=1; shift 2;; --tspeed) TSPEED="$2"; R2S=1; shift 2;; --tspeed-v) TSPEED_V="$2"; shift 2;; --yawhold) YAWHOLD="$2"; shift 2;; --r2s) R2S=1; shift;; *) echo "unknown arg: $1"; exit 1;; esac; done
rd() { python3 -c "import json,sys; print(json.load(open(sys.argv[1]))[sys.argv[2]])" "$PLAN" "$1"; }
WALK="${WALK:-$(rd walk)}"; BAL="$(rd balance)"; SPEC="$(rd spec)"; DUR="$(rd duration)"
for p in "$WALK" "$BAL"; do [[ -f "$ASPIRED_W/MovementModule/policy/$p/policy.onnx" ]] || { echo "FATAL: policy '$p' is not vendored in $ASPIRED_W/MovementModule/policy (use --walk NAME)"; exit 2; }; done
case "$ENC" in
  zero) ENCW="zero";;
  P[0-9]*) ENCW="$(python3 -c "import importlib.util,sys; s=importlib.util.spec_from_file_location('e','$SIM/tools/enc_patterns.py'); m=importlib.util.module_from_spec(s); s.loader.exec_module(m); print(m.wire(sys.argv[1]))" "$ENC")" || exit 2;;
  *) ENCW="$ENC"; [[ $(wc -w <<< "$ENCW") -eq 27 ]] || { echo "FATAL: --enc needs zero, a pattern key or 27 numbers"; exit 2; };;
esac
TAG="${TAG:-${WALK}_$(tr -c 'A-Za-z0-9\n' '_' <<< "${ENC:0:12}")}"; OUT="$SIM/logs/replay/$TAG"; mkdir -p "$OUT"
export LOCOSW_INSTANCE="$K"
LAUNCH="run_mujoco_homing.sh"; PLANT_ENV=()
if [[ $R2S -eq 1 ]]; then
  [[ -n "$TAG" ]] || { echo "FATAL: a plant variant needs its own --tag"; exit 2; }
  [[ -z "$SCENE" || -f "$SIM/../unitree_robots/h1_2/$SCENE" ]] || { echo "FATAL: scene $SCENE not in unitree_robots/h1_2 (tools/plant_variant.py writes it)"; exit 2; }
  python3 "$SIM/tools/r2s_launcher.py" || exit 2
  LAUNCH=".r2s_homing.sh"
  [[ -n "$SCENE" ]] && PLANT_ENV+=(LOCOSW_SCENE="$SCENE"); [[ -n "$DELAY" ]] && PLANT_ENV+=(SIM_LOCKSTEP_ACT_DELAY_FRAMES="$DELAY"); [[ -n "$CAP" ]] && PLANT_ENV+=(BRIDGE_TAU_CAP_FRAC="$CAP")
  [[ -n "$TSPEED" && -n "$SEA" ]] && { echo "FATAL: --tspeed and --sea are two different sim copies"; exit 2; }
  if [[ -n "$GEAR$FLEX$STIC$PLAY$GAIN$SEA$TSPEED" ]]; then B="$SIM/../simulate_r2s/build/unitree_mujoco"; [[ -n "$SEA" ]] && B="$SIM/../simulate_r2s_sea/build/unitree_mujoco"; [[ -n "$TSPEED" ]] && B="$SIM/../simulate_r2s_ts/build/unitree_mujoco"; [[ -x "$B" ]] || { echo "FATAL: $B missing (tools/r2s_sim_build.sh / tools/r2s_sea_build.sh)"; exit 2; }; PLANT_ENV+=(R2S_MJ_BIN="$B"); [[ -n "$GEAR" ]] && PLANT_ENV+=(SIM_GEAR_LOSS="$GEAR"); [[ -n "$FLEX" ]] && PLANT_ENV+=(SIM_FLEX="$FLEX"); [[ -n "$PLAY" ]] && PLANT_ENV+=(SIM_PLAY="$PLAY"); [[ -n "$GAIN" ]] && PLANT_ENV+=(SIM_GAIN="$GAIN"); [[ -n "$STIC" ]] && PLANT_ENV+=(SIM_GEAR_STICTION="$STIC"); [[ -n "$SEA" ]] && PLANT_ENV+=(SIM_SEA="$SEA"); [[ -n "$TSPEED" ]] && PLANT_ENV+=(SIM_TSPEED="$TSPEED"); [[ -n "$TSPEED" && -n "$TSPEED_V" ]] && PLANT_ENV+=(SIM_TSPEED_V="$TSPEED_V"); fi
  echo "scene=${SCENE:-rig default} delay_frames=${DELAY:-2} tau_cap_frac=${CAP:-0.6} gear_loss=${GEAR:-none} flex=${FLEX:-none} stiction=${STIC:-none} play=${PLAY:-none} gain=${GAIN:-none}${SEA:+ sea=$SEA}${TSPEED:+ tspeed=$TSPEED}${TSPEED_V:+ tspeed_v=$TSPEED_V}${YAWHOLD:+ yawhold=$YAWHOLD}" > "$OUT/plant.txt"
  echo ">>> PLANT VARIANT ACTIVE: $(cat "$OUT/plant.txt") (patched launcher copy, config.yaml untouched)"
fi
rm -f "$OUT/yawhold.txt"; [[ -n "$YAWHOLD" ]] && { PLANT_ENV+=(ARCHB_YAW_HOLD="$YAWHOLD"); echo "ARCHB_YAW_HOLD=$YAWHOLD" > "$OUT/yawhold.txt"; }
SFX="_$K"; JL="$SIM/logs/staircase$SFX.jsonl"; L="$SIM/logs/stack_locosw_latest$SFX.log"; FIFO="$SIM/logs/.sim_stdin$SFX"
echo "script $START $SPEC" > "$OUT/plan.txt"
bash "$SIM/run_mujoco_homing.sh" stop >/dev/null 2>&1; sleep 1
touch "$JL"; n0=$(wc -l < "$JL"); link0="$(readlink "$L" 2>/dev/null)"
echo ">>> replay $TAG: $WALK (balance $BAL), ${DUR} s of commands, enc ${ENC:0:40}, instance $K"
(cd "$SIM" && LOCKSTEP_DET=1 LOCKSTEP_DET_FF=1 HOMING_TEST_RESET=1 HOMING_ROWS_LEAN=1 HOMING_PLAN_FILE="/unitree_mujoco/mujoco_sim/logs/replay/$TAG/plan.txt" \
   HOMING_WALK="$WALK" HOMING_BALANCE="$BAL" LOCOSW_LOCKSTEP=1 HOMING_SEED=1 METRICS=0 env "${PLANT_ENV[@]}" bash "$LAUNCH" > "$OUT/rig.log" 2>&1 &)
for i in $(seq 1 60); do [[ "$(readlink "$L" 2>/dev/null)" != "$link0" ]] && break; sleep 1; done
# the offsets go in as soon as the sim reads its stdin (long before the plan's first frame at sim 40 s): the balance policy stands on
# the miscalibrated robot too, as on the real one
if [[ "$ENCW" != "zero" ]]; then
  for i in $(seq 1 60); do [[ -p "$FIFO" ]] && pgrep -x unitree_mujoco >/dev/null && break; sleep 0.5; done
  sleep 2; echo "enc $ENCW" > "$FIFO"; echo ">>> sent to the sim: enc ${ENCW:0:60}..."
fi
REC_PID=""
if [[ $RECORD -eq 1 ]]; then
  "${TV_PY:-$HOME/miniconda3/envs/tv/bin/python}" "$SIM/tools/sim_state_recorder.py" --domain "$((1 + K))" --out "$OUT/state" > "$OUT/state_rec.log" 2>&1 &
  REC_PID=$!
fi
TO=$(python3 -c "print(int(120 + float('$DUR') * 1.2))")
for i in $(seq 1 $((TO * 2))); do
  [[ "$(wc -l < "$JL")" -gt "$n0" ]] && break
  grep -q "sim died" "$OUT/rig.log" 2>/dev/null && { echo "!! the sim died (rig.log)"; break; }
  sleep 0.5
done
rc=0
if [[ "$(wc -l < "$JL")" -gt "$n0" ]]; then
  tail -1 "$JL" > "$OUT/record.json"
  TF="$(python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get('traj_file') or '')" "$OUT/record.json")"
  [[ -n "$TF" && -f "$SIM/logs/homing_traj$SFX/$TF" ]] && cp "$SIM/logs/homing_traj$SFX/$TF" "$OUT/rows.csv"
  ML="$(ls -t "$SIM"/logs/mujoco_locosw_*"$SFX".log 2>/dev/null | head -1)"; [[ -n "$ML" ]] && grep -a '^\[ENC\]' "$ML" > "$OUT/enc_sim.log"
  [[ $R2S -eq 1 && -n "$ML" ]] && grep -a -m3 -i 'scene\|act delay\|delay' "$ML" >> "$OUT/plant.txt"   # what the sim itself says it loaded
  python3 - "$OUT/record.json" "$OUT/enc_sim.log" <<'PY'
import json, sys
r = json.load(open(sys.argv[1])); enc = [l for l in open(sys.argv[2])] if len(sys.argv) > 2 else []
print(f">>> record: {r.get('result')}  t {r.get('t_total')} s  falls {[(f.get('seg'), f.get('why')) for f in r.get('falls') or []]}  segments {len(r.get('segments') or [])}"
      f" | sim [ENC] lines {len(enc)}" + (f" (last: {enc[-1].strip()[:90]})" if enc else ""))
PY
else echo "!! no record within $TO s"; rc=3; fi
[[ -n "$REC_PID" ]] && { kill -INT "$REC_PID" 2>/dev/null; sleep 1; }
# the stack log next to the replay (2026-11-30): a dropped lock-step frame makes the replay not bit-identical -> rerun it
cp "$L" "$OUT/stack.log" 2>/dev/null
DROP=$(grep -c "no MovementModule command for policy frame" "$OUT/stack.log" 2>/dev/null); DROP=${DROP:-0}
[[ "$DROP" -gt 0 ]] && echo "!! $DROP dropped lock-step frame(s) in this replay (stack.log): it is not the plant's own run, rerun it"
bash "$SIM/run_mujoco_homing.sh" stop >/dev/null 2>&1
cp "$PLAN" "$OUT/replay_plan.json"; echo "$ENCW" > "$OUT/enc.txt"; echo "$ENC" > "$OUT/enc_label.txt"
echo ">>> $OUT"; exit $rc
