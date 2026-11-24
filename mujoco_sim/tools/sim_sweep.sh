# sim_sweep.sh -- sourced by the MuJoCo launchers (2026-11-24): their "kill the leftovers" step kills only ITS OWN kind of sim.
#
# Why: a launcher without LOCOSW_INSTANCE (a manual start: fleetdeck sim2sim, Konsole, the desk / grasp / walk lines) used to run
# `pkill -x unitree_mujoco` / `pkill -f "$MJ_BIN"`, which killed EVERY sim on the box -- the numbered lock-step exam / video rigs
# included (2026-11-04 the homing-video batch; 2026-11-24 08:36 six land_lm7t rigs). Numbered rigs (exam.sh, LOCOSW_INSTANCE=k,
# k >= 1) carry LOCOSW_INSTANCE in their process environment (checked on 13 running rigs, 2026-11-24), so a sweep can tell them apart.
#
#   sweep_sims [k]      kill the unitree_mujoco sims (and their children) whose LOCOSW_INSTANCE equals k; no k = the UN-numbered ones
#                       (the manual sims), so the operator can open MuJoCo while an exam runs. Prints what it killed.
#   sweep_metrics [k]   the same for tools/balance_metrics.py (manual runs only start it; a numbered launch no longer kills the manual one's)
#
# A process whose environment cannot be read (it ended, or another user's) is left alone. SIM_SWEEP_NAME / SIM_SWEEP_METRICS (test only)
# replace the process name / the metrics pattern, so the sweep can be tested beside a real sim.

_sim_self() {   # this shell and every ancestor (a pattern sweep must never match the launching shell or its parents)
  local a="${BASHPID:-$$}"; while [[ -n "$a" && "$a" -gt 1 ]]; do echo "$a"; a=$(ps -o ppid= -p "$a" 2>/dev/null | tr -d ' '); done
}

_sim_inst() {   # the LOCOSW_INSTANCE value in the environment of pid $1 ("" = none); exit 1 when the environment is unreadable
  local env; env=$(tr '\0' '\n' < "/proc/$1/environ" 2>/dev/null) || return 1
  printf '%s' "$(printf '%s\n' "$env" | sed -n 's/^LOCOSW_INSTANCE=//p' | head -1)"
}

sweep_sims() {
  local want="${1:-}" p k n=0 self; self=" $(_sim_self | tr '\n' ' ')"
  for p in $(pgrep -x "${SIM_SWEEP_NAME:-unitree_mujoco}"); do
    [[ "$self" == *" $p "* ]] && continue
    k=$(_sim_inst "$p") || continue
    [[ "$k" == "$want" ]] || continue
    pkill -P "$p" 2>/dev/null; kill "$p" 2>/dev/null && n=$((n + 1))
  done
  if [[ $n -gt 0 ]]; then
    if [[ -n "$want" ]]; then echo ">>> [sweep] killed $n leftover instance-$want unitree_mujoco sim(s)"
    else echo ">>> [sweep] killed $n leftover un-numbered unitree_mujoco sim(s); numbered rigs (LOCOSW_INSTANCE) left running"; fi
  fi
  return 0
}

sweep_metrics() {
  local want="${1:-}" p k n=0 self; self=" $(_sim_self | tr '\n' ' ')"
  for p in $(pgrep -f "${SIM_SWEEP_METRICS:-balance_metrics[.]py}"); do   # [.]: the pattern does not match a shell whose own command line holds it
    [[ "$self" == *" $p "* ]] && continue
    k=$(_sim_inst "$p") || continue
    [[ "$k" == "$want" ]] || continue
    kill "$p" 2>/dev/null && n=$((n + 1))
  done
  [[ $n -gt 0 ]] && echo ">>> [sweep] killed $n leftover balance_metrics"
  return 0
}
