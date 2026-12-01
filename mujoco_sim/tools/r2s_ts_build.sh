#!/usr/bin/env bash
# r2s_ts_build.sh -- build a THIRD real2sim copy of the sim: unitree_mujoco/simulate_r2s_ts/build/unitree_mujoco (2026-12-01 night).
# Source = the r2s copy's own patched sources (simulate_r2s/src: gear loss, flex, play, gain, stiction) + ONE addition, a motor
# TORQUE-SPEED limit per joint (env SIM_TSPEED="<idx>:<tau_peak>:<w_k>:<w_0>,..." and a global factor SIM_TSPEED_V, default 1):
#     tau_max(w) = tau_peak * clip((V w_0 - |w|) / (V w_0 - V w_k), 0, 1)        w = the joint's speed (rad/s)
#     the torque the motor delivers (after the gear loss and the gain) is clipped to +-tau_max(w), before the flex reads it
#   i.e. full torque up to the knee speed V w_k, falling linearly to zero at the no-load speed V w_0; V scales both with the supply
#   voltage (a sagging battery). Worked: ankle pitch tau_peak 60 Nm, w_k 6, w_0 12 rad/s, V 1: at 9 rad/s at most 30 Nm.
# The exam's sims (simulate/build, simulate_r2s/build) and the SEA copy are not touched: tools/replay_run.sh --tspeed picks this
# binary for that replay only. With SIM_TSPEED unset this copy must reproduce simulate_r2s bit for bit (checked after the build).
set -euo pipefail
M="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; S="$M/simulate_r2s"; R="$M/simulate_r2s_ts"
[[ -f "$S/src/unitree_sdk2_bridge.h" ]] || { echo "FATAL: $S/src missing (tools/r2s_sim_build.sh first)"; exit 1; }
grep -q 'flex_init_' "$S/src/unitree_sdk2_bridge.h" || { echo "FATAL: $S/src is not the patched r2s source"; exit 1; }
rm -rf "$R/src"; mkdir -p "$R"; cp -r "$S/src" "$R/src"; cp "$S/CMakeLists.txt" "$R/"; cp "$S/config.yaml" "$R/"
[[ -e "$R/mujoco" ]] || ln -s ../simulate/mujoco "$R/mujoco"
python3 - "$R/src/unitree_sdk2_bridge.h" <<'PY'
import sys
p = sys.argv[1]; s = open(p).read()
old = "        // r2s copy: load-dependent UNSEEN roll, reported q = true q + k tau (SIM_FLEX = \"idx:rad_per_Nm,...\")\n"
assert s.count(old) == 1, s.count(old)
new = '''        // TS copy (2026-12-01 night): the motor's TORQUE-SPEED limit, SIM_TSPEED = "idx:tau_peak:w_k:w_0,...", SIM_TSPEED_V = V (default 1):
        //     tau_max(w) = tau_peak * clip((V w_0 - |w|) / (V w_0 - V w_k), 0, 1)
        static const std::vector<std::array<double, 3>> ts = [this] {
            std::vector<std::array<double, 3>> v(num_motor_, {0.0, 0.0, 0.0});
            const char* e = std::getenv("SIM_TSPEED"); if (!e) return v;
            double V = 1.0; if (const char* ev = std::getenv("SIM_TSPEED_V")) V = std::atof(ev);
            std::string str(e); size_t pos = 0;
            while (pos < str.size()) {
                size_t c = str.find(',', pos); if (c == std::string::npos) c = str.size();
                int idx = -1; double tp = 0.0, wk = 0.0, w0 = 0.0;
                if (std::sscanf(str.substr(pos, c - pos).c_str(), "%d:%lf:%lf:%lf", &idx, &tp, &wk, &w0) == 4 && idx >= 0 && idx < num_motor_ && w0 > wk)
                    v[idx] = {tp, V * wk, V * w0};
                pos = c + 1;
            }
            return v; }();
        for (int i = 0; i < num_motor_; i++) {
            const double tp = ts[i][0];
            if (tp <= 0.0) continue;
            const double w = std::fabs(mj_data_->sensordata[i + num_motor_]);
            const double tmax = tp * std::max(0.0, std::min(1.0, (ts[i][2] - w) / (ts[i][2] - ts[i][1])));
            mj_data_->ctrl[i] = std::max(-tmax, std::min(tmax, mj_data_->ctrl[i]));
        }
'''
s = s.replace(old, new + old)
if "#include <array>" not in s:
    s = "#include <array>\n" + s
open(p, "w").write(s)
PY
mkdir -p "$R/build"; cd "$R/build"; cmake .. -DCMAKE_BUILD_TYPE=Release > cmake.log 2>&1; nice -n 10 make -j8 unitree_mujoco > make.log 2>&1 || { tail -20 make.log; exit 1; }
ls -la "$R/build/unitree_mujoco"
