#!/usr/bin/env bash
# r2s_sim_build.sh -- build the real2sim COPY of the sim: unitree_mujoco/simulate_r2s/build/unitree_mujoco (2026-11-25).
# A copy of simulate/src with ONE addition, a load-dependent gear loss after the PD (env SIM_GEAR_LOSS="hips,knees,ankles", fractions;
# 6 values = per side, left then right, 2026-11-25 evening for tools/plant_fit.py):
#     tau_link = tau - mu |tau| tanh(dq / 0.05)        the gear takes a share mu of the torque it transmits, against the motion
#   Worked: mu 0.2, a stance hip carrying 80 Nm while moving -> 16 Nm lost; the same hip swinging at 10 Nm -> 2 Nm.
# and a SECOND addition (02:10): roll the encoders do not see, growing with the load (env SIM_FLEX="<motor index>:<rad per Nm>,..."):
#     reported q = true q + k * tau        (tau = that joint's PD torque, 20 ms low-pass) through the sim's own encoder-offset path
#   i.e. play / flex between the motor's encoder and the link. Worked: k 0.00145 rad/Nm (0.083 deg/Nm), a stance hip roll carrying
#   70 Nm -> the link sits 0.10 rad (5.8 deg) away from where its encoder says.
# The exam's sim (simulate/build) and its sources are not touched; tools/replay_run.sh --gear uses this binary through the patched
# launcher copy only. With SIM_GEAR_LOSS unset the copy must reproduce the exam's sim bit for bit (checked after every build).
set -euo pipefail
M="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; R="$M/simulate_r2s"
rm -rf "$R/src"; mkdir -p "$R"; cp -r "$M/simulate/src" "$R/src"; cp "$M/simulate/CMakeLists.txt" "$R/"; cp "$M/simulate/config.yaml" "$R/"
[[ -e "$R/mujoco" ]] || ln -s ../simulate/mujoco "$R/mujoco"
python3 - "$R/src/unitree_sdk2_bridge.h" <<'PY'
import sys
p = sys.argv[1]; s = open(p).read()
old = "    void pd_from(const typename LowCmd_t::MsgType& msg)\n    {\n"
assert s.count(old) == 1, s.count(old)
new = '''    void pd_from(const typename LowCmd_t::MsgType& msg)
    {
        pd_raw(msg);
        // r2s copy: load-dependent gear loss, tau_link = tau - mu |tau| tanh(dq / 0.05); SIM_GEAR_LOSS = "hips,knees,ankles" (both
        // legs) or "hipsL,kneesL,anklesL,hipsR,kneesR,anklesR" (per side, tools/plant_fit.py's left / right ratio)
        static const std::vector<double> mu = [] { std::vector<double> v(6, 0.0); const char* e = std::getenv("SIM_GEAR_LOSS");
                                                   if (e) { int n = std::sscanf(e, "%lf,%lf,%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
                                                            if (n <= 3) { v[3] = v[0]; v[4] = v[1]; v[5] = v[2]; } }
                                                   return v; }();
        static const int grp[12] = {0, 0, 0, 1, 2, 2, 3, 3, 3, 4, 5, 5};
        for (int i = 0; i < 12 && i < num_motor_; i++) {
            const double m = mu[grp[i]];
            if (m <= 0) continue;
            mj_data_->ctrl[i] -= m * std::fabs(mj_data_->ctrl[i]) * std::tanh(mj_data_->sensordata[i + num_motor_] / 0.05);
        }
        // r2s copy (2026-11-26): load-dependent STICTION -- the gear's dry friction grows with the torque it carries:
        //     frictionloss_i = F0_i + s |tau_i|        (MuJoCo's own friction constraint: it also HOLDS a joint at rest, which the
        // tanh loss above cannot -- that one vanishes at dq = 0). SIM_GEAR_STICTION = fractions like SIM_GEAR_LOSS (3 or 6 values).
        static const std::vector<double> st = [] { std::vector<double> v(6, 0.0); const char* e = std::getenv("SIM_GEAR_STICTION");
                                                   if (e) { int n = std::sscanf(e, "%lf,%lf,%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
                                                            if (n <= 3) { v[3] = v[0]; v[4] = v[1]; v[5] = v[2]; } }
                                                   return v; }();
        static std::vector<double> fl0;
        if (fl0.empty()) for (int i = 0; i < 12; i++) fl0.push_back(mj_model_->dof_frictionloss[6 + i]);
        for (int i = 0; i < 12 && i < num_motor_; i++) {
            const double s_ = st[grp[i]];
            if (s_ <= 0) continue;
            mj_model_->dof_frictionloss[6 + i] = fl0[i] + s_ * std::fabs(mj_data_->ctrl[i]);
        }
        // r2s copy: load-dependent UNSEEN roll, reported q = true q + k tau (SIM_FLEX = "idx:rad_per_Nm,...")
        if (!flex_init_) {
            flex_init_ = true;
            flex_k_.assign(num_motor_, 0.0); flex_off_.assign(num_motor_, 0.0); flex_tau_.assign(num_motor_, 0.0);
            if (const char* e = std::getenv("SIM_FLEX")) {
                std::string str(e); size_t pos = 0;
                while (pos < str.size()) {
                    size_t c = str.find(',', pos); if (c == std::string::npos) c = str.size();
                    int idx = -1; double k = 0.0;
                    if (std::sscanf(str.substr(pos, c - pos).c_str(), "%d:%lf", &idx, &k) == 2 && idx >= 0 && idx < num_motor_) { flex_k_[idx] = k; flex_on_ = flex_on_ || k != 0.0; }
                    pos = c + 1;
                }
            }
        }
        if (flex_on_) {
            std::lock_guard<std::mutex> lk(enc_mtx_);
            for (int i = 0; i < num_motor_; i++) {
                if (flex_k_[i] == 0.0) continue;
                flex_tau_[i] += 0.1 * (mj_data_->ctrl[i] - flex_tau_[i]);          // 2 ms frames, 20 ms time constant
                flex_off_[i] = flex_k_[i] * flex_tau_[i];
            }
        }
    }

    void pd_raw(const typename LowCmd_t::MsgType& msg)
    {
'''
s = s.replace(old, new)
for old, new in (
    ("    std::atomic<bool> enc_on_{false};\n",
     "    std::atomic<bool> enc_on_{false};\n    bool flex_init_ = false, flex_on_ = false;\n    std::vector<double> flex_k_, flex_off_, flex_tau_;\n"),
    ("    bool encoder_offsets_on() const { return enc_on_.load(std::memory_order_acquire); }",
     "    bool encoder_offsets_on() const { return enc_on_.load(std::memory_order_acquire) || flex_on_; }"),
    ("        std::lock_guard<std::mutex> lk(enc_mtx_);\n        return enc_offset_;\n",
     "        std::lock_guard<std::mutex> lk(enc_mtx_);\n        if (!flex_on_) return enc_offset_;\n"
     "        std::vector<double> o(num_motor_, 0.0);\n"
     "        for (int i = 0; i < num_motor_; i++) o[i] = (i < (int)enc_offset_.size() ? enc_offset_[i] : 0.0) + flex_off_[i];\n"
     "        return o;\n")):
    assert s.count(old) == 1, old
    s = s.replace(old, new)
s = "#include <cmath>\n#include <cstdio>\n#include <cstdlib>\n#include <string>\n" + s
open(p, "w").write(s)
PY
mkdir -p "$R/build"; cd "$R/build"; cmake .. -DCMAKE_BUILD_TYPE=Release > cmake.log 2>&1; make -j16 unitree_mujoco > make.log 2>&1 || { tail -20 make.log; exit 1; }
ls -la "$R/build/unitree_mujoco"
