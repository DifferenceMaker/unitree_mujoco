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
# THIRD and FOURTH (2026-11-26 day): joint play, a free band between the motor's encoder and the link (env SIM_PLAY="<idx>:<rad>,..."):
#     T = dz(T0, kp b), reported q = true q + clip(T0 / kp, -b, b)        and a motor gain error (env SIM_GAIN="hips,knees,ankles"): tau x g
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
        if (!flex_init_) {                                  // r2s copy: SIM_FLEX / SIM_PLAY = "idx:value,...", parsed once before the first PD
            flex_k_.assign(num_motor_, 0.0); flex_off_.assign(num_motor_, 0.0); flex_tau_.assign(num_motor_, 0.0);
            play_b_.assign(num_motor_, 0.0); play_off_.assign(num_motor_, 0.0);
            bool fon = false, pon = false;
            auto parse = [this](const char* name, std::vector<double>& v, bool& on) {
                const char* e = std::getenv(name); if (!e) return;
                std::string str(e); size_t pos = 0;
                while (pos < str.size()) {
                    size_t c = str.find(',', pos); if (c == std::string::npos) c = str.size();
                    int idx = -1; double k = 0.0;
                    if (std::sscanf(str.substr(pos, c - pos).c_str(), "%d:%lf", &idx, &k) == 2 && idx >= 0 && idx < num_motor_) { v[idx] = k; on = on || k != 0.0; }
                    pos = c + 1;
                }
            };
            parse("SIM_FLEX", flex_k_, fon); parse("SIM_PLAY", play_b_, pon);
            { std::lock_guard<std::mutex> lk(enc_mtx_); flex_on_ = fon; play_on_ = pon; }
            flex_init_ = true;
        }
        pd_raw(msg);
        // r2s copy: load-dependent gear loss, tau_link = tau - mu |tau| tanh(dq / 0.05); SIM_GEAR_LOSS = "hips,knees,ankles" (both
        // legs) or "hipsL,kneesL,anklesL,hipsR,kneesR,anklesR" (per side, tools/plant_fit.py's left / right ratio)
        static const std::vector<double> mu = [] { std::vector<double> v(6, 0.0); const char* e = std::getenv("SIM_GEAR_LOSS");
                                                   if (e) { int n = std::sscanf(e, "%lf,%lf,%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
                                                            if (n <= 3) { v[3] = v[0]; v[4] = v[1]; v[5] = v[2]; } }
                                                   return v; }();
        static const int grp[12] = {0, 0, 0, 1, 2, 2, 3, 3, 3, 4, 5, 5};
        // r2s copy (2026-11-26b): MOTOR GAIN error -- the motor delivers g x the torque its PD asks for. SIM_GAIN = "hips,knees,ankles"
        // (or 6 values, per side), default 1.
        static const std::vector<double> gn = [] { std::vector<double> v(6, 1.0); const char* e = std::getenv("SIM_GAIN");
                                                   if (e) { int n = std::sscanf(e, "%lf,%lf,%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
                                                            if (n <= 3) { v[3] = v[0]; v[4] = v[1]; v[5] = v[2]; } }
                                                   return v; }();
        for (int i = 0; i < 12 && i < num_motor_; i++) mj_data_->ctrl[i] *= gn[grp[i]];
        // r2s copy (2026-11-26b): JOINT PLAY (backlash) -- between the motor (its encoder) and the link there is a free band of +-b rad
        // (SIM_PLAY = "idx:b,..."). With the rotor taken as settled (it is light), the gear touches only when the PD pushes harder than
        // kp b, and the link gets what is left:
        //     T = dz(T0, kp b),   dz(x, w) = x - clip(x, -w, w)        T0 = the PD torque with the play closed
        //     reported q = true q + clip(T0 / kp, -b, b)               the encoder sits on the motor's side of the gap
        // Inside the band the link is FREE (no torque, the encoder reads the command): it stays where it was left, which a spring
        // (SIM_FLEX) can not do. Worked: b 0.01 rad (0.57 deg), hip roll kp 200 -> no torque until the PD asks for 2 Nm.
        if (play_on_) {
            std::lock_guard<std::mutex> lk(enc_mtx_);
            for (int i = 0; i < num_motor_; i++) {
                const double b = play_b_[i];
                if (b <= 0.0) continue;
                const double kp = msg.motor_cmd()[i].kp() * (i < 12 ? gn[grp[i]] : 1.0);
                if (kp <= 0.0) continue;                                 // damping mode: no position loop, the last offset stays
                const double T0 = mj_data_->ctrl[i] + kp * play_off_[i];    // pd_raw closed the PD on the reading, which held the last play offset
                const double po = std::max(-b, std::min(b, T0 / kp));
                play_off_[i] = po;
                mj_data_->ctrl[i] = T0 - kp * po;
            }
        }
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
     "    std::atomic<bool> enc_on_{false};\n    bool flex_init_ = false, flex_on_ = false, play_on_ = false;\n    std::vector<double> flex_k_, flex_off_, flex_tau_, play_b_, play_off_;\n"),
    ("    bool encoder_offsets_on() const { return enc_on_.load(std::memory_order_acquire); }",
     "    bool encoder_offsets_on() const { return enc_on_.load(std::memory_order_acquire) || flex_on_ || play_on_; }"),
    ("        std::lock_guard<std::mutex> lk(enc_mtx_);\n        return enc_offset_;\n",
     "        std::lock_guard<std::mutex> lk(enc_mtx_);\n        if (!flex_on_ && !play_on_) return enc_offset_;\n"
     "        std::vector<double> o(num_motor_, 0.0);\n"
     "        for (int i = 0; i < num_motor_; i++) o[i] = (i < (int)enc_offset_.size() ? enc_offset_[i] : 0.0) + flex_off_[i] + play_off_[i];\n"
     "        return o;\n")):
    assert s.count(old) == 1, old
    s = s.replace(old, new)
s = "#include <algorithm>\n#include <cmath>\n#include <cstdio>\n#include <cstdlib>\n#include <string>\n" + s
open(p, "w").write(s)
PY
mkdir -p "$R/build"; cd "$R/build"; cmake .. -DCMAKE_BUILD_TYPE=Release > cmake.log 2>&1; make -j16 unitree_mujoco > make.log 2>&1 || { tail -20 make.log; exit 1; }
ls -la "$R/build/unitree_mujoco"
