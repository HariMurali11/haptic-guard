#include "haptic_guard/fixture.hpp"
#include "haptic_guard/passivity.hpp"
#include "haptic_guard/tissue.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <fstream>
#include <iostream>
#include <vector>

struct SimResult {
    std::vector<double> time_s;
    std::vector<double> tip_force_n;
    std::vector<double> slave_pos_mm;
    double peak_force_n{0.0};
};

static SimResult run_teleop(bool enable_guard, std::size_t delay_ms) {
    constexpr double dt = 0.001; // 1 kHz control loop
    constexpr std::size_t steps = 2500; // 2.5 seconds
    constexpr double mass_m = 0.15;
    constexpr double mass_s = 0.12;
    constexpr double kp = 160.0;
    constexpr double kd = 6.0;
    constexpr double kGuardKd = 20.0;
    constexpr double kPushLimitN = 6.0;

    haptic_guard::HuntCrossleyTissue tissue{};
    haptic_guard::PassivityController tdpa(dt, 300.0);
    haptic_guard::VirtualFixture fixture(haptic_guard::Vec3{0.0, 0.0, 0.03}, 0.01, 400.0, 6.5);

    double xm = 0.0, vm = 0.0;
    double xs = 0.0, vs = 0.0;

    std::deque<double> pos_pipe(delay_ms, 0.0);
    std::deque<double> force_pipe(delay_ms, 0.0);

    SimResult res;
    res.time_s.reserve(steps);
    res.tip_force_n.reserve(steps);
    res.slave_pos_mm.reserve(steps);

    for (std::size_t k = 0; k < steps; ++k) {
        const double t = static_cast<double>(k) * dt;
        // Surgeon applies a steady 4.0 N push toward tissue located at x = 0.005 m
        const double f_human = (t < 2.0) ? 4.0 : 0.0;

        const double delayed_force = force_pipe.front();
        force_pipe.pop_front();

        const double f_fb = enable_guard
            ? fixture.clamp_force(tdpa.step(delayed_force, vm))
            : delayed_force;

        // Master console dynamics
        const double am = (f_human - f_fb - 2.5 * vm) / mass_m;
        vm += am * dt;
        xm += vm * dt;

        pos_pipe.push_back(xm);
        const double delayed_xm = pos_pipe.front();
        pos_pipe.pop_front();

        // Patient-side slave robot + Hunt-Crossley tissue contact at x >= 0.005 m
        const double f_tissue = tissue.contact_force(xs - 0.005, vs);
        double f_ctrl = kp * (delayed_xm - xs) - kd * vs;
        if (enable_guard) {
            // Limit the push below the tissue limit and add patient-side damping so that
            // momentum does not carry the tool past it on contact.
            const double push = std::clamp(kp * (delayed_xm - xs), -kPushLimitN, kPushLimitN);
            f_ctrl = fixture.clamp_force(push - kGuardKd * vs);
        }

        const double as = (f_ctrl - f_tissue) / mass_s;
        vs += as * dt;
        xs += vs * dt;

        force_pipe.push_back(f_tissue);

        res.time_s.push_back(t);
        res.tip_force_n.push_back(f_tissue);
        res.slave_pos_mm.push_back(xs * 1000.0);
        res.peak_force_n = std::max(res.peak_force_n, std::abs(f_tissue));
    }
    return res;
}

int main() {
    constexpr std::size_t kDelayMs = 60; // 60 ms one-way (120 ms RTT) telesurgery link
    const auto unguarded = run_teleop(false, kDelayMs);
    const auto guarded = run_teleop(true, kDelayMs);

    std::ofstream csv("sim_trace.csv");
    csv << "time_s,unguarded_force_n,guarded_force_n,unguarded_pos_mm,guarded_pos_mm\n";
    for (std::size_t i = 0; i < unguarded.time_s.size(); ++i) {
        csv << unguarded.time_s[i] << ","
            << unguarded.tip_force_n[i] << ","
            << guarded.tip_force_n[i] << ","
            << unguarded.slave_pos_mm[i] << ","
            << guarded.slave_pos_mm[i] << "\n";
    }

    std::cout << "60 ms One-Way Telesurgery Link (1 kHz Loop)\n"
              << "Uncontrolled Peak Tissue Force: " << unguarded.peak_force_n << " N\n"
              << "haptic-guard Peak Tissue Force: " << guarded.peak_force_n << " N (Limit: 6.5 N)\n";
    if (guarded.peak_force_n > 6.5) {
        std::cerr << "FAIL: guarded peak tissue force exceeds 6.5 N\n";
        return 1;
    }
    return 0;
}