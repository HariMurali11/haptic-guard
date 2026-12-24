#pragma once

#include <algorithm>
#include <cmath>

namespace haptic_guard {

// 1-DOF Time-Domain Passivity Approach (TDPA):
// Passivity Observer (PO) integrates net energy flowing into the delayed channel.
// Passivity Controller (PC) injects exact variable damping when E_obs < 0.
class PassivityController {
public:
    explicit PassivityController(double dt_s = 0.001, double max_damping = 250.0) noexcept
        : dt_(dt_s), max_damping_(max_damping) {}

    void reset() noexcept {
        energy_j_ = 0.0;
        last_damping_ = 0.0;
    }

    // Returns passive-stabilized feedback force (N).
    double step(double raw_force_n, double velocity_mps) noexcept {
        if (!std::isfinite(raw_force_n) || !std::isfinite(velocity_mps)) {
            return 0.0; // Fail-safe on sensor/network NaN
        }

        // Power entering the delayed port: P = f * v
        energy_j_ += raw_force_n * velocity_mps * dt_;
        last_damping_ = 0.0;

        if (energy_j_ < 0.0) {
            const double v2 = velocity_mps * velocity_mps;
            if (v2 > 1e-8) {
                const double alpha = std::min(max_damping_, -energy_j_ / (dt_ * v2));
                const double f_damp = alpha * velocity_mps;
                energy_j_ += alpha * v2 * dt_;
                last_damping_ = alpha;
                return raw_force_n + f_damp;
            }
        }
        return raw_force_n;
    }

    double observed_energy() const noexcept { return energy_j_; }
    double last_damping() const noexcept { return last_damping_; }

private:
    double dt_;
    double max_damping_;
    double energy_j_{0.0};
    double last_damping_{0.0};
};

} // namespace haptic_guard