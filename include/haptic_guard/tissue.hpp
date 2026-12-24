#pragma once

#include <algorithm>
#include <cmath>

namespace haptic_guard {

// Nonlinear Hunt-Crossley viscoelastic soft-tissue contact model:
// F(x, v) = K * x^n + B * x^n * v   for x > 0, else 0.
struct HuntCrossleyTissue {
    double stiffness_k{1800.0}; // N / m^n
    double damping_b{950.0};    // N*s / m^(n+1)
    double exponent_n{1.5};     // Hertzian/soft-tissue nonlinearity

    double contact_force(double penetration_m, double velocity_mps) const noexcept {
        if (!std::isfinite(penetration_m) || !std::isfinite(velocity_mps) || penetration_m <= 0.0) {
            return 0.0;
        }
        const double xn = std::pow(penetration_m, exponent_n);
        const double force = (stiffness_k + damping_b * velocity_mps) * xn;
        return std::max(0.0, force); // Tissue cannot pull on the instrument tip
    }
};

} // namespace haptic_guard