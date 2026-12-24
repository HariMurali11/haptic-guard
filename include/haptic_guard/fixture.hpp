#pragma once

#include <algorithm>
#include <cmath>

namespace haptic_guard {

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

// Forbidden-Region Virtual Fixture (FRVF) with hard clinical force clamp (6.5 N).
class VirtualFixture {
public:
    VirtualFixture(Vec3 center_m, double radius_m, double stiffness_npm = 400.0, double max_force_n = 6.5) noexcept
        : center_(center_m), radius_(radius_m), stiffness_(stiffness_npm), max_force_(max_force_n) {}

    // Computes repulsive guidance force pushing the tool away from the keep-out sphere.
    Vec3 guidance_force(Vec3 tip_m) const noexcept {
        const double dx = tip_m.x - center_.x;
        const double dy = tip_m.y - center_.y;
        const double dz = tip_m.z - center_.z;
        const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

        if (!std::isfinite(dist) || dist >= radius_ || dist < 1e-9) {
            return Vec3{0.0, 0.0, 0.0};
        }
        const double pen = radius_ - dist;
        const double mag = std::min(max_force_, stiffness_ * pen);
        const double inv_d = 1.0 / dist;
        return Vec3{mag * dx * inv_d, mag * dy * inv_d, mag * dz * inv_d};
    }

    double clamp_force(double force_n) const noexcept {
        if (!std::isfinite(force_n)) return 0.0;
        return std::clamp(force_n, -max_force_, max_force_);
    }

    double max_force() const noexcept { return max_force_; }

private:
    Vec3 center_;
    double radius_;
    double stiffness_;
    double max_force_;
};

} // namespace haptic_guard