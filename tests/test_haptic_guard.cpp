#include "haptic_guard/fixture.hpp"
#include "haptic_guard/passivity.hpp"
#include "haptic_guard/tissue.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

#define CHECK(cond)                                                                           \
    do {                                                                                      \
        if (!(cond)) {                                                                        \
            std::cerr << "CHECK FAILED at line " << __LINE__ << ": " << #cond << "\n";        \
            std::exit(1);                                                                     \
        }                                                                                     \
    } while (0)

int main() {
    // 1. Hunt-Crossley soft tissue: zero force in free space, positive on penetration
    haptic_guard::HuntCrossleyTissue tissue{};
    CHECK(tissue.contact_force(-0.002, 0.1) == 0.0);
    CHECK(tissue.contact_force(0.005, 0.0) > 0.0);
    CHECK(tissue.contact_force(0.005, 0.2) > tissue.contact_force(0.005, 0.0));

    // 2. TDPA Passivity Controller: dissipates injected active energy & fails safe on NaN
    haptic_guard::PassivityController pc(0.001, 250.0);
    const double f_out = pc.step(-5.0, 0.2); // active energy injection (f * v < 0)
    CHECK(pc.last_damping() > 0.0);
    CHECK(f_out > -5.0);
    CHECK(pc.step(std::numeric_limits<double>::quiet_NaN(), 0.1) == 0.0);

    // 3. Virtual Fixture: repulsive guidance inside sphere & hard 6.5 N force clamp
    haptic_guard::VirtualFixture vf(haptic_guard::Vec3{0.0, 0.0, 0.0}, 0.02, 1000.0, 6.5);
    const auto outside = vf.guidance_force(haptic_guard::Vec3{0.05, 0.0, 0.0});
    CHECK(outside.x == 0.0 && outside.y == 0.0 && outside.z == 0.0);
    const auto inside = vf.guidance_force(haptic_guard::Vec3{0.01, 0.0, 0.0});
    CHECK(inside.x > 0.0 && inside.x <= 6.5);
    CHECK(vf.clamp_force(18.4) == 6.5);
    CHECK(vf.clamp_force(-12.0) == -6.5);

    std::cout << "All haptic-guard safety tests passed.\n";
    return 0;
}