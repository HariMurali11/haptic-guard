# haptic-guard

A 1 kHz C++20 bilateral surgical teleoperation passivity controller and virtual fixture safety kernel designed to keep tool-tip forces stable and below clinical thresholds (6.5 N) under delayed network links.

## Architecture

- **Hunt-Crossley Soft-Tissue Physics (tissue.hpp)**: Nonlinear viscoelastic contact model capturing tissue stiffness, hysteresis, and one-sided contact.
- **Time-Domain Passivity Controller (passivity.hpp)**: Tracks real-time mechanical energy across the delayed communication channel at 1 kHz and injects exact variable damping whenever network latency injects destabilizing energy.
- **Forbidden-Region Virtual Fixtures (fixture.hpp)**: Computes repulsive 3D guidance forces around anatomical keep-out zones and enforces a hard 6.5 N peak force clamp with NaN fail-safe behavior.
- **Telesurgery Fault-Injection Harness (sim_main.cpp)**: Compares uncontrolled force feedback against haptic-guard over a 60 ms one-way (120 ms RTT) link and exports sim_trace.csv for plotting.

## Limitations

- The 6.5 N result holds for this simulated plant and tissue model only. It is not a safety guarantee for hardware.
- Uses a lumped-parameter 1-DOF master-slave plant rather than a full 7-DOF surgical manipulator kinematics chain.
- Models constant 60 ms link delay; production telesurgery links also require packet-loss interpolation and clock-skew compensation.

## Build & Run

    cmake -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build --parallel
    ctest --test-dir build --output-on-failure
    ./build/haptic_guard_sim
    python scripts/plot_stability.py
