#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <array>
#include <bitset>
#include <optional>
#include <span>

namespace dice {

using Vec = glm::dvec3;
using Quat = glm::dquat;

struct Cube {
    double side = 0.016; // m
    double mass = 0.0042; // kg
    double radius = 0.0015; // m, spherical offset of the inner cube

    constexpr double coreHalf() const { return side * 0.5 - radius; }
    // Cubic symmetry gives three identical principal moments even with rounding.
    double volume() const;
    double inertia() const;
};

struct Tray {
    double width = 0.30;
    double depth = 0.20;
    double gravity = 9.80665;
    double restitution = 0.42;
    double friction = 0.38;
    double bounceThreshold = 0.04; // m/s
    double cornerModulus = 10e6; // Pa, effective die/floor modulus. Zero selects ideal point contact.
};

struct Pose {
    Vec center{0.0};
    Quat orientation{1.0, 0.0, 0.0, 0.0}; // body to world
};

struct State {
    Pose pose;
    Vec momentum{0.0};        // kg m/s, world space
    Vec angularMomentum{0.0}; // kg m^2/s, about the center of mass
};

struct Face {
    Vec normal;
    int number;
};

inline constexpr std::array<Face, 6> faces{{
    {{0, 1, 0}, 1}, {{1, 0, 0}, 2}, {{0, 0, 1}, 3},
    {{0, 0, -1}, 4}, {{-1, 0, 0}, 5}, {{0, -1, 0}, 6}
}};

int topFace(const Pose& pose);
Pose interpolate(const Pose& previous, const Pose& current, double alpha);

// One fixed step. All parameters use SI units. No sleeping or global state.
inline constexpr int maxDice = 8;
struct Impact {
    int a = -1;
    int b = -1; // -1 for the tray
    double impulse = 0; // largest individual normal impulse in this step, N s
    double approach = 0;
    Vec point{0.0};
    Vec normal{0.0};
};

struct StepReport {
    std::bitset<maxDice> supported; // upward normal impulse in the last substep
    std::array<double, maxDice> twistImpulse{}; // torque integrated about +Y (N m s), corner patch only
    bool diceContact = false;     // pair impulse at any point in the step
    bool sweepLimitReached = false; // remaining time used a discrete step
    Impact strongest;
};
StepReport advance(std::span<State> bodies, const Cube& cube, const Tray& tray, double dt);
void advance(State& body, const Cube& cube, const Tray& tray, double dt);

// Read-only observer. Reporting a result never changes the motion.
class Result {
public:
    void observe(const State& body, const Cube& cube, double dt, bool supported = false);
    std::optional<int> value() const { return face; }
    bool tilted() const { return tiltTime >= 0.5; }

private:
    double quietTime = 0.0;
    double tiltTime = 0.0;
    std::optional<int> face;
};

} // namespace dice
