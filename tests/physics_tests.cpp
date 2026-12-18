#include <dice/throw.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {
using namespace dice;
constexpr Cube cube{.radius = 0}; // original sharp-cube baseline
constexpr double dt = 1.0 / 2000;

void check(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}

void flight() {
    Tray tray;
    State s;
    s.pose.center.y = 1.0;
    for (int i = 0; i < 400; ++i)
        advance(s, cube, tray, dt);
    check(std::abs(s.pose.center.y - (1 - 0.02 * tray.gravity)) < 1e-12, "fall distance");
    check(std::abs(s.momentum.y / cube.mass + 0.2 * tray.gravity) < 1e-12, "fall speed");

    tray.gravity = 0.0;
    s.momentum = cube.mass * Vec(0.1, 0.3, -0.02);
    const Vec axis = glm::normalize(Vec(2, 1, -3));
    const double inertia = cube.mass * cube.side * cube.side / 6;
    s.angularMomentum = inertia * 15.0 * axis;
    s.pose.orientation = glm::angleAxis(1.0, Vec(1, 0, 0));
    const State before = s;
    for (int i = 0; i < 1000; ++i)
        advance(s, cube, tray, dt);
    check(s.momentum == before.momentum && s.angularMomentum == before.angularMomentum,
          "free momentum conservation");
    auto expected = glm::angleAxis(7.5, axis) * before.pose.orientation;
    check(glm::length(s.pose.orientation - expected) < 1e-11, "world-space rotation");
    check(std::abs(glm::length(s.pose.orientation) - 1) < 1e-14, "quaternion norm");
}

void impacts() {
    Tray tray;
    tray.gravity = 0;
    tray.friction = 0;
    tray.restitution = 0.65;
    State s;
    s.pose.center.y = cube.side / 2 + 0.0004;
    s.momentum = cube.mass * Vec(0.2, -2, 0.3);
    advance(s, cube, tray, dt);
    check(glm::length(s.momentum / cube.mass - Vec(0.2, 1.3, 0.3)) < 1e-7,
          "restitution and tangential momentum");
    check(glm::length(s.angularMomentum) / cube.inertia() < 1e-5, "symmetric face impact");
    check(std::abs(s.pose.center.y - cube.side / 2 - 0.00039) < 1e-8, "bounce timing");

    // An elastic impact at a single corner must preserve angular momentum
    // about that fixed contact point and exchange translation for rotation.
    tray.restitution = 1;
    s = {};
    s.pose.orientation = glm::angleAxis(0.35, glm::normalize(Vec(1, 0, -2)));
    Vec arm = s.pose.orientation * Vec(cube.side / 2, -cube.side / 2, cube.side / 2);
    s.pose.center.y = -arm.y;
    s.momentum = cube.mass * Vec(0, -1, 0);
    const Vec contact = s.pose.center + arm;
    const Vec initialL = glm::cross(-arm, s.momentum);
    advance(s, cube, tray, dt);
    const Vec finalL = glm::cross(s.pose.center - contact, s.momentum) + s.angularMomentum;
    const double twiceEnergy = glm::dot(s.momentum, s.momentum) / cube.mass
        + glm::dot(s.angularMomentum, s.angularMomentum) / cube.inertia();
    check(glm::length(s.angularMomentum) > 1e-6, "off-center torque");
    check(glm::length(initialL - finalL) < 1e-12, "angular momentum about contact");
    check(std::abs(twiceEnergy - cube.mass) < 1e-10, "elastic corner energy");
    check(glm::length(s.pose.center - (contact - arm + dt * s.momentum / cube.mass)) < 1e-12,
          "impact at beginning of step");

    // The full face slides diagonally. Total tangential impulse should
    // saturate the circular Coulomb bound, independent of slip direction.
    tray.friction = 0.2;
    tray.restitution = 0;
    s = {};
    s.pose.center.y = cube.side / 2 + 0.0001;
    s.momentum = cube.mass * Vec(3, -1, 4);
    advance(s, cube, tray, dt);
    check(glm::length(s.momentum / cube.mass - Vec(2.88, 0, 3.84)) < 1e-6, "Coulomb sliding");

    tray.friction = 0;
    tray.restitution = 1;
    s = {};
    s.pose.center = {tray.width / 2 - cube.side / 2 - 0.00025, cube.side / 2 + 0.00025, 0};
    s.momentum = cube.mass * Vec(1, -1, 0);
    advance(s, cube, tray, dt);
    check(glm::length(s.momentum / cube.mass - Vec(-1, 1, 0)) < 1e-6, "wall plus floor");
}

// Rotate a floor impact onto the left wall. With gravity off, both solver
// paths must produce the same rebound, friction and torque up to rotation.
void floorWallEquivalence() {
    Tray tray;
    tray.gravity = 0;
    const Quat turn(Vec(0, 1, 0), Vec(1, 0, 0));
    const Vec origin(-tray.width / 2, 0.06, 0);
    for (const Cube shape : {cube, Cube{}}) {
        for (double angle : {0.0, 0.34}) {
            State floor;
            floor.pose.orientation = glm::angleAxis(angle, glm::normalize(Vec(1, 0, 2)));
            const auto r = glm::mat3_cast(floor.pose.orientation);
            floor.pose.center.y = shape.radius + shape.coreHalf()
                * (std::abs(r[0].y) + std::abs(r[1].y) + std::abs(r[2].y));
            floor.momentum = shape.mass * Vec(1.3, -2, -0.65);
            floor.angularMomentum = shape.inertia() * Vec(14, -25, 30);
            State wall{{origin + turn * floor.pose.center, turn * floor.pose.orientation},
                       turn * floor.momentum, turn * floor.angularMomentum};
            const auto hit = advance(std::span(&floor, 1), shape, tray, dt);
            const auto other = advance(std::span(&wall, 1), shape, tray, dt);
            check(hit.strongest.impulse > 0 &&
                  std::abs(hit.strongest.impulse - other.strongest.impulse) < 1e-12,
                  "rotated contact impulse");
            check(glm::length(turn * floor.momentum - wall.momentum) / shape.mass < 1e-9,
                  "rotated rebound and friction");
            check(glm::length(turn * floor.angularMomentum - wall.angularMomentum)
                  / shape.inertia() < 1e-7, "rotated contact torque");
        }
    }
}

void rest() {
    State s;
    s.pose.center.y = cube.side / 2;
    Result result;
    for (int i = 0; i < 10000; ++i) {
        advance(s, cube, Tray{}, dt);
        result.observe(s, cube, dt);
    }
    check(result.value() == 1, "settled face");
    check(glm::length(s.pose.center - Vec(0, cube.side / 2, 0)) < 1e-7, "rest drift");
    check(glm::length(s.momentum) / cube.mass < 1e-7, "rest speed");
    check(glm::length(s.angularMomentum) / cube.inertia() < 1e-5, "rest spin");
    s.momentum = cube.mass * Vec(0.01, 0, 0);
    result.observe(s, cube, dt, true);
    check(!result.value(), "moving again clears the settled result");
    s.momentum = Vec(0);
    s.pose.orientation = glm::angleAxis(0.7, Vec(1, 0, 0));
    s.pose.center.y = cube.side / 2 * (std::sin(0.7) + std::cos(0.7));
    for (int i = 0; i < 1100; ++i)
        result.observe(s, cube, dt);
    check(result.tilted(), "tilted die indicator");
    check(!result.value(), "no premature result while leaning on an edge");
    for (auto f : faces) {
        s.pose.orientation = Quat(f.normal, Vec(0, 1, 0));
        check(topFace(s.pose) == f.number, "face mapping");
    }
}

// Compare tipping about a supported edge before the next face strikes.
double tipping(int hz) {
    State s;
    const double angle = 0.42;
    s.pose.center.y = cube.side / 2 * (std::cos(angle) + std::sin(angle));
    s.pose.orientation = glm::angleAxis(angle, Vec(0, 0, 1));
    for (int i = 0; i < hz / 50; ++i)
        advance(s, cube, Tray{}, 1.0 / hz);
    return 2 * std::atan2(s.pose.orientation.z, s.pose.orientation.w);
}

void convergence() {
    const double reference = tipping(80000);
    check(reference < 0.40 && reference > 0.1, "tipping direction");
    double prior = 1;
    for (int hz : {500, 1000, 2000, 4000, 5000, 8000, 10000, 12000, 16000, 20000}) {
        const double error = std::abs(tipping(hz) - reference);
        std::cout << hz << " Hz tipping error (rad): " << error << '\n';
        check(error < prior && error < 0.01, "timestep convergence");
        prior = error;
    }
}

void rolls(int hz, int count) {
    std::mt19937 engine(5600);
    Tray tray;
    // Keep the original deadline at lower rates. At high rates a wall-braced
    // die can take over 20 s to tip as numerical contact drift decreases.
    const int limitSeconds = hz >= 10000 ? 30 : 10;
    int pastTenSeconds = 0;
    double longest = 0;
    for (int roll = 0; roll < count; ++roll) {
        State s = randomThrow(cube, tray, engine);
        Result result;
        int i = 0;
        for (; i < limitSeconds * hz && !result.value(); ++i) {
            advance(s, cube, tray, 1.0 / hz);
            result.observe(s, cube, 1.0 / hz);
            const auto& p = s.pose.center;
            auto r = glm::mat3_cast(s.pose.orientation);
            Vec e = cube.side / 2 * (glm::abs(r[0]) + glm::abs(r[1]) + glm::abs(r[2]));
            check(p.y >= e.y - 1e-10 && std::abs(p.x) + e.x <= tray.width / 2 + 1e-10
                  && std::abs(p.z) + e.z <= tray.depth / 2 + 1e-10, "tray containment");
        }
        longest = std::max(longest, double(i) / hz);
        pastTenSeconds += i > 10 * hz;
        check(result.value().has_value(), "throw failed to settle within the test horizon");
    }
    std::cout << hz << " Hz: " << count << " throws, longest " << longest << " s, "
              << pastTenSeconds << " beyond 10 s\n";
}
} // namespace

int main(int argc, char** argv) {
    const bool stress = argc == 2 && std::string_view(argv[1]) == "--stress";
    if (argc != 1 && !stress)
        return 2;
    try {
        flight();
        impacts();
        floorWallEquivalence();
        rest();
        convergence();
        for (int hz : {500, 1000, 2000, 4000, 10000, 20000})
            rolls(hz, stress ? 1000 : 32);
        std::cout << "Physics checks passed\n";
    } catch (const std::exception& e) {
        std::cerr << "Failure: " << e.what() << '\n';
        return 1;
    }
}
