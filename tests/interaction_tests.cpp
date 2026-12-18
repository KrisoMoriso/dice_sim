#include <dice/collision.hpp>
#include <dice/throw.hpp>

#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string_view>

namespace {
using namespace dice;
constexpr Cube cube{.radius = 0}; // original sharp-cube baseline
constexpr double h = cube.side / 2;
constexpr double dt = 1.0 / 2000;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

Vec angular(const State& s) {
    return s.angularMomentum + glm::cross(s.pose.center, s.momentum);
}

void faceImpact() {
    Tray tray;
    tray.gravity = tray.friction = 0;
    tray.restitution = 0.6;
    std::array<State, 2> s;
    s[0].pose.center = {-h - 0.0002, 0.1, 0};
    s[1].pose.center = {h, 0.1, 0};
    s[1].pose.orientation = glm::angleAxis(std::acos(-1.0) / 4, Vec(1,0,0));
    const auto axis = separation(s[0].pose, s[1].pose, h);
    check(std::abs(axis.gap - 0.0002) < 1e-12, "face separation");
    check(contactPoints(s[0].pose, s[1].pose, h, axis, 0.001).count == 8,
          "rotated face intersection should be an octagon");
    s[0].momentum.x = cube.mass;
    advance(s, cube, tray, dt);
    check(std::abs(s[0].momentum.x / cube.mass - 0.2) < 1e-7 &&
          std::abs(s[1].momentum.x / cube.mass - 0.8) < 1e-7, "equal mass restitution");
    check(std::abs(s[1].pose.center.x - h - 0.00024) < 1e-8, "pair impact timing");
    for (auto& body : s)
        check(glm::length(body.angularMomentum) < 1e-11, "spurious centered torque");
}

void obliqueImpact() {
    Tray tray;
    tray.gravity = 0;
    std::array<State, 2> s;
    s[0].pose.center = {-h, 0.1, 0.011};
    s[1].pose.center = {h, 0.1, 0};
    s[0].momentum = Vec(1,0.3,0) * cube.mass;
    const Vec p = s[0].momentum;
    const Vec l = angular(s[0]);
    advance(s, cube, tray, dt);
    check(glm::length(s[0].momentum + s[1].momentum - p) < 1e-12, "pair linear momentum");
    check(glm::length(angular(s[0]) + angular(s[1]) - l) < 1e-12, "pair angular momentum");
    check(s[1].momentum.y > 0 && glm::length(s[1].angularMomentum) > 1e-6,
          "friction and spin transfer");
}

void edgeImpact() {
    // Supporting edges along u and v, with a common normal perpendicular to both.
    const Vec n(0,1,0);
    std::array<State, 2> s;
    s[0].pose.orientation = glm::angleAxis(0.65, Vec(1,0,0));
    s[1].pose.orientation = glm::angleAxis(0.8, Vec(0,1,0)) * glm::angleAxis(0.72, Vec(1,0,0));
    const Vec p(0,0.1,0);
    for (int i = 0; i < 2; ++i) {
        const auto q = s[i].pose.orientation;
        s[i].pose.center = p + (i ? -h : h) * (q * Vec(0,1,-1));
    }
    const auto axis = separation(s[0].pose, s[1].pose, h);
    check(axis.axisA == 0 && axis.axisB == 0 && glm::length(axis.normal - n) < 1e-10,
          "edge separating axis");
    const auto points = contactPoints(s[0].pose, s[1].pose, h, axis, 1e-6);
    check(points.count == 1 && glm::length(points.points[0] - p) < 1e-10, "edge closest point");
    Tray tray;
    tray.gravity = tray.friction = 0;
    s[0].momentum = -cube.mass * n;
    advance(s, cube, tray, dt);
    check(s[1].momentum.y < 0 && glm::length(s[0].angularMomentum) > 1e-6, "edge impact");
}

void simultaneous(double spacing, double speed, double duration) {
    Tray tray;
    tray.gravity = tray.friction = 0;
    tray.restitution = 1;
    std::array<State, 3> s;
    for (int i = 0; i < 3; ++i) {
        s[i].pose.center = {(i - 1) * spacing, 0.1, 0};
        s[i].momentum.x = (1 - i) * speed * cube.mass;
    }
    advance(s, cube, tray, duration);
    for (int i = 0; i < 3; ++i)
        check(std::abs(s[i].momentum.x / cube.mass - (i - 1) * speed) < 1e-7, "three-body symmetry");
}

void repeatedBounces() {
    Tray tray;
    tray.gravity = tray.friction = 0;
    tray.restitution = 1;
    tray.width = 2 * cube.side;
    std::array<State, 1> s;
    s[0].pose.center.y = 0.1;
    s[0].momentum.x = 50 * cube.mass;
    const auto report = advance(s, cube, tray, 1.0 / 500);
    // 100 mm total travel, reversing at 8, 24, 40, 56, 72 and 88 mm.
    check(!report.sweepLimitReached, "exhausted sweep budget");
    check(std::abs(s[0].pose.center.x - 0.004) < 1e-8, "multiple wall impacts in one step");
    check(std::abs(s[0].momentum.x / cube.mass - 50) < 1e-7, "multiple elastic rebounds");
}

void fastCrossing() {
    Tray tray;
    tray.gravity = tray.friction = 0;
    tray.restitution = 0.6;
    constexpr double duration = 1.0 / 500;
    // Both endpoints of the unconstrained flight are outside the bounding spheres.
    auto launch = [](double offset) {
        std::array<State, 2> s;
        s[0].pose.center = {-0.025, 0.1, offset};
        s[1].pose.center = { 0.025, 0.1, 0};
        s[0].momentum.x =  30 * cube.mass;
        s[1].momentum.x = -30 * cube.mass;
        return s;
    };
    for (int steps : {1, 2, 4, 8}) {
        auto s = launch(0);
        bool hit = false;
        for (int i = 0; i < steps; ++i)
            hit |= advance(s, cube, tray, duration / steps).diceContact;
        check(hit, "missed transient face impact");
        const double after = duration - (0.025 - h) / 30;
        check(std::abs(s[0].pose.center.x + h + 18 * after) < 1e-8, "fast impact timing");
        check(std::abs(s[1].momentum.x / cube.mass - 18) < 1e-7, "fast restitution");
    }
    auto miss = launch(cube.side + 1e-5);
    check(!advance(miss, cube, tray, duration).diceContact, "false grazing collision");
    auto graze = launch(cube.side - 1e-5);
    check(advance(graze, cube, tray, duration).diceContact, "missed grazing collision");
}

void spinSweep() {
    Tray tray;
    tray.gravity = tray.friction = 0;
    constexpr double duration = 1.0 / 500;
    // The projected width is identical at both ends of a quarter turn.
    std::array<State, 2> s;
    s[0].pose.center = {0, 0.1, 0};
    s[0].angularMomentum.z = cube.inertia() * std::numbers::pi / (2 * duration);
    s[1].pose.center = {h + 0.0105, 0.1, 0};
    State single = s[0];
    single.pose.center.y = 0.0105;
    advance(single, cube, tray, duration);
    check(single.momentum.y > 0, "missed spinning edge against floor");
    check(advance(s, cube, tray, duration).diceContact, "missed spinning edge against die");
    check(s[1].momentum.x > 0, "spinning edge impulse direction");
}

void stack() {
    std::array<State, 3> s;
    std::array<Result, 3> results;
    for (int i = 0; i < 3; ++i)
        s[i].pose.center.y = h + cube.side * i;
    for (int k = 0; k < 1000; ++k) {
        auto report = advance(s, cube, Tray{}, dt);
        for (int i = 0; i < 3; ++i)
            results[i].observe(s[i], cube, dt, report.supported[i]);
    }
    for (int i = 0; i < 3; ++i) {
        check(results[i].value() == 1, "stack result");
        check(glm::length(s[i].pose.center - Vec(0, h + cube.side*i, 0)) < 1e-6, "stack drift");
    }
}

void nearlyFlatStack() {
    // Reproduce the rocking in 20 kHz throw 3079983539 without depending
    // on a particular random number distribution. Two slightly tilted faces
    // meet at crossing edges, with the upper center over the overlap.
    constexpr double step = 1.0 / 20000;
    std::array<State, 2> s;
    const auto tilt = glm::angleAxis(1e-5, Vec(1,0,0));
    s[0].pose.orientation = tilt;
    s[1].pose.orientation = glm::angleAxis(2.4, Vec(0,1,0)) * tilt;
    const Vec lowerArm = tilt * Vec(0,h,-h);
    s[0].pose.center.y = lowerArm.y;
    s[1].pose.center = s[0].pose.center + lowerArm + s[1].pose.orientation * Vec(0,h,-h);
    const auto& a = s[1].pose;
    const auto& b = s[0].pose;
    const auto axis = separation(a, b, h);
    check(axis.axisA == 0 && axis.axisB == 0, "expected crossing edges on stack");
    check(contactPoints(a, b, h, axis, 2e-6).count >= 3, "missing stack support polygon");
    check(contactPoints(a, b, h, axis, 1e-9).count == 1, "expanded contact outside tolerance");

    const Vec start = a.center;
    Result result;
    for (int k = 0; k < 5000; ++k) {
        const auto report = advance(s, cube, Tray{}, step);
        result.observe(s[1], cube, step, report.supported[1]);
        check(glm::length(s[1].angularMomentum) / cube.inertia() < 1e-4, "stack rocking");
    }
    check(result.value() == 1 && glm::length(a.center - start) < 1e-7, "stack failed to settle");
}

void groups(int count, int trials, int hz = 2000, double speed = 1, Cube shape = cube) {
    std::mt19937 engine(5600);
    double worst = 0;
    int settled = 0, tilted = 0, collisions = 0;
    for (int trial = 0; trial < trials; ++trial) {
        std::array<State, maxDice> storage;
        std::span<State> s(storage.data(), std::size_t(count));
        std::array<Result, maxDice> results;
        throwDice(s, shape, Tray{}, engine);
        for (auto& body : s)
            body.momentum *= Vec(speed, 1, speed);
        bool met = false;
        for (int step = 0; step < 2 * hz; ++step) {
            auto report = advance(s, shape, Tray{}, 1.0 / hz);
            check(!report.sweepLimitReached, "sweep budget exhausted in group throw");
            met |= report.diceContact;
            bool complete = true;
            for (int i = 0; i < count; ++i) {
                results[i].observe(s[i], shape, 1.0 / hz, report.supported[i]);
                complete &= results[i].value().has_value();
                const auto& p = s[i].pose.center;
                const auto r = glm::mat3_cast(s[i].pose.orientation);
                const Vec e = shape.coreHalf() * (glm::abs(r[0]) + glm::abs(r[1]) + glm::abs(r[2]))
                            + shape.radius;
                check(p.y >= e.y - 1e-9 && std::abs(p.x) + e.x <= Tray{}.width / 2 + 1e-9
                      && std::abs(p.z) + e.z <= Tray{}.depth / 2 + 1e-9, "containment");
                for (int j = 0; j < i; ++j) {
                    if (glm::length(p - s[j].pose.center) > 0.03)
                        continue;
                    const auto axis = separation(s[i].pose, s[j].pose, shape.coreHalf(), shape.radius);
                    worst = std::max(worst, -axis.gap);
                }
            }
            if (complete) {
                ++settled;
                break;
            }
        }
        bool leaning = false;
        for (int i = 0; i < count; ++i)
            leaning |= results[i].tilted();
        tilted += leaning;
        collisions += met;
    }
    std::cout << count << " dice at " << hz << " Hz, " << shape.radius * 1000 << " mm, "
              << speed << "x: " << settled << "/" << trials
              << " settled in 2 s, " << tilted << " tilted, " << collisions << " with contact, max overlap "
              << worst * 1e6 << " um" << std::endl;
    check(collisions > 0, "group throws never meet");
    check(worst < 1e-6, "excessive overlap");
    if (speed == 1) {
        // A two-throw smoke test can contain a legitimately braced die.
        // Only use the group completion rate on the larger stress sample.
        if (trials == 2)
            check(settled > 0 && settled + tilted == trials, "unclassified resting group");
        else
            check(settled >= trials * 0.75, "frequent unresolved rolls");
    }
}
} // namespace

int main(int argc, char** argv) {
    const bool stress = argc == 2 && std::string_view(argv[1]) == "--stress";
    try {
        faceImpact();
        obliqueImpact();
        edgeImpact();
        simultaneous(cube.side, 1, dt);
        simultaneous(0.04, 40, 1.0 / 500);
        repeatedBounces();
        fastCrossing();
        spinSweep();
        stack();
        nearlyFlatStack();
        groups(maxDice, stress ? 100 : 2, 500, 10);
        for (int count : {2, 3, 5, 8})
            groups(count, stress ? 100 : 2);
        groups(maxDice, stress ? 100 : 2, 500, 10, Cube{});
        groups(maxDice, stress ? 100 : 2, 2000, 1, Cube{});
    } catch (const std::exception& e) {
        std::cerr << "Failure: " << e.what() << '\n';
        return 1;
    }
}
