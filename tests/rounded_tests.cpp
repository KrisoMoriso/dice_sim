#include <dice/collision.hpp>
#include <dice/options.hpp>

#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace dice;
constexpr Cube die;
constexpr double h = die.coreHalf(), r = die.radius;

void check(bool valid, const char* message) {
    if (!valid)
        throw std::runtime_error(message);
}

void properties() {
    Cube c;
    check(std::abs(c.volume() - 4.00781192229366e-6) < 1e-18, "rounded volume");
    check(std::abs(c.inertia() - 1.74706873777714e-7) < 1e-19, "rounded inertia");
    c.radius = c.side / 2; // spherical limit of the mass integral
    check(std::abs(c.volume() - 4*std::numbers::pi*std::pow(c.radius, 3)/3) < 1e-18 &&
          std::abs(c.inertia() - 0.4*c.mass*c.radius*c.radius) < 1e-19, "sphere limit");
    check(parseRadius("0", c) && c.inertia() == c.mass*c.side*c.side/6, "sharp limit");
    check(parseRadius("1.5", c) && c.radius == r && parseRadius("4", c), "radius in mm");
    check(!parseRadius("nan", c) && !parseRadius("-1", c) && !parseRadius("4.1", c),
          "accepted invalid radius");
}

void geometry() {
    Pose a, b;
    // Prescribe the closest core points. Their connecting line is a
    // supporting normal, including cases outside the 15 box SAT axes.
    for (Vec direction : {Vec(1,0,0), Vec(1,2,0), Vec(1,2,3)}) {
        const Vec n = glm::normalize(direction);
        for (double gap : {-1e-5, 0.0, 1e-5}) {
            a.center = 2*h*glm::sign(n) + (2*r + gap)*n;
            const auto axis = separation(a, b, h, r);
            check(std::abs(axis.gap - gap) < 1e-12 && glm::length(axis.normal - n) < 1e-10,
                  "rounded gap or normal");
            const auto patch = contactPoints(a, b, h, axis, 2e-6, r);
            const int expected = gap > 0 ? 0 : direction.y == 0 ? 4 : direction.z == 0 ? 2 : 1;
            check(patch.count == expected, "face, cylinder or sphere contact count");
            for (int i = 0; i < patch.count; ++i)
                check(std::abs(glm::dot(patch.points[i] - 0.5*a.center, n)) < 1e-12,
                      "contact midpoint");
        }
    }

    // A rotated corner against the middle of a cylindrical edge.
    const Vec n = glm::normalize(Vec(1,2,0));
    a.orientation = glm::angleAxis(0.35, Vec(1,0,0));
    const Vec p(h, h, 0.3*h);
    a.center = p + 2*r*n + a.orientation * Vec(h,h,-h);
    const auto axis = separation(a, b, h, r);
    const auto m = contactPoints(a, b, h, axis, 2e-6, r);
    check(std::abs(axis.gap) < 1e-12 && glm::length(axis.normal - n) < 1e-10 &&
          m.count == 1 && glm::length(m.points[0] - p - r*n) < 1e-12, "corner against edge");
}

void impacts() {
    Tray tray;
    tray.gravity = tray.friction = 0;
    tray.restitution = 1;
    // Both paths cross the unrounded boxes. Only one reaches the rounded
    // surface, with closest core distance sqrt(2) times the offset.
    for (double offset : {0.002, 0.0022}) {
        std::array<State, 2> s;
        s[0].pose.center = {-0.03, 0.1, 0};
        s[1].pose.center = {0.03, 0.1 + 2*h + offset, 2*h + offset};
        s[0].momentum.x = 30 * die.mass;
        s[1].momentum.x = -30 * die.mass;
        const auto report = advance(s, die, tray, 1.0/500);
        check(!report.sweepLimitReached && report.diceContact == (offset < std::sqrt(2.0)*r),
              "rounded high-speed grazing hit or miss");
        check(glm::length(s[0].momentum + s[1].momentum) < 1e-12, "linear momentum");
        double energy = 0;
        for (const auto& body : s)
            energy += glm::dot(body.momentum, body.momentum) / (2*die.mass)
                    + glm::dot(body.angularMomentum, body.angularMomentum) / (2*die.inertia());
        check(std::abs(energy - die.mass*900) < 1e-8, "elastic pair energy");
    }

    // The corner touches the tray one radius below the core vertex.
    std::array<State, 1> s;
    auto& body = s[0];
    body.pose.orientation = glm::angleAxis(0.35, glm::normalize(Vec(1,0,-2)));
    const Vec arm = body.pose.orientation * Vec(h,-h,h) - Vec(0,r,0);
    body.pose.center.y = -arm.y + 0.0001;
    body.momentum.y = -die.mass;
    const auto hit = advance(s, die, tray, 0.0002).strongest;
    check(hit.impulse > 0 && glm::length(hit.point - Vec(arm.x,0,arm.z)) < 1e-10,
          "spherical corner contact point");
    check(glm::length(body.angularMomentum - glm::cross(arm, hit.impulse * hit.normal)) < 1e-12,
          "corner torque");
}

double tip(int hz) {
    State body;
    constexpr double angle = 0.42;
    body.pose.orientation = glm::angleAxis(angle, Vec(0,0,1));
    body.pose.center.y = h * (std::cos(angle) + std::sin(angle)) + r;
    for (int i = 0; i < hz / 50; ++i)
        advance(body, die, Tray{}, 1.0/hz);
    return 2 * std::atan2(body.pose.orientation.z, body.pose.orientation.w);
}

void convergenceAndRest() {
    const double reference = tip(80000);
    double prior = 0.01;
    for (int hz : {500, 2000, 10000, 20000}) {
        const double error = std::abs(tip(hz) - reference);
        std::cout << hz << " Hz rounded tipping error (rad): " << error << '\n';
        check(error < prior, "rounded tipping convergence");
        prior = error;
    }
    std::array<State, 2> s;
    s[0].pose.center.y = die.side/2;
    s[1].pose.center.y = 1.5*die.side;
    s[1].pose.orientation = glm::angleAxis(0.6, Vec(0,1,0));
    Result result;
    for (int i = 0; i < 5000; ++i) {
        const auto report = advance(s, die, Tray{}, 1.0/20000);
        result.observe(s[1], die, 1.0/20000, report.supported[1]);
    }
    check(result.value() == 1 && glm::length(s[1].pose.center - Vec(0,1.5*die.side,0)) < 1e-7,
          "rounded stack stability");
}
} // namespace

int main() {
    try {
        properties();
        geometry();
        impacts();
        convergenceAndRest();
    } catch (const std::exception& e) {
        std::cerr << "Failure: " << e.what() << '\n';
        return 1;
    }
}
