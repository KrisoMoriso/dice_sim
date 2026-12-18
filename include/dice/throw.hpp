#pragma once

#include <dice/physics.hpp>
#include <algorithm>
#include <random>

namespace dice {

// A normalized isotropic Gaussian in four dimensions is uniform on S^3.
inline State randomThrow(const Cube& cube, const Tray& tray, std::mt19937& engine) {
    std::normal_distribution<double> gaussian;
    auto sample = [&](double lo, double hi) {
        return std::uniform_real_distribution<double>(lo, hi)(engine);
    };
    State body;
    body.pose.center = {-0.33 * tray.width, sample(0.045, 0.075), sample(-0.04, 0.04)};
    body.pose.orientation = glm::normalize(Quat{
        gaussian(engine), gaussian(engine), gaussian(engine), gaussian(engine)
    });
    body.momentum = cube.mass * Vec{sample(0.8, 1.8), sample(0.15, 0.7), sample(-0.8, 0.8)};
    body.angularMomentum = cube.inertia() * Vec{
        sample(-100, 100), sample(-100, 100), sample(-100, 100)
    };
    return body;
}

// Launch from separated lanes with a common forward bias. Aim the lanes
// inward so dice meet during flight, keeping the spin and aim randomized.
inline void throwDice(std::span<State> bodies, const Cube& cube, const Tray& tray,
                      std::mt19937& engine) {
    const int count = int(bodies.size());
    const int lanes = std::min(count, 4);
    const double pitch = 2.0 * cube.side;
    std::uniform_real_distribution<double> jitter(-0.15, 0.15);
    const double lift = std::uniform_real_distribution<double>(0.25, 0.60)(engine);
    for (int i = 0; i < count; ++i) {
        auto& body = bodies[i];
        body = randomThrow(cube, tray, engine);
        if (count == 1)
            continue;
        const int row = i / lanes;
        const int width = std::min(lanes, count - row * lanes);
        const double z = pitch * (i % lanes - (width - 1) * 0.5);
        body.pose.center = {-tray.width * 0.28 - row * pitch, 0.06 + jitter(engine) * 0.03, z};
        body.momentum = cube.mass * Vec(1.05 + row * 0.48 + jitter(engine),
                                       lift + jitter(engine), -z / 0.075 + jitter(engine));
    }
}

} // namespace dice
