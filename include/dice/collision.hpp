#pragma once

#include <dice/physics.hpp>

namespace dice {

// A positive gap means separation. Normal points from B toward A.
// Feature indices identify a face (-1 on the opposite box), two edges,
// or a rounded vertex-to-box contact (both -1).
struct Separation {
    double gap;
    Vec normal;
    int axisA, axisB;
};

Separation separation(const Pose& a, const Pose& b, double coreHalf, double radius = 0);
// Signed gap on a fixed world axis from B to A, even if the centers swap sides.
double projectedGap(const Pose& a, const Pose& b, double coreHalf, Vec normal, double radius = 0);

struct Manifold {
    std::array<Vec, 8> points{};
    int count = 0;
};

Manifold contactPoints(const Pose& a, const Pose& b, double coreHalf,
                       const Separation& axis, double tolerance, double radius = 0);

} // namespace dice
