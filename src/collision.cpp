#include <dice/collision.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace dice {
namespace {
using Basis = glm::dmat3;

double radius(const Basis& basis, Vec n, double h) {
    const Vec projections = glm::abs(glm::transpose(basis) * n);
    return h * (projections.x + projections.y + projections.z);
}

// Project each vertex onto the opposite core box. A projection is a
// closest pair exactly when the vertex also supports its own box along
// the connecting line. In that case the line is normal to both solids.
bool vertexPairs(const Pose& a, const Basis& ra, const Pose& b, const Basis& rb,
                 double h, auto visit) {
    const auto toB = glm::transpose(rb);
    const Vec offset = toB * (a.center - b.center);
    const Basis axes = toB * ra;
    for (int k = 0; k < 8; ++k) {
        const Vec corner{k & 1 ? h : -h, k & 2 ? h : -h, k & 4 ? h : -h};
        const Vec p = offset + axes * corner;
        const Vec delta = p - glm::clamp(p, -h, h);
        const Vec gradient = glm::transpose(axes) * delta;
        if (glm::any(glm::greaterThan(corner * gradient, Vec(1e-14 * h * h))))
            continue;
        if (glm::dot(delta, delta) > 0 && visit(a.center + ra * corner, rb * delta))
            return true;
    }
    return false;
}

Manifold roundedContacts(const Pose& a, const Pose& b, double h) {
    const Basis ra = glm::mat3_cast(a.orientation), rb = glm::mat3_cast(b.orientation);
    Manifold out;
    // Parallel cylindrical edges have a segment of closest points. Its
    // endpoints come from opposite boxes when the edges overlap partially.
    auto add = [&](Vec vertex, Vec delta) {
        const Vec point = vertex - 0.5 * delta;
        if (!out.count || glm::length(point - out.points[0]) > 1e-11)
            out.points[out.count++] = point;
        return out.count == 2;
    };
    if (!vertexPairs(a, ra, b, rb, h, add))
        vertexPairs(b, rb, a, ra, h, add);
    return out;
}

Vec edgeCenter(const Pose& pose, const Basis& axes, int edge, Vec direction, double h) {
    Vec p = pose.center;
    for (int k = 0; k < 3; ++k)
        if (k != edge)
            p += std::copysign(h, glm::dot(axes[k], direction)) * axes[k];
    return p;
}

struct SupportFace {
    int index;
    Vec normal;
    double spread;
};

// Of the two faces sharing the edge, find the one closest to the support
// plane. Only the transverse side contributes to its projected width.
SupportFace supportFace(const Basis& r, int edge, Vec outward, double side) {
    int i = (edge + 1) % 3, j = (edge + 2) % 3;
    if (std::abs(glm::dot(r[i], outward)) < std::abs(glm::dot(r[j], outward)))
        std::swap(i, j);
    const Vec n = glm::dot(r[i], outward) < 0 ? -r[i] : r[i];
    return {i, n, side * std::abs(glm::dot(r[j], outward))};
}

// Closest points on the two supporting edge segments. Both bodies receive
// their impulse at the same world point to conserve angular momentum.
Vec edgeContact(const Pose& a, const Pose& b, double h, const Separation& axis,
                const Basis& ra, const Basis& rb) {
    const Vec u = ra[axis.axisA], v = rb[axis.axisB];
    const Vec p = edgeCenter(a, ra, axis.axisA, -axis.normal, h);
    const Vec q = edgeCenter(b, rb, axis.axisB, axis.normal, h);
    const double c = glm::dot(u, v);
    const double x = glm::dot(q - p, u), y = glm::dot(q - p, v);
    double s = std::clamp((x - c * y) / (1 - c * c), -h, h);
    const double t = std::clamp(c * s - y, -h, h);
    s = std::clamp(x + c * t, -h, h);
    return (p + s * u + q + t * v) * 0.5;
}

// Sutherland-Hodgman clipping against one side of the reference face.
// Four half planes can grow a convex quadrilateral to at most eight points.
Manifold clip(const Manifold& polygon, Vec center, Vec n, double h) {
    Manifold out;
    if (!polygon.count)
        return out;
    Vec a = polygon.points[polygon.count - 1];
    double da = glm::dot(a - center, n) - h;
    for (int i = 0; i < polygon.count; ++i) {
        const Vec b = polygon.points[i];
        const double db = glm::dot(b - center, n) - h;
        if ((da < 0 && db > 0) || (da > 0 && db < 0))
            out.points[out.count++] = a + (b - a) * (da / (da - db));
        if (db <= 0)
            out.points[out.count++] = b;
        a = b;
        da = db;
    }
    return out;
}

Manifold faceContacts(const Pose& ref, const Pose& incident, int face, Vec outward,
                      double h, double tolerance) {
    const Basis r = glm::mat3_cast(ref.orientation);
    const Basis s = glm::mat3_cast(incident.orientation);
    int k = 0;
    for (int j = 1; j < 3; ++j)
        if (std::abs(glm::dot(outward, s[j])) > std::abs(glm::dot(outward, s[k])))
            k = j;
    const Vec p = incident.center - std::copysign(h, glm::dot(outward, s[k])) * s[k];
    const Vec u = h * s[(k + 1) % 3], v = h * s[(k + 2) % 3];
    Manifold polygon{{p-u-v, p+u-v, p+u+v, p-u+v}, 4};
    for (int i = 0; i < 3; ++i) {
        if (i == face)
            continue;
        polygon = clip(polygon, ref.center, r[i], h);
        polygon = clip(polygon, ref.center, -r[i], h);
    }

    Manifold out;
    for (int i = 0; i < polygon.count; ++i) {
        const Vec point = polygon.points[i];
        const double gap = glm::dot(point - ref.center, outward) - h;
        if (gap <= tolerance)
            out.points[out.count++] = point - outward * (0.5 * gap);
    }
    return out;
}
} // namespace

double projectedGap(const Pose& a, const Pose& b, double h, Vec normal, double rounding) {
    return glm::dot(a.center - b.center, normal)
         - radius(glm::mat3_cast(a.orientation), normal, h)
         - radius(glm::mat3_cast(b.orientation), normal, h) - 2 * rounding;
}

Separation separation(const Pose& a, const Pose& b, double h, double rounding) {
    const Basis ra = glm::mat3_cast(a.orientation), rb = glm::mat3_cast(b.orientation);
    Separation best{-std::numeric_limits<double>::infinity(), {}, -1, -1};
    auto consider = [&](Vec n, int i, int j) {
        const double distance = glm::dot(a.center - b.center, n);
        const double gap = std::abs(distance) - radius(ra, n, h) - radius(rb, n, h);
        // Prefer a face manifold when axes coincide to roundoff.
        if (gap > best.gap + 1e-12)
            best = {gap, distance < 0 ? -n : n, i, j};
    };
    for (int i = 0; i < 3; ++i) {
        consider(ra[i], i, -1);
        consider(rb[i], -1, i);
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const Vec n = glm::cross(ra[i], rb[j]);
            const double length2 = glm::dot(n, n);
            if (length2 > 1e-14)
                consider(n / std::sqrt(length2), i, j);
        }
    }
    if (rounding > 0 && best.gap > 0) {
        // Face and crossing-edge distances are already SAT axes. For
        // disjoint cores a vertex against an edge or another vertex can
        // instead give a larger Euclidean distance than any of those axes.
        auto refine = [&](Vec delta) {
            const double distance = glm::length(delta);
            const Vec n = delta / distance;
            if (glm::length(n - best.normal) > 1e-9)
                best = {distance, n, -1, -1};
            return true;
        };
        if (!vertexPairs(a, ra, b, rb, h, [&](Vec, Vec d) { return refine(d); }))
            vertexPairs(b, rb, a, ra, h, [&](Vec, Vec d) { return refine(-d); });
    }
    best.gap -= 2 * rounding;
    return best;
}

Manifold contactPoints(const Pose& a, const Pose& b, double h,
                       const Separation& axis, double tolerance, double rounding) {
    if (axis.gap > tolerance)
        return {};
    if (axis.axisA < 0 && axis.axisB < 0)
        return roundedContacts(a, b, h);
    // Equal offsets cancel in each contact midpoint. The core faces
    // themselves are still separated by two radii at first touch.
    const double depth = tolerance + 2 * rounding;
    if (axis.axisB < 0)
        return faceContacts(a, b, axis.axisA, -axis.normal, h, depth);
    if (axis.axisA < 0)
        return faceContacts(b, a, axis.axisB, axis.normal, h, depth);

    // A cross product can win SAT by nanometres on a stack. Using just
    // the crossing edges then rocks the upper die between opposite corners.
    // Keep the exact SAT normal and gap, but clip the overlapping faces if
    // both lie within the contact tolerance of their support planes.
    const Basis ra = glm::mat3_cast(a.orientation), rb = glm::mat3_cast(b.orientation);
    const auto fa = supportFace(ra, axis.axisA, -axis.normal, 2 * h);
    const auto fb = supportFace(rb, axis.axisB, axis.normal, 2 * h);
    if (std::max(fa.spread, fb.spread) <= tolerance) {
        const auto patch = fa.spread <= fb.spread
            ? faceContacts(a, b, fa.index, fa.normal, h, depth)
            : faceContacts(b, a, fb.index, fb.normal, h, depth);
        if (patch.count > 1)
            return patch;
    }
    return {{edgeContact(a, b, h, axis, ra, rb)}, 1};
}

} // namespace dice
