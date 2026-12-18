#include <dice/collision.hpp>
#include <stdexcept>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace dice {
double Cube::volume() const {
    const double h = coreHalf(), r = radius;
    return 8*h*h*h + 24*h*h*r + 6*std::numbers::pi*h*r*r + 4*std::numbers::pi*r*r*r/3;
}

double Cube::inertia() const {
    if (radius == 0)
        return mass * side * side / 6.0;
    constexpr double pi = std::numbers::pi;
    const double h = coreHalf(), r = radius;
    const double hh = h*h, hr = h*r, rr = r*r;
    // Integral of squared distance from the center over the core, six
    // slabs, twelve quarter cylinders and eight spherical octants.
    const double core = 8*hh*h * hh;
    const double slabs = 24*hh*r * (5*hh/3 + hr + rr/3);
    const double edges = 6*pi*h*rr * (7*hh/3 + 16*hr/(3*pi) + rr/2);
    const double corners = 4*pi*rr*r/3 * (3*hh + 9*hr/4 + 3*rr/5);
    return (2*mass/3) * (core + slabs + edges + corners) / volume();
}

namespace {

// Gaps are measured along inward unit normals, positive inside the tray.
constexpr std::array<Vec, 5> normals{{
    {0, 1, 0}, {1, 0, 0}, {-1, 0, 0}, {0, 0, 1}, {0, 0, -1}
}};
using Gaps = std::array<double, normals.size()>;
using TrayGaps = std::array<Gaps, maxDice>;
constexpr double skin = 2e-6; // contact tolerance in metres
constexpr double touch = 1e-10; // geometric contact, within the wider solver tolerance
constexpr double speedTolerance = 1e-7; // m/s

// Immutable properties shared by every die and substep of this tick.
struct Step {
    const Cube& cube;
    const Tray& tray;
    double dt;
    double inertia = cube.inertia();
    double manifoldDepth = std::max(skin, tray.gravity * dt * dt);
};

Vec extent(const Quat& q, const Cube& cube) {
    const auto r = glm::mat3_cast(q);
    return cube.coreHalf() * (glm::abs(r[0]) + glm::abs(r[1]) + glm::abs(r[2])) + cube.radius;
}

Gaps gaps(const Pose& pose, const Cube& cube, const Tray& tray) {
    const auto e = extent(pose.orientation, cube);
    const auto& p = pose.center;
    const double x = tray.width * 0.5 - e.x;
    const double z = tray.depth * 0.5 - e.z;
    return {p.y - e.y, x + p.x, x - p.x, z + p.z, z - p.z};
}

// Constant gravity and isotropic inertia make both free-flight flows exact.
Pose drift(const Pose& pose, Vec v, Vec w, double gravity, double dt) {
    Pose next = pose;
    next.center += v * dt;
    next.center.y -= 0.5 * gravity * dt * dt;
    const double speed = glm::length(w);
    if (speed > 0.0) {
        const auto rotation = glm::angleAxis(speed * dt, w / speed);
        next.orientation = glm::normalize(rotation * pose.orientation);
    }
    return next;
}

constexpr int maxPairs = maxDice * (maxDice - 1) / 2;

bool nearby(const Pose& a, const Pose& b, const Cube& cube) {
    const Vec d = a.center - b.center;
    const double limit = std::sqrt(3.0) * (2 * cube.coreHalf() + skin) + 2 * cube.radius;
    return glm::dot(d, d) <= limit * limit;
}

struct Pair {
    int a, b;
    Separation axis;
};

// Project translations onto the active nonpenetration constraints. Equal
// masses share each displacement. Never modify spin or add a bias velocity.
int project(std::span<State> bodies, const Step& step, TrayGaps& planes, Pair* pairs, int count) {
    const auto& cube = step.cube;
    const int size = int(bodies.size());
    std::array<Vec, maxDice> shift{};
    for (int pass = 0; pass < 64; ++pass) {
        double largest = 0;
        for (int k = 0; k < count; ++k) {
            const auto& [a, b, axis] = pairs[k];
            const double gap = axis.gap + glm::dot(shift[a] - shift[b], axis.normal);
            if (gap < 0) {
                const Vec correction = (-0.5 * gap) * axis.normal;
                shift[a] += correction;
                shift[b] -= correction;
                largest = std::max(largest, -gap);
            }
        }
        for (int i = 0; i < size; ++i) {
            for (std::size_t k = 0; k < normals.size(); ++k) {
                const double gap = planes[i][k] + glm::dot(shift[i], normals[k]);
                if (gap < 0) {
                    shift[i] -= gap * normals[k];
                    largest = std::max(largest, -gap);
                }
            }
        }
        if (!count || largest < 1e-11)
            break;
    }
    for (int i = 0; i < size; ++i) {
        if (shift[i] != Vec(0)) {
            bodies[i].pose.center += shift[i];
            planes[i] = gaps(bodies[i].pose, cube, step.tray);
        }
    }
    int active = 0;
    for (int k = 0; k < count; ++k) {
        auto& [a, b, axis] = pairs[k];
        axis.gap += glm::dot(shift[a] - shift[b], axis.normal);
        // A translation tangential to a curved contact can change its normal.
        if (cube.radius > 0 && axis.gap <= skin && shift[a] != shift[b])
            axis = separation(bodies[a].pose, bodies[b].pose, cube.coreHalf(), cube.radius);
        if (axis.gap <= skin)
            pairs[active++] = pairs[k];
    }
    return active;
}

struct Motion {
    Vec v, w;
    Vec velocity(Vec arm) const { return v + glm::cross(w, arm); }
};

struct Contact {
    int a, b; // b == maxDice denotes the immovable tray
    Vec armA, armB, normal;
    double target, normalMass, tangentMass, approach;
    double load;
    Vec shear;

    double updateLoad(double normalSpeed) {
        const double previous = load;
        load = std::max(0.0, previous + normalMass * (target - normalSpeed));
        return load - previous;
    }

    // Project the accumulated tangent impulse onto the Coulomb disk.
    Vec updateShear(Vec slip, double friction) {
        const Vec previous = shear;
        shear -= tangentMass * slip;
        const double limit = friction * load;
        const double norm2 = glm::dot(shear, shear);
        if (norm2 > limit * limit)
            shear *= limit / std::sqrt(norm2);
        return shear - previous;
    }
};

class Solver {
    // At most eight vertices per plane or clipped box pair.
    std::array<Contact, 8 * (maxDice * normals.size() + maxPairs)> contacts;
    std::array<Motion, maxDice + 1> motion;
    int count = 0;
    bool closing = false;
    const Tray& tray;
    double invMass, invInertia;

    Vec relative(const Contact& c) const {
        return motion[c.a].velocity(c.armA) - motion[c.b].velocity(c.armB);
    }

    void apply(const Contact& c, Vec impulse) {
        motion[c.a].v += invMass * impulse;
        motion[c.a].w += invInertia * glm::cross(c.armA, impulse);
        if (c.b != maxDice) {
            motion[c.b].v -= invMass * impulse;
            motion[c.b].w -= invInertia * glm::cross(c.armB, impulse);
        }
    }

    double solveContact(Contact& c) {
        const Vec normalDelta = c.updateLoad(glm::dot(relative(c), c.normal)) * c.normal;
        apply(c, normalDelta);
        const Vec u = relative(c);
        const Vec delta = c.updateShear(u - glm::dot(u, c.normal) * c.normal, tray.friction);
        apply(c, delta);
        return glm::dot(delta, delta) + glm::dot(normalDelta, normalDelta);
    }

    // The floor is stationary with normal +Y. Evaluate just the Y component
    // of v + w x r before the normal impulse, then XZ for friction.
    double solveFloor(Contact& c) {
        auto& [v, w] = motion[c.a];
        const Vec r = c.armA;
        const double push = c.updateLoad(v.y + (w.z * r.x - w.x * r.z));
        v.y += invMass * push;
        w.x -= invInertia * (r.z * push);
        w.z += invInertia * (r.x * push);

        const Vec slip{v.x + (w.y * r.z - w.z * r.y), 0,
                       v.z + (w.x * r.y - w.y * r.x)};
        const Vec delta = c.updateShear(slip, tray.friction);
        v.x += invMass * delta.x;
        v.z += invMass * delta.z;
        // The tangent impulse has no Y component.
        w.x += invInertia * (r.y * delta.z);
        w.y += invInertia * (r.z * delta.x - r.x * delta.z);
        w.z -= invInertia * (r.y * delta.x);
        return glm::dot(delta, delta) + push * push;
    }

public:
    Solver(std::span<State> bodies, const Step& step)
        : tray(step.tray), invMass(1 / step.cube.mass), invInertia(1 / step.inertia) {
        for (std::size_t i = 0; i < bodies.size(); ++i)
            motion[i] = {bodies[i].momentum / step.cube.mass, bodies[i].angularMomentum / step.inertia};
        motion[maxDice] = {Vec(0), Vec(0)};
    }

    void add(int a, Vec armA, Vec normal, int b = maxDice, Vec armB = Vec(0)) {
        const Vec u = glm::cross(armA, normal), v = glm::cross(armB, normal);
        const double translation = b == maxDice ? invMass : 2 * invMass;
        auto& c = contacts[count++];
        c = {a, b, armA, armB, normal, 0,
             1 / (translation + invInertia * (glm::dot(u,u) + glm::dot(v,v))),
             1 / (translation + invInertia * (glm::dot(armA,armA) + glm::dot(armB,armB))),
             0, 0, Vec(0)};
        const double vn = glm::dot(relative(c), normal);
        c.approach = -vn;
        closing |= vn < -speedTolerance;
        c.target = vn < -tray.bounceThreshold ? -tray.restitution * vn : 0;
    }

    void solve(std::span<State> bodies, const Step& step, bool initial, bool coupled, StepReport& report) {
        if (!count || (initial && !closing))
            return;
        for (int pass = 0; pass < (coupled ? 480 : 64); ++pass) {
            double largest = 0;
            for (int i = 0; i < count; ++i) {
                auto& c = contacts[i];
                const bool floor = c.b == maxDice && c.normal.y == 1;
                largest = std::max(largest, floor ? solveFloor(c) : solveContact(c));
            }
            if (largest * invMass * invMass < 1e-18)
                break;
        }
        for (int i = 0; i < count; ++i) {
            const auto& c = contacts[i];
            if (c.load > 0) {
                if (c.approach > tray.bounceThreshold && c.load > report.strongest.impulse)
                    report.strongest = {c.a, c.b == maxDice ? -1 : c.b, c.load, c.approach,
                                        bodies[c.a].pose.center + c.armA, c.normal};
                report.diceContact |= c.b != maxDice;
                if (c.normal.y > 0.5) report.supported.set(c.a);
                if (c.b != maxDice && c.normal.y < -0.5) report.supported.set(c.b);
            }
        }
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            bodies[i].momentum = motion[i].v * step.cube.mass;
            bodies[i].angularMomentum = motion[i].w * step.inertia;
        }
    }
};

void resolve(std::span<State> bodies, const Step& step, TrayGaps& planes,
             bool initial, StepReport& report) {
    report.supported.reset();
    const auto& cube = step.cube;
    const double h = cube.coreHalf();
    std::array<Pair, maxPairs> pairs;
    int nearbyCount = 0;
    bool touching = false;
    for (int i = 0; i < int(bodies.size()); ++i) {
        touching |= std::ranges::min(planes[i]) <= skin;
        const auto& a = bodies[i].pose;
        for (int j = 0; j < i; ++j) {
            const auto& b = bodies[j].pose;
            if (!nearby(a, b, cube))
                continue;
            const auto axis = separation(a, b, h, cube.radius);
            touching |= axis.gap <= skin;
            // Projecting another contact can close a nearby positive gap.
            pairs[nearbyCount++] = {i, j, axis};
        }
    }
    if (!touching)
        return;
    const int count = project(bodies, step, planes, pairs.data(), nearbyCount);
    Solver solver(bodies, step);
    const double depth = step.manifoldDepth;
    for (int i = 0; i < int(bodies.size()); ++i) {
        const auto& pose = bodies[i].pose;
        const auto& gap = planes[i];
        const auto r = glm::mat3_cast(pose.orientation);
        for (std::size_t j = 0; j < normals.size(); ++j) {
            if (gap[j] > skin)
                continue;
            const Vec n = normals[j];
            const Vec localNormal = glm::transpose(r) * n;
            const Vec a = glm::abs(localNormal);
            const double support = h * (a.x + a.y + a.z);
            for (int k = 0; k < 8; ++k) {
                const Vec corner{k & 1 ? h : -h, k & 2 ? h : -h, k & 4 ? h : -h};
                if (gap[j] + support + glm::dot(corner, localNormal) <= depth)
                    solver.add(i, r * corner - cube.radius * n, n);
            }
        }
    }
    for (int k = 0; k < count; ++k) {
        const auto& [i, j, axis] = pairs[k];
        const auto& a = bodies[i].pose;
        const auto& b = bodies[j].pose;
        const auto points = contactPoints(a, b, h, axis, depth, cube.radius);
        for (int m = 0; m < points.count; ++m) {
            const Vec p = points.points[m];
            solver.add(i, p - a.center, axis.normal, j, p - b.center);
        }
    }
    solver.solve(bodies, step, initial, count > 0, report);
}

// For any two vertices projected on a fixed separating axis, the gap at
// fraction u is bounded below by the chord between the endpoint gaps minus
// A*T^2*u*(1-u)/2. A bounds the second derivative from above. This also
// bounds the minimum over vertices, even when the supporting corner changes.
// Gravity cancels for pairs and bends the floor gap ABOVE its chord.
double safeFraction(double start, double end, double curvature) {
    // First root of start - b*u + curvature*u^2, or 1 if positive throughout.
    if (std::min(start, end) > 0.25 * curvature)
        return 1;
    const double b = start - end + curvature;
    const double discriminant = b * b - 4 * curvature * start;
    if (b <= 0 || discriminant < 0)
        return 1;
    return std::min(1.0, 2 * start / (b + std::sqrt(discriminant)));
}

// Advance along certified collision-free intervals, updating the axis each
// time. If progress is slow, return the safe prefix and restart after resolve.
double sweep(double duration, double acceleration, Separation axis,
             auto separationAt, auto endGap) {
    double time = 0;
    for (int i = 0; i < 32; ++i) {
        const double left = duration - time;
        const double fraction = safeFraction(axis.gap, endGap(axis.normal),
                                             0.5 * acceleration * left * left);
        if (fraction >= 1)
            return duration;
        time += left * fraction;
        axis = separationAt(time);
        if (axis.gap <= touch)
            break;
    }
    return time;
}

struct Flight {
    Pose start, end;
    Motion motion;
    double acceleration; // maximum rotational acceleration of any vertex
    bool onFloor;
};

// Relative center motion is linear because all bodies share gravity.
bool sweptSpheres(Vec offset, Vec travel, double diameter) {
    const double length2 = glm::dot(travel, travel);
    if (length2 > 0)
        offset += travel * std::clamp(-glm::dot(offset, travel) / length2, 0.0, 1.0);
    return glm::dot(offset, offset) <= diameter * diameter;
}

double interval(std::span<const State> bodies, const Step& step, double dt,
                std::array<Flight, maxDice>& flights, TrayGaps& planes) {
    const auto& cube = step.cube;
    const auto& tray = step.tray;
    const double h = cube.coreHalf();
    const double radius = std::sqrt(3.0) * h + cube.radius;
    double earliest = dt;
    auto predict = [&](const Flight& f, double t) {
        return drift(f.start, f.motion.v, f.motion.w, tray.gravity, t);
    };

    // Already touching shapes are handled by the constraint solver. Limit
    // motion in fast sustained contacts so we can detect separation and
    // subsequent re-impact without repeatedly reporting a zero-time hit.
    auto limitContactTravel = [&](double speed) {
        const double maxTravel = cube.side / 8;
        if (speed * earliest > maxTravel)
            earliest = maxTravel / speed;
    };

    for (int i = 0; i < int(bodies.size()); ++i) {
        auto& a = flights[i];
        a.start = bodies[i].pose;
        a.motion = {bodies[i].momentum / cube.mass, bodies[i].angularMomentum / step.inertia};
        a.end = predict(a, dt);
        a.acceleration = radius * glm::dot(a.motion.w, a.motion.w);
        const auto& start = planes[i];
        a.onFloor = std::abs(start[0]) <= touch;
        const auto end = gaps(a.end, cube, tray);
        for (std::size_t k = 0; k < normals.size(); ++k) {
            if (start[k] <= skin) {
                if (end[k] < 0.5 * a.acceleration * dt * dt)
                    limitContactTravel(radius * glm::length(glm::cross(a.motion.w, normals[k])));
                continue;
            }
            if (std::min(start[k], end[k]) > a.acceleration * dt * dt / 8)
                continue;
            const auto distance = [&](double t) {
                return Separation{gaps(predict(a, t), cube, tray)[k], normals[k], -1, -1};
            };
            earliest = std::min(earliest, sweep(dt, a.acceleration, {start[k], normals[k], -1, -1},
                                                distance, [&](Vec) { return end[k]; }));
        }
        planes[i] = end;
        for (int j = 0; j < i; ++j) {
            const auto& b = flights[j];
            const Vec velocity = a.motion.v - b.motion.v;
            if (!sweptSpheres(a.start.center - b.start.center, velocity * earliest, 2 * radius + skin))
                continue;
            const auto axis = separation(a.start, b.start, h, cube.radius);
            const auto endpoint = [&](Vec n) { return projectedGap(a.end, b.end, h, n, cube.radius); };
            const double acceleration = a.acceleration + b.acceleration;
            if (axis.gap <= skin) {
                // With a nonnegative start and end >= curvature, the chord
                // bound stays nonnegative. Clean rebounds need no subdivision.
                if (endpoint(axis.normal) < 0.5 * acceleration * dt * dt)
                    limitContactTravel(glm::length(velocity) +
                                       radius * (glm::length(a.motion.w) + glm::length(b.motion.w)));
                continue;
            }
            const auto distance = [&](double t) {
                return separation(predict(a, t), predict(b, t), h, cube.radius);
            };
            earliest = std::min(earliest, sweep(dt, acceleration, axis, distance, endpoint));
        }
    }
    return earliest;
}

// Mean displacement of a core vertex over the step. Integrate Rodrigues'
// formula from 0 to 1, using series to avoid cancellation at small angles.
Vec meanDisplacement(Vec vertex, Vec turn) {
    const double t = glm::dot(turn, turn);
    const double a = 0.5 - t * (1.0/24 - t * (1.0/720 - t/40320));
    const double b = 1.0/6 - t * (1.0/120 - t * (1.0/5040 - t/362880));
    const Vec u = glm::cross(turn, vertex);
    return a * u + b * glm::cross(turn, u);
}

// Velocity increment J/m that cancels a point velocity u. For isotropic
// inertia, invert (1 + m/I |r|^2) Id - (m/I) r r^T analytically.
Vec stick(Vec u, Vec arm, double ratio) {
    return -(u + ratio * glm::dot(u, arm) * arm) / (1 + ratio * glm::dot(arm, arm));
}

bool admissible(Vec push, double friction) {
    const double limit = friction * push.y;
    return push.y > 0 && push.x * push.x + push.z * push.z <= limit * limit;
}

// Ballistic drift followed by lifting a rolling body out of the floor can
// inject potential energy every tick. Split the support into two impulses:
// enforce no slip over the drift, then enforce it at the new contact point.
bool rollCorner(State& body, const Step& step, double dt, std::span<const Flight> flights,
                std::size_t i) {
    const auto& f = flights[i];
    const auto& cube = step.cube;
    const double h = cube.coreHalf();
    const Vec up = normals[0];
    const Vec local = glm::conjugate(f.start.orientation) * up;
    const double clearance = 2 * h * std::min({std::abs(local.x), std::abs(local.y), std::abs(local.z)});
    if (clearance <= step.manifoldDepth)
        return false;
    const Vec corner = -h * glm::sign(local);
    const Vec vertex = f.start.orientation * corner;
    const Vec offset = cube.radius * up;
    const Vec arm = vertex - offset;
    const Vec slip = f.motion.velocity(arm);
    if (glm::dot(slip, slip) > speedTolerance * speedTolerance)
        return false;

    // Keep the swept collision checks valid. Bound the center travel of
    // rolling bodies by radius * angle, and of free bodies by ballistic travel.
    constexpr double maxTurn = 0.25;
    const double radius = std::sqrt(3.0) * h + cube.radius;
    const double reach = radius * (1 + maxTurn) + skin;
    const Vec p = f.start.center;
    if (std::abs(p.x) + reach >= step.tray.width / 2 ||
        std::abs(p.z) + reach >= step.tray.depth / 2)
        return false;
    for (const auto& other : flights) {
        if (&other == &f)
            continue;
        const double travel = dt * (glm::length(other.motion.v) + 0.5 * step.tray.gravity * dt);
        const double limit = reach + radius + std::max(travel, radius * maxTurn);
        const Vec d = p - other.start.center;
        if (glm::dot(d, d) <= limit * limit)
            return false;
    }

    // The first impulse acts at the starting arm. Iterate because changing
    // the angular velocity also changes the arc traced by the core vertex.
    const double ratio = cube.mass / step.inertia;
    const Vec halfFall = -0.5 * step.tray.gravity * dt * up;
    Vec midW = f.motion.w;
    for (int pass = 0; pass < 12; ++pass) {
        const Vec turn = dt * midW;
        if (glm::dot(turn, turn) > maxTurn * maxTurn)
            return false;
        const Vec change = meanDisplacement(vertex, turn);
        const Vec first = stick(slip + halfFall + glm::cross(midW, change), arm, ratio);
        const Vec next = f.motion.w + ratio * glm::cross(arm, first);
        const Vec error = radius * (next - midW); // bound on point speed change
        midW = next;
        if (glm::length(error) > 1e-13)
            continue;

        // A direction cosine can change by at most the angle swept.
        const double angle = dt * glm::length(midW);
        if (angle > maxTurn || clearance <= step.manifoldDepth + 2 * h * angle ||
            !admissible(first, step.tray.friction))
            return false;
        const Vec midV = f.motion.v + halfFall + first;
        const Pose end = drift(f.start, midV, midW, 0, dt);
        const Vec endArm = end.orientation * corner - offset;
        const Vec second = stick(midV + halfFall + glm::cross(midW, endArm), endArm, ratio);
        if (!admissible(second, step.tray.friction))
            return false;
        body.pose = end;
        body.momentum = cube.mass * (midV + halfFall + second);
        body.angularMomentum = step.inertia * (midW + ratio * glm::cross(endArm, second));
        return true;
    }
    return false;
}

} // namespace

StepReport advance(std::span<State> bodies, const Cube& cube, const Tray& tray, double dt) {
    if (bodies.size() > maxDice)
        throw std::invalid_argument("Too many dice");
    if (!(cube.radius >= 0 && cube.coreHalf() > 0))
        throw std::invalid_argument("Invalid die radius");
    StepReport report;
    const Step step{cube, tray, dt};
    TrayGaps planes;
    for (std::size_t i = 0; i < bodies.size(); ++i)
        planes[i] = gaps(bodies[i].pose, cube, tray);
    resolve(bodies, step, planes, true, report);
    double remaining = dt;
    std::array<Flight, maxDice> flights;
    for (int part = 0; remaining > 0; ++part) {
        report.sweepLimitReached = part >= 64;
        const double span = report.sweepLimitReached ? remaining
            : interval(bodies, step, remaining, flights, planes);
        std::bitset<maxDice> rolling;
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            auto& s = bodies[i];
            if (!report.sweepLimitReached && flights[i].onFloor &&
                rollCorner(s, step, span, std::span(flights).first(bodies.size()), i)) {
                planes[i] = gaps(s.pose, cube, tray);
                rolling.set(i);
                continue;
            }
            // interval also predicted the tray gaps at the full endpoint.
            if (!report.sweepLimitReached && span == remaining)
                s.pose = flights[i].end;
            else {
                s.pose = drift(s.pose, s.momentum / cube.mass, s.angularMomentum / step.inertia,
                               tray.gravity, span);
                planes[i] = gaps(s.pose, cube, tray);
            }
            s.momentum.y -= cube.mass * tray.gravity * span;
        }
        resolve(bodies, step, planes, false, report);
        report.supported |= rolling;
        remaining -= span;
    }
    return report;
}

void advance(State& body, const Cube& cube, const Tray& tray, double dt) {
    advance(std::span(&body, 1), cube, tray, dt);
}

int topFace(const Pose& pose) {
    return std::ranges::max(faces, {}, [&](const Face& f) {
        return (pose.orientation * f.normal).y;
    }).number;
}

Pose interpolate(const Pose& a, const Pose& b, double alpha) {
    return {glm::mix(a.center, b.center, alpha), glm::slerp(a.orientation, b.orientation, alpha)};
}

void Result::observe(const State& body, const Cube& cube, double dt, bool supported) {
    // Moving dice cannot accumulate either timer. Avoid measuring orientation
    // and spin on every tick of a throw.
    if (glm::length(body.momentum) / cube.mass >= 0.001) {
        quietTime = tiltTime = 0;
        face.reset();
        return;
    }
    const double halfHeight = extent(body.pose.orientation, cube).y;
    const double bottom = body.pose.center.y - halfHeight;
    // A die braced against a wall can creep very slowly before tipping.
    const bool flat = halfHeight <= 1.01 * cube.side * 0.5;
    const bool quiet = (supported || std::abs(bottom) <= skin)
                    && glm::length(body.angularMomentum) / cube.inertia() < 0.05;
    tiltTime = quiet && !flat ? tiltTime + dt : 0;
    if (quiet && flat) {
        quietTime += dt;
        if (quietTime >= 0.2)
            face = topFace(body.pose);
    } else {
        quietTime = 0.0;
        face.reset();
    }
}

} // namespace dice
