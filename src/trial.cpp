#include <dice/trial.hpp>
#include <dice/throw.hpp>

#include <algorithm>
#include <stdexcept>

namespace dice {

void Trial::launch(const Experiment& config, std::uint32_t seed) {
    if (config.count < 1 || config.count > maxDice || config.hz < 500 || config.hz > 20000)
        throw std::invalid_argument("Invalid experiment size or frequency");
    *this = {};
    std::mt19937 engine(seed);
    auto active = std::span(bodies).first(config.count);
    throwDice(active, config.cube, config.tray, engine);
    for (auto& body : active) {
        body.momentum.x *= config.launchSpeed;
        body.momentum.z *= config.launchSpeed;
    }
}

int Trial::face(int i) const {
    return observers[i].value().value_or(observers[i].tilted() ? -1 : 0);
}

void Trial::step(const Experiment& config, SolverObserver* observer) {
    const auto report = advance(std::span(bodies).first(config.count), config.cube,
                                config.tray, config.dt(), observer);
    ++tick;
    if (report.maxIterations > solverPeak.iterations)
        solverPeak = {report.maxIterations, tick};
    impact = report.strongest;
    impactSteps += impact.impulse > 0;
    pairSteps += report.diceContact;
    peakImpulse = std::max(peakImpulse, impact.impulse);
    int sum = 0;
    bool complete = true;
    for (int i = 0; i < config.count; ++i) {
        twistTorque[i] = report.twistImpulse[i] * config.hz;
        observers[i].observe(bodies[i], config.cube, config.dt(), report.supported[i]);
        sum += face(i);
        complete &= face(i) > 0;
    }
    total = complete ? sum : 0;
}

double mechanicalEnergy(const State& body, const Experiment& config) {
    const auto& c = config.cube;
    return glm::dot(body.momentum, body.momentum) / (2 * c.mass)
         + glm::dot(body.angularMomentum, body.angularMomentum) / (2 * c.inertia())
         + c.mass * config.tray.gravity * (body.pose.center.y - c.side / 2);
}

void Recording::start(const Experiment& settings, std::uint32_t seed, Trial& trial) {
    config = settings;
    trial.launch(config, seed);
    stride = std::max(1, config.hz / 250);
    samples.clear();
    events.clear();
    samples.reserve(seconds * config.hz / stride + 1);
    events.reserve(seconds * config.hz);
    samples.push_back(trial);
    last = 0;
    peak = {};
}

void Recording::append(const Trial& trial) {
    if (trial.tick <= last || trial.tick > config.hz * seconds)
        return;
    if (trial.tick != last + 1)
        throw std::logic_error("Recording skipped a step");
    if (trial.tick % stride == 0)
        samples.push_back(trial);
    if (trial.impact.impulse > 0)
        events.push_back({trial.tick, trial.impact});
    last = trial.tick;
    peak = trial.solverPeak;
}

void Recording::seek(Trial& trial, int tick) const {
    if (samples.empty())
        return;
    tick = std::clamp(tick, 0, last);
    trial = samples[tick / stride];
    while (trial.tick < tick)
        trial.step(config);
}

int SolverPass::worst(double ContactSample::*metric) const {
    return int(std::ranges::max_element(samples, {}, metric) - samples.begin());
}

void SolverTrace::beginSolve(std::span<const State> bodies, int contacts, int limit) {
    auto& call = calls.emplace_back();
    call.limit = limit;
    call.contacts.reserve(contacts);
    for (std::size_t i = 0; i < bodies.size(); ++i)
        call.poses[i] = bodies[i].pose;
}

void SolverTrace::contact(const SolverContact& geometry) {
    calls.back().contacts.push_back(geometry);
}

void SolverTrace::beginPass(double correction, bool converged, double kineticChange) {
    auto& call = calls.back();
    call.converged = converged;
    auto& pass = call.passes.emplace_back();
    pass.correction = correction;
    pass.kineticChange = kineticChange;
    pass.samples.reserve(call.contacts.size());
}

void SolverTrace::sample(const ContactSample& value) {
    calls.back().passes.back().samples.push_back(value);
}

SolverTrace Recording::inspect(int tick) const {
    SolverTrace trace;
    if (tick > 0 && tick <= last) {
        Trial scratch;
        seek(scratch, tick - 1);
        scratch.step(config, &trace);
    }
    return trace;
}

int Recording::adjacent(int tick, bool forward) const {
    if (forward) {
        auto it = std::ranges::upper_bound(events, tick, {}, &Marker::tick);
        return it == events.end() ? last : it->tick;
    }
    auto it = std::ranges::lower_bound(events, tick, {}, &Marker::tick);
    return it == events.begin() ? 0 : (it - 1)->tick;
}

} // namespace dice
