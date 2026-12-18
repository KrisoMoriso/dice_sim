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

void Trial::step(const Experiment& config) {
    const auto report = advance(std::span(bodies).first(config.count), config.cube,
                                config.tray, config.dt());
    ++tick;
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
}

void Recording::seek(Trial& trial, int tick) const {
    if (samples.empty())
        return;
    tick = std::clamp(tick, 0, last);
    trial = samples[tick / stride];
    while (trial.tick < tick)
        trial.step(config);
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
