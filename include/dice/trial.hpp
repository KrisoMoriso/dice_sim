#pragma once

#include <dice/physics.hpp>

#include <cstdint>
#include <vector>

namespace dice {

struct Experiment {
    Cube cube;
    Tray tray;
    int count = 3;
    int hz = 2000;
    double launchSpeed = 1.0; // horizontal speed multiplier, sampled only at launch
    double dt() const { return 1.0 / hz; }
};

struct Trial {
    std::array<State, maxDice> bodies;
    std::array<Result, maxDice> observers;
    int tick = 0;
    int total = 0;
    int impactSteps = 0;
    int pairSteps = 0;
    double peakImpulse = 0;
    Impact impact;
    std::array<double, maxDice> twistTorque{}; // N m, mean over the last tick

    void launch(const Experiment& settings, std::uint32_t seed);
    void step(const Experiment& settings);
    int face(int i) const;
};

double mechanicalEnergy(const State& body, const Experiment& settings);

struct Marker {
    int tick;
    Impact impact;
};

// Store complete checkpoints (including result timers) every few milliseconds.
// Seeking only needs to integrate the short tail after a checkpoint.
class Recording {
public:
    static constexpr int seconds = 30; // allow slow tipping in high-rate recordings
    void start(const Experiment& settings, std::uint32_t seed, Trial& trial);
    void append(const Trial& trial);
    void seek(Trial& trial, int tick) const;
    int adjacent(int tick, bool forward) const;
    int end() const { return last; }
    int spacing() const { return stride; }
    const Experiment& settings() const { return config; }
    std::span<const Trial> frames() const { return samples; }
    std::span<const Marker> impacts() const { return events; }
private:
    Experiment config;
    int stride = 1;
    int last = 0;
    std::vector<Trial> samples;
    std::vector<Marker> events;
};

} // namespace dice
