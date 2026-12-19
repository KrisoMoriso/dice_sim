#pragma once

#include <dice/trial.hpp>

#include <atomic>
#include <chrono>
#include <iosfwd>
#include <mutex>
#include <thread>

namespace dice {

inline constexpr int batchSeconds = 10;

struct ThrowResult {
    std::array<int, maxDice> faces{};
    int total = 0, ticks = 0, impacts = 0, pairSteps = 0;
    double peak = 0;
    bool tilted = false;
    SolverPeak solverPeak;
};

struct FailedThrow {
    std::uint32_t seed;
    int die; // first die responsible for this classification
};

struct FailedThrows {
    std::vector<FailedThrow> tilted, timeouts;
    void add(std::uint32_t seed, const ThrowResult& row, int count);
};

struct Statistics {
    Experiment config;
    std::uint32_t seed = 0;
    unsigned requested = 0, finished = 0, complete = 0, tilted = 0;
    std::array<unsigned, 7> faces{};
    std::array<unsigned, 6 * maxDice + 1> sums{};
    std::uint64_t totalTicks = 0, totalSum = 0;
    double seconds = 0;
    bool cancelled = false;
    SolverPeak solverPeak;
    std::uint32_t peakSeed = 0;

    bool running() const { return !cancelled && finished < requested; }
    unsigned timeouts() const { return finished - complete - tilted; }
    double meanSum() const { return complete ? double(totalSum) / complete : 0; }
    double meanTime() const { return complete ? double(totalTicks) / complete / config.hz : 0; }
    void add(std::uint32_t rowSeed, const ThrowResult& row);
};

// Workers own independent trials. The UI only reads a locked copy of the
// counters. Seed-ordered rows are available for export after joining.
class Batch {
public:
    Batch(const Experiment& config, std::uint32_t seed, unsigned rolls, unsigned threads);
    ~Batch();
    void cancel();
    void wait();
    Statistics snapshot() const;
    FailedThrows failures();
    void writeCsv(std::ostream& out);

private:
    using Clock = std::chrono::steady_clock;
    mutable std::mutex mutex;
    Statistics stats;
    std::vector<ThrowResult> rows;
    std::atomic<unsigned> next{0};
    Clock::time_point start;
    std::vector<std::jthread> workers;
    void run(std::stop_token stop);
};

} // namespace dice
