#include <dice/batch.hpp>

#include <algorithm>
#include <iomanip>
#include <ostream>
#include <stdexcept>

namespace dice {

void FailedThrows::add(std::uint32_t seed, const ThrowResult& row, int count) {
    if (!row.ticks || row.total) return;
    for (int i = 0; i < count; ++i) {
        if (row.faces[i] == (row.tilted ? -1 : 0)) {
            (row.tilted ? tilted : timeouts).push_back({seed, i});
            return;
        }
    }
}

FailedThrows Batch::failures() {
    wait(); // read finished rows in seed order, including gaps after cancellation
    FailedThrows result;
    for (unsigned i = 0; i < rows.size(); ++i)
        result.add(stats.seed + i, rows[i], stats.config.count);
    return result;
}

void Statistics::add(std::uint32_t rowSeed, const ThrowResult& row) {
    // Break ties in launch order, even across seed wrap and out-of-order workers.
    if (row.solverPeak.iterations > solverPeak.iterations ||
        (row.solverPeak.iterations && row.solverPeak.iterations == solverPeak.iterations &&
         rowSeed - seed < peakSeed - seed)) {
        solverPeak = row.solverPeak;
        peakSeed = rowSeed;
    }
    ++finished;
    if (!row.total) {
        tilted += row.tilted;
        return;
    }
    ++complete;
    totalTicks += row.ticks;
    totalSum += row.total;
    ++sums[row.total];
    for (int i = 0; i < config.count; ++i)
        ++faces[row.faces[i]];
}

Batch::Batch(const Experiment& config, std::uint32_t seed, unsigned rolls, unsigned threads)
    : stats{config, seed, rolls} {
    if (!rolls || !threads || config.count < 1 || config.count > maxDice ||
        config.hz < 500 || config.hz > 20000 || !(config.cube.radius >= 0 && config.cube.coreHalf() > 0))
        throw std::invalid_argument("Invalid batch settings");
    rows.resize(rolls);
    start = Clock::now();
    for (unsigned i = 0; i < std::min(rolls, threads); ++i)
        workers.emplace_back([this](std::stop_token stop) { run(stop); });
}

Batch::~Batch() {
    cancel();
}

void Batch::run(std::stop_token stop) {
    const auto& config = stats.config;
    while (!stop.stop_requested()) {
        const auto index = next.fetch_add(1, std::memory_order_relaxed);
        if (index >= rows.size())
            break;
        Trial trial;
        trial.launch(config, stats.seed + index);
        while (!trial.total && trial.tick < config.hz * batchSeconds) {
            if (stop.stop_requested())
                return;
            trial.step(config);
        }
        auto& row = rows[index];
        row = {{}, trial.total, trial.tick, trial.impactSteps, trial.pairSteps, trial.peakImpulse,
               false, trial.solverPeak};
        for (int i = 0; i < config.count; ++i) {
            row.faces[i] = trial.face(i);
            row.tilted |= row.faces[i] < 0;
        }
        std::lock_guard lock(mutex);
        stats.add(stats.seed + index, row);
        stats.seconds = std::chrono::duration<double>(Clock::now() - start).count();
    }
}

void Batch::wait() {
    for (auto& worker : workers)
        worker.join();
    workers.clear();
}

void Batch::cancel() {
    for (auto& worker : workers)
        worker.request_stop();
    wait();
    std::lock_guard lock(mutex);
    stats.cancelled = stats.finished != stats.requested;
}

Statistics Batch::snapshot() const {
    std::lock_guard lock(mutex);
    auto copy = stats;
    if (copy.running())
        copy.seconds = std::chrono::duration<double>(Clock::now() - start).count();
    return copy;
}

void Batch::writeCsv(std::ostream& out) {
    wait();
    const auto& config = stats.config;
    out << "seed,dice,hz,status,ticks,impact_steps,pair_contact_steps,peak_normal_impulse_Ns,total";
    for (int i = 1; i <= config.count; ++i) out << ",die_" << i;
    out << ",radius_mm,launch_speed,corner_mpa,max_iterations,max_iterations_tick\n" << std::setprecision(17);
    for (unsigned i = 0; i < rows.size(); ++i) {
        const auto& row = rows[i];
        if (!row.ticks) continue; // unfinished at cancellation
        out << stats.seed + i << ',' << config.count << ',' << config.hz << ','
            << (row.total ? "complete" : row.tilted ? "tilted" : "timeout") << ','
            << row.ticks << ',' << row.impacts << ',' << row.pairSteps << ',' << row.peak << ',';
        if (row.total) out << row.total;
        for (int j = 0; j < config.count; ++j) {
            out << ',';
            if (row.faces[j] > 0) out << row.faces[j];
            if (row.faces[j] < 0) out << 'X';
        }
        out << ',' << config.cube.radius * 1000 << ',' << config.launchSpeed << ','
            << config.tray.cornerModulus / 1e6 << ',' << row.solverPeak.iterations << ','
            << row.solverPeak.tick << '\n';
    }
}

} // namespace dice
