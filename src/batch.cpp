#include <dice/batch.hpp>
#include <dice/options.hpp>
#include <dice/csv.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>

namespace {
using namespace dice;

struct Options {
    Experiment config;
    unsigned rolls = 100;
    unsigned threads = std::clamp(std::thread::hardware_concurrency(), 1u, 32u);
    std::uint32_t seed = 5600;
    const char* csv = nullptr;
};

bool parse(int argc, char** argv, Options& options) {
    for (int i = 1; i < argc; ++i) {
        const std::string_view key = argv[i];
        if (++i == argc)
            return false;
        if (key == "--csv") {
            options.csv = argv[i];
            continue;
        }
        const std::string_view value = argv[i];
        if (key == "--corner-mpa") {
            if (!parseCornerModulus(value, options.config.tray))
                return false;
            continue;
        }
        if (key == "--speed") {
            if (!parseSpeed(value, options.config.launchSpeed))
                return false;
            continue;
        }
        if (key == "--radius-mm") {
            if (!parseRadius(value, options.config.cube))
                return false;
            continue;
        }
        unsigned n = 0;
        const auto end = value.data() + value.size();
        const auto [ptr, error] = std::from_chars(value.data(), end, n);
        if (error != std::errc{} || ptr != end)
            return false;
        if (key == "--rolls" && n >= 1 && n <= 1000000) options.rolls = n;
        else if (key == "--threads" && n >= 1 && n <= 64) options.threads = n;
        else if (key == "--dice" && n >= 1 && n <= maxDice) options.config.count = int(n);
        else if (key == "--hz" && n >= 500 && n <= 20000) options.config.hz = int(n);
        else if (key == "--seed") options.seed = n;
        else return false;
    }
    options.threads = std::min(options.rolls, options.threads);
    return true;
}

void summarize(const Statistics& stats) {
    if (stats.solverPeak.iterations)
        std::cout << "Max solver iterations " << stats.solverPeak.iterations
                  << "   Seed " << stats.peakSeed << "   Tick " << stats.solverPeak.tick << '\n';
    std::cout << "Complete " << stats.complete << "   Tilted " << stats.tilted
              << "   Timeout " << stats.timeouts() << '\n';
    if (!stats.complete) return;
    std::cout << "Mean settle time " << stats.meanTime() << " s\n"
              << "Mean sum " << stats.meanSum() << "\nFace counts across complete throws\n";
    for (int i = 1; i <= 6; ++i) {
        const double fraction = double(stats.faces[i]) / (stats.complete * stats.config.count);
        std::cout << i << "  " << std::setw(7) << stats.faces[i] << "  "
                  << std::string(int(std::round(60 * fraction)), '#') << "  "
                  << std::fixed << std::setprecision(2) << 100 * fraction << "%\n";
    }
    std::cout << "Sum counts";
    for (int i = stats.config.count; i <= stats.config.count * 6; ++i)
        if (stats.sums[i]) std::cout << "  " << i << '=' << stats.sums[i];
    std::cout << '\n';
}
} // namespace

int main(int argc, char** argv) {
    Options options;
    if (!parse(argc, argv, options)) {
        std::cerr << "Usage: dice_batch [--rolls 1..1000000] [--dice 1..8] [--seed uint32] "
                     "[--hz 500..20000] [--radius-mm 0..4] [--speed 1..10] "
                     "[--corner-mpa 0..100000] [--threads 1..64] [--csv new-file]\n";
        return 2;
    }
    if (options.csv) {
        std::error_code error;
        if (std::filesystem::exists(options.csv, error) || error) {
            std::cerr << "Cannot create CSV. Use a new writable path.\n";
            return 1;
        }
    }
    std::cout << options.rolls << " throws of " << options.config.count << "d6 at "
              << options.config.hz << " Hz, radius " << options.config.cube.radius * 1000
              << " mm, corner modulus " << options.config.tray.cornerModulus / 1e6
              << " MPa (0 = point), speed " << options.config.launchSpeed << "x, first seed " << options.seed << ", "
              << options.threads << " workers" << std::endl;
    Batch batch(options.config, options.seed, options.rolls, options.threads);
    batch.wait();
    const auto stats = batch.snapshot();
    summarize(stats);
    if (options.csv) {
        if (const auto error = exportCsv(batch, options.csv)) {
            std::cerr << "CSV write failed: " << error.message() << '\n';
            return 1;
        }
    }
    std::cout << options.rolls / stats.seconds << " throws/s\n";
}
