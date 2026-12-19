#include <dice/batch.hpp>
#include <dice/csv.hpp>
#include <dice/options.hpp>

#include <charconv>
#include <istream>
#include <stdexcept>
#include <string>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <cerrno>
#include <fstream>
#endif

namespace dice {
namespace {
void requireCsv(bool valid) {
    if (!valid) throw std::runtime_error("Invalid or incompatible dice CSV");
}

template<typename T = int>
T number(std::string_view field) {
    T value{};
    const auto end = field.data() + field.size();
    const auto [ptr, error] = std::from_chars(field.data(), end, value);
    requireCsv(error == std::errc{} && ptr == end);
    return value;
}
} // namespace

SavedStats readStatsCsv(std::istream& input) {
    SavedStats result;
    auto& s = result.stats;
    std::string line;
    requireCsv(bool(std::getline(input, line)));
    if (line.ends_with('\r')) line.pop_back();
    constexpr std::string_view peakFields = ",max_iterations,max_iterations_tick";
    const bool hasPeak = line.ends_with(peakFields);
    if (hasPeak) line.resize(line.size() - peakFields.size());
    const bool hasModulus = line.ends_with(",corner_mpa");
    requireCsv(!hasPeak || hasModulus);
    const auto suffix = hasModulus ? ",radius_mm,launch_speed,corner_mpa" : ",radius_mm,launch_speed";
    std::string header = "seed,dice,hz,status,ticks,impact_steps,pair_contact_steps,peak_normal_impulse_Ns,total";
    int count = 0;
    while (count < maxDice && line != header + suffix)
        header += ",die_" + std::to_string(++count);
    requireCsv(count && line == header + suffix);

    while (std::getline(input, line)) {
        requireCsv(s.finished < 1000000);
        if (line.ends_with('\r')) line.pop_back();
        std::string_view rest(line);
        auto take = [&]() {
            const auto comma = rest.find(',');
            requireCsv(comma != rest.npos);
            const auto field = rest.substr(0, comma);
            rest.remove_prefix(comma + 1);
            return field;
        };
        const auto seed = number<std::uint32_t>(take());
        requireCsv(number(take()) == count);
        const int hz = number(take());
        requireCsv(hz >= 500 && hz <= 20000);
        const auto status = take();
        ThrowResult row;
        row.ticks = number(take());
        requireCsv(row.ticks > 0 && row.ticks <= hz * batchSeconds);
        take(); take(); take(); // impact counters and peak are recomputed by replay
        const auto total = take();
        bool missing = false;
        int sum = 0;
        for (int i = 0; i < count; ++i) {
            const auto face = take();
            if (face == "X") {
                row.faces[i] = -1;
                row.tilted = true;
            } else if (face.empty()) {
                missing = true;
            } else {
                row.faces[i] = number(face);
                requireCsv(row.faces[i] >= 1 && row.faces[i] <= 6);
                sum += row.faces[i];
            }
        }
        if (row.tilted || missing) {
            requireCsv(total.empty() && row.ticks == hz * batchSeconds &&
                       status == (row.tilted ? "tilted" : "timeout"));
        } else {
            requireCsv(status == "complete" && number(total) == sum);
            row.total = sum;
        }
        Experiment config;
        config.count = count;
        config.hz = hz;
        requireCsv(parseRadius(take(), config.cube));
        requireCsv(parseSpeed(hasModulus ? take() : rest, config.launchSpeed));
        config.tray.cornerModulus = 0;
        if (hasModulus)
            requireCsv(parseCornerModulus(hasPeak ? take() : rest, config.tray));
        if (hasPeak) {
            const int iterations = number(take());
            const int tick = number(rest);
            requireCsv((iterations == 0 && tick == 0) ||
                       (iterations > 0 && iterations <= (count == 1 ? trayIterationLimit : coupledIterationLimit)
                        && tick > 0 && tick <= row.ticks));
            row.solverPeak = {iterations, tick};
        }
        if (!s.finished) {
            s.seed = seed;
            s.config = config;
        }
        requireCsv(hz == s.config.hz && config.cube.radius == s.config.cube.radius &&
                   config.launchSpeed == s.config.launchSpeed &&
                   config.tray.cornerModulus == s.config.tray.cornerModulus);
        s.add(seed, row);
        result.failures.add(seed, row, count);
    }
    requireCsv(input.eof() && !input.bad() && s.finished);
    s.requested = s.finished;
    return result;
}

#ifdef _WIN32
namespace {
// The legacy Windows CRT used by some MinGW builds does not reliably
// support fopen's exclusive "x" mode. Keep the CREATE_NEW handle open
// for the entire write and stream large experiments in bounded chunks.
class CsvBuffer final : public std::streambuf {
    HANDLE file;
    char buffer[32768];
    std::error_code error;

    int sync() override {
        if (error) return -1;
        const auto size = static_cast<DWORD>(pptr() - pbase());
        DWORD written = 0;
        if (size && !WriteFile(file, buffer, size, &written, nullptr))
            error = {static_cast<int>(GetLastError()), std::system_category()};
        else if (written != size)
            error = std::make_error_code(std::errc::io_error);
        setp(buffer, buffer + sizeof(buffer));
        return error ? -1 : 0;
    }

    int_type overflow(int_type ch) override {
        if (sync() != 0) return traits_type::eof();
        if (!traits_type::eq_int_type(ch, traits_type::eof()))
            sputc(traits_type::to_char_type(ch));
        return traits_type::not_eof(ch);
    }

public:
    explicit CsvBuffer(HANDLE handle) : file(handle) { setp(buffer, buffer + sizeof(buffer)); }
    ~CsvBuffer() override {
        if (file != INVALID_HANDLE_VALUE) CloseHandle(file);
    }
    std::error_code finish() {
        sync();
        if (!CloseHandle(file) && !error)
            error = {static_cast<int>(GetLastError()), std::system_category()};
        file = INVALID_HANDLE_VALUE;
        return error;
    }
};
} // namespace
#endif

std::error_code exportCsv(Batch& batch, const std::filesystem::path& path) {
#ifdef _WIN32
    const HANDLE file = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW,
                                    FILE_ATTRIBUTE_NORMAL, nullptr);
    if (file == INVALID_HANDLE_VALUE)
        return {static_cast<int>(GetLastError()), std::system_category()};
    CsvBuffer buffer(file);
    std::ostream out(&buffer);
    batch.writeCsv(out);
    if (auto error = buffer.finish())
        return error;
#else
    errno = 0;
    std::ofstream out(path, std::ios::out | std::ios::noreplace);
    if (!out)
        return errno ? std::error_code(errno, std::generic_category())
                     : std::make_error_code(std::errc::io_error);
    batch.writeCsv(out);
    out.close();
#endif
    return out ? std::error_code{} : std::make_error_code(std::errc::io_error);
}
} // namespace dice
