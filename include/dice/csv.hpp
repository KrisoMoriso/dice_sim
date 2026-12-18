#pragma once

#include <dice/batch.hpp>
#include <filesystem>
#include <system_error>

namespace dice {
struct SavedStats {
    Statistics stats;
    FailedThrows failures;
};

// Read the simulator's numeric, unquoted export format.
SavedStats readStatsCsv(std::istream& input);

// Exclusively create a new file. An existing export is never truncated.
std::error_code exportCsv(Batch& batch, const std::filesystem::path& path);

} // namespace dice
