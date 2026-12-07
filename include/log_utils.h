// =============================================================================
// log_utils.h -- Small helpers for the CSV logs written by the programs
// =============================================================================
#pragma once

#include <filesystem>
#include <string>

namespace log_utils {

/// Returns folder/<base>.csv, or folder/<base>_dup<k>.csv if that file already
/// exists, so a repeated trial never overwrites earlier data
/// (REVIEW_NOTES.md item 10). The first run keeps exactly the original name,
/// which is the one the MATLAB scripts look for.
/// @param folder output folder (must exist)
/// @param base   file name without the .csv extension
inline std::filesystem::path unique_csv_path(const std::filesystem::path& folder, const std::string& base) {
    std::filesystem::path path = folder / (base + ".csv");
    for (int k = 1; std::filesystem::exists(path); ++k)
        path = folder / (base + "_dup" + std::to_string(k) + ".csv");
    return path;
}

}  // namespace log_utils
