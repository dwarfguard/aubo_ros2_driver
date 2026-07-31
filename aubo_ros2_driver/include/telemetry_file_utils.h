#ifndef AUBO_DRIVER_TELEMETRY_FILE_UTILS_H
#define AUBO_DRIVER_TELEMETRY_FILE_UTILS_H

#include <filesystem>
#include <string>
#include <system_error>

namespace aubo_driver {

// Remove a telemetry artifact if it exists.  A missing path is success; every
// real filesystem error is returned to the caller for fail-fast handling.
inline bool removeTelemetryFileIfExists(const std::string &path,
                                        std::error_code &error) noexcept
{
    error.clear();
    const auto status = std::filesystem::symlink_status(path, error);
    if (error == std::errc::no_such_file_or_directory) {
        error.clear();
        return true;
    }
    if (error) {
        return false;
    }
    if (!std::filesystem::is_regular_file(status) &&
        !std::filesystem::is_symlink(status)) {
        error = std::make_error_code(std::errc::invalid_argument);
        return false;
    }
    std::filesystem::remove(path, error);
    return !error;
}

} // namespace aubo_driver

#endif
