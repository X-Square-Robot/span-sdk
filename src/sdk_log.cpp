#include "sdk_log.h"
#include <cstddef>
#include <filesystem>
#include <memory>

#include "logger/log_level.h"
#include "logger/logger/rotate_file_logger.h"
#include "logger/logger/stdout_logger.h"
#include "logger/logging.h"

namespace xr {

constexpr std::size_t kMaxLogFileBytes = 10U * 1024U * 1024U;
constexpr std::size_t kMaxLogFileCount = 10U;

bool g_log_init_once = false;
bool SdkLog::InitSdkLog(const std::string& default_path)
{
    if (g_log_init_once) return true;
    ::xr::sdk::logger::Logging::SetLogLevel(::xr::sdk::logger::LogLevel::kInfo);

    // 终端日志不依赖文件系统，先注册，保证后续初始化错误在终端可见。
    const bool console_registered =
        ::xr::sdk::logger::Logging::RegisterLogger(std::make_shared<::xr::sdk::logger::StdoutLogger>());
    if (!console_registered) return false;

    std::filesystem::path log_dir = default_path;
    if (log_dir.empty())
    {
        std::error_code error;
        const std::filesystem::path current_dir = std::filesystem::current_path(error);
        if (error) return false;
        log_dir = current_dir / "span_sdk";
    }

    std::error_code error;
    std::filesystem::create_directories(log_dir, error);
    if (error) return false;

    if (::xr::sdk::logger::Logging::RegisterLogger(std::make_shared<::xr::sdk::logger::RotateFileLogger>(
            log_dir.string(), kMaxLogFileBytes, kMaxLogFileCount)))
    {
        g_log_init_once = true;
        return true;
    }
    return false;
}

}  // namespace xr
