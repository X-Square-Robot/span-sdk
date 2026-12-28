// 各相机后端共用的 JPEG 保存逻辑，校验帧标记后直接写入目标文件。
#include "jpeg_writer.h"
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <system_error>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "logger/logging.h"

namespace xr {
namespace {

constexpr std::uint8_t kJpegSoi0 = 0xFF;
constexpr std::uint8_t kJpegSoi1 = 0xD8;
constexpr std::uint8_t kJpegEoi0 = 0xFF;
constexpr std::uint8_t kJpegEoi1 = 0xD9;

// 相机后端已完成载荷定位；保存层再次验证起止标记，避免传入截断数据。
bool HasJpegMarkers(const JpegFrameView& frame)
{
    return frame.data != nullptr && frame.size >= 4 && frame.data[0] == kJpegSoi0 && frame.data[1] == kJpegSoi1 &&
           frame.data[frame.size - 2] == kJpegEoi0 && frame.data[frame.size - 1] == kJpegEoi1;
}

/**
 * @brief 在同一描述符上检查目标并直接覆盖，避免先截断再发现目标不是独立的普通文件。
 * @param fd 已打开的目标文件，调用方负责关闭。
 * @param frame 已校验标记的 JPEG 帧，写入期间由调用方保持有效。
 * @return 覆盖成功返回 true，目标类型、链接数、截断或写入异常时返回 false。
 */
bool WriteJpeg(int fd, const JpegFrameView& frame)
{
    struct stat info;
    if (::fstat(fd, &info) != 0 || !S_ISREG(info.st_mode) || info.st_nlink != 1) return false;
    if (::ftruncate(fd, 0) != 0) return false;

    // write 可能只接受部分数据；中断且尚未写入时从当前位置重试。
    std::size_t offset = 0;
    while (offset < frame.size)
    {
        const auto count = ::write(fd, frame.data + offset, frame.size - offset);
        if (count < 0 && errno == EINTR) continue;
        if (count <= 0) return false;
        offset += static_cast<std::size_t>(count);
    }
    return true;
}

}  // namespace

SDKResult<void> SaveJpeg(const std::string& save_path, const JpegFrameView& frame)
{
    // POSIX 路径以空字符结尾，拒绝只会写入前半段路径的输入。
    if (save_path.empty() || save_path.find('\0') != std::string::npos)
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    if (!HasJpegMarkers(frame))
    {
        XRLOG_ERROR(span_sdk) << "take_photo rejected: invalid JPEG payload";
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }

    const std::filesystem::path path(save_path);
    if (path.has_parent_path())
    {
        std::error_code error;
        std::filesystem::create_directories(path.parent_path(), error);
        if (error)
        {
            XRLOG_ERROR(span_sdk) << "JPEG directory creation failed: " << save_path << ", error=" << error.message();
            return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
        }
    }

    // 直接打开目标，禁止跟随末级符号链接；非阻塞打开避免误传 FIFO 时一直等待读端。
    // 新文件沿用普通文件的默认权限和进程 umask，已有文件保留原权限。
    const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_NOFOLLOW | O_CLOEXEC | O_NONBLOCK | O_NOCTTY, 0666);
    if (fd < 0)
    {
        XRLOG_ERROR(span_sdk) << "JPEG file open failed: " << save_path;
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }
    const bool written = WriteJpeg(fd, frame);
    // 即使写入失败也必须关闭，关闭时报告的延迟写错误同样向上传递。
    if (::close(fd) != 0 || !written)
    {
        XRLOG_ERROR(span_sdk) << "JPEG file write failed: " << save_path;
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }
    return SDKResult<void>::Ok();
}

}  // namespace xr
