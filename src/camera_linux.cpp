/**
 * @file camera_linux.cpp
 * @brief Linux Camera 公共实现和 V4L2 私有采集实现。
 *
 * 本文件只使用内核 V4L2 ioctl、poll 和 mmap，不直接实现 USB 协议。UVC 设备的
 * 格式枚举、USB 传输和重传由内核 uvcvideo 驱动负责。
 */

#include "camera_backend.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <ios>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "jpeg_writer.h"
#include "logger/logging.h"
#include "sdk_log.h"
#include "v4l2_frame.h"

namespace xr {
namespace {

// 缓冲过少容易因应用处理一帧而丢失新帧，过多则会增加首帧延迟和内存占用。
constexpr std::uint32_t kMinBuffers = 2;
constexpr std::uint32_t kMaxBuffers = 8;
constexpr std::uint32_t kMaxFps = 240;
constexpr std::uint32_t kMaxDimension = 8192;

/**
 * @brief 单路 V4L2 相机的内部实现。
 *
 * 该类只在当前翻译单元可见，负责设备 fd、mmap 缓冲区和 V4L2 流生命周期。
 */
class V4l2Camera
{
   public:
    V4l2Camera() = default;
    ~V4l2Camera();

    V4l2Camera(const V4l2Camera&) = delete;
    V4l2Camera& operator=(const V4l2Camera&) = delete;
    V4l2Camera(V4l2Camera&&) = delete;
    V4l2Camera& operator=(V4l2Camera&&) = delete;

    /**
     * @brief 打开设备、协商 MJPG、映射缓冲区并启动视频流。
     * @param config 相机参数。
     * @return 成功返回 SDKResult<void>::Ok()，失败返回对应相机错误码。
     */
    SDKResult<void> Open(const CameraParam& config);

    /**
     * @brief 在超时时间内读取一帧 JPEG。
     * @param out 后端拥有的非拥有帧视图。
     * @param timeout 最长等待时间。
     * @return 取帧结果。
     */
    SDKResult<void> ReadFrame(JpegFrameView& out, std::chrono::milliseconds timeout);

    // 停止视频流并释放全部 V4L2 资源。
    void Close();

   private:
    // 一块由 mmap 映射的 V4L2 缓冲区。
    class Buffer
    {
       public:
        Buffer() = default;
        Buffer(void* start, std::size_t length);
        ~Buffer();

        Buffer(const Buffer&) = delete;
        Buffer& operator=(const Buffer&) = delete;
        Buffer(Buffer&& other) noexcept;

        const std::uint8_t* Data() const;

        /**
         * @brief 查询本缓冲区在 QUERYBUF 后实际映射的容量。
         * @return 映射字节数，已释放或移走时为零。
         */
        std::size_t Length() const noexcept { return length_; }

       private:
        void Reset() noexcept;

        void* start_ = nullptr;
        std::size_t length_ = 0;
    };

    bool ValidateConfig() const;
    // log_errors 为 false 时用于启动预热：丢弃坏帧和等待超时都不写日志。
    SDKResult<void> WaitReadable(std::chrono::milliseconds timeout, bool log_errors = true);
    SDKResult<void> RequeueHeldBuffer(bool log_errors = true);
    SDKResult<void> RequeueBuffer(std::uint32_t index, bool log_errors = true);
    SDKResult<void> ReadFrameInternal(JpegFrameView& out, std::chrono::milliseconds timeout, bool log_errors);

    int fd_ = -1;
    int held_index_ = -1;
    CameraParam config_;
    std::vector<Buffer> buffers_;
};

std::string FourccText(std::uint32_t fourcc)
{
    // V4L2 FourCC 按低字节优先保存，转成可读字符便于定位格式协商结果。
    std::string text(4, '?');
    for (std::size_t index = 0; index < text.size(); ++index)
    {
        const auto value = static_cast<unsigned char>((fourcc >> (index * 8U)) & 0xFFU);
        if (value >= 0x20U && value <= 0x7EU) text[index] = static_cast<char>(value);
    }
    return text;
}

V4l2Camera::Buffer::Buffer(void* start, std::size_t length)
    : start_(start), length_(length)
{
}

V4l2Camera::Buffer::~Buffer()
{
    Reset();
}

V4l2Camera::Buffer::Buffer(Buffer&& other) noexcept
    : start_(std::exchange(other.start_, nullptr)),
      length_(std::exchange(other.length_, 0))
{
}

const std::uint8_t* V4l2Camera::Buffer::Data() const
{
    return static_cast<const std::uint8_t*>(start_);
}

void V4l2Camera::Buffer::Reset() noexcept
{
    if (start_ != nullptr)
    {
        // 视频流运行中必须先 STREAMOFF，才能保证驱动不再访问该映射。
        ::munmap(start_, length_);
        start_ = nullptr;
        length_ = 0;
    }
}

V4l2Camera::~V4l2Camera()
{
    Close();
}

bool V4l2Camera::ValidateConfig() const
{
    // 在 open 之前拒绝明显的配置错误，避免打开 fd 后再走完整的清理路径。
    if (config_.device.empty() || config_.width == 0 || config_.height == 0 ||
        config_.width > kMaxDimension || config_.height > kMaxDimension ||
        config_.fps == 0 || config_.fps > kMaxFps ||
        config_.buffer_count_for_linux < kMinBuffers ||
        config_.buffer_count_for_linux > kMaxBuffers ||
        (config_.enable_warmup && config_.warmup_timeout_ms == 0))
    {
        XRLOG_ERROR(span_sdk)
            << "camera config rejected: device=" << config_.device << ", size="
            << config_.width << "x" << config_.height << ", fps=" << config_.fps
            << ", buffers=" << config_.buffer_count_for_linux
            << ", enable_warmup=" << config_.enable_warmup
            << ", warmup_timeout_ms=" << config_.warmup_timeout_ms << ", result="
            << ErrorInfo(SDKError::INVALID_CONFIG);
        return false;
    }
    return true;
}

SDKResult<void> V4l2Camera::Open(const CameraParam& config)
{
    if (fd_ >= 0)
    {
        XRLOG_WARNING(span_sdk) << config_.device << ": camera open rejected: already open, result="
                                << ErrorInfo(SDKError::INVALID_ARGUMENT);
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }

    config_ = config;
    if (!ValidateConfig()) return SDKResult<void>::Err(SDKError::INVALID_CONFIG);

    // O_NONBLOCK 配合 poll 使用；O_CLOEXEC 防止子进程意外继承相机 fd。
    fd_ = ::open(config_.device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0)
    {
        const int system_error = errno;
        const SDKError error = system_error == EBUSY
                                   ? SDKError::CAMERA_BUSY
                                   : system_error == ENOENT || system_error == ENODEV || system_error == ENXIO
                                         ? SDKError::CAMERA_NOT_FOUND
                                         : SDKError::CAMERA_IO_ERROR;
        XRLOG_ERROR(span_sdk) << config_.device << ": open camera failed, result=" << ErrorInfo(error);
        return SDKResult<void>::Err(error);
    }

    // 查询设备能力
    v4l2_capability capability{};
    if (::ioctl(fd_, VIDIOC_QUERYCAP, &capability) < 0)
    {
        XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_QUERYCAP failed, result="
                              << ErrorInfo(SDKError::CAMERA_UNSUPPORTED);
        Close();
        return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
    }

    // 支持 DEVICE_CAPS 的驱动应使用 device_caps；它描述当前 video 节点而不是物理设备。
    std::uint32_t capabilities = capability.capabilities;
    if ((capabilities & V4L2_CAP_DEVICE_CAPS) != 0) capabilities = capability.device_caps;

    if ((capabilities & V4L2_CAP_VIDEO_CAPTURE) == 0 || (capabilities & V4L2_CAP_STREAMING) == 0)
    {
        XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_QUERYCAP failed, caps=0x" << std::hex << capabilities
                              << std::dec << ", result=" << ErrorInfo(SDKError::CAMERA_UNSUPPORTED);
        Close();
        return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
    }

    // S_FMT 是协商而非命令：UVC 驱动会把宽高取整到最近的可用档位。
    v4l2_format format{};
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    format.fmt.pix.width = config_.width;
    format.fmt.pix.height = config_.height;
    format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    format.fmt.pix.field = V4L2_FIELD_ANY;
    if (::ioctl(fd_, VIDIOC_S_FMT, &format) < 0)
    {
        const int system_error = errno;
        const SDKError error = system_error == EBUSY ? SDKError::CAMERA_BUSY : SDKError::CAMERA_UNSUPPORTED;
        XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_S_FMT failed, requested=" << config_.width << "x"
                              << config_.height << " MJPG, result=" << ErrorInfo(error);
        Close();
        return SDKResult<void>::Err(error);
    }
    if (format.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG)
    {
        XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_S_FMT refused MJPG, requested=" << config_.width << "x"
                              << config_.height << ", negotiated=" << format.fmt.pix.width << "x"
                              << format.fmt.pix.height << ", pixelformat="
                              << FourccText(format.fmt.pix.pixelformat) << "(" << format.fmt.pix.pixelformat
                              << "), result=" << ErrorInfo(SDKError::CAMERA_UNSUPPORTED);
        Close();
        return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
    }

    // UVC 常把帧率当作建议值；设置失败时继续使用驱动默认帧率。
    v4l2_streamparm parameters{};
    parameters.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parameters.parm.capture.timeperframe.numerator = 1;
    parameters.parm.capture.timeperframe.denominator = config_.fps;
    if (::ioctl(fd_, VIDIOC_S_PARM, &parameters) < 0)
    {
        XRLOG_WARNING(span_sdk) << config_.device << ": VIDIOC_S_PARM failed, requested_fps=" << config_.fps
                                << "; using driver default frame rate";
    }

    // MMAP 模式让内核填充缓冲区，用户态只取得映射地址，避免每帧复制整幅图像。
    v4l2_requestbuffers request{};
    request.count = config_.buffer_count_for_linux;
    request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    request.memory = V4L2_MEMORY_MMAP;
    if (::ioctl(fd_, VIDIOC_REQBUFS, &request) < 0)
    {
        XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_REQBUFS failed, requested_buffers="
                              << config_.buffer_count_for_linux << ", result="
                              << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        Close();
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }
    if (request.count < kMinBuffers || request.count > kMaxBuffers)
    {
        XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_REQBUFS returned invalid buffer count, requested_buffers="
                              << config_.buffer_count_for_linux << ", buffer_count=" << request.count << ", allowed=["
                              << kMinBuffers << ", " << kMaxBuffers << "], result="
                              << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        Close();
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }

    // 先查询每块缓冲区的偏移和长度，再映射；Buffer 析构负责 munmap。
    buffers_.reserve(request.count);
    for (std::uint32_t index = 0; index < request.count; ++index)
    {
        v4l2_buffer buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = index;
        if (::ioctl(fd_, VIDIOC_QUERYBUF, &buffer) < 0)
        {
            XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_QUERYBUF failed, index=" << index
                                  << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
            Close();
            return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
        }

        void* start = ::mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_,
                             static_cast<off_t>(buffer.m.offset));
        if (start == MAP_FAILED)
        {
            XRLOG_ERROR(span_sdk) << config_.device << ": mmap failed, index=" << index
                                  << ", length=" << buffer.length << ", offset=" << buffer.m.offset
                                  << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
            Close();
            return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
        }
        buffers_.emplace_back(start, buffer.length);
    }

    // 流启动前必须把所有缓冲区交还给驱动，否则设备没有可写入的帧槽位。
    for (std::uint32_t index = 0; index < request.count; ++index)
    {
        v4l2_buffer buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = index;
        if (::ioctl(fd_, VIDIOC_QBUF, &buffer) < 0)
        {
            XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_QBUF failed, index=" << index
                                  << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
            Close();
            return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
        }
    }

    // STREAMON 后设备开始 DMA/UVC 传帧；首次出帧可能包含数百毫秒的启动延迟。
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (::ioctl(fd_, VIDIOC_STREAMON, &type) < 0)
    {
        XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_STREAMON failed, result="
                              << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        Close();
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }

    config_.width = format.fmt.pix.width;
    config_.height = format.fmt.pix.height;
    config_.buffer_count_for_linux = request.count;

    // 启动预热：按 CameraParam 配置丢弃驱动标记损坏或 JPEG 无效的启动帧，
    // 直到拿到第一张有效帧或超过预热超时。成功拿到的好帧也归还驱动，
    // 让第一次正式 TakeFrame 取后续的新帧，避免返回陈旧帧。
    if (config_.enable_warmup)
    {
        const auto warmup_timeout = std::chrono::milliseconds(config_.warmup_timeout_ms);
        const auto warmup_deadline = std::chrono::steady_clock::now() + warmup_timeout;
        bool warmed_up = false;
        while (true)
        {
            const auto now = std::chrono::steady_clock::now();
            if (now >= warmup_deadline) break;
            auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(warmup_deadline - now);
            if (remaining.count() <= 0) remaining = std::chrono::milliseconds(1);

            JpegFrameView warmup_frame;
            const SDKResult<void> read_result = ReadFrameInternal(warmup_frame, remaining, false);
            if (read_result.is_success)
            {
                const SDKResult<void> requeue_result = RequeueHeldBuffer(false);
                if (!requeue_result.is_success)
                {
                    XRLOG_ERROR(span_sdk) << config_.device << ": startup warm-up frame requeue failed, result="
                                          << ErrorInfo(requeue_result);
                    Close();
                    return requeue_result;
                }
                warmed_up = true;
                break;
            }
            // 损坏帧和等待超时都会返回 CAMERA_TIMEOUT；前者立即归还缓冲后继续等，后者会由 deadline 退出。
            if (read_result.error != SDKError::CAMERA_TIMEOUT)
            {
                XRLOG_ERROR(span_sdk) << config_.device << ": startup warm-up failed, result="
                                      << ErrorInfo(read_result);
                Close();
                return read_result;
            }
        }
        if (!warmed_up)
        {
            XRLOG_ERROR(span_sdk) << config_.device << ": no valid frame within "
                                  << config_.warmup_timeout_ms << "ms startup warm-up, result="
                                  << ErrorInfo(SDKError::CAMERA_TIMEOUT);
            Close();
            return SDKResult<void>::Err(SDKError::CAMERA_TIMEOUT);
        }
    }

    XRLOG_INFO(span_sdk) << "camera started: " << config_.device << ", negotiated=" << format.fmt.pix.width << "x"
                           << format.fmt.pix.height << " MJPG, sizeimage=" << format.fmt.pix.sizeimage
                           << ", buffers=" << request.count;
    return SDKResult<void>::Ok();
}

SDKResult<void> V4l2Camera::RequeueHeldBuffer(bool log_errors)
{
    if (held_index_ < 0) return SDKResult<void>::Ok();

    // JpegFrameView::data 指向上一次 DQBUF 的映射区。归还后可被驱动覆盖，因此
    // 这里先清除 held_index_，再通过 QBUF 把该缓冲重新加入空闲队列。
    return RequeueBuffer(static_cast<std::uint32_t>(std::exchange(held_index_, -1)), log_errors);
}

SDKResult<void> V4l2Camera::RequeueBuffer(std::uint32_t index, bool log_errors)
{
    if (index >= buffers_.size())
    {
        if (log_errors)
        {
            XRLOG_ERROR(span_sdk) << config_.device << ": RequeueBuffer failed, index=" << index
                                  << ", buffer_count=" << buffers_.size()
                                  << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        }
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }

    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    buffer.index = index;
    if (::ioctl(fd_, VIDIOC_QBUF, &buffer) < 0)
    {
        if (log_errors)
        {
            XRLOG_ERROR(span_sdk) << config_.device << ": RequeueBuffer VIDIOC_QBUF failed, index=" << index
                                  << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        }
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }
    return SDKResult<void>::Ok();
}

SDKResult<void> V4l2Camera::WaitReadable(std::chrono::milliseconds timeout, bool log_errors)
{
    const long long requested_ms = std::max<long long>(0, timeout.count());
    const int poll_timeout = static_cast<int>(std::min<long long>(requested_ms, INT_MAX));

    pollfd descriptor{};
    descriptor.fd = fd_;
    descriptor.events = POLLIN;
    const int ready = ::poll(&descriptor, 1, poll_timeout);
    if (ready > 0)
    {
        if (log_errors && ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 ||
                           (descriptor.revents & POLLIN) == 0))
        {
            XRLOG_WARNING(span_sdk) << config_.device << ": poll returned abnormal events, revents=0x" << std::hex
                                    << static_cast<unsigned short>(descriptor.revents) << std::dec << ", result=OK";
        }
        return SDKResult<void>::Ok();
    }
    if (ready == 0)
    {
        if (log_errors && poll_timeout > 0)
        {
            XRLOG_WARNING(span_sdk) << config_.device << ": frame wait timed out, timeout_ms=" << poll_timeout
                                    << ", result=" << ErrorInfo(SDKError::CAMERA_TIMEOUT);
        }
        return SDKResult<void>::Err(SDKError::CAMERA_TIMEOUT);
    }

    if (log_errors)
    {
        XRLOG_ERROR(span_sdk) << config_.device << ": poll failed, timeout_ms=" << poll_timeout
                              << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
    }
    return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
}

SDKResult<void> V4l2Camera::ReadFrame(JpegFrameView& out, std::chrono::milliseconds timeout)
{
    return ReadFrameInternal(out, timeout, true);
}

SDKResult<void> V4l2Camera::ReadFrameInternal(JpegFrameView& out, std::chrono::milliseconds timeout, bool log_errors)
{
    if (fd_ < 0) return SDKResult<void>::Err(SDKError::NOT_STARTED);
    if (timeout.count() < 0)
    {
        if (log_errors)
        {
            XRLOG_WARNING(span_sdk) << config_.device << ": frame read rejected, timeout_ms=" << timeout.count()
                                    << ", result=" << ErrorInfo(SDKError::INVALID_ARGUMENT);
        }
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }

    // Frame 是零拷贝视图，只为当前帧保留一块缓冲。调用方可在本次返回后继续使用，
    // 但下一次 ReadFrame 开始时会归还并覆盖上一帧。
    const SDKResult<void> requeue_result = RequeueHeldBuffer(log_errors);
    if (!requeue_result.is_success)
    {
        Close();
        return requeue_result;
    }

    if (const SDKResult<void> wait_result = WaitReadable(timeout, log_errors); !wait_result.is_success)
    {
        if (wait_result.error == SDKError::CAMERA_IO_ERROR) Close();
        return wait_result;
    }

    // poll 只表示可能有帧；DQBUF 完成从驱动到用户态的所有权转移。
    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    if (::ioctl(fd_, VIDIOC_DQBUF, &buffer) < 0)
    {
        const int system_error = errno;
        if (system_error == EAGAIN)
        {
            if (log_errors)
            {
                XRLOG_WARNING(span_sdk) << config_.device << ": VIDIOC_DQBUF returned EAGAIN after poll, result="
                                        << ErrorInfo(SDKError::CAMERA_TIMEOUT);
            }
            return SDKResult<void>::Err(SDKError::CAMERA_TIMEOUT);
        }
        if (log_errors)
        {
            XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_DQBUF failed, result="
                                  << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        }
        Close();
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }
    if (buffer.index >= buffers_.size())
    {
        if (log_errors)
        {
            XRLOG_ERROR(span_sdk) << config_.device << ": VIDIOC_DQBUF returned invalid buffer index, index="
                                  << buffer.index << ", buffer_count=" << buffers_.size()
                                  << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        }
        Close();
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }

    // 预热和正常采集共用检查。只有 QUERYBUF 时记录的映射长度可以界定可读内存。
    const auto& mapped = buffers_[buffer.index];
    const auto frame =
        ParseV4l2Frame(mapped.Data(), mapped.Length(), buffer.bytesused, (buffer.flags & V4L2_BUF_FLAG_ERROR) != 0);
    if (!frame.is_success)
    {
        // 无效帧不能交给调用方，也不能占用缓冲区。归还失败时保留原有关闭流程。
        const SDKResult<void> requeue_result = RequeueBuffer(buffer.index, log_errors);
        const SDKError error = requeue_result.is_success ? *frame.error : *requeue_result.error;
        if (log_errors)
        {
            XRLOG_WARNING(span_sdk) << config_.device << ": discard invalid MJPG frame, index=" << buffer.index
                                    << ", sequence=" << buffer.sequence << ", flags=0x" << std::hex << buffer.flags
                                    << std::dec << ", bytes=" << buffer.bytesused << ", mapped=" << mapped.Length()
                                    << ", result=" << ErrorInfo(error);
        }
        if (!requeue_result.is_success) Close();
        return SDKResult<void>::Err(error);
    }

    // 从 DQBUF 到下一次 QBUF 期间，该 index 对应的 mmap 区归用户态使用。
    held_index_ = static_cast<int>(buffer.index);
    out = *frame.data;
    return SDKResult<void>::Ok();
}

void V4l2Camera::Close()
{
    if (fd_ < 0) return;

    // 先 STREAMOFF，确保驱动停止访问这些缓冲区，再解除映射和关闭 fd。
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    (void)::ioctl(fd_, VIDIOC_STREAMOFF, &type);
    buffers_.clear();
    held_index_ = -1;
    ::close(fd_);
    fd_ = -1;
}

}  // namespace

/**
 * @brief Linux 平台 Camera 的 PIMPL 实现。
 */
class LinuxCamera final : public detail::CameraBackend
{
   public:
    /**
     * @brief 保存相机参数。
     * @param config 相机参数。
     */
    explicit LinuxCamera(CameraParam config) : config_(std::move(config)) {}

    // 关闭相机并释放 V4L2 资源。
    ~LinuxCamera() override { Close(); }
    bool IsOpen() const override { return camera_ != nullptr; }

    /**
     * @brief 初始化日志并打开 V4L2 相机。
     * @return 相机打开结果。
     */
    SDKResult<void> Open() override
    {
        if (camera_)
        {
            XRLOG_WARNING(span_sdk) << config_.device << ": camera open rejected: already open, result="
                                    << ErrorInfo(SDKError::INVALID_ARGUMENT);
            return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
        }

        if (!SdkLog::InitSdkLog(config_.log_dir))
        {
            XRLOG_ERROR(span_sdk) << config_.device << ": camera log initialization failed, result="
                                  << ErrorInfo(SDKError::LOG_FAILED);
            return SDKResult<void>::Err(SDKError::LOG_FAILED);
        }

        auto camera = std::make_unique<V4l2Camera>();
        const SDKResult<void> open_result = camera->Open(config_);
        if (!open_result.is_success) return open_result;
        camera_ = std::move(camera);
        return SDKResult<void>::Ok();
    }

    /**
     * @brief 获取一帧后端拥有的 JPEG 视图。
     * @param out 输出帧视图。
     * @param timeout 等待新帧的最长时间。
     * @return 取帧结果。
     */
    SDKResult<void> TakeFrame(JpegFrameView& out, std::chrono::milliseconds timeout) override
    {
        out = {};
        if (!camera_)
        {
            XRLOG_WARNING(span_sdk) << config_.device << ": take_frame rejected: camera is not open, result="
                                    << ErrorInfo(SDKError::NOT_STARTED);
            return SDKResult<void>::Err(SDKError::NOT_STARTED);
        }

        const SDKResult<void> result = camera_->ReadFrame(out, timeout);
        if (result.error == SDKError::CAMERA_IO_ERROR) camera_.reset();
        return result;
    }

    /**
     * @brief 获取一帧并写入 JPEG 文件。
     * @param save_path 保存路径。
     * @param timeout 等待新帧的最长时间。
     * @return JPEG 保存结果。
     */
    SDKResult<void> TakePhoto(const std::string& save_path, std::chrono::milliseconds timeout) override
    {
        if (save_path.empty() || timeout.count() < 0)
        {
            XRLOG_WARNING(span_sdk) << config_.device << ": take_photo rejected: save_path="
                                    << (save_path.empty() ? "<empty>" : save_path)
                                    << ", timeout_ms=" << timeout.count()
                                    << ", result=" << ErrorInfo(SDKError::INVALID_ARGUMENT);
            return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
        }

        JpegFrameView view;
        const SDKResult<void> frame_result = TakeFrame(view, timeout);
        if (!frame_result.is_success) return frame_result;
        return SaveJpeg(save_path, view);
    }

    /**
     * @brief 关闭相机，重复调用保持成功。
     * @return 始终返回 SDKResult<void>::Ok()。
     */
    SDKResult<void> Close() override
    {
        if (!camera_) return SDKResult<void>::Ok();
        camera_->Close();
        camera_.reset();
        return SDKResult<void>::Ok();
    }

   private:
    CameraParam config_;
    std::unique_ptr<V4l2Camera> camera_;
};

std::unique_ptr<detail::CameraBackend> detail::MakePlatformCamera(CameraParam config)
{
    return std::make_unique<LinuxCamera>(std::move(config));
}

}  // namespace xr
