// MuJoCo 仿真相机：获取场景快照，并返回 JPEG 及同帧标定。
#include "camera_backend.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "jpeg_writer.h"
#include "logger/logging.h"
#include "sdk_log.h"
#include <limits>

#if defined(SPAN_WITH_MUJOCO) && defined(SPAN_HAS_SIM_CAMERA)
#include <csetjmp>
#include <future>
#include <memory>
#include <jpeglib.h>
#include "dual_simulation.h"
#endif

namespace xr {
namespace {

#if defined(SPAN_WITH_MUJOCO) && defined(SPAN_HAS_SIM_CAMERA)
struct JpegError {
    jpeg_error_mgr manager{};
    std::jmp_buf recovery;
};

// libjpeg 的 error_exit 不能返回。跳回当前帧的编码边界，由调用者释放所有资源。
void RecoverJpegError(j_common_ptr codec)
{
    std::longjmp(reinterpret_cast<JpegError*>(codec->err)->recovery, 1);
}

// 仅在此函数内跳转；编码状态和输出流都由上层持有，不跨过 C++ 对象的析构。
bool WriteRgbFrame(jpeg_compress_struct& cinfo, JpegError& error, FILE* stream,
                   const span_mujoco::SimRobot::CameraImage& image, int quality)
{
    if (setjmp(error.recovery)) return false;
    jpeg_create_compress(&cinfo);
    jpeg_stdio_dest(&cinfo, stream);
    cinfo.image_width = static_cast<JDIMENSION>(image.width);
    cinfo.image_height = static_cast<JDIMENSION>(image.height);
    cinfo.input_components = 3;
    cinfo.in_color_space = JCS_RGB;

    jpeg_set_defaults(&cinfo);
    jpeg_set_quality(&cinfo, quality, TRUE);
    jpeg_start_compress(&cinfo, TRUE);

    const std::size_t stride = static_cast<std::size_t>(image.width) * 3U;
    while (cinfo.next_scanline < cinfo.image_height)
    {
        auto* row = const_cast<JSAMPLE*>(
            reinterpret_cast<const JSAMPLE*>(image.rgb.data() + static_cast<std::size_t>(cinfo.next_scanline) * stride));
        jpeg_write_scanlines(&cinfo, &row, 1);
    }

    jpeg_finish_compress(&cinfo);
    return true;
}

bool EncodeRgbToJpeg(const span_mujoco::SimRobot::CameraImage& image, int quality,
                       std::vector<std::uint8_t>& out_jpeg)
{
    out_jpeg.clear();
    if (image.width <= 0 || image.height <= 0 ||
        image.rgb.size() != static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height) * 3U)
    {
        return false;
    }

    jpeg_compress_struct cinfo{};
    JpegError error{};
    cinfo.err = jpeg_std_error(&error.manager);
    error.manager.error_exit = RecoverJpegError;

    // 用内存流接收 JPEG；即便编码失败，关闭流后仍可释放已输出的数据。
    char* data = nullptr;
    std::size_t size = 0;
    FILE* stream = open_memstream(&data, &size);
    if (!stream) return false;
    const bool encoded = WriteRgbFrame(cinfo, error, stream, image, quality);
    jpeg_destroy_compress(&cinfo);
    const int closed = std::fclose(stream);
    std::unique_ptr<char, decltype(&std::free)> buffer(data, &std::free);
    if (!encoded || closed != 0 || !buffer || !size) return false;
    out_jpeg.assign(data, data + size);
    return true;
}
#endif

}  // namespace

class SimCamera final : public detail::CameraBackend
{
   public:
    explicit SimCamera(CameraParam config) : config_(std::move(config)) {}
    ~SimCamera() override { Close(); }
    bool IsOpen() const override { return is_open_; }

    SDKResult<void> Open() override
    {
        if (is_open_)
        {
            XRLOG_WARNING(span_sdk) << "camera open rejected: already open";
            return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
        }

        if (!SdkLog::InitSdkLog(config_.log_dir)) return SDKResult<void>::Err(SDKError::LOG_FAILED);
#if defined(SPAN_WITH_MUJOCO) && defined(SPAN_HAS_SIM_CAMERA)
        if (!config_.width || !config_.height || config_.width > std::numeric_limits<int>::max() ||
            config_.height > std::numeric_limits<int>::max())
        {
            XRLOG_ERROR(span_sdk) << "sim camera config rejected: width=" << config_.width
                                   << ", height=" << config_.height;
            return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
        }
        const std::string cam_name = config_.device.substr(sizeof(detail::kSimCameraScheme) - 1);
        if (cam_name.empty()) return SDKResult<void>::Err(SDKError::INVALID_CONFIG);

        if (!config_.simulation_source) return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
        auto robot = config_.simulation_source->acquire();
        if (!robot || !robot->IsRunning())
        {
            XRLOG_ERROR(span_sdk) << "sim camera open failed: no active simulation robot";
            return SDKResult<void>::Err(SDKError::NOT_STARTED);
        }

        const auto names = robot->CameraNames();
        if (std::find(names.begin(), names.end(), cam_name) == names.end())
        {
            XRLOG_ERROR(span_sdk) << "sim camera not found in MJCF: " << cam_name;
            return SDKResult<void>::Err(SDKError::CAMERA_NOT_FOUND);
        }

        sim_robot_ = std::move(robot);
        sim_camera_name_ = cam_name;
        is_open_ = true;
        return SDKResult<void>::Ok();
#else
        return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
#endif
    }

    SDKResult<void> TakeFrame(JpegFrameView& out, std::chrono::milliseconds timeout) override
    {
        out = {};
        if (timeout.count() < 0) return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
        if (!is_open_)
        {
            XRLOG_WARNING(span_sdk) << "take_frame rejected: camera is not open";
            return SDKResult<void>::Err(SDKError::NOT_STARTED);
        }

        return ReadSimFrame(out, nullptr, &timeout);
    }

    SDKResult<void> TakeSimFrame(JpegFrameView& out, SimCameraCalibration& calibration) override
    {
        out = {};
        calibration = {};
        if (!is_open_) return SDKResult<void>::Err(SDKError::NOT_STARTED);
        return ReadSimFrame(out, &calibration, nullptr);
    }

    SDKResult<void> TakePhoto(const std::string& save_path, std::chrono::milliseconds timeout) override
    {
        if (save_path.empty() || timeout.count() < 0)
        {
            XRLOG_WARNING(span_sdk) << "take_photo rejected: invalid path or timeout";
            return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
        }

        JpegFrameView view;
        const SDKResult<void> frame_result = TakeFrame(view, timeout);
        if (!frame_result.is_success) return frame_result;
        return SaveJpeg(save_path, view);
    }

    SDKResult<void> Close() override
    {
        if (!is_open_) return SDKResult<void>::Ok();
#if defined(SPAN_WITH_MUJOCO) && defined(SPAN_HAS_SIM_CAMERA)
        // 渲染可能在上一次超时后仍在执行；释放或复用缓冲区前先等待任务结束。
        if (pending_frame_.valid()) {
            pending_frame_.wait();
            pending_frame_ = {};
        }
        sim_robot_.reset();
        sim_camera_name_.clear();
        sim_jpeg_buffer_.clear();
#endif
        is_open_ = false;
        return SDKResult<void>::Ok();
    }

   private:
    /** @brief 获取唯一在途的帧。超时保留任务供下一次轮询，不积压渲染。
     * @param out JPEG 借用视图。 @param calibration 可选同帧标定。 @param timeout 为空时同步等待。
     * @return 就绪、超时或后端错误。
     */
    SDKResult<void> ReadSimFrame(JpegFrameView& out, SimCameraCalibration* calibration,
                          const std::chrono::milliseconds* timeout)
    {
#if defined(SPAN_WITH_MUJOCO) && defined(SPAN_HAS_SIM_CAMERA)
        auto robot = sim_robot_.lock();
        if (!robot || !robot->IsRunning()) return SDKResult<void>::Err(SDKError::NOT_STARTED);
        if (timeout) {
            using Clock = std::chrono::steady_clock;
            const auto start = Clock::now();
            const auto max_wait = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::time_point::max() - start);
            const auto deadline = start + std::min(*timeout, max_wait);
            if (!pending_frame_.valid()) {
                pending_frame_ = std::async(std::launch::async, &SimCamera::RenderJpeg, this);
            }
            if (pending_frame_.wait_until(deadline) != std::future_status::ready) return SDKResult<void>::Err(SDKError::CAMERA_TIMEOUT);
        } else if (pending_frame_.valid()) {
            // 普通轮询可续取超时的帧；同步标定请求必须在本次调用内重新采样。
            pending_frame_.wait();
            pending_frame_ = {};
        }
        const auto result = pending_frame_.valid() ? pending_frame_.get() : RenderJpeg();
        if (!result.is_success) return result;
        if (!robot->IsRunning()) return SDKResult<void>::Err(SDKError::NOT_STARTED);
        if (calibration) {
            if (sim_calibration_.k[8] == 0) return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
            *calibration = sim_calibration_;
        }
        out.data = sim_jpeg_buffer_.data();
        out.size = sim_jpeg_buffer_.size();
        return SDKResult<void>::Ok();
#else
        (void)out;
        (void)calibration;
        (void)timeout;
        return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
#endif
    }

#if defined(SPAN_WITH_MUJOCO) && defined(SPAN_HAS_SIM_CAMERA)
    // 仅在同步调用或唯一的异步任务中写入，消费方在 get 后读取。
    SDKResult<void> RenderJpeg()
    {
        auto robot = sim_robot_.lock();
        if (!robot || !robot->IsRunning()) return SDKResult<void>::Err(SDKError::NOT_STARTED);
        span_mujoco::SimRobot::CameraImage rgb;
        std::string error;
        if (!robot->RenderCamera(sim_camera_name_, static_cast<int>(config_.width),
                                 static_cast<int>(config_.height), rgb, error))
        {
            XRLOG_ERROR(span_sdk) << "sim camera render failed (" << sim_camera_name_ << "): " << error;
            return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
        }
        if (!EncodeRgbToJpeg(rgb, 85, sim_jpeg_buffer_))
        {
            XRLOG_ERROR(span_sdk) << "sim camera JPEG encode failed";
            return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
        }
        sim_calibration_ = {rgb.width, rgb.height, rgb.sim_time, rgb.k, rgb.world_from_camera};
        return SDKResult<void>::Ok();
    }
#endif

    CameraParam config_;
    bool is_open_ = false;
#if defined(SPAN_WITH_MUJOCO) && defined(SPAN_HAS_SIM_CAMERA)
    std::weak_ptr<span_mujoco::SimRobot> sim_robot_;
    std::string sim_camera_name_;
    std::vector<std::uint8_t> sim_jpeg_buffer_;
    SimCameraCalibration sim_calibration_;
    std::future<SDKResult<void>> pending_frame_;
#endif
};

std::unique_ptr<detail::CameraBackend> detail::MakeSimCamera(CameraParam config)
{
    return std::make_unique<SimCamera>(std::move(config));
}

}  // namespace xr
