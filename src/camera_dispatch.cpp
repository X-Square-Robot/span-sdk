// 平台无关的相机入口。sim:// 显式选择仿真；其余设备参数原样传给系统相机。
#include "camera_backend.h"
#include <utility>

namespace xr {

Camera::Camera(CameraParam config)
    : impl_(config.device.rfind(detail::kSimCameraScheme, 0) == 0
                ? detail::MakeSimCamera(std::move(config))
                : detail::MakePlatformCamera(std::move(config)))
{
}

Camera::~Camera() = default;

SDKResult<void> Camera::Open() { return impl_->Open(); }

SDKResult<void> Camera::TakeFrame(JpegFrameView& out, std::chrono::milliseconds timeout)
{
    return impl_->TakeFrame(out, timeout);
}

SDKResult<void> Camera::TakeSimFrame(JpegFrameView& out, SimCameraCalibration& calibration)
{
    return impl_->TakeSimFrame(out, calibration);
}

SDKResult<void> Camera::TakePhoto(const std::string& save_path, std::chrono::milliseconds timeout)
{
    return impl_->TakePhoto(save_path, timeout);
}

SDKResult<void> Camera::Close() { return impl_->Close(); }

}  // namespace xr
