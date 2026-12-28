// 相机的内部后端接口。平台实现管理设备，仿真实现管理场景帧；公共入口按设备地址选择一次。
#pragma once

#include <span_sdk/camera.h>

namespace xr::detail {

inline constexpr char kSimCameraScheme[] = "sim://";

class CameraBackend
{
   public:
    virtual ~CameraBackend() = default;
    // 平台后端自行维护打开状态；读取失败后可能已自动关闭。
    virtual bool IsOpen() const = 0;
    virtual SDKResult<void> Open() = 0;
    virtual SDKResult<void> Close() = 0;
    virtual SDKResult<void> TakeFrame(JpegFrameView& out, std::chrono::milliseconds timeout) = 0;
    virtual SDKResult<void> TakePhoto(const std::string& path, std::chrono::milliseconds timeout) = 0;

    // 平台设备没有仿真标定；未打开时沿用 Camera 的生命周期错误。
    virtual SDKResult<void> TakeSimFrame(JpegFrameView& out, SimCameraCalibration& calibration)
    {
        out = {};
        calibration = {};
        return SDKResult<void>::Err(IsOpen() ? SDKError::CAMERA_UNSUPPORTED : SDKError::NOT_STARTED);
    }
};

// 两个工厂只构造后端；设备打开和权限请求仍由 Open() 执行。
std::unique_ptr<CameraBackend> MakePlatformCamera(CameraParam config);
std::unique_ptr<CameraBackend> MakeSimCamera(CameraParam config);

}  // namespace xr::detail
