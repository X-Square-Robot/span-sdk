#pragma once

/**
 * @file camera.h
 * @brief 相机采集参数和独立相机接口。
 */

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include <span_sdk/jpeg_frame.h>
#include <span_sdk/result.h>

namespace xr {
struct Config;
class ArmController;
namespace detail { class CameraBackend; struct SimCameraSource; }

/**
 * @brief USB UVC 或 MuJoCo 仿真相机的打开参数。
 *
 * Linux 后端使用 V4L2，macOS 后端使用 AVFoundation。公共接口只暴露
 * 平台无关参数和 JPEG 输出。sim:// 相机通过 ConfigureSimulationCamera() 显式绑定场景。
 */
struct CameraParam
{
    // 平台设备 ID：Linux 为 /dev/videoN，macOS 为 AVFoundation uniqueID。
    // 为空时 Linux 使用 /dev/video0，macOS 选择第一路外部相机。
    std::string device;
    // 请求宽度；后端可能取整为最接近的支持值。
    std::uint32_t width = 640;
    // 请求高度；驱动可能取整为最接近的支持值。
    std::uint32_t height = 480;
    // 请求帧率；后端不支持时可能保持默认帧率。
    std::uint32_t fps = 30;
    // Linux V4L2 mmap 缓冲区数量，允许范围为 2~8；macOS 后端忽略。
    std::uint32_t buffer_count_for_linux = 4;
    // SDK 日志目录；为空时使用当前目录下的 span_sdk。
    // 注意：SDK 日志在进程内只初始化一次，由首次 ArmController::Start() 或
    // Camera::Open() 调用的 log_dir 决定；后续不同目录不会生效。
    std::string log_dir;
    // 是否在 Linux V4L2 Open() 后预热等待首张有效帧；其他平台忽略。
    bool enable_warmup = true;
    // 启动预热超时时间（毫秒）；仅 enable_warmup 为 true 时生效，必须大于 0。
    std::uint32_t warmup_timeout_ms = 2000;
    // 显式绑定的仿真会话；由 ConfigureSimulationCamera() 填写。
    std::shared_ptr<const detail::SimCameraSource> simulation_source;

    /**
     * @brief 从 SDK YAML 的 camera 映射增量加载相机参数字段。
     * @param camera_yaml_path SDK YAML 路径，非空且文件内容必须符合 schema_version 1。
     * @return 成功返回 SDKResult<void>::Ok()；路径为空返回 SDKError::INVALID_ARGUMENT；
     *         文件读取、YAML 语法、结构、类型或字段语义无效返回 SDKError::INVALID_CONFIG。
     * @note 仅修改文件中 camera 映射里显式出现的字段，未出现的字段、device 和
     *       simulation_source 保持不变；与 Config::LoadSdkFromYaml() 共用同一个
     *       sdk_config.yaml 时只会处理 camera 映射。所有失败分支均不修改原配置。
     */
    SPAN_SDK_API SDKResult<void> LoadFromYaml(const std::string& camera_yaml_path);
};

/**
 * @brief 将 CameraParam 绑定到指定仿真配置对应的 MuJoCo 相机。
 * @param param 待填写的相机参数。
 * @param arm_config 已由 ConfigureDualArmSimulation() 配对的配置，可先绑定再启动。
 * @param camera_name MJCF 中的相机名称（如 "head_cam"、"left/wrist_cam"、"right/wrist_cam"）。
 * @return 成功返回 SDKResult<void>::Ok()；配置未启用仿真或相机名为空返回 SDKError::INVALID_ARGUMENT；
 *         未开启仿真构建返回 SDKError::CAMERA_UNSUPPORTED。
 */
SPAN_SDK_API SDKResult<void> ConfigureSimulationCamera(
    CameraParam& param, const Config& arm_config, const std::string& camera_name);

/** @brief 绑定已启动控制器对应的仿真实例，适用于单臂和双臂。
 * @param param 待填写的相机配置。 @param arm 目标控制器，与其启停操作串行调用。
 * @param camera_name MJCF 相机名。 @return 未启动返回 SDKError::NOT_STARTED，真机或无相机构建返回 SDKError::CAMERA_UNSUPPORTED。
 */
SPAN_SDK_API SDKResult<void> ConfigureSimulationCamera(
    CameraParam& param, const ArmController& arm, const std::string& camera_name);

/** @brief 同一仿真快照的针孔相机标定，矩阵按行存储。 */
struct SimCameraCalibration
{
    int width = 0, height = 0;  // 实际图像尺寸，像素。
    double sim_time = 0;  // 渲染快照的仿真时间，秒。
    std::array<double, 9> k{};  // 内参；左上角像素中心坐标为 (0,0)。
    std::array<double, 16> world_from_camera{};  // OpenCV 相机坐标（右、下、前）到世界坐标，米。
};

/**
 * @brief 独立管理一路 USB UVC 相机的采集和 JPEG 保存。
 *
 * USB 相机可独立使用；仿真相机需要对应场景已启动。
 * Camera 对象不是线程安全的，Open() / TakeFrame() / TakePhoto() / Close()
 * 必须由调用方串行执行。
 */
class SPAN_SDK_API Camera
{
   public:
    /**
     * @brief 构造相机对象，只保存参数，不打开设备。
     * @param config 相机设备和采集参数，包含日志目录。
     */
    explicit Camera(CameraParam config);

    // 关闭相机并释放设备资源。
    ~Camera();

    // Camera 独占 PIMPL，禁止拷贝和移动。
    Camera(const Camera&) = delete;
    Camera& operator=(const Camera&) = delete;
    Camera(Camera&&) = delete;
    Camera& operator=(Camera&&) = delete;

    /**
     * @brief 打开设备、协商采集参数并启动视频流。
     * @return 成功返回 SDKResult<void>::Ok()；配置无效返回 SDKError::INVALID_CONFIG；
     *         设备不存在返回 SDKError::CAMERA_NOT_FOUND；设备被独占返回 SDKError::CAMERA_BUSY；
     *         不支持所需采集能力返回 SDKError::CAMERA_UNSUPPORTED；
     *         系统拒绝相机权限返回 SDKError::CAMERA_PERMISSION_DENIED；
     *         Linux 启动预热超时返回 SDKError::CAMERA_TIMEOUT 并关闭设备；
     *         其他设备 I/O 错误返回 SDKError::CAMERA_IO_ERROR。
     * @note 重复调用返回 SDKError::INVALID_ARGUMENT。
     *       Linux 启动视频流后，当 enable_warmup 为 true 时会预热等待首张有效 JPEG，
     *       最长等待 warmup_timeout_ms；预热阶段丢弃的坏帧不写日志，预热成功才返回。
     */
    SDKResult<void> Open();

    /** @brief 同步渲染一张 JPEG 并返回同一时刻的标定，帧寿命同 TakeFrame()。
     * @param out 借用的 JPEG。 @param calibration 此帧的分辨率、内外参和仿真时间。
     * @return 未打开或场景失效为 SDKError::NOT_STARTED，非仿真针孔相机为 SDKError::CAMERA_UNSUPPORTED，渲染失败为 SDKError::CAMERA_IO_ERROR。
     */
    SDKResult<void> TakeSimFrame(JpegFrameView& out, SimCameraCalibration& calibration);

    /**
     * @brief 获取一帧 MJPG/JPEG 数据，返回零拷贝视图。
     * @param out 输出的非拥有帧视图。
     * @param timeout 等待相机输出一帧的最长时间，不能为负。
     * @return 成功返回 SDKResult<void>::Ok()；相机未打开返回 SDKError::NOT_STARTED；
     *         等待超时返回 SDKError::CAMERA_TIMEOUT；设备错误返回对应相机错误码。
     * @note 视图指向当前 Camera 后端拥有的数据，并在下一次实际取帧
     *       （TakeFrame() 或 TakePhoto() 内部取帧）开始、Close()、析构或设备错误
     *       重置时失效。
     *       需要跨调用保存时必须构造 JpegFrame。仿真超时后可再次取帧，继续等待同一张在途图像。
     */
    SDKResult<void> TakeFrame(
        JpegFrameView& out,
        std::chrono::milliseconds timeout = std::chrono::milliseconds(1000));

    /**
     * @brief 获取一帧 MJPG 画面并直接保存为 JPEG 图片。
     * @param save_path 可信目录中的普通文件路径，缺失的父目录会自动创建。
     *        直接覆盖同名文件，拒绝末级符号链接和具有多个硬链接的文件。
     * @param timeout 等待相机输出一帧的最长时间，不能为负。
     * @return 保存成功返回 SDKResult<void>::Ok()；路径为空或超时为负返回 SDKError::INVALID_ARGUMENT；
     *         相机未打开返回 SDKError::NOT_STARTED；等待超时返回 SDKError::CAMERA_TIMEOUT；
     *         取帧、JPEG 校验或写文件失败返回 SDKError::CAMERA_IO_ERROR。
     * @note 相机流保持打开，可以重复调用。该接口进入取帧阶段后会立即使之前返回的
     *       JpegFrameView 失效。
     */
    SDKResult<void> TakePhoto(
        const std::string& save_path,
        std::chrono::milliseconds timeout = std::chrono::milliseconds(1000));

    /**
     * @brief 停止视频流并释放设备资源。
     * @return 成功返回 SDKResult<void>::Ok()；可以重复调用。
     * @note 调用后之前返回的 JpegFrameView 全部失效。
     */
    SDKResult<void> Close();

   private:
    // 隐藏 V4L2、AVFoundation、JPEG 写入和并发保护细节的 PIMPL 实现
    std::unique_ptr<detail::CameraBackend> impl_;
};

}  // namespace xr
