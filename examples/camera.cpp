// USB UVC 相机拍照：Camera::open -> take_photo(JPEG) -> close。
// 用法：camera [--device DEVICE_ID] [--output path.jpg] [--timeout-ms ms]
#include <charconv>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <system_error>
#include <thread>

#include <span_sdk/camera.h>

#include "common.h"

namespace {

constexpr int kPhotoAttempts = 60;
}  // namespace

int main(int argc, char** argv)
{
    // 解析设备节点、输出路径和拍照超时等命名参数。
    example::ArgumentMap arguments;
    if (!example::ParseArguments(argc, argv, arguments)) return 1;
    xr::CameraParam config;
    std::string save_path = "temp.jpg";
    int timeout_ms = 2000;

    if (arguments.find("help") != arguments.end())
    {
        std::printf("usage: %s [--device DEVICE_ID] [--output path.jpg] [--timeout-ms ms]\n", argv[0]);
        return 0;
    }
    // 先加载 SDK 默认配置中的 camera 映射，再填写设备节点和示例运行期参数。
    CHECK(config.LoadFromYaml(example::DefaultCameraConfigPath()));
    const auto device = arguments.find("device");
    const auto output = arguments.find("output");
    const auto timeout = arguments.find("timeout-ms");
    if (device != arguments.end()) config.device = device->second;
    if (output != arguments.end()) save_path = output->second;
    if (timeout != arguments.end()) timeout_ms = stoi(timeout->second);
    if (timeout_ms < 0)
    {
        std::fprintf(stderr, "timeout-ms must be a non-negative integer\n");
        return 1;
    }

    // 按平台设备 ID 打开相机；空字符串使用平台默认相机。
    xr::Camera camera(config);
    CHECK(camera.Open());
    // 前几帧比较慢，所以这里统一处理
    xr::JpegFrameView view;
    CHECK(camera.TakeFrame(view, std::chrono::milliseconds(2000)));

    // 自动曝光可能需要数帧稳定，因此连续拍照并覆盖同一文件。
    bool saved = false;
    xr::SDKResult<void> result = xr::SDKResult<void>::Err(xr::SDKError::CAMERA_TIMEOUT);
    auto next_capture_time = std::chrono::steady_clock::now();
    // 每轮拍照按 30Hz 周期推进，避免连续调用从相机队列中突发取帧。
    constexpr auto kCapturePeriod = std::chrono::nanoseconds(1'000'000'000 / 30);
    for (int attempt = 0; attempt < kPhotoAttempts; ++attempt)
    {
        const xr::SDKResult<void> attempt_result =
            camera.TakePhoto(save_path, std::chrono::milliseconds(timeout_ms));
        if (attempt_result.is_success)
        {
            saved = true;
        }
        else
        {
            printf("error: %d / %d, %s\n", attempt, kPhotoAttempts, xr::ErrorInfo(attempt_result));
        }
        result = attempt_result;

        // 计算下一次拍照时刻；若本轮已超时，则跳过落后周期，等待下一个未来周期。
        next_capture_time += kCapturePeriod;
        const auto now = std::chrono::steady_clock::now();
        if (next_capture_time <= now) next_capture_time = now + kCapturePeriod;
        std::this_thread::sleep_until(next_capture_time);
    }

    // 关闭相机，并根据最后一次结果决定进程退出码。
    camera.Close();
    if (!saved)
    {
        std::fprintf(stderr, "take_photo failed: %s\n", xr::ErrorInfo(result));
        return 1;
    }

    std::printf("JPEG saved: %s\n", save_path.c_str());
    return 0;
}
