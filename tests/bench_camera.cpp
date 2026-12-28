// 相机启动预热首帧稳定性测试程序。
// 用法：bench_camera <device> <rounds> <enable_warmup>
// 每轮重新 Open 相机，取一帧后 Close；重复 rounds 轮。
// 任意一轮 Open 或取帧失败时打印错误并返回非零，用于验证启动首帧预热是否稳定。
#include <chrono>
#include <cstdio>
#include <string>

#include <span_sdk/camera.h>

int main(int argc, char** argv)
{
    // 三个位置参数：设备 ID（可为空字符串使用平台默认设备）、检测轮数和是否启用启动预热。
    if (argc != 4)
    {
        std::fprintf(stderr, "usage: %s DEVICE ROUNDS ENABLE_WARMUP\n", argv[0]);
        return 1;
    }
    const std::string device = argv[1];
    int rounds = std::stoi(argv[2]);
    const bool enable_warmup = std::stoi(argv[3]) != 0;

    xr::CameraParam config;
    config.device = device;
    config.width = 640;
    config.height = 480;
    config.fps = 30;
    config.log_dir = "log/bench_camera";
    config.enable_warmup = enable_warmup;

    // 单次取帧等待上限；相机正常 30fps 出帧时远小于该值。
    constexpr auto kFrameTimeout = std::chrono::milliseconds(2000);

    int total_frames = 0;
    for (int round = 1; round <= rounds; ++round)
    {
        // 每轮使用全新的 Camera 对象并重新 Open，复现每次启动时的首帧场景。
        xr::Camera camera(config);
        const xr::SDKResult<void> open_result = camera.Open();
        if (!open_result.is_success)
        {
            std::fprintf(stderr, "round %d/%d: open failed: %s\n", round, rounds, xr::ErrorInfo(open_result));
            return 1;
        }

        xr::JpegFrameView view;
        const xr::SDKResult<void> frame_result = camera.TakeFrame(view, kFrameTimeout);
        if (!frame_result.is_success)
        {
            std::fprintf(stderr, "round %d/%d: take_frame failed: %s\n", round, rounds,
                         xr::ErrorInfo(frame_result));
            camera.Close();
            return 1;
        }
        std::printf("round %d/%d: ok bytes=%zu\n", round, rounds, view.size);
        ++total_frames;
        camera.Close();
    }

    std::printf("bench_camera passed: rounds=%d frames=%d\n", rounds, total_frames);
    return 0;
}
