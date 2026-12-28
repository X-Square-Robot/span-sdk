// 多相机并发开流与周期拍照稳定性测试程序（支持 1~3 路设备）。
// 用法：bench_multi_camera <device1> [device2] [device3]
// 打开所有传入设备后，每轮依次调用 TakePhoto() 拍照并按固定间隔重复固定轮数。
// 任意相机打开或拍照失败时返回非零，用于多路 USB 相机并发验证。
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <span_sdk/camera.h>

namespace {

// 测试轮数、拍照周期（ms）与每路循环覆盖上限直接内置于代码，
// 约等同 double_arm 的 5s 验证流程。
constexpr int kRounds = 10;
constexpr int kIntervalMs = 500;
constexpr int kMaxCameraPhotos = 50;

}  // namespace

/**
 * @brief 多相机并发拍照测试入口。
 * @param argc 命令行参数个数（2~4 个，对应 1~3 路相机）。
 * @param argv 命令行参数列表：DEVICE1 [DEVICE2] [DEVICE3]。
 * @return 所有相机开流且全部轮次拍照成功返回 0，否则返回 1。
 */
int main(int argc, char** argv)
{
    // 按参数数量直接判断配置了 1~3 路相机，无需额外命令行选项解析。
    if (argc < 2 || argc > 4)
    {
        std::fprintf(stderr, "usage: %s DEVICE1 [DEVICE2] [DEVICE3]\n", argv[0]);
        return 1;
    }

    xr::CameraParam config;
    config.width = 640;
    config.height = 480;
    config.fps = 30;
    config.log_dir = "log";

    std::vector<std::unique_ptr<xr::Camera>> cameras;
    for (int i = 1; i < argc; ++i)
    {
        config.device = argv[i];
        auto camera = std::make_unique<xr::Camera>(config);
        const xr::SDKResult<void> open_result = camera->Open();
        if (!open_result.is_success)
        {
            std::fprintf(stderr, "camera%d (%s) open failed: %s\n", i, argv[i], xr::ErrorInfo(open_result));
            return 1;
        }
        std::printf("camera%d opened: %s\n", i, argv[i]);
        cameras.push_back(std::move(camera));
    }

    // 单次拍照超时与周期参数与 double_arm 保持一致。
    constexpr auto kPhotoTimeout = std::chrono::seconds(1);
    int total_photos = 0;
    int failed_photos = 0;
    for (int round = 1; round <= kRounds; ++round)
    {
        const int photo_index = (round - 1) % kMaxCameraPhotos + 1;
        for (std::size_t idx = 0; idx < cameras.size(); ++idx)
        {
            const std::string save_path = "log/camera" + std::to_string(idx + 1) + "_" + std::to_string(photo_index) + ".jpg";
            const xr::SDKResult<void> photo_result = cameras[idx]->TakePhoto(save_path, kPhotoTimeout);
            if (!photo_result.is_success)
            {
                std::fprintf(stderr, "round %d/%d camera%zu failed: %s\n", round, kRounds, idx + 1,
                             xr::ErrorInfo(photo_result));
                ++failed_photos;
                continue;
            }
            ++total_photos;
        }
        std::printf("round %d/%d done\n", round, kRounds);
        if (round < kRounds) std::this_thread::sleep_for(std::chrono::milliseconds(kIntervalMs));
    }
    
    if (failed_photos > 0)
    {
        std::fprintf(stderr, "bench_multi_camera failed: cameras=%zu rounds=%d ok=%d failed=%d\n", cameras.size(),
                     kRounds, total_photos, failed_photos);
        return 1;
    }

    std::printf("bench_multi_camera passed: cameras=%zu rounds=%d photos=%d\n", cameras.size(), kRounds, total_photos);
    return 0;
}
