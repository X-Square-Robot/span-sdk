// 真机流程：打开 UVC 相机、保存 JPEG、校验文件头、关闭和重开。
// 未设置 SPAN_SDK_TEST_CAMERA 时由 CTest 标记为 SKIP。
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#include <span_sdk/camera.h>

namespace {

constexpr int kSkipReturnCode = 77;

bool Check(bool condition, const char* message)
{
    if (condition) return true;
    std::fprintf(stderr, "check failed: %s\n", message);
    return false;
}

bool IsJpeg(const std::filesystem::path& path)
{
    std::ifstream input(path, std::ios::binary);
    input.seekg(0, std::ios::end);
    const std::streamoff size = input.tellg();
    if (size < 4) return false;

    std::array<unsigned char, 3> start{};
    std::array<unsigned char, 2> end{};
    input.seekg(0);
    input.read(reinterpret_cast<char*>(start.data()),
               static_cast<std::streamsize>(start.size()));
    input.seekg(-2, std::ios::end);
    input.read(reinterpret_cast<char*>(end.data()),
               static_cast<std::streamsize>(end.size()));
    return input && start[0] == 0xFF && start[1] == 0xD8 && start[2] == 0xFF &&
           end[0] == 0xFF && end[1] == 0xD9;
}

}  // namespace

int main()
{
    const char* device = std::getenv("SPAN_SDK_TEST_CAMERA");
    if (device == nullptr || device[0] == '\0')
    {
        std::printf("SKIP: set SPAN_SDK_TEST_CAMERA to a platform camera ID\n");
        return kSkipReturnCode;
    }

    xr::CameraParam config;
    config.device = device;
    config.width = 640;
    config.height = 480;
    config.fps = 30;
    config.buffer_count_for_linux = 4;
    config.log_dir = "/tmp/span_sdk_camera_flow_test";

    xr::Camera camera(config);
    if (!Check(camera.Open().is_success, "open camera")) return 1;
    if (!Check(camera.Open().error == xr::SDKError::INVALID_ARGUMENT,
               "second open must return INVALID_ARGUMENT")) return 1;

    xr::JpegFrameView frame_view;
    xr::SDKResult<void> frame_result = xr::SDKResult<void>::Err(xr::SDKError::CAMERA_TIMEOUT);
    for (int attempt = 0; attempt < 3 && frame_result.error == xr::SDKError::CAMERA_TIMEOUT; ++attempt)
    {
        frame_result = camera.TakeFrame(frame_view, std::chrono::milliseconds(2000));
    }
    if (!Check(frame_result.is_success, "take frame")) return 1;
    if (!Check(!frame_view.Empty() && frame_view.size > 1024,
               "frame view must contain image data")) return 1;
    if (!Check(frame_view.data[0] == 0xFF && frame_view.data[1] == 0xD8 &&
                   frame_view.data[frame_view.size - 2] == 0xFF &&
                   frame_view.data[frame_view.size - 1] == 0xD9,
               "frame view must contain a JPEG byte stream")) return 1;
    const std::size_t owned_size = frame_view.size;
    const xr::JpegFrame owned_frame(frame_view);

    const std::filesystem::path root = "/tmp/span_sdk_camera_flow_test";
    const std::filesystem::path photo_path = root / "nested" / "photo.jpeg";
    std::error_code error;
    std::filesystem::remove_all(root, error);

    xr::SDKResult<void> result = xr::SDKResult<void>::Err(xr::SDKError::CAMERA_TIMEOUT);
    for (int attempt = 0; attempt < 3 && result.error == xr::SDKError::CAMERA_TIMEOUT; ++attempt)
    {
        result = camera.TakePhoto(photo_path.string(), std::chrono::milliseconds(2000));
    }
    if (!Check(result.is_success, "take photo")) return 1;
    if (!Check(owned_frame.bytes.size() == owned_size,
               "owned frame must survive the next frame acquisition")) return 1;
    if (!Check(owned_frame.bytes.front() == 0xFF && owned_frame.bytes.back() == 0xD9,
               "owned frame must retain JPEG markers")) return 1;
    if (!Check(std::filesystem::exists(photo_path), "JPEG file must exist")) return 1;
    if (!Check(std::filesystem::file_size(photo_path, error) > 1024,
               "JPEG file must contain image data")) return 1;
    if (!Check(IsJpeg(photo_path), "saved file must have a JPEG header")) return 1;
#if defined(__APPLE__)
    const std::filesystem::path unwritable_path = "/dev/null/photo.jpg";
#else
    const std::filesystem::path unwritable_path =
        "/proc/span_sdk_camera_flow_test/photo.jpg";
#endif
    if (!Check(camera.TakePhoto(unwritable_path.string(),
                              std::chrono::milliseconds(2000)).error ==
                   xr::SDKError::CAMERA_IO_ERROR,
               "unwritable photo path must return CAMERA_IO_ERROR")) return 1;

    const std::filesystem::path directory_target = root / "photo-target.jpg";
    std::filesystem::create_directories(directory_target, error);
    if (!Check(camera.TakePhoto(directory_target.string(), std::chrono::milliseconds(2000)).error ==
                   xr::SDKError::CAMERA_IO_ERROR,
               "writing to a directory must return CAMERA_IO_ERROR"))
        return 1;
    if (!Check(std::filesystem::is_directory(directory_target), "failed write must preserve the target directory"))
        return 1;

    if (!Check(camera.TakePhoto("", std::chrono::milliseconds(100)).error ==
                   xr::SDKError::INVALID_ARGUMENT,
               "empty path must be rejected")) return 1;
    if (!Check(camera.TakePhoto((root / "invalid.jpg").string(),
                              std::chrono::milliseconds(-1)).error ==
                   xr::SDKError::INVALID_ARGUMENT,
               "negative timeout must be rejected")) return 1;
    if (!Check(camera.Close().is_success, "close camera")) return 1;
    if (!Check(camera.TakePhoto((root / "closed.jpg").string()).error == xr::SDKError::NOT_STARTED,
               "TakePhoto after Close must return NOT_STARTED")) return 1;

    std::printf("camera_flow_test passed: device=%s photo=%s bytes=%llu\n",
                device, photo_path.c_str(),
                static_cast<unsigned long long>(std::filesystem::file_size(photo_path)));
    std::filesystem::remove_all(root, error);
    return 0;
}
