// 不依赖相机硬件的 API 测试：生命周期、错误码和无效设备节点。
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include <span_sdk/camera.h>
#include <unistd.h>  // macOS 在此声明 mkdtemp，Linux 通过上面的 <cstdlib> 引入。

#include "jpeg_writer.h"
#if defined(__linux__)
#include "v4l2_frame.h"
#endif

namespace {

bool Check(bool condition, const char* message)
{
    if (condition) return true;
    std::fprintf(stderr, "check failed: %s\n", message);
    return false;
}

bool IsOk(const xr::SDKResult<void>& result)
{
    return result.is_success && !result.error.has_value();
}

bool IsErr(const xr::SDKResult<void>& result, xr::SDKError expected)
{
    return !result.is_success && result.error == expected;
}

// 写入测试用 YAML 文本，创建失败时返回 false。
bool WriteTextFile(const std::filesystem::path& path, const std::string& text)
{
    std::ofstream output(path);
    if (!output) return false;
    output << text;
    return static_cast<bool>(output);
}

// 比较 CameraParam 的公开标量字段，验证 YAML 加载结果和失败时不修改原配置。
bool SameCameraConfig(const xr::CameraParam& current, const xr::CameraParam& expected)
{
    return current.device == expected.device && current.width == expected.width &&
           current.height == expected.height && current.fps == expected.fps &&
           current.buffer_count_for_linux == expected.buffer_count_for_linux &&
           current.log_dir == expected.log_dir && current.enable_warmup == expected.enable_warmup &&
           current.warmup_timeout_ms == expected.warmup_timeout_ms;
}

/**
 * @brief 在用例独占的目录中验证 JPEG 的创建、重复覆盖和异常路径处理。
 * @param root 用例临时目录，调用方在测试后统一清理。
 * @return 内容或返回码不符合预期时返回 false。
 */
bool CheckJpegWriter(const std::filesystem::path& root)
{
    const auto photo = root / "nested" / "photo.jpg";
    const std::array<std::uint8_t, 6> bytes{0xFF, 0xD8, 0x00, 0x01, 0xFF, 0xD9};
    const xr::JpegFrameView frame{bytes.data(), bytes.size()};
    if (!Check(IsOk(xr::SaveJpeg(photo.string(), frame)), "create nested JPEG")) return false;

    // 在同一目录创建参照文件，不改动进程 umask，验证保存逻辑沿用默认文件权限。
    const auto reference = photo.parent_path() / "reference";
    if (!Check(WriteTextFile(reference, "test") &&
                   std::filesystem::status(reference).permissions() == std::filesystem::status(photo).permissions(),
               "JPEG must use the default file permissions"))
        return false;

    // 先打开旧文件再覆盖，验证同一文件被截短、写入新内容，且没有旧数据残留。
    std::ifstream input(photo, std::ios::binary);
    const std::array<std::uint8_t, 4> shorter{0xFF, 0xD8, 0xFF, 0xD9};
    if (!Check(IsOk(xr::SaveJpeg(photo.string(), {shorter.data(), shorter.size()})), "overwrite JPEG")) return false;
    std::array<std::uint8_t, 4> actual{};
    input.read(reinterpret_cast<char*>(actual.data()), actual.size());
    if (!Check(input && actual == shorter && input.peek() == EOF, "overwrite must truncate the same file"))
        return false;

    // 路径或帧无效时，已有照片必须保持完整。
    if (!Check(IsErr(xr::SaveJpeg(photo.string() + std::string(1, '\0') + "suffix", frame),
                     xr::SDKError::INVALID_ARGUMENT),
               "reject embedded NUL"))
        return false;
    if (!Check(IsErr(xr::SaveJpeg(photo.string(), {bytes.data(), 3}), xr::SDKError::CAMERA_IO_ERROR),
               "reject incomplete JPEG"))
        return false;
    const auto link = root / "link.jpg";
    std::filesystem::create_symlink(photo, link);
    if (!Check(IsErr(xr::SaveJpeg(link.string(), frame), xr::SDKError::CAMERA_IO_ERROR), "reject symbolic link"))
        return false;
    const auto alias = root / "alias.jpg";
    std::filesystem::create_hard_link(photo, alias);
    if (!Check(IsErr(xr::SaveJpeg(alias.string(), frame), xr::SDKError::CAMERA_IO_ERROR), "reject multiple hard links"))
        return false;
    return Check(std::filesystem::file_size(photo) == shorter.size(), "rejected saves must preserve the photo");
}

}  // namespace

int main()
{
    // 每次运行分配独立目录，避免并行测试互相覆盖。
    auto root = (std::filesystem::temp_directory_path() / "span-sdk-jpeg-XXXXXX").string();
    if (!Check(::mkdtemp(root.data()) != nullptr, "create JPEG test directory")) return 1;
    const bool saved = CheckJpegWriter(root);
    std::filesystem::remove_all(root);
    if (!saved) return 1;

    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::CAMERA_NOT_FOUND), "CAMERA_NOT_FOUND") == 0,
               "CAMERA_NOT_FOUND must have a stable result name")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::CAMERA_TIMEOUT), "CAMERA_TIMEOUT") == 0,
               "CAMERA_TIMEOUT must have a stable result name")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::CAMERA_UNSUPPORTED),
                           "CAMERA_UNSUPPORTED") == 0,
               "CAMERA_UNSUPPORTED must have a stable result name")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::CAMERA_IO_ERROR), "CAMERA_IO_ERROR") == 0,
               "CAMERA_IO_ERROR must have a stable result name")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::CAMERA_BUSY), "CAMERA_BUSY") == 0,
               "CAMERA_BUSY must have a stable result name")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::CAMERA_PERMISSION_DENIED),
                           "CAMERA_PERMISSION_DENIED") == 0,
               "CAMERA_PERMISSION_DENIED must have a stable result name")) return 1;

    std::array<std::uint8_t, 4> jpeg_bytes{0xFF, 0xD8, 0xFF, 0xD9};
    const xr::JpegFrameView frame_view{jpeg_bytes.data(), jpeg_bytes.size()};
    xr::JpegFrame owned_frame(frame_view);
    jpeg_bytes[0] = 0;
    if (!Check(owned_frame.bytes.size() == frame_view.size,
               "JpegFrame must own a copy of the view")) return 1;
    if (!Check(owned_frame.bytes[0] == 0xFF && owned_frame.bytes[3] == 0xD9,
               "JpegFrame copy must not be affected by the source view")) return 1;
    if (!Check(owned_frame.View().size == owned_frame.bytes.size(),
               "JpegFrame::View must reference owned bytes")) return 1;

    xr::CameraParam config;
    if (!Check(config.device.empty(),
               "default camera device must use platform default")) return 1;
    if (!Check(config.enable_warmup && config.warmup_timeout_ms == 2000,
               "default camera warmup must be enabled with a 2000ms timeout")) return 1;
    config.log_dir = "/tmp/span_sdk_camera_api_test";

    // 默认 SDK YAML 的 camera 映射必须覆盖全部可加载字段，且不覆盖 device。
    xr::CameraParam default_yaml_config;
    default_yaml_config.device = "/dev/keep";
    if (!Check(IsOk(default_yaml_config.LoadFromYaml(SPAN_SDK_DEFAULT_CONFIG)),
               "CameraParam::LoadFromYaml must load the default sdk_config.yaml")) return 1;
    xr::CameraParam expected_default;
    expected_default.device = "/dev/keep";
    if (!Check(SameCameraConfig(default_yaml_config, expected_default),
               "default sdk_config.yaml camera mapping must match CameraParam defaults")) return 1;

    const std::filesystem::path yaml_dir = "/tmp/span_sdk_camera_api_test_yaml";
    std::error_code yaml_error;
    std::filesystem::create_directories(yaml_dir, yaml_error);
    if (!Check(!yaml_error, "create camera YAML test directory")) return 1;

    // 增量 YAML 只覆盖 camera 中显式出现的键，device 保持不变。
    const std::filesystem::path incremental_yaml = yaml_dir / "camera_incremental.yaml";
    if (!Check(WriteTextFile(incremental_yaml,
                             "schema_version: 1\n"
                             "camera:\n"
                             "  width: 320\n"
                             "  height: 240\n"
                             "  fps: 60\n"
                             "  buffer_count_for_linux: 6\n"
                             "  log_dir: camera_yaml_log\n"
                             "  enable_warmup: false\n"
                             "  warmup_timeout_ms: 0\n"),
               "write incremental camera YAML")) return 1;
    xr::CameraParam incremental = config;
    incremental.device = "/dev/keep";
    if (!Check(IsOk(incremental.LoadFromYaml(incremental_yaml.string())),
               "CameraParam::LoadFromYaml must load incremental camera fields")) return 1;
    xr::CameraParam expected_incremental;
    expected_incremental.device = "/dev/keep";
    expected_incremental.width = 320;
    expected_incremental.height = 240;
    expected_incremental.fps = 60;
    expected_incremental.buffer_count_for_linux = 6;
    expected_incremental.log_dir = "camera_yaml_log";
    expected_incremental.enable_warmup = false;
    expected_incremental.warmup_timeout_ms = 0;
    if (!Check(SameCameraConfig(incremental, expected_incremental),
               "incremental camera YAML must change only explicitly present fields")) return 1;

    // 空 camera 映射是无操作的成功加载。
    const std::filesystem::path empty_yaml = yaml_dir / "camera_empty.yaml";
    if (!Check(WriteTextFile(empty_yaml, "schema_version: 1\ncamera: {}\n"), "write empty camera YAML")) return 1;
    const xr::CameraParam before_empty = incremental;
    if (!Check(IsOk(incremental.LoadFromYaml(empty_yaml.string())) &&
                   SameCameraConfig(incremental, before_empty),
               "empty camera mapping must succeed without changing CameraParam")) return 1;

    // 与 Config 共用的 SDK YAML 根可同时包含 sdk 和 camera 映射。
    const std::filesystem::path shared_yaml = yaml_dir / "shared.yaml";
    if (!Check(WriteTextFile(shared_yaml,
                             "schema_version: 1\n"
                             "sdk:\n"
                             "  log_dir: ignored_by_camera\n"
                             "camera:\n"
                             "  width: 800\n"),
               "write shared SDK/camera YAML")) return 1;
    xr::CameraParam shared = config;
    shared.device = "/dev/keep";
    if (!Check(IsOk(shared.LoadFromYaml(shared_yaml.string())) && shared.width == 800 &&
                   shared.height == config.height && shared.device == "/dev/keep",
               "camera loader must accept a shared SDK YAML root and ignore sdk mapping")) return 1;

    // 所有非法输入都必须返回约定错误，并保持 CameraParam 全部公开字段不变。
    const std::vector<std::pair<std::string, std::string>> invalid_camera_yaml_cases = {
        {"malformed YAML", "schema_version: [\n"},
        {"non-map root", "- schema_version: 1\n"},
        {"missing schema_version", "camera: {}\n"},
        {"invalid schema_version type", "schema_version: one\ncamera: {}\n"},
        {"quoted schema_version", "schema_version: \"1\"\ncamera: {}\n"},
        {"unsupported schema_version", "schema_version: 2\ncamera: {}\n"},
        {"missing camera mapping", "schema_version: 1\n"},
        {"unknown top-level key", "schema_version: 1\ncamera: {}\nextra: 1\n"},
        {"unknown camera key", "schema_version: 1\ncamera:\n  extra: 1\n"},
        {"duplicate top-level key", "schema_version: 1\nschema_version: 1\ncamera: {}\n"},
        {"duplicate camera key", "schema_version: 1\ncamera:\n  width: 320\n  width: 640\n"},
        {"null camera mapping", "schema_version: 1\ncamera: null\n"},
        {"null camera field", "schema_version: 1\ncamera:\n  width: null\n"},
        {"invalid bool type", "schema_version: 1\ncamera:\n  enable_warmup: []\n"},
        {"quoted bool", "schema_version: 1\ncamera:\n  enable_warmup: \"true\"\n"},
        {"quoted integer", "schema_version: 1\ncamera:\n  width: \"640\"\n"},
        {"negative integer", "schema_version: 1\ncamera:\n  width: -1\n"},
        {"zero width", "schema_version: 1\ncamera:\n  width: 0\n"},
        {"width over limit", "schema_version: 1\ncamera:\n  width: 8193\n"},
        {"fps over limit", "schema_version: 1\ncamera:\n  fps: 241\n"},
        {"buffers under limit", "schema_version: 1\ncamera:\n  buffer_count_for_linux: 1\n"},
        {"buffers over limit", "schema_version: 1\ncamera:\n  buffer_count_for_linux: 9\n"},
        {"zero warmup timeout while enabled", "schema_version: 1\ncamera:\n  enable_warmup: true\n  warmup_timeout_ms: 0\n"},
        {"invalid string type", "schema_version: 1\ncamera:\n  log_dir: [first]\n"},
        {"implicit numeric string", "schema_version: 1\ncamera:\n  log_dir: 123\n"},
    };
    for (std::size_t index = 0; index < invalid_camera_yaml_cases.size(); ++index)
    {
        const std::string& text = invalid_camera_yaml_cases[index].second;
        const std::filesystem::path invalid_path = yaml_dir / ("invalid_" + std::to_string(index) + ".yaml");
        if (!Check(WriteTextFile(invalid_path, text), "write invalid camera YAML")) return 1;
        xr::CameraParam candidate = config;
        candidate.device = "/dev/keep";
        candidate.width = 321;
        candidate.height = 241;
        candidate.fps = 31;
        candidate.buffer_count_for_linux = 3;
        candidate.log_dir = "keep_log";
        candidate.enable_warmup = true;
        candidate.warmup_timeout_ms = 1234;
        const xr::CameraParam before_invalid = candidate;
        if (!Check(IsErr(candidate.LoadFromYaml(invalid_path.string()), xr::SDKError::INVALID_CONFIG) &&
                       SameCameraConfig(candidate, before_invalid),
                   "invalid camera YAML must return INVALID_CONFIG and leave CameraParam unchanged"))
            return 1;
    }

    xr::CameraParam path_error_candidate = config;
    if (!Check(IsErr(path_error_candidate.LoadFromYaml(""), xr::SDKError::INVALID_ARGUMENT),
               "empty camera YAML path must return INVALID_ARGUMENT")) return 1;
    if (!Check(IsErr(path_error_candidate.LoadFromYaml((yaml_dir / "missing.yaml").string()),
                     xr::SDKError::INVALID_CONFIG) &&
                   SameCameraConfig(path_error_candidate, config),
               "missing camera YAML must return INVALID_CONFIG and leave CameraParam unchanged")) return 1;

    xr::Camera camera(config);

    const std::filesystem::path photo_path = "/tmp/span_sdk_camera_api_test.jpg";
    std::error_code error;
    std::filesystem::remove(photo_path, error);

    xr::JpegFrameView view;
    if (!Check(IsErr(camera.TakeFrame(view), xr::SDKError::NOT_STARTED),
               "TakeFrame before Open must return NOT_STARTED")) return 1;
    if (!Check(view.Empty(), "failed TakeFrame must clear the view")) return 1;
    if (!Check(IsErr(camera.TakePhoto(photo_path.string()), xr::SDKError::NOT_STARTED),
               "TakePhoto before Open must return NOT_STARTED")) return 1;
    if (!Check(!std::filesystem::exists(photo_path),
               "failed TakePhoto must not create a file")) return 1;
    if (!Check(IsErr(camera.TakePhoto(""), xr::SDKError::INVALID_ARGUMENT),
               "empty save path must return INVALID_ARGUMENT")) return 1;
    if (!Check(IsErr(camera.TakePhoto(photo_path.string(), std::chrono::milliseconds(-1)),
                     xr::SDKError::INVALID_ARGUMENT),
               "negative timeout must return INVALID_ARGUMENT")) return 1;
    if (!Check(IsOk(camera.Close()),
               "Close before Open must be idempotent")) return 1;

    xr::CameraParam invalid_config;
    invalid_config.width = 0;
    invalid_config.log_dir = config.log_dir;
    xr::Camera invalid_camera(invalid_config);
    if (!Check(IsErr(invalid_camera.Open(), xr::SDKError::INVALID_CONFIG),
               "invalid camera size must be rejected")) return 1;

#if defined(__linux__)
    // 用带尾部填充的帧模拟驱动上报值，验证映射边界、坏帧和正常 JPEG 的不同返回值。
    const std::array<std::uint8_t, 6> mapped{0xFF, 0xD8, 0xFF, 0xD9, 0, 0};
    const auto oversize = xr::ParseV4l2Frame(mapped.data(), mapped.size(), mapped.size() + 1, false);
    if (!Check(oversize.error == xr::SDKError::CAMERA_IO_ERROR && !oversize.data,
               "V4L2 must reject bytesused larger than the mapping"))
        return 1;
    const auto exact = xr::ParseV4l2Frame(mapped.data(), mapped.size(), mapped.size(), false);
    if (!Check(exact.is_success && exact.data && exact.data->data == mapped.data() && exact.data->size == 4,
               "V4L2 must allow a full mapping and trim JPEG padding"))
        return 1;
    if (!Check(xr::ParseV4l2Frame(mapped.data(), mapped.size(), 3, false).error == xr::SDKError::CAMERA_TIMEOUT &&
                   xr::ParseV4l2Frame(mapped.data(), mapped.size(), 4, true).error == xr::SDKError::CAMERA_TIMEOUT,
               "V4L2 must discard truncated and driver-flagged frames"))
        return 1;

    // V4L2 可直接检测不存在的节点，无须实际相机或授权。
    xr::CameraParam missing_config;
    missing_config.device = "/dev/video_not_exists";
    missing_config.log_dir = config.log_dir;
    xr::Camera missing_device(missing_config);
    if (!Check(IsErr(missing_device.Open(), xr::SDKError::CAMERA_NOT_FOUND),
               "missing camera node must return CAMERA_NOT_FOUND")) return 1;
    if (!Check(IsOk(missing_device.Close()),
               "failed Open must leave camera closed")) return 1;

    xr::CameraParam non_capture_config;
    non_capture_config.device = "/dev/null";
    non_capture_config.log_dir = config.log_dir;
    xr::Camera non_capture(non_capture_config);
    if (!Check(IsErr(non_capture.Open(), xr::SDKError::CAMERA_UNSUPPORTED),
               "non V4L2 node must return CAMERA_UNSUPPORTED")) return 1;
    if (!Check(IsErr(non_capture.TakePhoto(photo_path.string()), xr::SDKError::NOT_STARTED),
               "failed Open must not expose a usable camera")) return 1;

    // 开启预热但超时为 0 应在打开设备前被配置校验拒绝；关闭预热时超时字段不再参与检查。
    xr::CameraParam invalid_warmup_config;
    invalid_warmup_config.device = "/dev/video_not_exists";
    invalid_warmup_config.warmup_timeout_ms = 0;
    invalid_warmup_config.log_dir = config.log_dir;
    xr::Camera invalid_warmup(invalid_warmup_config);
    if (!Check(IsErr(invalid_warmup.Open(), xr::SDKError::INVALID_CONFIG),
               "zero warmup timeout with warmup enabled must be rejected")) return 1;

    xr::CameraParam disabled_warmup_config;
    disabled_warmup_config.device = "/dev/video_not_exists";
    disabled_warmup_config.enable_warmup = false;
    disabled_warmup_config.warmup_timeout_ms = 0;
    disabled_warmup_config.log_dir = config.log_dir;
    xr::Camera disabled_warmup(disabled_warmup_config);
    if (!Check(IsErr(disabled_warmup.Open(), xr::SDKError::CAMERA_NOT_FOUND),
               "warmup timeout must be ignored when warmup is disabled")) return 1;
#endif

    std::printf("camera_api_test passed\n");
    return 0;
}
