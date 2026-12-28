/**
 * @file camera_macos.mm
 * @brief macOS Camera 公共实现和 AVFoundation 私有采集实现。
 *
 * 视频帧在 AVFoundation 串行队列中写入 Camera 内部的最新帧缓存，
 * 公共 take_frame() 通过条件变量等待新帧并转换成 JPEG；take_photo() 复用该
 * JPEG 帧并通过公共 save_jpeg() 原子写入文件。
 */

#import <AVFoundation/AVFoundation.h>
#import <CoreGraphics/CoreGraphics.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>
#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>

#include "camera_backend.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "jpeg_writer.h"
#include "logger/logging.h"
#include "sdk_log.h"

@class XRCameraVideoDelegate;

namespace xr {

namespace {

constexpr std::uint32_t kMaxFps = 240;
constexpr std::uint32_t kMaxDimension = 8192;
constexpr auto kPermissionTimeout = std::chrono::seconds(60);

// 将 NSString 转为 UTF-8 字符串；空值返回空字符串。
std::string ToString(NSString* value)
{
    if (value == nil) return {};
    const char* utf8 = [value UTF8String];
    return utf8 == nullptr ? std::string{} : std::string(utf8);
}

// 日志统一使用非空设备标识，避免默认外接相机在日志前缀中留空。
std::string DeviceLabel(const std::string& device)
{
    return device.empty() ? "<default external>" : device;
}

// 将 bool 转为统一日志文本。
const char* BoolText(bool value) { return value ? "true" : "false"; }

// 汇总设备占用、挂起状态文本；可选附带连接状态，消除 Open/TakeFrame 重复拼接。
std::string DescribeDeviceFlags(AVCaptureDevice* device, bool include_connected = false)
{
    if (device == nil) return "connected=false, in_use_by_another_app=false, suspended=false";
    std::string text;
    if (include_connected)
    {
        text = std::string("connected=") + BoolText(device.isConnected) + ", ";
    }
    text += std::string("in_use_by_another_app=") + BoolText(device.isInUseByAnotherApplication) +
            ", suspended=" + BoolText(device.isSuspended);
    return text;
}

// 读取 AVCaptureDeviceFormat 的视频宽高；格式描述无效时保持输出不变。
bool ReadFormatDimensions(AVCaptureDeviceFormat* format, std::uint32_t& width, std::uint32_t& height)
{
    if (format == nil || format.formatDescription == nullptr) return false;
    const CMVideoDimensions dims = CMVideoFormatDescriptionGetDimensions(format.formatDescription);
    if (dims.width <= 0 || dims.height <= 0) return false;
    width = static_cast<std::uint32_t>(dims.width);
    height = static_cast<std::uint32_t>(dims.height);
    return true;
}

// 计算候选分辨率相对目标宽高的归一化误差，用于选择最接近档位。
double ResolutionScore(std::uint32_t width, std::uint32_t height, double target_width, double target_height)
{
    const double width_error = (static_cast<double>(width) - target_width) / target_width;
    const double height_error = (static_cast<double>(height) - target_height) / target_height;
    return width_error * width_error + height_error * height_error;
}

// 将 CoreMedia FourCharCode 转为可读 4 字符编码（大端序）。
std::string FourCcText(FourCharCode code)
{
    std::string text(4, '?');
    for (std::size_t index = 0; index < text.size(); ++index)
    {
        const auto value = static_cast<unsigned char>((code >> ((3U - index) * 8U)) & 0xFFU);
        if (value >= 0x20U && value <= 0x7EU) text[index] = static_cast<char>(value);
    }
    return text;
}

// 格式化 AVCaptureDeviceFormat 的编解码器、分辨率与支持帧率范围，
// 便于启动和告警日志排障。
std::string DescribeDeviceFormat(AVCaptureDeviceFormat* format)
{
    if (format == nil) return "<nil>";
    @autoreleasepool
    {
        CMFormatDescriptionRef desc = format.formatDescription;
        std::string text = desc != nullptr ? FourCcText(CMFormatDescriptionGetMediaSubType(desc)) : "????";
        if (desc != nullptr)
        {
            const CMVideoDimensions dims = CMVideoFormatDescriptionGetDimensions(desc);
            text += " " + std::to_string(dims.width) + "x" + std::to_string(dims.height);
        }
        NSArray<AVFrameRateRange*>* ranges = format.videoSupportedFrameRateRanges;
        if (ranges != nil && [ranges count] > 0)
        {
            text += " fps=[";
            bool first = true;
            for (AVFrameRateRange* range in ranges)
            {
                if (!first) text += ", ";
                first = false;
                char buf[64];
                if (std::fabs(range.minFrameRate - range.maxFrameRate) < 1e-3)
                {
                    std::snprintf(buf, sizeof(buf), "%.2f", range.maxFrameRate);
                }
                else
                {
                    std::snprintf(buf, sizeof(buf), "%.2f-%.2f", range.minFrameRate, range.maxFrameRate);
                }
                text += buf;
            }
            text += "]";
        }
        return text;
    }
}

// 读取设备当前生效的帧率文本（基于 activeVideoMinFrameDuration），用于启动日志核对。
std::string DescribeActiveFps(AVCaptureDevice* device)
{
    if (device == nil) return "unknown";
    const CMTime min_duration = device.activeVideoMinFrameDuration;
    if (!CMTIME_IS_NUMERIC(min_duration) || min_duration.value <= 0 || min_duration.timescale <= 0)
    {
        return "default";
    }
    const double seconds = CMTimeGetSeconds(min_duration);
    if (!(seconds > 0.0)) return "default";
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.2f", 1.0 / seconds);
    return buf;
}

// 格式编码优先级：原生 MJPG（dmb1/jpeg）最优先，其次为 macOS UVCAssistant 解码后的 420v/420f，
// 最后回退到未压缩 YUV。
int FormatCodecPriority(FourCharCode codec)
{
    if (codec == kCMVideoCodecType_JPEG_OpenDML) return 3;
    if (codec == kCMVideoCodecType_JPEG) return 2;
    if (codec == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange ||
        codec == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange)
    {
        return 1;
    }
    return 0;
}

// 枚举设备支持的全部视频格式与帧率，用于无可用格式或排障时输出完整信息。
std::string DescribeAvailableFormats(AVCaptureDevice* device)
{
    if (device == nil) return "<none>";
    @autoreleasepool
    {
        std::string summary;
        for (AVCaptureDeviceFormat* format in device.formats)
        {
            if (!summary.empty()) summary += "; ";
            summary += DescribeDeviceFormat(format);
        }
        return summary.empty() ? "<none>" : summary;
    }
}

// 在给定格式中查找覆盖目标帧率的帧率区间（允许 0.05fps 容差兼容 29.97/30.00003）。
AVFrameRateRange* FindMatchingFrameRateRange(AVCaptureDeviceFormat* format, std::uint32_t fps)
{
    if (format == nil || fps == 0) return nil;
    const double target_fps = static_cast<double>(fps);
    for (AVFrameRateRange* range in format.videoSupportedFrameRateRanges)
    {
        if (range.minFrameRate - 0.05 <= target_fps && target_fps <= range.maxFrameRate + 0.05)
        {
            return range;
        }
    }
    return nil;
}

// 格式化 NSError 的域、错误码、描述和底层错误链，便于定位 AVFoundation/CMIO 异常原因。
std::string FormatNsError(NSError* error)
{
    if (error == nil) return "unknown NSError";
    @autoreleasepool
    {
        std::string result = "domain=" + ToString(error.domain) +
                             ", code=" + std::to_string(static_cast<long long>(error.code));
        const std::string description = ToString([error localizedDescription]);
        if (!description.empty()) result += ", message=" + description;
        const std::string reason = ToString([error localizedFailureReason]);
        if (!reason.empty()) result += ", reason=" + reason;
        id underlying = error.userInfo[NSUnderlyingErrorKey];
        if ([underlying isKindOfClass:[NSError class]])
        {
            NSError* underlying_error = underlying;
            result += ", underlying_domain=" + ToString(underlying_error.domain) +
                      ", underlying_code=" + std::to_string(static_cast<long long>(underlying_error.code));
            const std::string underlying_desc = ToString([underlying_error localizedDescription]);
            if (!underlying_desc.empty()) result += ", underlying_message=" + underlying_desc;
        }
        return result;
    }
}

// 从 CoreMedia dropped sample buffer 附件中提取丢帧原因与补充说明。
std::string ExtractDroppedFrameReason(CMSampleBufferRef sample_buffer)
{
    if (sample_buffer == nullptr) return {};
    @autoreleasepool
    {
        std::string result;
        if (@available(macOS 10.9, *))
        {
            CFTypeRef raw_reason =
                CMGetAttachment(sample_buffer, kCMSampleBufferAttachmentKey_DroppedFrameReason, nullptr);
            if (raw_reason != nullptr && CFGetTypeID(raw_reason) == CFStringGetTypeID())
            {
                result = ToString((__bridge NSString*)static_cast<CFStringRef>(raw_reason));
            }
        }
        if (@available(macOS 10.10, *))
        {
            CFTypeRef raw_info =
                CMGetAttachment(sample_buffer, kCMSampleBufferAttachmentKey_DroppedFrameReasonInfo, nullptr);
            if (raw_info != nullptr && CFGetTypeID(raw_info) == CFStringGetTypeID())
            {
                const std::string info = ToString((__bridge NSString*)static_cast<CFStringRef>(raw_info));
                if (!info.empty()) result += result.empty() ? info : (" (" + info + ")");
            }
        }
        return result;
    }
}

/**
 * @brief 判断设备是否为外接摄像头。
 * @param device AVFoundation 视频设备。
 * @return 外接设备返回 true；空指针或其他类型返回 false。
 */
bool IsExternalDevice(AVCaptureDevice* device)
{
    if (device == nil) return false;
    // macOS 14 使用 External 类型；旧系统公开类型名为 ExternalUnknown。
    if (@available(macOS 14.0, *))
    {
        return [device.deviceType isEqualToString:AVCaptureDeviceTypeExternal];
    }

#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
    return [device.deviceType isEqualToString:AVCaptureDeviceTypeExternalUnknown];
#pragma clang diagnostic pop
}

/**
 * @brief 发现当前系统可见的视频设备。
 * @return 内置、外接和 Continuity 等视频设备列表。
 */
NSArray<AVCaptureDevice*>* DiscoverVideoDevices()
{
    // 内置相机也进入发现结果，调用方仍可通过 uniqueID 显式选择。
    NSMutableArray<AVCaptureDeviceType>* device_types =
        [NSMutableArray arrayWithObject:AVCaptureDeviceTypeBuiltInWideAngleCamera];
    if (@available(macOS 14.0, *))
    {
        [device_types addObject:AVCaptureDeviceTypeContinuityCamera];
        [device_types addObject:AVCaptureDeviceTypeExternal];
        [device_types addObject:AVCaptureDeviceTypeDeskViewCamera];
    }
    else
    {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
        [device_types addObject:AVCaptureDeviceTypeExternalUnknown];
#pragma clang diagnostic pop
    }

    AVCaptureDeviceDiscoverySession* discovery =
        [AVCaptureDeviceDiscoverySession
            discoverySessionWithDeviceTypes:device_types
                                  mediaType:AVMediaTypeVideo
                                   position:AVCaptureDevicePositionUnspecified];
    return discovery.devices;
}

/**
 * @brief 按设备 ID 选择相机；空 ID 时选择第一台外接相机。
 * @param device_id AVFoundation uniqueID。
 * @return 选中的设备；找不到时返回 nil。
 */
AVCaptureDevice* SelectDevice(const std::string& device_id)
{
    if (!device_id.empty())
    {
        NSString* identifier = [NSString stringWithUTF8String:device_id.c_str()];
        return identifier == nil ? nil : [AVCaptureDevice deviceWithUniqueID:identifier];
    }

    for (AVCaptureDevice* device in DiscoverVideoDevices())
    {
        // 空设备 ID 表示外接相机，避免默认打开 Mac 内置相机。
        if (IsExternalDevice(device)) return device;
    }
    return nil;
}

/**
 * @brief 汇总当前系统可见的视频设备列表，用于设备未找到时输出诊断信息。
 * @return 可读设备列表字符串；没有可见设备时返回 `<none>`。
 */
std::string DescribeAvailableDevices()
{
    @autoreleasepool
    {
        NSArray<AVCaptureDevice*>* devices = DiscoverVideoDevices();
        if (devices == nil || [devices count] == 0) return "<none>";
        std::string summary;
        for (AVCaptureDevice* candidate in devices)
        {
            if (!summary.empty()) summary += ", ";
            summary += ToString(candidate.uniqueID);
            const std::string name = ToString(candidate.localizedName);
            if (!name.empty()) summary += " (" + name + ")";
            if (IsExternalDevice(candidate)) summary += " [external]";
        }
        return summary;
    }
}

/**
 * @brief 选择与目标宽高最接近且受会话支持的 session preset，避免默认 High 覆盖分辨率。
 * @param session 待配置的采集会话。
 * @param width 目标宽度。
 * @param height 目标高度。
 * @return 最接近的 preset；没有可用 preset 时返回 nil。
 */
AVCaptureSessionPreset ChooseSessionPreset(AVCaptureSession* session, std::uint32_t width, std::uint32_t height)
{
    struct PresetOption
    {
        int width;
        int height;
        __strong AVCaptureSessionPreset preset;
    };

    const PresetOption options[] = {
        {320, 240, AVCaptureSessionPreset320x240},
        {352, 288, AVCaptureSessionPreset352x288},
        {640, 480, AVCaptureSessionPreset640x480},
        {960, 540, AVCaptureSessionPreset960x540},
        {1280, 720, AVCaptureSessionPreset1280x720},
        {1920, 1080, AVCaptureSessionPreset1920x1080},
        {3840, 2160, AVCaptureSessionPreset3840x2160},
    };

    const double target_width = static_cast<double>(width);
    const double target_height = static_cast<double>(height);
    AVCaptureSessionPreset best_preset = nil;
    double best_score = std::numeric_limits<double>::infinity();
    for (const PresetOption& option : options)
    {
        if (![session canSetSessionPreset:option.preset]) continue;
        const double score = ResolutionScore(
            static_cast<std::uint32_t>(option.width), static_cast<std::uint32_t>(option.height),
            target_width, target_height);
        if (score < best_score)
        {
            best_score = score;
            best_preset = option.preset;
        }
    }
    return best_preset;
}

// 检查 startRunning 后设备格式或帧率是否被 AVFoundation 重置。
bool NeedsReapplyFormatOrFps(AVCaptureDevice* device, AVCaptureDeviceFormat* target_format, std::uint32_t fps)
{
    if (device == nil) return false;
    if (target_format != nil && device.activeFormat != target_format) return true;
    if (fps == 0 || device.activeFormat == nil) return false;
    AVFrameRateRange* matched_range = FindMatchingFrameRateRange(device.activeFormat, fps);
    if (matched_range == nil) return false;

    const CMTime min_duration = device.activeVideoMinFrameDuration;
    if (!CMTIME_IS_NUMERIC(min_duration) || min_duration.value <= 0 || min_duration.timescale <= 0) return true;
    const double actual_fps = 1.0 / CMTimeGetSeconds(min_duration);
    return std::fabs(actual_fps - static_cast<double>(fps)) > 1.0;
}

/**
 * @brief 从设备支持的视频格式中挑选最匹配的格式。
 * @param device 待配置的 AVFoundation 视频设备。
 * @param width 请求宽度。
 * @param height 请求高度。
 * @param fps 请求帧率。
 * @return 最匹配的视频格式；设备没有任何视频格式时返回 nil。
 * @note 优先匹配最接近的分辨率；同分辨率下优先选择支持目标 fps 的格式，
 *       再按原生 MJPG（dmb1/jpeg）> macOS UVC 硬件 MJPG 解码输出（420v/420f）> 未压缩 YUV 排序。
 */
AVCaptureDeviceFormat* ChooseVideoFormat(
    AVCaptureDevice* device, std::uint32_t width, std::uint32_t height, std::uint32_t fps)
{
    if (device == nil) return nil;
    const double target_width = static_cast<double>(width);
    const double target_height = static_cast<double>(height);
    AVCaptureDeviceFormat* best_format = nil;
    double best_score = std::numeric_limits<double>::infinity();
    bool best_supports_fps = false;
    int best_priority = -1;

    for (AVCaptureDeviceFormat* format in device.formats)
    {
        if (![format.mediaType isEqualToString:AVMediaTypeVideo]) continue;
        std::uint32_t format_width = 0;
        std::uint32_t format_height = 0;
        if (!ReadFormatDimensions(format, format_width, format_height)) continue;

        const double score = ResolutionScore(format_width, format_height, target_width, target_height);
        const bool supports_fps = FindMatchingFrameRateRange(format, fps) != nil;
        const int priority = FormatCodecPriority(CMFormatDescriptionGetMediaSubType(format.formatDescription));

        const bool better_score = score < best_score - 1e-9;
        const bool same_score = std::fabs(score - best_score) <= 1e-9;
        const bool better_tie =
            same_score &&
            ((supports_fps && !best_supports_fps) || (supports_fps == best_supports_fps && priority > best_priority));
        if (better_score || better_tie)
        {
            best_format = format;
            best_score = score;
            best_supports_fps = supports_fps;
            best_priority = priority;
        }
    }
    return best_format;
}

/**
 * @brief 将选中的设备格式和请求帧率写入 AVFoundation 设备。
 * @param device 已绑定到 session 的视频设备。
 * @param target_format 目标设备格式。
 * @param fps 请求帧率（帧/秒）。
 * @param device_label 日志前缀使用的设备标识。
 * @note 必须在同一配置锁内先设 activeFormat 再设帧率，避免切换格式重置帧率；
 *       若格式或帧率不被驱动接受，记录告警并保留当前默认设置，不中断 Open()。
 */
void ApplyVideoFormatAndFps(
    AVCaptureDevice* device, AVCaptureDeviceFormat* target_format, std::uint32_t fps, const std::string& device_label)
{
    if (device == nil || target_format == nil) return;

    NSError* lock_error = nil;
    if (![device lockForConfiguration:&lock_error])
    {
        XRLOG_WARNING(span_sdk) << device_label << ": could not lock device to configure format/fps, "
                                << FormatNsError(lock_error) << "; keeping device default format and frame rate";
        return;
    }

    @try
    {
        if (device.activeFormat != target_format)
        {
            device.activeFormat = target_format;
        }
        AVCaptureDeviceFormat* effective_format = device.activeFormat != nil ? device.activeFormat : target_format;
        if (fps > 0)
        {
            AVFrameRateRange* matched_range = FindMatchingFrameRateRange(effective_format, fps);
            if (matched_range == nil)
            {
                XRLOG_WARNING(span_sdk) << device_label << ": requested_fps=" << fps
                                        << " is not supported by active format ("
                                        << DescribeDeviceFormat(effective_format)
                                        << "); keeping device default frame rate";
            }
            else
            {
                CMTime duration = CMTimeMake(1, static_cast<int32_t>(fps));
                // 严格夹紧到驱动上报的 CMTime 上下界，
                // 防止纳秒舍入越界引发 NSInvalidArgumentException。
                if (CMTIME_IS_NUMERIC(matched_range.minFrameDuration) &&
                    CMTimeCompare(duration, matched_range.minFrameDuration) < 0)
                {
                    duration = matched_range.minFrameDuration;
                }
                if (CMTIME_IS_NUMERIC(matched_range.maxFrameDuration) &&
                    CMTimeCompare(duration, matched_range.maxFrameDuration) > 0)
                {
                    duration = matched_range.maxFrameDuration;
                }
                if (@available(macOS 15.0, *))
                {
                    if (device.isAutoVideoFrameRateEnabled) device.autoVideoFrameRateEnabled = NO;
                }
                device.activeVideoMinFrameDuration = duration;
                device.activeVideoMaxFrameDuration = duration;
            }
        }
    }
    @catch (NSException* exception)
    {
        XRLOG_WARNING(span_sdk) << device_label << ": failed to apply format (" << DescribeDeviceFormat(target_format)
                                << ") or fps=" << fps << ", exception=" << ToString(exception.name) << " ("
                                << ToString(exception.reason) << "); keeping device default";
    }
    @finally
    {
        [device unlockForConfiguration];
    }
}

/**
 * @brief 检查并请求 macOS 相机权限。
 * @param device_label 日志前缀使用的设备标识。
 * @return 已授权返回 Ok；拒绝返回 CameraPermissionDenied；等待超时返回 CameraTimeout。
 * @note 主线程调用时持续驱动 run loop，使系统权限弹窗能够完成。
 */
SDKResult<void> RequestCameraAccess(const std::string& device_label)
{
    const AVAuthorizationStatus status = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
    if (status == AVAuthorizationStatusAuthorized) return SDKResult<void>::Ok();
    if (status == AVAuthorizationStatusDenied || status == AVAuthorizationStatusRestricted)
    {
        XRLOG_ERROR(span_sdk) << device_label << ": camera permission denied by macOS privacy settings, auth_status="
                              << static_cast<long>(status)
                              << ", result=" << ErrorInfo(SDKError::CAMERA_PERMISSION_DENIED);
        return SDKResult<void>::Err(SDKError::CAMERA_PERMISSION_DENIED);
    }

    dispatch_semaphore_t semaphore = dispatch_semaphore_create(0);
    __block bool granted = false;
    // 权限回调可能异步投递；主线程调用 open() 时还需要驱动 run loop，
    // 让系统权限弹窗和回调继续得到处理。
    [AVCaptureDevice requestAccessForMediaType:AVMediaTypeVideo
                            completionHandler:^(BOOL allowed) {
                                granted = allowed == YES;
                                dispatch_semaphore_signal(semaphore);
                            }];

    const auto deadline = std::chrono::steady_clock::now() + kPermissionTimeout;
    while (dispatch_semaphore_wait(semaphore, dispatch_time(DISPATCH_TIME_NOW, 50 * NSEC_PER_MSEC)) != 0)
    {
        if (std::chrono::steady_clock::now() >= deadline)
        {
            XRLOG_ERROR(span_sdk) << device_label
                                  << ": timed out while waiting for camera permission, timeout_s="
                                  << kPermissionTimeout.count()
                                  << ", result=" << ErrorInfo(SDKError::CAMERA_TIMEOUT);
            return SDKResult<void>::Err(SDKError::CAMERA_TIMEOUT);
        }
        @autoreleasepool
        {
            // 主线程调用 open() 时继续处理系统权限弹窗相关事件。
            [[NSRunLoop currentRunLoop]
                runMode:NSDefaultRunLoopMode
                beforeDate:[NSDate dateWithTimeIntervalSinceNow:0.01]];
        }
    }

    if (!granted)
    {
        XRLOG_ERROR(span_sdk) << device_label << ": camera permission request was rejected, result="
                              << ErrorInfo(SDKError::CAMERA_PERMISSION_DENIED);
        return SDKResult<void>::Err(SDKError::CAMERA_PERMISSION_DENIED);
    }
    return SDKResult<void>::Ok();
}

/**
 * @brief 将 BGRA 像素缓冲编码为 JPEG。
 * @param bgra BGRA 字节缓冲区。
 * @param width 图像宽度。
 * @param height 图像高度。
 * @param bytes_per_row 每行字节数，包含可能的行尾 padding。
 * @param jpeg 输出 JPEG 字节流。
 * @param error_reason 编码失败时输出具体失败环节说明。
 * @return 编码成功返回 true。
 */
bool EncodeBgraToJpeg(const std::vector<std::uint8_t>& bgra,
                        int width,
                        int height,
                        std::size_t bytes_per_row,
                        std::vector<std::uint8_t>& jpeg,
                        std::string& error_reason)
{
    jpeg.clear();
    error_reason.clear();
    if (bgra.empty() || width <= 0 || height <= 0 || bytes_per_row == 0)
    {
        error_reason = "invalid BGRA dimensions or empty buffer";
        return false;
    }

    @autoreleasepool
    {
        CGColorSpaceRef color_space = CGColorSpaceCreateDeviceRGB();
        // provider 只借用 bgra 数据；CGImage/provider 在函数返回前全部释放，
        // 因此这里不需要复制输入缓冲区。
        CGDataProviderRef provider = CGDataProviderCreateWithData(nullptr, bgra.data(), bgra.size(), nullptr);
        CGImageRef image = nullptr;
        if (color_space == nullptr)
        {
            error_reason = "CGColorSpaceCreateDeviceRGB returned null";
        }
        else if (provider == nullptr)
        {
            error_reason = "CGDataProviderCreateWithData returned null";
        }
        else
        {
            // AVFoundation 的 32BGRA 在小端机器上对应 little-endian + alpha first。
            const CGBitmapInfo bitmap_info =
                static_cast<CGBitmapInfo>(kCGBitmapByteOrder32Little | kCGImageAlphaPremultipliedFirst);
            image = CGImageCreate(
                static_cast<std::size_t>(width),
                static_cast<std::size_t>(height), 8, 32,
                bytes_per_row, color_space, bitmap_info, provider, nullptr,
                false, kCGRenderingIntentDefault);
            if (image == nullptr) error_reason = "CGImageCreate returned null";
        }

        CFMutableDataRef output = CFDataCreateMutable(kCFAllocatorDefault, 0);
        if (output == nullptr && error_reason.empty()) error_reason = "CFDataCreateMutable returned null";
        CGImageDestinationRef destination = nullptr;
        bool encoded = false;
        if (image != nullptr && output != nullptr)
        {
            destination = CGImageDestinationCreateWithData(output, CFSTR("public.jpeg"), 1, nullptr);
            if (destination == nullptr) error_reason = "CGImageDestinationCreateWithData returned null";
        }
        if (destination != nullptr)
        {
            NSDictionary* options = @{
                (__bridge NSString*)
                    kCGImageDestinationLossyCompressionQuality : @(0.9)
            };
            CGImageDestinationAddImage(destination, image, (__bridge CFDictionaryRef)options);
            encoded = CGImageDestinationFinalize(destination) == true;
            if (!encoded) error_reason = "CGImageDestinationFinalize failed";
        }

        if (encoded)
        {
            // 将 ImageIO 产出的 CFData 复制到 Camera 拥有的 vector，
            // 返回的 JpegFrameView 才能在下一次取帧前持续有效。
            const auto* bytes = static_cast<const std::uint8_t*>(CFDataGetBytePtr(output));
            const CFIndex size = CFDataGetLength(output);
            if (bytes != nullptr && size > 0)
            {
                jpeg.assign(bytes, bytes + static_cast<std::size_t>(size));
            }
            else
            {
                encoded = false;
                error_reason = "encoded JPEG output buffer is empty";
            }
        }

        if (destination != nullptr) CFRelease(destination);
        if (output != nullptr) CFRelease(output);
        if (image != nullptr) CGImageRelease(image);
        if (provider != nullptr) CGDataProviderRelease(provider);
        if (color_space != nullptr) CGColorSpaceRelease(color_space);
        return encoded;
    }
}

/**
 * @brief 保存会话运行期异步通知和帧投递诊断计数。
 *
 * 由 shared_ptr 持有并被 NSNotificationCenter 观察块按值捕获，避免在 Close()
 * 或析构期间因异步通知回调访问已销毁的 MacCameraState。
 */
struct MacCameraDiagnostics
{
    struct Snapshot
    {
        std::uint64_t received_frames = 0;
        std::uint64_t dropped_frames = 0;
        std::uint64_t empty_sample_buffers = 0;
        bool runtime_error_occurred = false;
        bool session_stopped = false;
        bool session_interrupted = false;
        bool device_disconnected = false;
        std::string last_runtime_error;
        std::string last_drop_reason;
    };

    explicit MacCameraDiagnostics(std::string label) : device_label(std::move(label)) {}

    // 读取当前诊断状态快照；只短暂持有内部互斥锁，不与其他互斥锁嵌套。
    Snapshot ReadSnapshot() const
    {
        Snapshot snapshot;
        snapshot.received_frames = received_frames.load(std::memory_order_relaxed);
        const std::lock_guard<std::mutex> lock(mutex);
        snapshot.dropped_frames = dropped_frames;
        snapshot.empty_sample_buffers = empty_sample_buffers;
        snapshot.runtime_error_occurred = runtime_error_occurred;
        snapshot.session_stopped = session_stopped;
        snapshot.session_interrupted = session_interrupted;
        snapshot.device_disconnected = device_disconnected;
        snapshot.last_runtime_error = last_runtime_error;
        snapshot.last_drop_reason = last_drop_reason;
        return snapshot;
    }

    const std::string device_label;
    std::atomic<std::uint64_t> received_frames{0};
    mutable std::mutex mutex;
    bool active = true;
    bool expected_stop = false;
    bool runtime_error_occurred = false;
    bool session_stopped = false;
    bool session_interrupted = false;
    bool device_disconnected = false;
    std::uint64_t dropped_frames = 0;
    std::uint64_t empty_sample_buffers = 0;
    std::string last_runtime_error;
    std::string last_drop_reason;
};

}  // namespace

/**
 * @brief macOS Camera 的平台状态和操作。
 *
 * Objective-C delegate 只引用该对象的 `state`，不引用顶层 Camera。
 */
struct MacCameraState : detail::CameraBackend
{
    // ARC 强引用 AVFoundation 对象，使 session 和输出与 Camera 生命周期一致。
    __strong AVCaptureSession* session = nil;
    __strong AVCaptureDeviceInput* input = nil;
    __strong AVCaptureVideoDataOutput* video_output = nil;
    __strong XRCameraVideoDelegate* video_delegate = nil;
    __strong NSMutableArray<id<NSObject>>* notification_observers = nil;

    dispatch_queue_t session_queue = nullptr;
    dispatch_queue_t video_queue = nullptr;

    // 保存构造参数；自动选择设备后 device 会更新为实际 uniqueID。
    CameraParam config;
    // open/close 的公开状态；帧等待使用受 frame_mutex 保护的 closed。
    bool opened = false;
    // 当前打开会话对应的异步通知与帧计数诊断对象。
    std::shared_ptr<MacCameraDiagnostics> diagnostics;

    // frame_mutex 保护帧缓存、帧序号、frame_requested、closed 和 io_failed。
    std::mutex frame_mutex;
    std::condition_variable frame_condition;
    // take_frame() 请求后复制的 BGRA 帧；被移走后等待下一次请求。
    std::vector<std::uint8_t> latest_bgra;
    // 当前返回给 JpegFrameView 的 JPEG，下一次取帧或 close 时清空。
    std::vector<std::uint8_t> jpeg_bytes;
    int frame_width = 0;
    int frame_height = 0;
    std::size_t frame_stride = 0;
    // 回调递增 frame_sequence；take_frame() 用它确认消费的是新帧。
    std::uint64_t frame_sequence = 0;
    std::uint64_t consumed_sequence = 0;
    // 只有 take_frame() 等待时才复制视频帧，其他回调直接丢弃。
    bool frame_requested = false;
    // close 或视频 I/O 失败时唤醒等待中的 take_frame()。
    bool closed = true;
    bool io_failed = false;

    /**
     * @brief 创建 session 和 video 两个私有串行队列。
     * @note session 队列串行化启停和输出拆卸；video 队列串行化视频回调。
     */
    MacCameraState()
        : session_queue(dispatch_queue_create(
              "span_sdk.camera.session", DISPATCH_QUEUE_SERIAL)),
          video_queue(dispatch_queue_create(
              "span_sdk.camera.video", DISPATCH_QUEUE_SERIAL))
    {
    }

    // 销毁前停止 session、排空视频队列并释放帧缓存。
    ~MacCameraState() override { Close(); }
    bool IsOpen() const override { return opened; }

    /**
     * @brief 创建 AVFoundation 采集会话并启动相机视频流。
     * @return 成功返回 SDKResult<void>::Ok()；配置、权限、设备或会话初始化失败时
     *         返回对应错误码。
     */
    SDKResult<void> Open() override;

    /**
     * @brief 请求一帧视频并转换为 JPEG。
     * @param out 输出的非拥有 JPEG 视图，在下一次取帧或 close() 时失效。
     * @param timeout 等待新帧的最长时间，不能为负。
     * @return 成功返回 SDKResult<void>::Ok()；未打开、超时或采集失败时返回对应错误码。
     */
    SDKResult<void> TakeFrame(JpegFrameView& out, std::chrono::milliseconds timeout) override;

    /**
     * @brief 获取一帧 JPEG 并写入指定路径。
     * @param save_path JPEG 保存路径，不能为空。
     * @param timeout 等待新帧的最长时间，不能为负。
     * @return 保存成功返回 SDKResult<void>::Ok()；参数、取帧或写文件失败时返回对应错误码。
     */
    SDKResult<void> TakePhoto(const std::string& save_path, std::chrono::milliseconds timeout) override;

    /**
     * @brief 停止视频流、断开回调并释放 AVFoundation 会话资源。
     * @return 重复调用时仍返回 SDKResult<void>::Ok()。
     */
    SDKResult<void> Close() override;

    /**
     * @brief 接收 AVFoundation 视频回调，按需复制最新一帧 BGRA 数据。
     * @param sample_buffer 当前视频帧的 Core Media sample buffer。
     */
    void OnVideoFrame(CMSampleBufferRef sample_buffer);

    /**
     * @brief 记录 AVFoundation 丢帧回调并按限流策略输出告警日志。
     * @param sample_buffer 包含丢帧原因附件的 sample buffer。
     */
    void OnDroppedFrame(CMSampleBufferRef sample_buffer);

    /**
     * @brief 为当前采集会话和设备注册运行期错误、断开与中断通知观察者。
     * @param device 当前打开的 AVFoundation 视频设备。
     */
    void RegisterSessionObservers(AVCaptureDevice* device);

    /**
     * @brief 注销当前会话注册的全部 NSNotificationCenter 观察者。
     */
    void RemoveSessionObservers();

    /**
     * @brief 记录异常无像素帧回调，避免持续刷屏并保留超时排障线索。
     * @param valid Core Media sample buffer 有效性标记。
     * @param data_ready Core Media sample buffer 数据就绪标记。
     */
    void RecordEmptySampleBuffer(bool valid, bool data_ready);

    /**
     * @brief 判断某次丢帧或空帧回调是否需要输出限流告警（首次、每 30 次或等待中）。
     * @param count 当前累计异常回调次数。
     * @return 需要记录告警返回 true。
     */
    bool ShouldLogSampleIssue(std::uint64_t count);
};

}  // namespace xr

@interface XRCameraVideoDelegate : NSObject <AVCaptureVideoDataOutputSampleBufferDelegate>
@property(nonatomic, assign) xr::MacCameraState* state;
@end

// delegate 只转发回调；帧数据生命周期由 OnVideoFrame() 内的像素缓冲锁管理。
@implementation XRCameraVideoDelegate

/**
 * @brief 接收 AVFoundation 视频帧并转发到平台状态对象。
 * @param capture_output 产生帧的视频输出。
 * @param sample_buffer 当前视频帧。
 * @param connection 当前输入输出连接。
 */
- (void)captureOutput:(AVCaptureOutput*)capture_output
    didOutputSampleBuffer:(CMSampleBufferRef)sample_buffer
           fromConnection:(AVCaptureConnection*)connection
{
    (void)capture_output;
    (void)connection;
    if (self.state != nullptr) self.state->OnVideoFrame(sample_buffer);
}

/**
 * @brief 接收 AVFoundation 丢帧通知并转发到平台状态对象记录原因。
 * @param capture_output 丢帧的视频输出。
 * @param sample_buffer 附带丢帧原因的 sample buffer。
 * @param connection 当前输入输出连接。
 */
- (void)captureOutput:(AVCaptureOutput*)capture_output
    didDropSampleBuffer:(CMSampleBufferRef)sample_buffer
           fromConnection:(AVCaptureConnection*)connection
{
    (void)capture_output;
    (void)connection;
    if (self.state != nullptr) self.state->OnDroppedFrame(sample_buffer);
}

@end

namespace xr {

// 注册 AVFoundation 运行期错误、中断、停流与设备断开通知，确保异步异常即时落盘。
void MacCameraState::RegisterSessionObservers(AVCaptureDevice* device)
{
    RemoveSessionObservers();
    if (session == nil || !diagnostics) return;

    NSNotificationCenter* center = [NSNotificationCenter defaultCenter];
    NSMutableArray<id<NSObject>>* observers = [NSMutableArray array];
    std::shared_ptr<MacCameraDiagnostics> diag = diagnostics;

    enum class NotificationLogLevel
    {
        NONE,
        INFO,
        WARNING,
        ERROR
    };

    // 统一封装观察注册：锁内更新诊断状态并构造日志文本，锁外打印避免日志 I/O 持锁。
    auto observe = [&](NSNotificationName name,
                       id object,
                       NotificationLogLevel (^update)(NSNotification* note,
                                                      MacCameraDiagnostics& state,
                                                      std::string& message)) {
        [observers addObject:[center addObserverForName:name
                                                 object:object
                                                  queue:nil
                                             usingBlock:^(NSNotification* note) {
                                                 std::string message;
                                                 NotificationLogLevel level = NotificationLogLevel::NONE;
                                                 {
                                                     const std::lock_guard<std::mutex> lock(diag->mutex);
                                                     if (!diag->active) return;
                                                     level = update(note, *diag, message);
                                                     if (level != NotificationLogLevel::NONE)
                                                     {
                                                         message = diag->device_label + ": " + message;
                                                     }
                                                 }
                                                 if (level == NotificationLogLevel::ERROR)
                                                 {
                                                     XRLOG_ERROR(span_sdk) << message;
                                                 }
                                                 else if (level == NotificationLogLevel::WARNING)
                                                 {
                                                     XRLOG_WARNING(span_sdk) << message;
                                                 }
                                                 else if (level == NotificationLogLevel::INFO)
                                                 {
                                                     XRLOG_INFO(span_sdk) << message;
                                                 }
                                             }]];
    };

    observe(AVCaptureSessionRuntimeErrorNotification,
            session,
            ^NotificationLogLevel(NSNotification* note, MacCameraDiagnostics& state, std::string& message) {
                state.runtime_error_occurred = true;
                state.last_runtime_error = FormatNsError(note.userInfo[AVCaptureSessionErrorKey]);
                message = "AVFoundation session runtime error: " + state.last_runtime_error;
                return NotificationLogLevel::ERROR;
            });

    observe(AVCaptureSessionDidStopRunningNotification,
            session,
            ^NotificationLogLevel(NSNotification* note, MacCameraDiagnostics& state, std::string& message) {
                (void)note;
                state.session_stopped = true;
                if (state.expected_stop) return NotificationLogLevel::NONE;
                message = "AVFoundation capture session stopped unexpectedly";
                if (!state.last_runtime_error.empty()) message += ", last_error=" + state.last_runtime_error;
                return NotificationLogLevel::ERROR;
            });

    if (@available(macOS 10.14, *))
    {
        observe(AVCaptureSessionWasInterruptedNotification,
                session,
                ^NotificationLogLevel(NSNotification* note, MacCameraDiagnostics& state, std::string& message) {
                    (void)note;
                    state.session_interrupted = true;
                    message = "AVFoundation capture session was interrupted";
                    return NotificationLogLevel::WARNING;
                });

        observe(AVCaptureSessionInterruptionEndedNotification,
                session,
                ^NotificationLogLevel(NSNotification* note, MacCameraDiagnostics& state, std::string& message) {
                    (void)note;
                    state.session_interrupted = false;
                    // 中断结束保留 INFO 级别提示，便于与前面告警配对排查。
                    message = "AVFoundation capture session interruption ended";
                    return NotificationLogLevel::INFO;
                });
    }

    if (device != nil)
    {
        observe(AVCaptureDeviceWasDisconnectedNotification,
                device,
                ^NotificationLogLevel(NSNotification* note, MacCameraDiagnostics& state, std::string& message) {
                    (void)note;
                    state.device_disconnected = true;
                    message = "camera device disconnected";
                    return NotificationLogLevel::ERROR;
                });
    }

    notification_observers = observers;
}

// 从 NSNotificationCenter 注销已绑定的观察者，防止关闭后继续接收通知。
void MacCameraState::RemoveSessionObservers()
{
    if (notification_observers == nil) return;
    NSNotificationCenter* center = [NSNotificationCenter defaultCenter];
    for (id<NSObject> observer in notification_observers)
    {
        [center removeObserver:observer];
    }
    notification_observers = nil;
}

// 初始化权限、设备和采集会话，并在完整成功后发布平台状态。
SDKResult<void> MacCameraState::Open()
{
    // 在局部配置中完成初始化，成功前不覆盖成员 config。
    CameraParam current_config = config;
    const std::string requested_label = DeviceLabel(current_config.device);

    if (opened)
    {
        XRLOG_WARNING(span_sdk) << DeviceLabel(config.device) << ": camera open rejected: already open, result="
                                << ErrorInfo(SDKError::INVALID_ARGUMENT);
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }

    if (!SdkLog::InitSdkLog(current_config.log_dir))
    {
        XRLOG_ERROR(span_sdk) << requested_label << ": camera log initialization failed, log_dir="
                              << current_config.log_dir << ", result=" << ErrorInfo(SDKError::LOG_FAILED);
        return SDKResult<void>::Err(SDKError::LOG_FAILED);
    }

    if (current_config.width == 0 || current_config.height == 0 || current_config.width > kMaxDimension ||
        current_config.height > kMaxDimension || current_config.fps == 0 || current_config.fps > kMaxFps)
    {
        XRLOG_ERROR(span_sdk) << requested_label << ": camera config rejected: size=" << current_config.width << "x"
                              << current_config.height << ", fps=" << current_config.fps
                              << ", result=" << ErrorInfo(SDKError::INVALID_CONFIG);
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    // Close() 会断开 delegate 与状态对象的关联；重开时必须恢复。
    video_delegate.state = this;

    // 权限在创建 session 前处理，避免无权限时留下半初始化对象。
    const SDKResult<void> permission_result = RequestCameraAccess(requested_label);
    if (!permission_result.is_success) return permission_result;

    // 空 device 选择外接相机；显式 ID 使用 AVFoundation stable uniqueID。
    AVCaptureDevice* device = SelectDevice(current_config.device);
    if (device == nil)
    {
        XRLOG_ERROR(span_sdk) << requested_label << ": camera not found, available_devices=["
                              << DescribeAvailableDevices() << "], result=" << ErrorInfo(SDKError::CAMERA_NOT_FOUND);
        return SDKResult<void>::Err(SDKError::CAMERA_NOT_FOUND);
    }

    const std::string device_label =
        current_config.device.empty() ? ToString(device.uniqueID) : current_config.device;
    if (device.isInUseByAnotherApplication)
    {
        XRLOG_WARNING(span_sdk) << device_label << ": camera reports isInUseByAnotherApplication=true";
    }
    if (device.isSuspended)
    {
        XRLOG_WARNING(span_sdk) << device_label << ": camera reports isSuspended=true";
    }

    AVCaptureDeviceFormat* target_format =
        ChooseVideoFormat(device, current_config.width, current_config.height, current_config.fps);
    if (target_format == nil)
    {
        XRLOG_ERROR(span_sdk) << device_label << ": no supported video format, requested=" << current_config.width
                              << "x" << current_config.height << ", available_formats=["
                              << DescribeAvailableFormats(device)
                              << "], result=" << ErrorInfo(SDKError::CAMERA_UNSUPPORTED);
        return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
    }

    NSError* ns_error = nil;
    AVCaptureDeviceInput* next_input = [AVCaptureDeviceInput deviceInputWithDevice:device error:&ns_error];
    if (next_input == nil)
    {
        XRLOG_ERROR(span_sdk) << device_label << ": could not create camera input, " << FormatNsError(ns_error)
                              << ", " << DescribeDeviceFlags(device)
                              << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }

    AVCaptureSession* next_session = [AVCaptureSession new];
    AVCaptureVideoDataOutput* next_video_output = [AVCaptureVideoDataOutput new];

    // 先完成输入、输出及匹配分辨率的 sessionPreset 提交，
    // 防止默认 AVCaptureSessionPresetHigh 在 startRunning 时将分辨率改回最高档。
    [next_session beginConfiguration];
    if (![next_session canAddInput:next_input])
    {
        [next_session commitConfiguration];
        XRLOG_ERROR(span_sdk) << device_label << ": AVFoundation rejected camera input, "
                              << DescribeDeviceFlags(device) << ", result=" << ErrorInfo(SDKError::CAMERA_BUSY);
        return SDKResult<void>::Err(SDKError::CAMERA_BUSY);
    }
    [next_session addInput:next_input];

    next_video_output.videoSettings = @{(id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA)};
    // 丢弃迟到视频帧，防止回调队列积压后 TakeFrame() 返回过旧画面。
    next_video_output.alwaysDiscardsLateVideoFrames = YES;
    if (![next_session canAddOutput:next_video_output])
    {
        [next_session commitConfiguration];
        XRLOG_ERROR(span_sdk) << device_label << ": AVFoundation rejected video output (32BGRA), result="
                              << ErrorInfo(SDKError::CAMERA_UNSUPPORTED);
        return SDKResult<void>::Err(SDKError::CAMERA_UNSUPPORTED);
    }
    [next_session addOutput:next_video_output];
    // 视频回调统一进入串行 video_queue，避免并发修改最新帧缓存。
    [next_video_output setSampleBufferDelegate:video_delegate queue:video_queue];

    std::uint32_t preset_width = current_config.width;
    std::uint32_t preset_height = current_config.height;
    ReadFormatDimensions(target_format, preset_width, preset_height);
    AVCaptureSessionPreset preset = ChooseSessionPreset(next_session, preset_width, preset_height);
    if (preset != nil) next_session.sessionPreset = preset;
    [next_session commitConfiguration];

    // 不在 session begin/commitConfiguration 内触发 preset 重算，直接加设备锁设置格式与帧率。
    ApplyVideoFormatAndFps(device, target_format, current_config.fps, device_label);

    session = next_session;
    input = next_input;
    video_output = next_video_output;
    config = current_config;
    // 自动选择设备时记录实际 uniqueID，后续可从 CameraParam 读回。
    if (config.device.empty()) config.device = ToString(device.uniqueID);
    diagnostics = std::make_shared<MacCameraDiagnostics>(DeviceLabel(config.device));
    RegisterSessionObservers(device);

    // 清空上一次会话的帧状态，保证首帧序号从本轮 open 开始计算。
    {
        const std::lock_guard<std::mutex> lock(frame_mutex);
        latest_bgra.clear();
        jpeg_bytes.clear();
        frame_sequence = 0;
        consumed_sequence = 0;
        frame_requested = false;
        closed = false;
        io_failed = false;
    }

    // startRunning 会阻塞，由串行 session 队列执行，避免阻塞 AVFoundation 回调线程。
    dispatch_sync(session_queue, ^{
      [session startRunning];
    });
    if (!session.isRunning)
    {
        const MacCameraDiagnostics::Snapshot snapshot =
            diagnostics ? diagnostics->ReadSnapshot() : MacCameraDiagnostics::Snapshot{};
        XRLOG_ERROR(span_sdk) << DeviceLabel(config.device)
                              << ": AVFoundation failed to start camera session, "
                              << DescribeDeviceFlags(device, true)
                              << ", interrupted=" << BoolText(snapshot.session_interrupted)
                              << (snapshot.last_runtime_error.empty()
                                      ? ""
                                      : ", last_error=" + snapshot.last_runtime_error)
                              << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        Close();
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }

    // 部分 macOS 驱动会在 startRunning 时重置 activeFormat 或帧率，
    // 启动后需复查并在需要时重新锁定目标格式与帧率。
    if (NeedsReapplyFormatOrFps(device, target_format, current_config.fps))
    {
        dispatch_sync(session_queue, ^{
            ApplyVideoFormatAndFps(device, target_format, current_config.fps, device_label);
        });
    }
    ReadFormatDimensions(device.activeFormat, config.width, config.height);

    opened = true;
    XRLOG_INFO(span_sdk) << "camera started: " << config.device << ", " << config.width << "x" << config.height
                           << " BGRA, active_format=" << DescribeDeviceFormat(device.activeFormat)
                           << ", active_fps=" << DescribeActiveFps(device);
    return SDKResult<void>::Ok();
}

// 统一判断异常回调是否达到限流打印条件，避免先加 frame_mutex 锁。
bool MacCameraState::ShouldLogSampleIssue(std::uint64_t count)
{
    if (count == 1 || count % 30 == 0) return true;
    const std::lock_guard<std::mutex> lock(frame_mutex);
    return !closed && frame_requested;
}

// 统计 AVFoundation 丢帧事件并在首次、等待取帧或每 30 帧时记录告警。
void MacCameraState::OnDroppedFrame(CMSampleBufferRef sample_buffer)
{
    if (!diagnostics) return;
    const std::string reason = ExtractDroppedFrameReason(sample_buffer);
    std::uint64_t count = 0;
    std::string label;
    {
        const std::lock_guard<std::mutex> lock(diagnostics->mutex);
        count = ++diagnostics->dropped_frames;
        if (!reason.empty()) diagnostics->last_drop_reason = reason;
        label = diagnostics->device_label;
    }
    if (ShouldLogSampleIssue(count))
    {
        XRLOG_WARNING(span_sdk) << label << ": AVFoundation dropped video frame, dropped_count=" << count
                                << ", reason=" << (reason.empty() ? "unknown" : reason);
    }
}

// 统计空 sample buffer（无像素数据）并在等待取帧或限流触发时告警。
void MacCameraState::RecordEmptySampleBuffer(bool valid, bool data_ready)
{
    if (!diagnostics) return;
    std::uint64_t count = 0;
    std::string label;
    {
        const std::lock_guard<std::mutex> lock(diagnostics->mutex);
        count = ++diagnostics->empty_sample_buffers;
        label = diagnostics->device_label;
    }
    if (ShouldLogSampleIssue(count))
    {
        XRLOG_WARNING(span_sdk) << label << ": received sample buffer without pixel buffer, empty_count=" << count
                                << ", valid=" << BoolText(valid) << ", data_ready=" << BoolText(data_ready);
    }
}

// 在视频串行队列中筛选需要返回的帧，并通知正在等待的 TakeFrame()。
void MacCameraState::OnVideoFrame(CMSampleBufferRef sample_buffer)
{
    if (sample_buffer == nullptr)
    {
        RecordEmptySampleBuffer(false, false);
        return;
    }

    CVPixelBufferRef pixel_buffer = CMSampleBufferGetImageBuffer(sample_buffer);
    if (pixel_buffer == nullptr)
    {
        bool is_dropped_marker = false;
        if (@available(macOS 10.9, *))
        {
            is_dropped_marker =
                CMGetAttachment(sample_buffer, kCMSampleBufferAttachmentKey_DroppedFrameReason, nullptr) != nullptr;
        }
        if (is_dropped_marker)
        {
            OnDroppedFrame(sample_buffer);
        }
        else
        {
            RecordEmptySampleBuffer(CMSampleBufferIsValid(sample_buffer) == true,
                                    CMSampleBufferDataIsReady(sample_buffer) == true);
        }
        return;
    }

    if (diagnostics) diagnostics->received_frames.fetch_add(1, std::memory_order_relaxed);

    // 没有 take_frame() 等待时不锁像素缓冲、不复制 BGRA，直接丢弃该帧。
    bool notify = false;
    std::string io_error_detail;
    {
        const std::lock_guard<std::mutex> lock(frame_mutex);
        if (closed || !frame_requested) return;

        // 每次等待请求只消费一帧，后续空闲回调不会继续复制像素数据。
        frame_requested = false;
        const CVReturn lock_status = CVPixelBufferLockBaseAddress(pixel_buffer, kCVPixelBufferLock_ReadOnly);
        if (lock_status != kCVReturnSuccess)
        {
            // 锁失败必须唤醒等待方，使其立即返回 I/O 错误而不是等满超时。
            io_error_detail = "CVPixelBufferLockBaseAddress failed, status=" + std::to_string(lock_status);
            io_failed = true;
            notify = true;
        }
        else
        {
            // 复制完整 stride，而不是 width*4；行尾 padding 对 CGImage 解码是必需的。
            const auto* base = static_cast<const std::uint8_t*>(CVPixelBufferGetBaseAddress(pixel_buffer));
            const int width = static_cast<int>(CVPixelBufferGetWidth(pixel_buffer));
            const int height = static_cast<int>(CVPixelBufferGetHeight(pixel_buffer));
            const std::size_t stride = CVPixelBufferGetBytesPerRow(pixel_buffer);

            if (base == nullptr || width <= 0 || height <= 0 || stride == 0)
            {
                io_error_detail = std::string("invalid pixel buffer layout, base_null=") + BoolText(base == nullptr) +
                                  ", width=" + std::to_string(width) + ", height=" + std::to_string(height) +
                                  ", stride=" + std::to_string(stride);
                io_failed = true;
                notify = true;
            }
            else
            {
                try
                {
                    const std::size_t byte_count = stride * static_cast<std::size_t>(height);
                    latest_bgra.resize(byte_count);
                    std::copy_n(base, byte_count, latest_bgra.begin());
                    frame_width = width;
                    frame_height = height;
                    frame_stride = stride;
                    io_failed = false;
                    ++frame_sequence;
                    notify = true;
                }
                catch (const std::exception& error)
                {
                    // Objective-C 回调边界不能抛出 C++ 异常。
                    io_error_detail = std::string("camera frame copy failed: ") + error.what();
                    io_failed = true;
                    notify = true;
                }
            }
            CVPixelBufferUnlockBaseAddress(pixel_buffer, kCVPixelBufferLock_ReadOnly);
        }
    }

    // 日志输出放在 frame_mutex 锁外，避免日志 I/O 拉长锁持有时间。
    if (!io_error_detail.empty())
    {
        XRLOG_ERROR(span_sdk) << DeviceLabel(config.device) << ": " << io_error_detail
                              << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
    }
    if (notify) frame_condition.notify_all();
}

// 等待新帧序号出现，将 BGRA 缓存移出锁区后编码为 JPEG。
SDKResult<void> MacCameraState::TakeFrame(JpegFrameView& out, std::chrono::milliseconds timeout)
{
    // 每次调用先失效旧视图，与公共接口的生命周期约定一致。
    out = {};
    if (!opened)
    {
        XRLOG_WARNING(span_sdk) << DeviceLabel(config.device) << ": take_frame rejected: camera is not open, result="
                                << ErrorInfo(SDKError::NOT_STARTED);
        return SDKResult<void>::Err(SDKError::NOT_STARTED);
    }
    if (timeout.count() < 0)
    {
        XRLOG_WARNING(span_sdk) << DeviceLabel(config.device)
                                << ": take_frame rejected: timeout_ms=" << timeout.count()
                                << ", result=" << ErrorInfo(SDKError::INVALID_ARGUMENT);
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }

    std::vector<std::uint8_t> bgra;
    int width = 0;
    int height = 0;
    std::size_t stride = 0;
    bool timed_out = false;
    bool aborted_closed = false;
    bool callback_io_failed = false;
    {
        std::unique_lock<std::mutex> lock(frame_mutex);
        // 开始新一次取帧就使上一帧的 JpegFrameView 失效。
        jpeg_bytes.clear();
        frame_requested = true;
        // closed 和 io_failed 也参与唤醒，避免 close 或错误后等满 timeout。
        const bool ready = frame_condition.wait_for(
            lock, timeout, [this] {
                return closed || io_failed ||
                       frame_sequence > consumed_sequence;
            });
        if (!ready)
        {
            frame_requested = false;
            timed_out = true;
        }
        else if (closed)
        {
            frame_requested = false;
            aborted_closed = true;
        }
        else if (io_failed)
        {
            // 回调错误只影响当前请求；消费后清除，下一次取帧仍可等待新的回调结果。
            io_failed = false;
            frame_requested = false;
            callback_io_failed = true;
        }
        else
        {
            frame_requested = false;
            consumed_sequence = frame_sequence;
            // 移动 BGRA 缓存；下一次视频回调会重新填充 latest_bgra。
            bgra = std::move(latest_bgra);
            width = frame_width;
            height = frame_height;
            stride = frame_stride;
        }
    }

    if (timed_out)
    {
        const bool session_running = session != nil && session.isRunning;
        AVCaptureDevice* device = input != nil ? input.device : nil;
        const bool device_connected = device != nil && device.isConnected;
        const bool in_use = device != nil && device.isInUseByAnotherApplication;
        const bool suspended = device != nil && device.isSuspended;
        AVCaptureConnection* connection =
            video_output != nil ? [video_output connectionWithMediaType:AVMediaTypeVideo] : nil;
        const bool connection_active = connection != nil && connection.isActive;
        const MacCameraDiagnostics::Snapshot snapshot =
            diagnostics ? diagnostics->ReadSnapshot() : MacCameraDiagnostics::Snapshot{};
        const bool abnormal_session = !session_running || snapshot.runtime_error_occurred ||
                                      snapshot.session_stopped || snapshot.device_disconnected ||
                                      !device_connected || in_use || suspended || !connection_active;
        if (abnormal_session || timeout.count() > 0)
        {
            const std::string detail =
                std::string(abnormal_session ? "frame wait timed out with abnormal session state"
                                             : "frame wait timed out") +
                ", timeout_ms=" + std::to_string(timeout.count()) +
                ", session_running=" + BoolText(session_running) +
                ", connection_active=" + BoolText(connection_active) +
                (abnormal_session ? ", " + DescribeDeviceFlags(device, true) : "") +
                ", interrupted=" + BoolText(snapshot.session_interrupted) +
                ", frames_received=" + std::to_string(snapshot.received_frames) +
                ", frames_dropped=" + std::to_string(snapshot.dropped_frames) +
                ", empty_buffers=" + std::to_string(snapshot.empty_sample_buffers) +
                (snapshot.last_drop_reason.empty() ? "" : ", last_drop_reason=" + snapshot.last_drop_reason) +
                (snapshot.last_runtime_error.empty() ? "" : ", last_error=" + snapshot.last_runtime_error);
            if (abnormal_session)
            {
                XRLOG_ERROR(span_sdk) << DeviceLabel(config.device) << ": " << detail
                                      << ", result=" << ErrorInfo(SDKError::CAMERA_TIMEOUT);
            }
            else
            {
                XRLOG_WARNING(span_sdk) << DeviceLabel(config.device) << ": " << detail
                                        << ", result=" << ErrorInfo(SDKError::CAMERA_TIMEOUT);
            }
        }
        return SDKResult<void>::Err(SDKError::CAMERA_TIMEOUT);
    }
    if (aborted_closed)
    {
        XRLOG_WARNING(span_sdk) << DeviceLabel(config.device)
                                << ": take_frame aborted: camera closed while waiting, result="
                                << ErrorInfo(SDKError::NOT_STARTED);
        return SDKResult<void>::Err(SDKError::NOT_STARTED);
    }
    if (callback_io_failed)
    {
        XRLOG_ERROR(span_sdk) << DeviceLabel(config.device)
                              << ": take_frame failed due to video callback error, result="
                              << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }

    std::string encode_error;
    if (!EncodeBgraToJpeg(bgra, width, height, stride, jpeg_bytes, encode_error))
    {
        XRLOG_ERROR(span_sdk) << DeviceLabel(config.device) << ": BGRA to JPEG conversion failed, reason="
                              << encode_error << ", size=" << width << "x" << height << ", stride=" << stride
                              << ", bgra_bytes=" << bgra.size() << ", result=" << ErrorInfo(SDKError::CAMERA_IO_ERROR);
        return SDKResult<void>::Err(SDKError::CAMERA_IO_ERROR);
    }
    out.data = jpeg_bytes.data();
    out.size = jpeg_bytes.size();
    return SDKResult<void>::Ok();
}

// 复用视频取帧路径获得 JPEG，再交由公共写入函数完成文件持久化。
SDKResult<void> MacCameraState::TakePhoto(const std::string& save_path, std::chrono::milliseconds timeout)
{
    if (save_path.empty() || timeout.count() < 0)
    {
        XRLOG_WARNING(span_sdk) << DeviceLabel(config.device) << ": take_photo rejected: save_path="
                                << (save_path.empty() ? "<empty>" : save_path)
                                << ", timeout_ms=" << timeout.count()
                                << ", result=" << ErrorInfo(SDKError::INVALID_ARGUMENT);
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }

    JpegFrameView frame;
    const SDKResult<void> result = TakeFrame(frame, timeout);
    if (!result.is_success) return result;
    const SDKResult<void> save_result = SaveJpeg(save_path, frame);
    if (!save_result.is_success)
    {
        XRLOG_ERROR(span_sdk) << DeviceLabel(config.device) << ": take_photo failed to save JPEG: path="
                              << save_path << ", bytes=" << frame.size << ", result=" << ErrorInfo(save_result);
    }
    return save_result;
}

// 按停流、断开回调、排空视频队列的顺序释放采集资源。
SDKResult<void> MacCameraState::Close()
{
    if (diagnostics)
    {
        // 标记预期停流，避免主动 stopRunning 触发“意外停止”错误日志。
        const std::lock_guard<std::mutex> lock(diagnostics->mutex);
        diagnostics->expected_stop = true;
    }

    if (session != nil)
    {
        // 先停止并移除输出，防止新的视频帧进入 delegate。
        dispatch_sync(session_queue, ^{
            if (session.isRunning) [session stopRunning];
            [video_output setSampleBufferDelegate:nil queue:nil];
            if (input != nil) [session removeInput:input];
            if (video_output != nil) [session removeOutput:video_output];
        });
        // 同步提交空任务，等待已经进入 video 队列的回调全部结束。
        dispatch_sync(video_queue, ^{
                      });
    }

    RemoveSessionObservers();
    if (diagnostics)
    {
        const std::lock_guard<std::mutex> lock(diagnostics->mutex);
        diagnostics->active = false;
    }
    diagnostics.reset();
    video_delegate.state = nullptr;
    session = nil;
    input = nil;
    video_output = nil;
    {
        const std::lock_guard<std::mutex> lock(frame_mutex);
        opened = false;
        closed = true;
        frame_requested = false;
        latest_bgra.clear();
        jpeg_bytes.clear();
    }
    // 状态清理完成后再唤醒所有等待方，避免它们读到仍在释放中的会话。
    frame_condition.notify_all();
    return SDKResult<void>::Ok();
}

// 创建平台后端，并保持原来的 delegate 和采集状态的所有权关系。
std::unique_ptr<detail::CameraBackend> detail::MakePlatformCamera(CameraParam config)
{
    auto state = std::make_unique<MacCameraState>();
    state->config = std::move(config);
    state->video_delegate = [XRCameraVideoDelegate new];
    state->video_delegate.state = state.get();
    return state;
}

}  // namespace xr
