#pragma once

/**
 * @file v4l2_frame.h
 * @brief 在 V4L2 映射边界内定位 JPEG，独立于设备操作以便离线测试。
 */
#include <span_sdk/jpeg_frame.h>
#include <span_sdk/result.h>

namespace xr {

/**
 * @brief 检查驱动上报的帧并去除 JPEG 末尾的对齐字节。
 * @param data 仍由调用方持有的映射起点。
 * @param capacity 当前映射的实际字节数。
 * @param size 驱动在 DQBUF 中报告的 bytesused。
 * @param corrupted 驱动是否标记了 V4L2_BUF_FLAG_ERROR。
 * @return 成功时返回借用视图；映射无效或长度越界返回 CAMERA_IO_ERROR，坏帧返回 CAMERA_TIMEOUT。
 */
inline SDKResult<JpegFrameView> ParseV4l2Frame(const std::uint8_t* data,
                                               std::size_t capacity,
                                               std::size_t size,
                                               bool corrupted)
{
    constexpr std::uint8_t kMarkerPrefix = 0xFF;
    constexpr std::uint8_t kSoi = 0xD8;
    constexpr std::uint8_t kEoi = 0xD9;

    // 先校验长度再访问任意字节，禁止把越界帧截短后当成有效 JPEG。
    if (data == nullptr || size > capacity) return SDKResult<JpegFrameView>::Err(SDKError::CAMERA_IO_ERROR);
    if (corrupted || size < 4 || data[0] != kMarkerPrefix || data[1] != kSoi)
    {
        return SDKResult<JpegFrameView>::Err(SDKError::CAMERA_TIMEOUT);
    }
    // 从尾部反向查找最后一个 EOI，可同时移除驱动附带的尾部对齐数据。
    for (std::size_t index = size - 2; index > 0; --index)
    {
        if (data[index] == kMarkerPrefix && data[index + 1] == kEoi)
        {
            return SDKResult<JpegFrameView>::Ok({data, index + 2});
        }
    }
    return SDKResult<JpegFrameView>::Err(SDKError::CAMERA_TIMEOUT);
}

}  // namespace xr
