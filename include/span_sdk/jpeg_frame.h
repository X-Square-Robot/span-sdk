#pragma once

/**
 * @file jpeg_frame.h
 * @brief JPEG 帧的拥有型和借用型数据结构。
 */

#include <cstddef>
#include <cstdint>
#include <vector>

namespace xr {

/**
 * @brief 一帧 MJPG/JPEG 数据的非拥有视图。
 *
 * data 指向 Camera 后端拥有的内部缓冲区。视图从 TakeFrame() 成功返回开始有效，
 * 到下一次实际取帧（TakeFrame() 或 TakePhoto() 内部取帧）开始、Camera::Close()、
 * Camera 析构或相机 I/O 错误重置设备时失效。需要跨调用保存数据时必须转换为
 * JpegFrame。
 */
struct JpegFrameView
{
    // JPEG 数据起始地址。
    const std::uint8_t* data = nullptr;
    // 从 JPEG SOI 到 EOI 的有效字节数。
    std::size_t size = 0;

    // 视图为空时返回 true。
    bool Empty() const noexcept { return data == nullptr || size == 0; }
};

/**
 * @brief 拥有 JPEG 数据的帧。
 *
 * 数据存储在自身的 vector 中，不受 Camera 后续取帧、关闭或析构影响。
 */
struct JpegFrame
{
    // JPEG 字节流。
    std::vector<std::uint8_t> bytes;

    JpegFrame() = default;

    /**
     * @brief 从非拥有视图复制一份 JPEG 数据。
     * @param source 源视图；为空时创建空帧。
     */
    explicit JpegFrame(JpegFrameView source)
    {
        if (!source.Empty()) bytes.assign(source.data, source.data + source.size);
    }

    /**
     * @brief 获取指向当前拥有数据视图。
     * @return 非拥有视图；有效期不超过当前 JpegFrame 对象。
     */
    JpegFrameView View() const noexcept
    {
        return {bytes.empty() ? nullptr : bytes.data(), bytes.size()};
    }
};

}  // namespace xr
