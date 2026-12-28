#pragma once

/**
 * @file jpeg_writer.h
 * @brief JPEG 帧到文件的保存接口。
 */

#include <string>

#include <span_sdk/jpeg_frame.h>
#include <span_sdk/result.h>

namespace xr {

/**
 * @brief 将一帧 JPEG 字节流直接写入目标文件。
 * @param save_path 可信目录中的普通文件路径，不接受末级符号链接或多硬链接文件。
 * @param frame 待保存的 JPEG 帧视图。
 * @return 保存成功返回 SDKResult<void>::Ok()；参数无效返回 SDKError::INVALID_ARGUMENT；
 *         创建目录、校验 JPEG 标记或写文件失败返回 SDKError::CAMERA_IO_ERROR。
 * @note 不进行二次编码，自动创建缺失的父目录。直接截断同名文件，写入失败时可能只留下部分内容。
 */
SDKResult<void> SaveJpeg(const std::string& save_path, const JpegFrameView& frame);

}  // namespace xr
