#pragma once

/**
 * @file sdk_log.h
 * @brief SDK 自己的日志初始化接口。
 */

#include <string>

namespace xr {

/**
 * @brief SDK 日志后端管理。
 */
class SdkLog
{
   public:
    /**
     * @brief 初始化 SDK 日志。
     * @param default_path SDK 日志目录；为空时使用当前目录下的 span_sdk。
     * @return 初始化成功返回 true；终端或文件日志注册失败时返回 false。
     * @note 日志级别固定为 Info；终端日志先注册，文件日志初始化失败时仍会输出到终端。
     *       文件日志和终端日志各只注册一次。
     */
    static bool InitSdkLog(const std::string& default_path);
};

}  // namespace xr
