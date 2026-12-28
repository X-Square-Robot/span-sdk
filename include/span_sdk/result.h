#pragma once

/**
 * @file result.h
 * @brief SDK 错误码与统一返回结构定义。
 */

#include <cstdint>
#include <optional>
#include <utility>

#ifndef SPAN_SDK_API
#define SPAN_SDK_API __attribute__((visibility("default")))
#endif

namespace xr {

/**
 * @brief SDK 错误码定义。
 *
 * 0x0001 ~ 0x0FFF 与 arm_control 的 arm_controller_driver::Error 逐项对齐，需要时可以直接
 * static_cast 回驱动错误码；0x1000 起是 SDK 自己产生的错误。
 */
enum class SDKError : std::uint32_t
{
    // ==== 驱动层错误码（arm_controller_driver::Error） ====
    INVALID_CONFIG = 0x0001,                  ///< 配置无效。
    ENDPOINT_BUSY = 0x0002,                   ///< CAN 端点被占用。
    OPEN_FAILED = 0x0003,                     ///< 打开驱动失败。
    UNSUPPORTED_ENDPOINT = 0x0004,            ///< 不支持的端点。
    NOT_STARTED = 0x0005,                     ///< 尚未启动。
    MODEL_FAILED = 0x0006,                    ///< 模型加载失败。
    IK_FAILED = 0x0007,                       ///< 逆运动学失败。
    LOG_FAILED = 0x0008,                      ///< 日志初始化失败。
    LIMIT_EXCEEDED = 0x0009,                  ///< 超出关节限位。
    START_FAILED = 0x000A,                    ///< 启动时电机未能进入运行状态。
    INVALID_ARGUMENT = 0x000B,                ///< 参数无效。
    UNSUPPORTED_MODEL = 0x000C,               ///< 不支持的机械臂或夹爪型号。
    MODE_SWITCH_FAILED = 0x000D,              ///< 电机模式切换失败。
    TRAJECTORY_FAILED = 0x000E,               ///< 轨迹规划或采样失败。
    TRAJECTORY_DISCONTINUOUS = 0x000F,        ///< 关节轨迹相邻点速度不连续。
    RESET_IN_PROGRESS = 0x0010,               ///< 驱动恢复进行中。
    RESET_FAILED = 0x0011,                    ///< 驱动恢复失败。
    JOINT_UNAVAILABLE = 0x0012,               ///< 命令包含异常停控、等待恢复的关节。
    START_STATE_IN_COLLISION = 0x0013,        ///< 自碰撞避障规划的起点存在碰撞。
    GOAL_STATE_IN_COLLISION = 0x0014,         ///< 自碰撞避障规划的目标存在碰撞。
    TRAJECTORY_TIMEOUT = 0x0015,              ///< 轨迹规划超过总时间预算。
    SAFETY_POSITION_TRACKING_LOST = 0x0065,   ///< 安全监控触发跟随误差保护。
    SAFETY_POSITION_LIMIT_EXCEEDED = 0x0066,  ///< 安全监控触发实测位置越限保护。
    SAFETY_MOTOR_FAULT = 0x0067,              ///< 安全监控触发电机故障保护。
    SAFETY_COMMUNICATION_LOST = 0x0068,       ///< 安全监控触发通讯丢失保护。
    SAFETY_MODE_SWITCH_FAILED = 0x0069,       ///< 安全监控触发模式切换超时保护。
    SAFETY_DEVICE_DISCONNECTED = 0x006A,      ///< 安全监控触发 CAN 设备断联保护。

    // ==== SDK 层错误码 ====
    SDK_ERROR_START = 0x1000,           ///< SDK 错误码起始值。
    NOT_IMPLEMENTED = 0x1002,           ///< 接口已预留但底层尚未实现。
    QUEUE_FULL = 0x1003,                ///< 控制任务队列已满，本次任务未提交。
    CAMERA_NOT_FOUND = 0x1004,          ///< 相机节点不存在。
    CAMERA_UNSUPPORTED = 0x1005,        ///< 相机不支持所需采集能力或 JPEG 输出。
    CAMERA_TIMEOUT = 0x1006,            ///< 指定时间内没有可用帧。
    CAMERA_IO_ERROR = 0x1007,           ///< 相机取帧、JPEG 校验或图片写入失败。
    CAMERA_BUSY = 0x1008,               ///< 相机节点被其他进程独占。
    READ_FAILED = 0x1009,               ///< 驱动状态读取失败。
    WRITE_FAILED = 0x100A,              ///< 驱动命令写入失败。
    SDK_START_FAILED = 0x100B,          ///< SDK 层启动失败。
    CAMERA_PERMISSION_DENIED = 0x100C,      ///< 操作系统拒绝相机访问权限。
    TASK_CANCELLED = 0x100D,                ///< 异步任务在完成前被停止或取消。
    SERVO_CARTESIAN_RESET_FAILED = 0x100E,  ///< 实时笛卡尔伺服计算器重置失败。
    SERVO_CARTESIAN_UPDATE_FAILED = 0x100F, ///< 实时笛卡尔伺服计算器更新失败。
    GRIPPER_UPDATE_FAILED = 0x1010,         ///< 夹爪阻抗计算器更新失败。
    SERVO_TARGET_SUPERSEDED = 0x1011,       ///< 实时笛卡尔目标执行前已被新目标覆盖，未下发。

    // ==== 通用 ====
    ERROR = 0xF000,    ///< 通用错误。
    UNKNOWN = 0xF001,  ///< 未知错误。
};

/**
 * @brief SDK 统一返回结构（带业务数据）。
 * @tparam T 成功时携带的业务数据类型；无业务数据时使用特化 SDKResult<void>。
 */
template <typename T = void>
struct SDKResult
{
    bool is_success = false;        ///< 是否调用成功。
    std::optional<T> data;          ///< 成功时携带的业务数据；失败时为空。
    std::optional<SDKError> error;  ///< 失败时的错误码，或成功但需说明的状态码；普通成功时为空。

    /**
     * @brief 构造成功返回结果。
     * @param value 成功时携带的业务数据。
     * @return is_success=true、error=std::nullopt 的结果对象。
     */
    static SDKResult Ok(T value)
    {
        return SDKResult{true, std::move(value), std::nullopt};
    }

    /**
     * @brief 构造失败返回结果。
     * @param err 失败对应的错误码。
     * @return is_success=false、data=std::nullopt 的结果对象。
     */
    static SDKResult Err(SDKError err)
    {
        return SDKResult{false, std::nullopt, err};
    }

    /**
     * @brief 判断本次调用是否成功。
     * @return 成功返回 true，失败返回 false。
     */
    explicit operator bool() const noexcept { return is_success; }
};

/**
 * @brief SDK 统一返回结构的无数据特化版本。
 */
template <>
struct SDKResult<void>
{
    bool is_success = false;        ///< 是否调用成功。
    std::optional<SDKError> error;  ///< 失败时的错误码，或成功但需说明的状态码；普通成功时为空。

    /**
     * @brief 构造成功返回结果。
     * @return is_success=true、error=std::nullopt 的结果对象。
     */
    static SDKResult Ok()
    {
        return SDKResult{true, std::nullopt};
    }

    /**
     * @brief 构造成功但附带状态码的返回结果。
     * @param code 说明调用语义的状态码，例如目标已被新目标覆盖。
     * @return is_success=true、error=code 的结果对象。
     * @note 该结果仍按成功处理，但 ErrorInfo() 优先返回状态码名称，便于日志区分。
     */
    static SDKResult Ok(SDKError code)
    {
        return SDKResult{true, code};
    }

    /**
     * @brief 构造失败返回结果。
     * @param err 失败对应的错误码。
     * @return is_success=false、error=err 的结果对象。
     */
    static SDKResult Err(SDKError err)
    {
        return SDKResult{false, err};
    }

    /**
     * @brief 判断本次调用是否成功。
     * @return 成功返回 true，失败返回 false。
     */
    explicit operator bool() const noexcept { return is_success; }
};

/**
 * @brief 返回错误码对应的稳定英文名称，日志和测试用。
 * @param error 要转换的错误码。
 * @return 对应的英文名称；未知值返回 "UNKNOWN"。
 */
SPAN_SDK_API const char* ErrorInfo(SDKError error);

/**
 * @brief 返回 SDKResult 对应的稳定英文状态或错误名称，日志和测试用。
 * @param result 待转换的返回结果。
 * @return 存在 error 时返回对应名称；普通成功返回 "OK"；无错误码的失败返回 "UNKNOWN"。
 */
template <typename T>
inline const char* ErrorInfo(const SDKResult<T>& result)
{
    if (result.error) return ErrorInfo(*result.error);
    return result.is_success ? "OK" : "UNKNOWN";
}

}  // namespace xr
