#pragma once

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include <span_sdk/config.h>
#include <armcontrol/motor/command.h>

// 在 main 中执行返回 SDKResult 的 SDK 调用；失败时输出源码行、调用表达式和错误信息，
// 返回异常让局部对象正常析构。
#define CHECK(...)                                                                                            \
    do                                                                                                        \
    {                                                                                                         \
        const auto check_result = (__VA_ARGS__);                                                              \
        if (!check_result.is_success)                                                                         \
        {                                                                                                     \
            std::fprintf(stderr, "%d %s failed: %s\n", __LINE__, #__VA_ARGS__, xr::ErrorInfo(check_result)); \
            return 1;                                                                                         \
        }                                                                                                     \
    } while (false)

namespace example {

// 示例命名参数表；键不包含前导 `--`。
using ArgumentMap = std::map<std::string, std::string>;

/**
 * @brief 一次遍历命令行并生成命名参数表，不抛出异常。
 * @param argc 参数数量。
 * @param argv 参数数组。
 * @param arguments 输出参数表；成功前清空，`--help` 映射到空值。
 * @return 解析成功返回 true；参数错误时打印错误并返回 false。
 */
bool ParseArguments(int argc, char** argv, ArgumentMap& arguments);

/**
 * @brief 返回当前 SDK 安装树或构建树中的默认 SDK 配置路径。
 * @return 已由构建系统写入的 `sdk_config.yaml` 路径。
 */
std::string DefaultSdkConfigPath();

/**
 * @brief 返回当前 SDK 安装树或构建树中包含相机映射的默认配置路径。
 * @return 已由构建系统写入的 `sdk_config.yaml` 路径。
 */
std::string DefaultCameraConfigPath();

/**
 * @brief 返回当前 arm_control 安装树中的默认机械臂 URDF 路径。
 * @return SpanV2 机械臂组件 URDF 的绝对路径。
 */
std::string DefaultArmUrdfPath();

/**
 * @brief 返回指定机械臂型号在 arm_control 安装树中的内置参数 YAML 路径。
 * @param arm_type 机械臂型号，默认 SpanV2。
 * @return SpanV2 或 JqlHyV2 返回对应参数文件的绝对路径；没有内置 YAML 的型号返回空字符串。
 */
std::string DefaultArmConfigPath(
    arm_controller_driver::ArmType arm_type = arm_controller_driver::ArmType::kSpanV2);

/**
 * @brief 返回当前 arm_control 安装树中的默认夹爪 URDF 路径。
 * @return ArtiXonGGripperV1 夹爪组件 URDF 的绝对路径。
 */
std::string DefaultGripperUrdfPath();

/**
 * @brief 返回指定夹爪型号在 arm_control 安装树中的内置参数 YAML 路径。
 * @param gripper_type 夹爪型号，默认 ArtiXonGGripperV1。
 * @return ArtiXonGGripperV1 返回参数文件的绝对路径；None 或没有内置 YAML 的型号返回空字符串。
 */
std::string DefaultGripperConfigPath(
    arm_controller_driver::GripperType gripper_type = arm_controller_driver::GripperType::kArtiXonGGripperV1);

/**
 * @brief 打印关节状态。
 * @param state 待打印的关节状态，关节名直接取自每个状态项。
 */
void PrintState(const std::vector<arm_controller_driver::JointState>& state);

/**
 * @brief 在指定时长内重复调用回调。
 * @param duration 循环持续时长；小于等于 0 时不调用回调。
 * @param callback 每次循环调用的回调；回调执行时间计入总时长。
 * @note 回调返回后立即开始下一次调用，调用方需要在回调内控制循环节奏。
 */
void LoopFor(std::chrono::milliseconds duration, const std::function<void()>& callback);

}  // namespace example
