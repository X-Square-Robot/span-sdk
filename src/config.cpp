/**
 * @file config.cpp
 * @brief Config 与 CameraParam 辅助接口实现（URDF 拼接与 YAML 加载）。
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <set>
#include <string>
#include <string_view>
#include <utility>

#include <armcontrol/arm_control_config.h>
#include <armcontrol/urdf_combiner.h>
#include <span_sdk/camera.h>
#include <span_sdk/config.h>
#include <yaml-cpp/yaml.h>

namespace xr {
namespace {

// SDK YAML 当前唯一受支持的格式版本和机械臂关节数量。
constexpr int kSdkConfigSchemaVersion = 1;
constexpr std::size_t kArmJointCount = 6;
// 与 Linux V4L2 CameraParam 配置校验一致的相机参数范围。
constexpr std::uint32_t kMinCameraBuffers = 2;
constexpr std::uint32_t kMaxCameraBuffers = 8;
constexpr std::uint32_t kMaxCameraFps = 240;
constexpr std::uint32_t kMaxCameraDimension = 8192;

/**
 * @brief 检查机械臂型号枚举是否属于受支持型号。
 * @param arm_type 机械臂型号枚举。
 * @return 受支持返回 true，未知枚举值返回 false。
 */
bool IsValidArmType(arm_controller_driver::ArmType arm_type)
{
    switch (arm_type)
    {
        case arm_controller_driver::ArmType::kSpanV1:
        case arm_controller_driver::ArmType::kSpanV2:
        case arm_controller_driver::ArmType::kJqlHyV2: return true;
    }
    return false;
}

/**
 * @brief 检查夹爪型号枚举是否属于受支持型号。
 * @param gripper_type 夹爪型号枚举。
 * @return 受支持返回 true，未知枚举值返回 false。
 */
bool IsValidGripperType(arm_controller_driver::GripperType gripper_type)
{
    switch (gripper_type)
    {
        case arm_controller_driver::GripperType::kNone:
        case arm_controller_driver::GripperType::kArtiXonGGripperV1: return true;
    }
    return false;
}

/**
 * @brief 检查 YAML 映射的全部键是否都属于白名单、互不重复且对应值不为 null。
 * @param mapping 待检查的 YAML 节点。
 * @param allowed_keys 当前映射允许出现的键集合。
 * @return 节点是映射且所有键合法时返回 true；否则返回 false。
 * @note 遍历原始映射条目而不是通过 Node::operator[] 查询，从而保留并识别 YAML 中的重复键。
 */
bool HasOnlyAllowedKeys(const YAML::Node& mapping, std::initializer_list<std::string_view> allowed_keys)
{
    if (!mapping.IsMap()) return false;

    std::set<std::string> seen_keys;
    for (auto entry = mapping.begin(); entry != mapping.end(); ++entry)
    {
        // yaml-cpp 的迭代代理会临时构造节点，必须按值持有，
        // 避免引用绑定到已销毁的临时代理成员。
        const YAML::Node key_node = entry->first;
        const YAML::Node value_node = entry->second;
        if (!key_node.IsScalar() || key_node.IsNull() || value_node.IsNull()) return false;

        const std::string key = key_node.as<std::string>();
        const bool allowed = std::any_of(allowed_keys.begin(), allowed_keys.end(),
                                         [&key](std::string_view candidate) { return candidate == key; });
        if (!allowed || !seen_keys.insert(key).second) return false;
    }
    return true;
}

/**
 * @brief 判断普通标量是否能按指定类型解析。
 * @tparam T 待探测的目标类型。
 * @param node 已确认不是引号字符串的 YAML 标量。
 * @return yaml-cpp 可把该标量解释为 T 时返回 true；转换不适用时返回 false。
 */
template <typename T>
bool IsPlainScalarConvertible(const YAML::Node& node)
{
    try
    {
        static_cast<void>(node.as<T>());
        return true;
    }
    catch (const YAML::Exception&)
    {
        // yaml-cpp 用异常报告不匹配的类型；这里仅探测普通标量的隐式类型，
        // 不传播该转换失败。
        return false;
    }
}

/**
 * @brief 将字符串 YAML 标量转换到目标字符串。
 * @param node 待转换的 YAML 节点。
 * @param value 输出字符串；函数返回 false 时保持调用前内容不变。
 * @return 节点为字符串标量时返回 true；
 *         数组、映射或隐式为其他类型的普通标量返回 false。
 */
bool ReadString(const YAML::Node& node, std::string& value)
{
    if (!node.IsScalar()) return false;
    // 引号字符串必须保持字符串语义，不能因为内容形如数字或布尔值而被隐式改写。
    if (node.Tag() == "!")
    {
        value = node.as<std::string>();
        return true;
    }
    if (IsPlainScalarConvertible<bool>(node) || IsPlainScalarConvertible<long long>(node) ||
        IsPlainScalarConvertible<double>(node))
    {
        return false;
    }
    value = node.as<std::string>();
    return true;
}

/**
 * @brief 将布尔 YAML 标量转换到目标布尔值。
 * @param node 待转换的 YAML 节点。
 * @param value 输出布尔值；函数返回 false 时保持调用前内容不变。
 * @return 节点为合法布尔标量时返回 true；结构或类型不符返回 false。
 */
bool ReadBool(const YAML::Node& node, bool& value)
{
    if (!node.IsScalar() || node.Tag() == "!") return false;
    value = node.as<bool>();
    return true;
}

/**
 * @brief 将整数 YAML 标量转换到目标整数。
 * @param node 待转换的 YAML 节点。
 * @param value 输出整数；函数返回 false 时保持调用前内容不变。
 * @return 节点为合法整数标量时返回 true；结构或类型不符返回 false。
 */
bool ReadInt(const YAML::Node& node, int& value)
{
    if (!node.IsScalar() || node.Tag() == "!") return false;
    value = node.as<int>();
    return true;
}

/**
 * @brief 将无符号 32 位整数 YAML 标量转换到目标值。
 * @param node 待转换的 YAML 节点。
 * @param value 输出值；函数返回 false 时保持调用前内容不变。
 * @return 节点为 0 到 UINT32_MAX 的整数标量时返回 true；其余情况返回 false。
 */
bool ReadUint32(const YAML::Node& node, std::uint32_t& value)
{
    if (!node.IsScalar() || node.Tag() == "!") return false;
    try
    {
        const long long parsed = node.as<long long>();
        if (parsed < 0 || parsed > static_cast<long long>(std::numeric_limits<std::uint32_t>::max())) return false;
        value = static_cast<std::uint32_t>(parsed);
        return true;
    }
    catch (const YAML::Exception&)
    {
        return false;
    }
}

/**
 * @brief 将标量 YAML 序列转换到目标容器。
 * @tparam T 目标元素类型，例如 double 或 int。
 * @param node 待转换的 YAML 节点。
 * @param values 输出容器；函数返回 false 时保持调用前内容不变。
 * @return 节点是序列且不含 null 与不可转换元素时返回 true；否则返回 false。
 */
template <typename T>
bool ReadSequence(const YAML::Node& node, std::vector<T>& values)
{
    if (!node.IsSequence()) return false;

    std::vector<T> converted;
    for (const YAML::Node item : node)
    {
        if (!item.IsScalar() || item.IsNull() || item.Tag() == "!") return false;
        converted.push_back(item.as<T>());
    }
    values = std::move(converted);
    return true;
}

/**
 * @brief 检查数值数组是否全部为有限数。
 * @param values 待检查的数值数组。
 * @return 每个元素都满足 std::isfinite 时返回 true；空数组也返回 true。
 */
bool AreAllFinite(const std::vector<double>& values)
{
    return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

/**
 * @brief 检查数值数组是否为长度固定且全部为有限正数。
 * @param values 待检查的数值数组。
 * @return 长度等于机械臂关节数且每个元素均为有限正数时返回 true。
 */
bool IsPositiveArmValue(const std::vector<double>& values)
{
    return values.size() == kArmJointCount &&
           std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value) && value > 0.0; });
}

/**
 * @brief 解析 SDK YAML 并将其中的显式字段合并到临时 Config。
 * @param path 非空的 SDK YAML 路径。
 * @param next 接收本次增量字段的临时配置；调用方仅在函数成功后提交该对象。
 * @return 文件、结构、类型及合并后字段语义全部合法时返回 true；否则返回 false。
 * @throw YAML::Exception 文件读取、语法或节点类型转换失败时由 yaml-cpp 抛出，
 *        由公开接口统一转换。
 */
bool ParseSdkYaml(const std::string& path, Config& next)
{
    const YAML::Node root = YAML::LoadFile(path);
    if (!root.IsMap() || !HasOnlyAllowedKeys(root, {"schema_version", "sdk", "camera"}) ||
        !root["schema_version"].IsDefined() || !root["sdk"].IsDefined())
    {
        return false;
    }

    int schema_version = 0;
    if (!ReadInt(root["schema_version"], schema_version) || schema_version != kSdkConfigSchemaVersion) return false;

    const YAML::Node sdk = root["sdk"];
    if (!HasOnlyAllowedKeys(
            sdk, {"home_positions", "use_default_kinematic_limits", "max_vel", "max_acc", "max_jerk", "log_dir",
                  "thread_priority", "cpu_affinity", "simulation", "simulation_model_path", "simulation_viewer"}))
    {
        return false;
    }
    // 空映射按增量协议是明确的成功无操作，
    // 不因调用方此前手工写入的字段值而改变结果。
    if (sdk.size() == 0) return true;

    bool max_vel_loaded = false;
    bool max_acc_loaded = false;
    bool max_jerk_loaded = false;
    for (auto entry = sdk.begin(); entry != sdk.end(); ++entry)
    {
        const YAML::Node key_node = entry->first;
        const YAML::Node value = entry->second;
        const std::string key = key_node.as<std::string>();
        if (key == "home_positions")
        {
            if (!ReadSequence(value, next.home_positions)) return false;
        }
        else if (key == "use_default_kinematic_limits")
        {
            if (!ReadBool(value, next.use_default_kinematic_limits)) return false;
        }
        else if (key == "max_vel")
        {
            if (!ReadSequence(value, next.max_vel)) return false;
            max_vel_loaded = true;
        }
        else if (key == "max_acc")
        {
            if (!ReadSequence(value, next.max_acc)) return false;
            max_acc_loaded = true;
        }
        else if (key == "max_jerk")
        {
            if (!ReadSequence(value, next.max_jerk)) return false;
            max_jerk_loaded = true;
        }
        else if (key == "log_dir")
        {
            if (!ReadString(value, next.log_dir)) return false;
        }
        else if (key == "thread_priority")
        {
            if (!ReadInt(value, next.thread_priority)) return false;
        }
        else if (key == "cpu_affinity")
        {
            if (!ReadSequence(value, next.cpu_affinity)) return false;
        }
        else if (key == "simulation")
        {
            if (!ReadBool(value, next.simulation)) return false;
        }
        else if (key == "simulation_model_path")
        {
            if (!ReadString(value, next.simulation_model_path)) return false;
        }
        else if (!ReadBool(value, next.simulation_viewer))
        {
            // 键白名单已在前一步检查，因此剩余键只可能是 simulation_viewer。
            return false;
        }
    }

    // 所有语义检查均针对合并后的完整 Config，
    // 确保默认值、已有字段和本次增量字段保持一致。
    if ((!next.home_positions.empty() &&
         (next.home_positions.size() != kArmJointCount || !AreAllFinite(next.home_positions))) ||
        next.thread_priority < 0 || next.thread_priority > 99 ||
        std::any_of(next.cpu_affinity.begin(), next.cpu_affinity.end(), [](int cpu) { return cpu < 0; }))
    {
        return false;
    }
    if (next.use_default_kinematic_limits)
    {
        if (!IsPositiveArmValue(next.max_vel) || !IsPositiveArmValue(next.max_acc) ||
            !IsPositiveArmValue(next.max_jerk))
        {
            return false;
        }
    }
    else if ((max_vel_loaded && !AreAllFinite(next.max_vel)) || (max_acc_loaded && !AreAllFinite(next.max_acc)) ||
             (max_jerk_loaded && !AreAllFinite(next.max_jerk)))
    {
        return false;
    }
    return true;
}

/**
 * @brief 解析 SDK YAML 中的 camera 映射并增量合并到临时 CameraParam。
 * @param path 非空的 SDK YAML 路径。
 * @param next 接收本次增量字段的临时配置；调用方仅在成功后提交。
 * @return 文件、结构、类型及合并后字段语义全部合法时返回 true。
 * @throw YAML::Exception 文件读取、语法或节点类型转换失败时由 yaml-cpp 抛出，
 *        由公开接口统一转换。
 */
bool ParseCameraYaml(const std::string& path, CameraParam& next)
{
    const YAML::Node root = YAML::LoadFile(path);
    if (!root.IsMap() || !HasOnlyAllowedKeys(root, {"schema_version", "camera", "sdk"}) ||
        !root["schema_version"].IsDefined() || !root["camera"].IsDefined())
    {
        return false;
    }

    std::uint32_t schema_version = 0;
    if (!ReadUint32(root["schema_version"], schema_version) ||
        schema_version != static_cast<std::uint32_t>(kSdkConfigSchemaVersion))
        return false;

    const YAML::Node camera = root["camera"];
    if (!HasOnlyAllowedKeys(camera, {"width", "height", "fps", "buffer_count_for_linux", "log_dir", "enable_warmup",
                                     "warmup_timeout_ms"}))
    {
        return false;
    }
    // 空映射是明确的成功无操作，不因调用方当前字段值而失败。
    if (camera.size() == 0) return true;

    for (auto entry = camera.begin(); entry != camera.end(); ++entry)
    {
        const std::string key = entry->first.as<std::string>();
        const YAML::Node value = entry->second;
        if (key == "width")
        {
            if (!ReadUint32(value, next.width)) return false;
        }
        else if (key == "height")
        {
            if (!ReadUint32(value, next.height)) return false;
        }
        else if (key == "fps")
        {
            if (!ReadUint32(value, next.fps)) return false;
        }
        else if (key == "buffer_count_for_linux")
        {
            if (!ReadUint32(value, next.buffer_count_for_linux)) return false;
        }
        else if (key == "log_dir")
        {
            if (!ReadString(value, next.log_dir)) return false;
        }
        else if (key == "enable_warmup")
        {
            if (!ReadBool(value, next.enable_warmup)) return false;
        }
        else if (!ReadUint32(value, next.warmup_timeout_ms))
        {
            // 键白名单已在前一步检查，因此剩余键只可能是 warmup_timeout_ms。
            return false;
        }
    }

    // 所有语义检查均针对合并后的完整配置，确保默认值、已有字段和本次增量保持一致。
    if (next.width == 0 || next.width > kMaxCameraDimension || next.height == 0 ||
        next.height > kMaxCameraDimension || next.fps == 0 || next.fps > kMaxCameraFps ||
        next.buffer_count_for_linux < kMinCameraBuffers || next.buffer_count_for_linux > kMaxCameraBuffers ||
        (next.enable_warmup && next.warmup_timeout_ms == 0))
    {
        return false;
    }
    return true;
}

}  // namespace

SDKResult<void> Config::CombineUrdf(arm_controller_driver::ArmType arm_type,
                                    const std::string& arm_urdf_path,
                                    arm_controller_driver::GripperType gripper_type,
                                    const std::string& gripper_urdf_path)
{
    if (!IsValidArmType(arm_type) || !IsValidGripperType(gripper_type))
    {
        return SDKResult<void>::Err(SDKError::UNSUPPORTED_MODEL);
    }

    const bool has_gripper = gripper_type != arm_controller_driver::GripperType::kNone;
    // 校验型号与路径的一致性：机械臂路径必填；无夹爪时路径必须为空，有夹爪时路径必填。
    if (arm_urdf_path.empty() || (has_gripper == gripper_urdf_path.empty()))
    {
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }

    // YAML 已提交时，替换型号会使现有 joint_names、安全数组和夹爪参数与 URDF 撕裂；
    // 因此必须在访问任何 URDF 文件前拒绝不匹配的型号，并保持原配置不变。
    if (yaml_loaded_ && (arm_type != arm.arm || gripper_type != arm.gripper))
    {
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    const arm_controller_driver::UrdfConnection end_effector_connection =
        has_gripper ? arm_controller_driver::UrdfConnection{"gripper_connector", "arm_link6", "gripper_base_link"}
                    : arm_controller_driver::UrdfConnection{};

    std::string combined_xml;
    const arm_controller_driver::Error error = arm_controller_driver::combine_urdf(
        arm_urdf_path, has_gripper ? gripper_urdf_path : std::string{}, {}, end_effector_connection, {}, combined_xml);
    if (error != arm_controller_driver::Error::kOk)
    {
        return SDKResult<void>::Err(static_cast<SDKError>(static_cast<std::uint32_t>(error)));
    }

    // 仅在 URDF 拼接完全成功后才提交型号与 XML，失败时保留原配置不变。
    arm.arm = arm_type;
    arm.gripper = gripper_type;
    arm.urdf_xml = std::move(combined_xml);
    urdf_combined_ = true;
    return SDKResult<void>::Ok();
}

SDKResult<void> Config::LoadArmControlFromYaml(const std::string& arm_yaml_path,
                                               const std::string& gripper_yaml_path,
                                               int frequency_hz)
{
    if (arm_yaml_path.empty() || frequency_hz < 100 || frequency_hz >= 500)
    {
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }

    arm_controller_driver::ArmControlConfig yaml;
    if (yaml.load(arm_yaml_path, gripper_yaml_path, frequency_hz) != arm_controller_driver::Error::kOk)
    {
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    // 所有数据先写入副本，只有全部字段加载成功后才替换当前配置。
    Config next = *this;
    arm_controller_driver::ArmOptions arm_options;
    arm_controller_driver::JointImpedanceCalculatorParams arm_params;
    arm_controller_driver::GravityCalculatorParams gravity_params;
    arm_controller_driver::CartesianCalculatorParams cartesian_params;
    arm_controller_driver::CartesianQpCalculatorParams cartesian_qp_params;
    arm_controller_driver::CartesianLineTrajectoryCalculatorParams cartesian_line_params;
    if (yaml.get_arm_options(arm_options) != arm_controller_driver::Error::kOk ||
        yaml.get_calculator_params("arm_impedance_calculator", arm_params) != arm_controller_driver::Error::kOk ||
        yaml.get_calculator_params("gravity_calculator", gravity_params) != arm_controller_driver::Error::kOk ||
        yaml.get_calculator_params("cartesian_calculator", cartesian_params) != arm_controller_driver::Error::kOk ||
        yaml.get_calculator_params("cartesian_qp_calculator", cartesian_qp_params) != arm_controller_driver::Error::kOk ||
        yaml.get_calculator_params("cartesian_line_trajectory_calculator", cartesian_line_params) !=
            arm_controller_driver::Error::kOk)
    {
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    // 已显式提交非空 URDF 时，YAML 必须描述同一套机械臂和夹爪型号；否则提交后会覆盖型号，
    // 导致关节顺序、安全数组、夹爪参数与已拼接 URDF 不再对应。校验发生在提交临时副本之前。
    if (urdf_combined_ && !arm.urdf_xml.empty() && (arm_options.arm != arm.arm || arm_options.gripper != arm.gripper))
    {
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    // CAN 接口、日志目录和 URDF 不属于组件 YAML，保留调用方已填写的运行时值。
    arm_options.interface_name = arm.interface_name;
    arm_options.log_path = arm.log_path;
    arm_options.urdf_xml = arm.urdf_xml;
    // 已通过统一调度接口显式设置时，YAML 不得静默覆盖驱动线程参数；
    // 未显式设置时保留 YAML 加载值，让配置文件可以独立指定电机线程调度。
    if (arm_thread_scheduling_set_)
    {
        arm_options.thread_priority = arm.thread_priority;
        arm_options.cpu_affinity = arm.cpu_affinity;
    }
    next.arm = std::move(arm_options);
    next.arm_params = std::move(arm_params);
    next.gravity_params = std::move(gravity_params);
    next.cartesian_params = std::move(cartesian_params);
    next.cartesian_qp_params = std::move(cartesian_qp_params);
    next.cartesian_line_params = std::move(cartesian_line_params);

    if (gripper_yaml_path.empty())
    {
        next.gripper_params.joint_name.clear();
    }
    else
    {
        arm_controller_driver::GripperImpedanceCalculatorParams gripper_params;
        if (yaml.get_calculator_params("gripper_impedance_calculator", gripper_params) !=
            arm_controller_driver::Error::kOk)
        {
            return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
        }
        next.gripper_params = std::move(gripper_params);
    }

    // 避障计算器是可选配置；旧 YAML 缺少该块时保留空的 SRDF，不阻止普通轨迹模式。
    next.joint_collision_params.srdf_xml.clear();
    arm_controller_driver::JointCollisionTrajectoryCalculatorParams collision_params;
    const arm_controller_driver::Error collision_error =
        yaml.get_calculator_params("arm_joint_collision_trajectory_calculator", collision_params);
    if (collision_error == arm_controller_driver::Error::kOk)
        next.joint_collision_params = std::move(collision_params);
    else if (collision_error != arm_controller_driver::Error::kInvalidArgument)
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);

    // 只有完整加载并校验成功后才记录 YAML 已提交；失败路径不会把该状态写入当前配置。
    next.yaml_loaded_ = true;
    *this = std::move(next);
    return SDKResult<void>::Ok();
}

SDKResult<void> Config::LoadSdkFromYaml(const std::string& sdk_yaml_path)
{
    if (sdk_yaml_path.empty()) return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);

    // 全部字段先写入副本；任何 YAML 或语义错误都不会触碰当前 Config。
    Config next = *this;
    try
    {
        if (!ParseSdkYaml(sdk_yaml_path, next)) return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    catch (const YAML::Exception&)
    {
        // yaml-cpp 的语法、文件读取和标量转换错误统一映射为 SDK 的配置错误。
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    *this = std::move(next);
    return SDKResult<void>::Ok();
}

SDKResult<void> CameraParam::LoadFromYaml(const std::string& camera_yaml_path)
{
    if (camera_yaml_path.empty()) return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);

    // 所有字段先写入副本；任何 YAML 或语义错误都不会触碰当前配置。
    CameraParam next = *this;
    try
    {
        if (!ParseCameraYaml(camera_yaml_path, next)) return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }
    catch (const YAML::Exception&)
    {
        // yaml-cpp 的语法、文件读取和标量转换错误统一映射为配置错误。
        return SDKResult<void>::Err(SDKError::INVALID_CONFIG);
    }

    *this = std::move(next);
    return SDKResult<void>::Ok();
}

SDKResult<void> Config::SetThreadScheduling(int arm_thread_priority,
                                            const std::vector<int>& arm_cpu_affinity,
                                            int sdk_thread_priority,
                                            const std::vector<int>& sdk_cpu_affinity)
{
    const auto has_negative_cpu = [](const std::vector<int>& affinity) {
        return std::any_of(affinity.begin(), affinity.end(), [](int cpu) { return cpu < 0; });
    };

    // 先完成全部校验，保证任何失败都不会修改驱动层或 SDK 层的线程调度配置。
    if (arm_thread_priority < 0 || arm_thread_priority > 99 || sdk_thread_priority < 0 || sdk_thread_priority > 99 ||
        has_negative_cpu(arm_cpu_affinity) || has_negative_cpu(sdk_cpu_affinity) ||
        (sdk_thread_priority > 0 && arm_thread_priority <= sdk_thread_priority))
    {
        return SDKResult<void>::Err(SDKError::INVALID_ARGUMENT);
    }

    // 先在局部副本中完成可能分配内存的拷贝，再以不抛异常的交换提交，避免部分写入。
    std::vector<int> next_arm_cpu_affinity(arm_cpu_affinity);
    std::vector<int> next_sdk_cpu_affinity(sdk_cpu_affinity);
    arm.thread_priority = arm_thread_priority;
    thread_priority = sdk_thread_priority;
    arm.cpu_affinity.swap(next_arm_cpu_affinity);
    cpu_affinity.swap(next_sdk_cpu_affinity);
    arm_thread_scheduling_set_ = true;
    return SDKResult<void>::Ok();
}

}  // namespace xr
