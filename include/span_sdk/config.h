#pragma once

/**
 * @file config.h
 * @brief SDK 配置类型。
 */

#include <memory>
#include <string>
#include <vector>

// SDK 的公共类型直接复用驱动层的声明（与设计文档一致：透传，不做镜像类型）。
#include <span_sdk/result.h>
#include <armcontrol/motor/arm_controller_driver.h>
#include <armcontrol/motion/arm_params.h>

namespace xr {
namespace detail { struct SimArmBinding; }

/**
 * @brief ArmController 的构造参数。
 *
 * 只保存参数，不加载任何驱动资源。
 */
struct Config
{
    // 驱动参数：CAN 口、控制频率、已拼接 URDF XML、arm_control 日志目录、型号和日志级别。
    // urdf_xml 可通过 Config::CombineUrdf() 或 arm_controller_driver::combine_urdf() 生成，SDK 和全部计算器共用。
    // arm.log_path 只用于 arm_control 的 motor/motion 日志，与 SDK 的 log_dir 独立。
    arm_controller_driver::ArmOptions arm;

    // 前 6 个机械臂关节的阻抗参数，包含关节名、kp 和 kd。
    arm_controller_driver::JointImpedanceCalculatorParams arm_params;

    // 点到点笛卡尔 IK 参数，供 MoveCartesianPtp() 使用。
    // max_solve_time 是单次 IK 计算耗时上限，不是机械臂运动时间。
    arm_controller_driver::CartesianCalculatorParams cartesian_params;

    // 实时笛卡尔 QP 参数，供 SetCartesianPose() 在 SERVO_CARTESIAN 模式下使用。
    // period 必须等于 1 / arm.frequency_hz。
    arm_controller_driver::CartesianQpCalculatorParams cartesian_qp_params;

    // 笛卡尔直线轨迹参数，包含 IK 链、坐标系、求解预算、采样周期和关节速度检查。
    arm_controller_driver::CartesianLineTrajectoryCalculatorParams cartesian_line_params;

    // 前 6 个机械臂关节的重力补偿参数。
    arm_controller_driver::GravityCalculatorParams gravity_params;

    // 第 7 个夹爪关节的阻抗参数；period 必须等于 1 / arm.frequency_hz。
    arm_controller_driver::GripperImpedanceCalculatorParams gripper_params;

    // 自碰撞避障关节轨迹参数；srdf_xml 为空时不加载避障计算器。
    arm_controller_driver::JointCollisionTrajectoryCalculatorParams joint_collision_params;

    // Homing() 的机械臂目标位置，长度必须为 6。为空表示 6 个机械臂关节回 0。
    std::vector<double> home_positions;

    // 是否允许无显式策略的 MoveJoint()、MoveCartesianPtp() 和 Homing() 使用下面的默认运动学限值。
    // false 时不校验 max_vel/max_acc/max_jerk，调用上述默认入口返回 SDKError::INVALID_CONFIG。
    bool use_default_kinematic_limits = true;

    // 默认关节最大速度，顺序与 arm_params.joint_names 一致。
    std::vector<double> max_vel{0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
    // 默认关节最大加速度，顺序与 arm_params.joint_names 一致。
    std::vector<double> max_acc{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    // 默认关节最大加加速度，顺序与 arm_params.joint_names 一致。
    std::vector<double> max_jerk{5.0, 5.0, 5.0, 5.0, 5.0, 5.0};

    // SDK 自己的日志目录，与 arm.log_path 独立。为空时使用当前目录下的 span_sdk。
    std::string log_dir;

    // SDK 控制线程的 Linux SCHED_FIFO 优先级，范围 [0, 99]，数值越大优先级越高。
    // 默认 80，低于 arm.thread_priority 的默认值 90；0 表示不提升实时优先级。
    // 缺少 rtprio 或 CAP_SYS_NICE 权限时记录警告并保持普通优先级；macOS 忽略该字段。
    int thread_priority = 80;

    // SDK 控制线程在 Linux 上绑定的逻辑核号列表；空列表表示不绑核。
    // 越界核号或 pthread_setaffinity_np 失败时只记录警告并保持不绑核；macOS 忽略该字段。
    std::vector<int> cpu_affinity;

    // 启用 MuJoCo 后端；默认使用 CAN。
    bool simulation = false;
    // 自定义仿真场景 MJCF 路径；为空时使用包内默认模型。
    std::string simulation_model_path;
    // 仿真模式下是否拉起原生窗口；无显示器环境可设为 false。
    bool simulation_viewer = true;
    // 由 ConfigureDualArmSimulation() 填写；空值保留原单臂场景。
    std::shared_ptr<const detail::SimArmBinding> simulation_arm;

    /**
     * @brief 按机械臂和夹爪型号及 URDF 文件路径拼接完整 URDF，并同步写入 `arm.arm`、`arm.gripper` 和 `arm.urdf_xml`。
     * @param arm_type 目标机械臂型号。
     * @param arm_urdf_path 机械臂 URDF 文件路径（非空）。
     * @param gripper_type 目标夹爪型号；默认 `GripperType::kNone`（仅拼接机械臂 URDF）。
     * @param gripper_urdf_path 夹爪 URDF 文件路径；`gripper_type == GripperType::kNone` 时应为空字符串，其他夹爪型号必填。
     * @return 成功返回 SDKResult<void>::Ok()；未知型号返回 SDKError::UNSUPPORTED_MODEL；路径为空或型号与路径
     *         不匹配返回 SDKError::INVALID_ARGUMENT；已加载 YAML 而传入型号与当前配置不一致返回
     *         SDKError::INVALID_CONFIG；文件缺失或拼接失败返回 SDKError::MODEL_FAILED 等错误码。
     * @note 同时使用两个配置入口时，推荐先调用 CombineUrdf() 明确型号和 URDF，再调用
     *       LoadArmControlFromYaml()。若此前已通过 LoadArmControlFromYaml() 提交 YAML，
     *       则传入的机械臂和夹爪型号必须与当前 `arm.arm`、`arm.gripper` 完全一致；
     *       不一致时直接返回 SDKError::INVALID_CONFIG，不访问 URDF 文件，并保持原 Config 不变。
     *       所有失败分支均不修改原 Config。
     */
    SPAN_SDK_API SDKResult<void> CombineUrdf(
        arm_controller_driver::ArmType arm_type,
        const std::string& arm_urdf_path,
        arm_controller_driver::GripperType gripper_type = arm_controller_driver::GripperType::kNone,
        const std::string& gripper_urdf_path = "");

    /**
     * @brief 从 arm_control 组件 YAML 加载电机和计算器参数。
     * @param arm_yaml_path 机械臂 YAML 路径，非空。
     * @param gripper_yaml_path 夹爪 YAML 路径；为空表示无夹爪。
     * @param frequency_hz 控制频率，范围 [100, 500)。
     * @return 成功返回 SDKResult<void>::Ok()；参数无效返回 SDKError::INVALID_ARGUMENT；
     *         YAML 文件、内容或字段无效返回 SDKError::INVALID_CONFIG；已拼接 URDF 而 YAML 中的机械臂或
     *         夹爪型号与当前配置不一致时返回 SDKError::INVALID_CONFIG。
     * @note 仅提交完整加载结果，所有 get 操作成功后一次性写入 Config；
     *       保留原有 arm.interface_name、arm.log_path 和 arm.urdf_xml。
     *       SDK 控制线程的 thread_priority 与 cpu_affinity 始终随当前 Config 保留；若此前已通过
     *       SetThreadScheduling() 显式设置驱动线程调度参数，则 arm.thread_priority 和
     *       arm.cpu_affinity 也保留当前值，否则按 YAML 正常加载。
     *       同时使用两个配置入口时，推荐先调用 CombineUrdf()，再调用 LoadArmControlFromYaml()。
     *       若此前已通过 CombineUrdf() 提交且 `arm.urdf_xml` 非空，则 YAML 解析得到的 `arm.arm` 和
     *       `arm.gripper` 必须与当前配置完全一致；不一致时保持原 Config 不变。
     *       LoadArmControlFromYaml() 不要求 `arm.urdf_xml` 非空，可单独调用，也可在手动填写
     *       `arm.urdf_xml` 后调用。所有失败分支均不修改原 Config。
     */
    SPAN_SDK_API SDKResult<void> LoadArmControlFromYaml(const std::string& arm_yaml_path,
                                                        const std::string& gripper_yaml_path = "",
                                                        int frequency_hz = 200);

    /**
     * @brief 从 SDK YAML 增量加载 `xr::Config` 的 SDK 层字段。
     * @param sdk_yaml_path SDK YAML 路径，非空且文件内容必须符合 schema_version 1。
     * @return 成功返回 SDKResult<void>::Ok()；路径为空返回 SDKError::INVALID_ARGUMENT；
     *         文件读取、YAML 语法、结构、类型或字段语义无效返回 SDKError::INVALID_CONFIG。
     * @note 仅修改文件 `sdk:` 映射中显式出现的字段，其余 SDK 字段以及驱动参数、计算器参数、
     *       `simulation_arm`、URDF 状态、arm_control YAML 状态和显式驱动线程调度状态均保持不变。
     *       未设置默认运动学限值策略时，显式加载的速度、加速度和加加速度数组只要求元素全部有限；
     *       启用默认策略时，合并后的三个数组必须均为长度 6 的正有限数。
     *       所有失败分支均不修改原 Config。
     */
    SPAN_SDK_API SDKResult<void> LoadSdkFromYaml(const std::string& sdk_yaml_path);

    /**
     * @brief 同时设置驱动层与 SDK 控制线程的优先级和 CPU 亲和性。
     * @param arm_thread_priority 驱动电机线程的 Linux SCHED_FIFO 优先级，范围 [0, 99]；0 表示不提升实时优先级。
     * @param arm_cpu_affinity 驱动电机线程的 Linux 逻辑核号列表；空列表表示不绑核，核号不得小于 0。
     * @param sdk_thread_priority SDK 控制线程的 Linux SCHED_FIFO 优先级，范围 [0, 99]；0 表示不提升实时优先级。
     * @param sdk_cpu_affinity SDK 控制线程的 Linux 逻辑核号列表；空列表表示不绑核，核号不得小于 0。
     * @return 参数及优先级层级合法时一次性提交并返回 SDKResult<void>::Ok()；否则返回
     *         SDKError::INVALID_ARGUMENT，且不修改原 Config。
     * @note 数值越大优先级越高且不允许相等：sdk_thread_priority > 0 时必须满足
     *       arm_thread_priority > sdk_thread_priority。双方均为 0 或仅驱动层启用实时调度均允许。
     *       成功后，后续 LoadArmControlFromYaml() 保留本次显式设置的驱动线程优先级和 CPU 亲和性。
     *       核号在 Linux 运行时越界或系统调用失败只降级并记录警告；macOS 忽略调度参数。
     */
    SPAN_SDK_API SDKResult<void> SetThreadScheduling(int arm_thread_priority,
                                                     const std::vector<int>& arm_cpu_affinity,
                                                     int sdk_thread_priority,
                                                     const std::vector<int>& sdk_cpu_affinity);

   private:
    // 记录是否已通过 CombineUrdf() 显式提交 URDF 构型；随 Config 拷贝保留，用于加载 YAML 前核验型号。
    bool urdf_combined_ = false;
    // 记录是否已通过 LoadArmControlFromYaml() 显式提交 YAML 参数；随 Config 拷贝保留，
    // 用于拼接 URDF 前核验型号。
    bool yaml_loaded_ = false;
    // 记录是否已通过 SetThreadScheduling() 显式设置驱动线程调度参数；随 Config 拷贝保留，YAML 不得覆盖。
    bool arm_thread_scheduling_set_ = false;
};

/** @brief 为两份配置创建独立的双臂仿真会话，分别绑定左臂与右臂。
 * @param left 左臂配置。 @param right 右臂配置。请先填好两侧的型号及阻抗增益。
 * @param model_path 可选自定义双臂场景 MJCF 路径；为空时优先取配置内 simulation_model_path，再回退默认模型。
 * @return 成功为 SDKResult<void>::Ok()；参数重复、型号不符或增益无效时返回错误；普通构建为 SDKError::UNSUPPORTED_ENDPOINT。失败时保留原配置。
 */
SPAN_SDK_API SDKResult<void> ConfigureDualArmSimulation(
    Config& left, Config& right, const std::string& model_path = {});
}  // namespace xr
