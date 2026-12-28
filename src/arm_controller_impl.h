#pragma once

/**
 * @file arm_controller_impl.h
 * @brief ArmController 的内部运行期实现声明。
 *
 * 该头文件仅供 SDK 内部源文件使用，不安装到对外 include/ 目录。
 */

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "arm_io.h"
#include <armcontrol/motion/cartesian_calculator.h>
#include <armcontrol/motion/cartesian_line_trajectory_calculator.h>
#include <armcontrol/motion/cartesian_qp_calculator.h>
#include <armcontrol/motion/gravity_calculator.h>
#include <armcontrol/motion/gripper_impedance_calculator.h>
#include <armcontrol/motion/joint_collision_trajectory_calculator.h>
#include <armcontrol/motion/joint_impedance_calculator.h>
#include <armcontrol/motion/joint_trajectory_calculator.h>
#include <armcontrol/motor/arm_controller_driver.h>
#include "spsc_queue.h"

namespace xr {

// 控制任务队列容量。
inline constexpr std::size_t kControlQueueCapacity = 128;

// 点位和回零任务在提交时确定的关节轨迹规划参数；所有策略统一交由 JointTrajectoryCalculator 生成五次多项式。
struct JointMotionPlan
{
    // 单段指定时长（秒）；0 表示由轨迹计算器按 limits 自动确定共同耗时。
    double segment_duration_s = 0.0;
    // 已按配置关节顺序归一化的运动学限值；指定时长时填入正有限占位值满足计算器输入校验。
    trajectory::JointKinematicLimits limits;
    // 为 true 时使用 JointCollisionTrajectoryCalculator 规划，否则沿用普通关节轨迹计算器。
    bool collision_avoidance = false;
};

/**
 * @brief ArmController 的运行期实现。
 *
 * 负责驱动、计算器管理、任务队列和控制线程。每周期执行完全部任务；
 * 零力模式额外更新重力补偿，笛卡尔伺服模式额外更新实时 QP 并下发命令。
 */
class ArmController::Impl
{
   public:
    // PromiseState 的完整定义位于实现文件；伺服目标 Future 只由控制线程持有和结算。
    class PromiseState;

    using ActuatorCommand = arm_controller_driver::ActuatorCommand;
    using Error = arm_controller_driver::Error;
    using JointState = arm_controller_driver::JointState;
    using JointTrajectory = arm_controller_driver::JointTrajectory;
    using Pose = arm_controller_driver::Pose;
    using CartesianLineTarget = arm_controller_driver::CartesianLineTrajectoryCalculatorTarget;
    using Waypoints = std::vector<std::vector<double>>;
    // 驱动关节状态容器
    using JointStateVec = std::vector<JointState>;
    // @brief 驱动执行命令容器
    using ActuatorCmdVec = std::vector<ActuatorCommand>;

    /**
     * @brief 控制线程执行的任务函数。
     * @note 参数依次为状态缓冲和 6 轴机械臂临时命令缓冲；仅用于避免热路径重复分配，不跨任务保留内容。
     */
    using ControlTask = std::function<void(JointStateVec&, ActuatorCmdVec&)>;
    // 带实际执行结果的异步任务；由控制线程返回后写入 Promise。
    using ResultTask = std::function<SDKResult<void>(JointStateVec&, ActuatorCmdVec&)>;

    /**
     * @brief 构造实现对象并初始化配置和关节名。
     * @param config SDK 配置，只保存，不打开驱动。
     */
    explicit Impl(Config config) : cfg_(std::move(config)) {}

    /**
     * @brief 停止 worker 并释放驱动资源。
     */
    ~Impl() { Close(); }

    /**
     * @brief 校验配置、加载计算器、启动驱动和控制线程。
     * @return 成功返回 SDKResult<void>::Ok()；失败返回对应错误码。
     */
    SDKResult<void> Start();

    /**
     * @brief 暂停 SDK 内部线程并调用底层驱动恢复。
     * @return 控制器未启动返回 SDKError::NOT_STARTED；否则返回驱动恢复结果。
     * @note 成功时恢复原有模式；失败时切回 Mode::IDLE，
     *       两种情况下返回前都会重新启动控制线程。
     */
    SDKResult<void> ResetDriver();

    /**
     * @brief 停止控制线程并失能驱动，保留总线。
     * @return 成功返回 SDKResult<void>::Ok()；失能失败时返回对应错误码。
     */
    SDKResult<void> Stop();

    /**
     * @brief 停止控制线程并关闭驱动资源。
     * @return 成功返回 SDKResult<void>::Ok()；失败返回首个错误。
     */
    SDKResult<void> Close();

    /**
     * @brief 提交机械臂模式切换任务。
     * @param mode 目标机械臂模式。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> SetMode(Mode mode);

    /**
     * @brief 提交 6 个机械臂关节目标。
     * @param target 机械臂目标位置。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> SetJointPosition(const std::vector<double>& target);

    /**
     * @brief 更新实时笛卡尔末端目标位姿，由控制线程按周期执行伺服步进。
     * @param target 目标末端位姿。
     * @return 完成 Future；提交失败时返回已完成的失败 Future；上一目标执行前被覆盖时返回
     *         is_success=true、error=SERVO_TARGET_SUPERSEDED；最新目标返回其执行结果。
     */
    std::future<SDKResult<void>> SetCartesianPose(const Pose& target);

    /**
     * @brief 在 PASS_THROUGH 模式下直接向驱动写入一条命令。
     * @param command 执行器命令。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> SetDriverCmd(const ActuatorCommand& command);

    /**
     * @brief 提交使用默认运动学限值的点到点笛卡尔移动。
     * @param target 目标末端位姿。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> MoveCartesianPtp(const Pose& target);

    /**
     * @brief 提交使用时间约束的点到点笛卡尔移动。
     * @param target 目标末端位姿。
     * @param strategy 时间约束策略。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> MoveCartesianPtp(const Pose& target, const trajectory::TimeLimitedStrategy& strategy);

    /**
     * @brief 提交使用显式运动学限值的点到点笛卡尔移动。
     * @param target 目标末端位姿。
     * @param strategy 运动学约束策略。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> MoveCartesianPtp(const Pose& target, const trajectory::KinematicLimitedStrategy& strategy);

    /**
     * @brief 提交使用自碰撞避障策略的点到点笛卡尔移动。
     * @param target 目标末端位姿。
     * @param strategy 自碰撞避障策略。
     * @return 完成 Future；未加载避障配置返回 INVALID_CONFIG，策略无效返回 INVALID_ARGUMENT。
     */
    std::future<SDKResult<void>> MoveCartesianPtp(const Pose& target,
                                                  const trajectory::CollisionAvoidanceStrategy& strategy);

    /**
     * @brief 提交已验证目标位姿和轨迹规划参数的笛卡尔点位任务。
     * @param target 已校验的目标末端位姿。
     * @param plan 已解析的轨迹规划参数。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> SubmitCartesianMotion(const Pose& target, JointMotionPlan plan);

    /**
     * @brief 提交已验证目标序列和轨迹规划参数的关节移动任务。
     * @param waypoints 已校验的 6 关节目标序列。
     * @param plan 已解析的单段轨迹规划参数。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> SubmitJointMove(Waypoints waypoints, JointMotionPlan plan);

    /**
     * @brief 提交一段笛卡尔直线轨迹。
     * @param target 直线终点及末端运动约束。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> MoveCartesianLine(const CartesianLineTarget& target);

    /**
     * @brief 提交多段笛卡尔直线轨迹。
     * @param targets 直线终点序列。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> MoveCartesianLine(const std::vector<CartesianLineTarget>& targets);

    /**
     * @brief 提交夹爪目标。
     * @param target 夹爪目标位置。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> SetGripperTarget(double target);

    // 使用 Config 默认运动学限值提交单目标移动，并返回完成 Future。
    std::future<SDKResult<void>> MoveJoint(const std::vector<double>& target);

    // 使用 Config 默认运动学限值提交多点位移动。
    std::future<SDKResult<void>> MoveJoint(const Waypoints& waypoints);

    // 使用时间约束提交单目标移动。
    std::future<SDKResult<void>> MoveJoint(const std::vector<double>& target, const trajectory::TimeLimitedStrategy& strategy);

    // 使用时间约束提交多点位移动。
    std::future<SDKResult<void>> MoveJoint(const Waypoints& waypoints, const trajectory::TimeLimitedStrategy& strategy);

    // 使用显式运动学限值提交单目标移动。
    std::future<SDKResult<void>> MoveJoint(const std::vector<double>& target, const trajectory::KinematicLimitedStrategy& strategy);

    // 使用显式运动学限值提交多点位移动。
    std::future<SDKResult<void>> MoveJoint(const Waypoints& waypoints, const trajectory::KinematicLimitedStrategy& strategy);

    // 使用自碰撞避障策略提交单目标移动。
    std::future<SDKResult<void>> MoveJoint(const std::vector<double>& target,
                                           const trajectory::CollisionAvoidanceStrategy& strategy);

    // 使用自碰撞避障策略提交多点位移动。
    std::future<SDKResult<void>> MoveJoint(const Waypoints& waypoints,
                                           const trajectory::CollisionAvoidanceStrategy& strategy);

    // 使用 Config 默认运动学限值提交回零。
    std::future<SDKResult<void>> Homing();

    // 使用时间约束提交回零。
    std::future<SDKResult<void>> Homing(const trajectory::TimeLimitedStrategy& strategy);

    // 使用显式运动学限值提交回零。
    std::future<SDKResult<void>> Homing(const trajectory::KinematicLimitedStrategy& strategy);

    // 使用自碰撞避障策略提交回零。
    std::future<SDKResult<void>> Homing(const trajectory::CollisionAvoidanceStrategy& strategy);

    /**
     * @brief 在调用线程直接读取驱动状态。
     * @param out 输出关节状态。
     * @return 驱动读取结果。
     */
    SDKResult<void> GetJointStates(JointStateVec& out);

    /**
     * @brief 读取当前反馈并计算末端位姿。
     * @param out 输出当前末端位姿。
     * @return 读取和正运动学结果。
     */
    SDKResult<void> GetEndPose(Pose& out);

    /**
     * @brief 校验与驱动实例无关的配置。
     * @return 有效返回 SDKResult<void>::Ok()，否则返回 SDKError::INVALID_CONFIG。
     */
    SDKResult<void> CheckConfig() const;

    /**
     * @brief 启动失败时回收已打开的驱动。
     */
    void CleanupDriver();

    /**
     * @brief 周期控制线程主循环。
     */
    void Loop();

    /**
     * @brief 执行零力模式单拍重力补偿更新与下发。
     * @param state 状态缓冲；每次重力更新前由本函数重新读取并覆盖。
     * @param arm_commands 预填六个机械臂关节名的临时命令缓冲；夹爪命令由驱动保留。
     * @note 重力补偿 reset、状态读取或驱动写入失败时切回 Mode::IDLE，不停止控制线程。
     */
    void StepZeroForce(JointStateVec& state, ActuatorCmdVec& arm_commands);

    /**
     * @brief 在 SERVO_CARTESIAN 模式下更新并下发一次实时笛卡尔 QP。
     * @param state 状态缓冲；每次执行由 ReadState() 覆盖。
     * @return 本拍伺服执行结果。
     * @note 进入模式或驱动恢复后 reset 一次。reset、读取、更新或写入失败时
     *       保持当前模式并记录日志，下一周期继续尝试；写入失败后先重新 reset。
     */
    SDKResult<void> StepServoCartesian(JointStateVec& state);

    /**
     * @brief 无锁提交任务到 SPSC 队列。
     * @param task 待执行任务。
     * @return SDKResult<void>::Ok()、SDKError::NOT_STARTED 或 SDKError::QUEUE_FULL。
     */
    SDKResult<void> SubmitTask(ControlTask task);

    /**
     * @brief 提交带完成结果的异步任务。
     * @param task 执行完成后返回实际 SDKResult 的任务。
     * @return 与任务生命周期绑定的 Future。
     */
    std::future<SDKResult<void>> SubmitResultTask(ResultTask task);

    /**
     * @brief 在 worker 内检查机械臂模式。
     * @param mode 期望的机械臂模式。
     * @return 模式允许时返回 true。
     */
    bool IsMode(Mode mode) const;

    /**
     * @brief 更新机械臂模式，并在零力模式进入或离开时标记虚拟墙需要重新初始化。
     * @param mode 目标机械臂模式。
     * @note 在 worker 内调用，或在 worker 已回收后由生命周期接口调用。
     */
    void UpdateMode(Mode mode);

    /**
     * @brief 读取并校验关节状态。
     * @param state 输出状态缓冲。
     * @return 读取成功且关节数正确时返回 true。
     */
    bool ReadState(JointStateVec& state);

    /**
     * @brief 读取当前六轴位置，通过阻抗计算器生成并下发一次保持命令。
     * @param state 当前驱动状态缓冲。
     * @param arm_commands 预填六个机械臂关节名的临时命令缓冲；不写入夹爪。
     * @return 读取、计算和写入全部成功时返回 Ok，否则返回对应错误码。
     */
    SDKResult<void> HoldCurrentPosition(JointStateVec& state, ActuatorCmdVec& arm_commands);

    /**
     * @brief 通过 SDK 内部统一入口读取驱动状态。
     * @param state 输出驱动状态。
     * @return 成功为 Ok，仿真关窗为 NotStarted，其他读错误为 ReadFailed。
     */
    [[nodiscard]] bool ReadDriver(JointStateVec& state);

    /**
     * @brief 通过 SDK 内部统一入口下发驱动命令。
     * @param commands 待下发的命令缓冲。
     * @return 驱动写入成功返回 true，否则返回 false。
     */
    [[nodiscard]] bool WriteDriver(const ActuatorCmdVec& commands);

    /**
     * @brief 准备当前配置对应的 6 关节回零目标。
     * @param out 输出回零目标；成功时覆盖原值。
     * @return 目标长度或数值无效时返回 SDKError::INVALID_CONFIG，否则返回 SDKResult<void>::Ok()。
     */
    SDKResult<void> PrepareHomeTarget(std::vector<double>& out) const;

    /**
     * @brief 提交已校验参数的回零任务。
     * @param target 已校验的 6 关节回零目标。
     * @param plan 已解析的回零插值参数。
     * @return 完成 Future；提交失败时返回已完成的失败 Future。
     */
    std::future<SDKResult<void>> SubmitHome(std::vector<double> target, JointMotionPlan plan);

    /**
     * @brief 校验自碰撞避障策略并生成统一关节轨迹规划参数。
     * @param strategy 调用方传入的避障策略。
     * @param segment_count 本次规划经过的段数，必须大于 0。
     * @param plan 输出规划参数；只在成功时写入避障标志和单段时长。
     * @param field 日志字段名。
     * @return 策略无效返回 INVALID_ARGUMENT，配置未提供 SRDF 返回 INVALID_CONFIG，否则返回 Ok。
     */
    SDKResult<void> BuildCollisionPlan(const trajectory::CollisionAvoidanceStrategy& strategy,
                                       std::size_t segment_count,
                                       JointMotionPlan& plan,
                                       const char* field) const;

    /**
     * @brief 存在夹爪时将夹爪阻抗命令更新为回零目标 0.0。
     * @param state 当前驱动状态。
     * @param commands 含夹爪关节名的临时命令缓冲。
     * @return 无夹爪或更新成功返回 true；计算器出错时仅记录日志并返回 false。
     */
    bool UpdateGripperHome(const JointStateVec& state, ActuatorCmdVec& commands);

    /**
     * @brief 按时间戳执行计算器生成的关节轨迹。
     * @param state 当前驱动状态缓冲。
     * @param commands 预填受控关节名的临时命令缓冲（home_gripper 为 true 且存在夹爪时须含夹爪槽位）。
     * @param trajectory 待执行的关节轨迹。
     * @param home_gripper 为 true 且存在夹爪时每拍同步将夹爪目标更新为 0.0。
     * @return worker 仍在运行且执行成功时返回 true。
     */
    bool RunJointTrajectory(JointStateVec& state,
                            ActuatorCmdVec& commands,
                            const JointTrajectory& trajectory,
                            bool home_gripper = false);

    /**
     * @brief 按已解析策略调用 JointTrajectoryCalculator 规划并执行目标关节运动。
     * @param state 当前驱动状态缓冲。
     * @param arm_commands 预填六个机械臂关节名的临时命令缓冲。
     * @param target 目标关节位置。
     * @param plan 已解析的轨迹规划参数（collision_avoidance 选择避障计算器；segment_duration_s
     *             > 0 按指定时长规划，否则按计算器默认限值规划）。
     * @param home_gripper 为 true 且存在夹爪时构造临时 7 关节缓冲同步将夹爪回零到 0.0。
     * @return 执行成功返回 Ok()；worker 停止时返回 TASK_CANCELLED；轨迹或避障计算器失败返回
     *         对应驱动错误码（如 START_STATE_IN_COLLISION、GOAL_STATE_IN_COLLISION、
     *         TRAJECTORY_TIMEOUT、TRAJECTORY_FAILED）；其余执行失败返回 TRAJECTORY_FAILED。
     */
    SDKResult<void> RunJointMotion(JointStateVec& state,
                                   ActuatorCmdVec& arm_commands,
                                   const std::vector<double>& target,
                                   const JointMotionPlan& plan,
                                   bool home_gripper = false);

    // 构造 Config 中的默认运动学限值。
    trajectory::JointKinematicLimits DefaultKinematicLimits() const;

    // 构造时保存的配置
    Config cfg_;
    // 仿真首帧准备并启动后的结果，由 worker 通知 start()。
    std::optional<std::promise<SDKResult<void>>> sim_ready_;
    // 驱动句柄
    std::unique_ptr<detail::ArmIo> driver_;
    // start() 打开驱动后记录的实际总关节数（无夹爪为 6，含夹爪为 7），用于后续校验反馈长度
    std::size_t joint_count_{0};
    // 机械臂阻抗计算器
    arm_controller_driver::JointImpedanceCalculator impedance_;
    // 机械臂关节轨迹计算器
    arm_controller_driver::JointTrajectoryCalculator trajectory_;
    // 自碰撞避障关节轨迹计算器；仅在 joint_collision_params.srdf_xml 非空时加载
    arm_controller_driver::JointCollisionTrajectoryCalculator joint_collision_;
    // 点到点笛卡尔 IK 计算器，由控制线程使用
    arm_controller_driver::CartesianCalculator cartesian_;
    // 实时笛卡尔 QP 计算器，由控制线程在 SERVO_CARTESIAN 下逐周期使用
    arm_controller_driver::CartesianQpCalculator cartesian_qp_;
    // 笛卡尔直线轨迹计算器，由控制线程使用
    arm_controller_driver::CartesianLineTrajectoryCalculator cartesian_line_;
    // SERVO_CARTESIAN 的最新目标；控制线程独占读写
    arm_controller_driver::CartesianQpCalculatorTarget servo_cartesian_target_;
    // SERVO_CARTESIAN 的逐周期输出缓冲；控制线程独占，避免热路径反复构造缓冲
    arm_controller_driver::CartesianQpCalculatorOutput servo_cartesian_output_;
    // 下一次 SERVO_CARTESIAN 更新前是否需要 reset；仅在 worker 运行或已停止时访问
    bool servo_cartesian_needs_reset_{true};
    // 待下发实时笛卡尔目标的 Promise；仅由控制线程访问，worker 回收后的生命周期代码除外
    std::shared_ptr<PromiseState> servo_cartesian_promise_;
    // 机械臂重力补偿计算器
    arm_controller_driver::GravityCalculator gravity_;
    // 下一次进入零力模式时是否需要初始化 GravityCalculator 的虚拟墙边界
    bool gravity_needs_reset_{true};
    // 夹爪阻抗计算器
    arm_controller_driver::GripperImpedanceCalculator gripper_;
    // 机械臂模式；夹爪模式不受它影响
    std::atomic<int> mode_{static_cast<int>(Mode::IDLE)};
    // 唯一控制线程
    std::thread worker_;
    // 应用线程到控制线程的 SPSC 任务队列
    SpscQueue<ControlTask, kControlQueueCapacity> tasks_;
    // SDK 生命周期状态
    alignas(SpscQueue<ControlTask, kControlQueueCapacity>::kCacheLineSize) std::atomic<bool> running_{false};
};

}  // namespace xr
