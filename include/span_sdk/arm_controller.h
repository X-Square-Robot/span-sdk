#pragma once

/**
 * @file arm_controller.h
 * @brief 机械臂 SDK 的 ArmController 接口。
 */

#include <future>
#include <memory>
#include <string>
#include <vector>

#include <span_sdk/config.h>
#include <armcontrol/motion/arm_targets.h>
#include <armcontrol/motor/command.h>
#include <span_sdk/result.h>
#include <span_sdk/trajectory.h>

namespace xr {
struct CameraParam;

/**
 * @brief 控制器模式。
 *
 * 模式是否允许由控制线程在任务执行时检查。
 */
enum class Mode
{
    IDLE = 0,              ///< 机械臂保持当前位置；夹爪仍独立控制。
    MOVE_JOINT,            ///< 机械臂关节移动：MoveJoint / Homing 可用。
    MOVE_CARTESIAN,        ///< 笛卡尔移动：MoveCartesianPtp / MoveCartesianLine 可用。
    GRAVITY_COMPENSATION,  ///< 机械臂重力补偿（零力）；夹爪仍独立控制。
    SERVO_JOINT,           ///< 实时关节伺服：SetJointPosition 更新关节目标。
    SERVO_CARTESIAN,       ///< 实时笛卡尔伺服：持续跟踪 SetCartesianPose 的最新目标。
    PASS_THROUGH,          ///< 驱动透传：SetDriverCmd 直接将执行器命令写入驱动。
};

/**
 * @brief 机械臂 SDK 入口。
 *
 * @par 生命周期
 * @code
 * xr::ArmController arm(cfg);
 * arm.Start();                       // 打开总线、使能、启动内部唯一控制线程，模式为 Mode::IDLE
 * arm.SetMode(xr::Mode::MOVE_JOINT);
 * arm.SetJointPosition(target);      // 或者在 SetMode 之后调用 MoveJoint / Homing
 * arm.Stop();                        // 失能，保留总线
 * arm.Close();                       // 关闭总线
 * @endcode
 *
 * @par 线程模型
 * Start() 创建一个控制线程。线程按控制频率周期醒来并执行本拍开始时已就绪的任务；
 * 运动任务按自己的目标完成计算器 update 和驱动 write。SERVO_CARTESIAN
 * 在该模式持续期间每个周期读取反馈并下发实时笛卡尔 QP 指令。
 * SetMode() / SetJointPosition() / SetCartesianPose() / SetDriverCmd() / MoveJoint() /
 * MoveCartesianPtp() / MoveCartesianLine() / Homing() / SetGripperTarget() 只把任务提交到
 * SPSC 无锁队列后立即返回；控制线程按 FIFO 执行任务。
 * GetJointStates() 和 GetEndPose() 在调用者线程直接读驱动，不经过控制线程。
 *
 * @note 使用独立线程查询状态时，应先结束并等待查询线程，再调用 Stop/Close 或析构。
 * @note 生命周期接口（Start/ResetDriver/Stop/Close）和析构不能在多个线程里并发调用。
 *       任务提交接口是单生产者模型：SetMode() / SetJointPosition() /
 *       SetCartesianPose() / SetDriverCmd() / MoveJoint() / MoveCartesianPtp() /
 *       MoveCartesianLine() / Homing() / SetGripperTarget() 必须由同一个应用线程调用；
 *       GetJointStates() / GetEndPose() 可以由另一个线程调用。
 */
class SPAN_SDK_API ArmController
{
   public:
    /**
     * @brief 构造控制器。
     * @param config 控制器配置，只保存，不加载驱动资源。
     */
    explicit ArmController(Config config);

    /**
     * @brief 析构控制器，停止控制线程并关闭驱动资源。
     */
    ~ArmController();

    // ArmController 独占 PIMPL，禁止拷贝和移动，避免误复制控制线程。
    ArmController(const ArmController&) = delete;
    ArmController& operator=(const ArmController&) = delete;
    ArmController(ArmController&&) = delete;
    ArmController& operator=(ArmController&&) = delete;

    /**
     * @brief 启动驱动、使能电机（MIT 模式）、加载控制器并启动控制线程。
     * @return 成功返回 SDKResult<void>::Ok()；失败返回对应错误码。
     * @note 成功后模式为 Mode::IDLE，并保持启动时的姿态。
     */
    SDKResult<void> Start();

    /**
     * @brief 停止 SDK 内部线程并调用驱动恢复，用于电机保护解除或 CAN 设备重新连接。
     * @return 成功返回 SDKResult<void>::Ok()；控制器未启动返回 SDKError::NOT_STARTED；
     *         驱动恢复失败返回驱动的具体错误；仿真后端返回 SDKError::UNSUPPORTED_ENDPOINT。
     * @note 调用期间 SDK 控制线程暂停，返回前控制线程恢复运行；
     *       成功时保留进入前的机械臂模式，失败时切回 Mode::IDLE。
     *       方法与生命周期接口具有相同并发约束，不能与 Start/Stop/Close、析构、
     *       GetJointStates/GetEndPose 或其他 ResetDriver 调用并发。
     */
    SDKResult<void> ResetDriver();

    /**
     * @brief 停止控制线程并让驱动失能，保留总线。
     * @return 成功返回 SDKResult<void>::Ok()；失败返回对应错误码。
     * @note 可以重复调用；控制线程最多在一个控制周期后退出。
     */
    SDKResult<void> Stop();

    /**
     * @brief 关闭总线。
     * @return 成功返回 SDKResult<void>::Ok()；失败返回对应错误码。
     * @note Stop() 之后调用。再次 Start() 会重新打开总线；可以重复调用。
     */
    SDKResult<void> Close();

    /**
     * @brief 查询 SDK 生命周期状态。
     * @return 已启动返回 true，否则返回 false。
     * @note 只反映 SDK 生命周期，不表示当前模式，也不表示电机是否真的在动。
     */
    bool IsRunning() const;

    /**
     * @brief 查询控制线程最后成功执行的模式。
     * @return 最后成功执行的模式。
     * @note 已提交但尚未执行的模式切换不会反映在返回值中。
     */
    Mode GetMode() const;

    /**
     * @brief 切换机械臂控制器状态（1~6 关节）。
     * @param mode 目标模式，支持 Mode::IDLE、Mode::MOVE_JOINT、Mode::MOVE_CARTESIAN、
     *             Mode::GRAVITY_COMPENSATION、Mode::SERVO_JOINT、Mode::SERVO_CARTESIAN
     *             和 Mode::PASS_THROUGH。
     * @return 完成 Future；get() 返回模式切换及保持命令下发的实际执行结果。未启动返回
     *         SDKError::NOT_STARTED；队列满返回
     *         SDKError::QUEUE_FULL；保持命令读/写/计算失败返回对应错误码；
     *         队列清空或停止时返回 SDKError::TASK_CANCELLED。
     * @note 切到 Mode::SERVO_CARTESIAN 时控制线程会 reset 一次
     *       CartesianQpCalculator；reset 失败时保持当前模式、记录 SDK 日志并重试。
     *       每次实际切换模式后都会读取当前六轴位置，并通过
     *       JointImpedanceCalculator 向驱动发送一次保持命令。
     *       只切换机械臂计算器；夹爪阻抗控制不受影响。
     */
    std::future<SDKResult<void>> SetMode(Mode mode);

    /**
     * @brief 设置关节目标。
     * @param target 6 个机械臂关节目标位置。
     * @return 完成 Future；get() 返回任务实际执行结果。参数长度或数值无效返回
     *         SDKError::INVALID_ARGUMENT；未启动返回 SDKError::NOT_STARTED；
     *         队列满返回 SDKError::QUEUE_FULL；控制线程未处于 Mode::SERVO_JOINT 返回
     *         SDKError::MODE_SWITCH_FAILED；读驱动失败返回 SDKError::READ_FAILED；
     *         写驱动失败返回 SDKError::WRITE_FAILED；计算器错误返回对应错误码；
     *         队列清空或停止时返回 SDKError::TASK_CANCELLED。
     * @note 提交后返回 Future；控制线程只在 Mode::SERVO_JOINT 下执行该任务。
     */
    std::future<SDKResult<void>> SetJointPosition(const std::vector<double>& target);

    /**
     * @brief 更新实时笛卡尔末端目标位姿。
     * @param target 目标末端位姿。
     * @return 完成 Future；get() 返回本次实时伺服步进的实际执行结果。位姿无效返回
     *         SDKError::INVALID_ARGUMENT；未启动返回 SDKError::NOT_STARTED；
     *         队列满返回 SDKError::QUEUE_FULL；控制线程未处于 Mode::SERVO_CARTESIAN 返回
     *         SDKError::MODE_SWITCH_FAILED；读驱动失败返回 SDKError::READ_FAILED；
     *         写驱动失败返回 SDKError::WRITE_FAILED；QP 重置失败返回
     *         SDKError::SERVO_CARTESIAN_RESET_FAILED；QP 更新失败返回
     *         SDKError::SERVO_CARTESIAN_UPDATE_FAILED；
     *         队列清空或停止时返回 SDKError::TASK_CANCELLED。
     * @note 任务提交后立即返回。控制线程在 Mode::SERVO_CARTESIAN 下按 frequency_hz 每周期执行
     *       read -> CartesianQpCalculator::update -> write，不做轨迹插值。若上一目标尚未执行
     *       就被新目标覆盖，其 Future 返回 is_success=true、error=SERVO_TARGET_SUPERSEDED；
     *       控制线程只下发最新目标。
     */
    std::future<SDKResult<void>> SetCartesianPose(const arm_controller_driver::Pose& target);

    /**
     * @brief 在驱动透传模式下直接下发一条执行器命令。
     * @param command 执行器命令，关节名必须由当前驱动识别。
     * @return 完成 Future；get() 返回任务实际执行结果。命令字段无效返回
     *         SDKError::INVALID_ARGUMENT；未启动返回 SDKError::NOT_STARTED；
     *         队列满返回 SDKError::QUEUE_FULL；控制线程未处于 Mode::PASS_THROUGH 返回
     *         SDKError::MODE_SWITCH_FAILED；写驱动失败返回 SDKError::WRITE_FAILED；
     *         队列清空或停止时返回 SDKError::TASK_CANCELLED。
     * @note 任务提交后立即返回。控制线程只在 Mode::PASS_THROUGH 下执行，不经过轨迹、
     *       笛卡尔或阻抗计算，直接调用驱动 write。命令合法性由驱动最终校验。
     */
    std::future<SDKResult<void>> SetDriverCmd(const arm_controller_driver::ActuatorCommand& command);

    /**
     * @brief 从当前位姿求笛卡尔逆解，再按 Config 默认关节运动学限值移动到目标位姿。
     * @param target 目标末端位姿。
     * @return 完成 Future；get() 返回实际执行结果。位姿无效返回
     *         SDKError::INVALID_ARGUMENT；默认运动学限值关闭时返回 SDKError::INVALID_CONFIG；
     *         控制线程只在 Mode::MOVE_CARTESIAN 下执行该任务。
     */
    std::future<SDKResult<void>> MoveCartesianPtp(const arm_controller_driver::Pose& target);

    /**
     * @brief 从当前位姿求笛卡尔逆解，再按时间约束移动到目标位姿。
     * @param target 目标末端位姿。
     * @param strategy 时间约束策略。
     * @return 完成 Future；get() 返回实际执行结果。位姿或移动时间无效返回
     *         SDKError::INVALID_ARGUMENT；
     *         控制线程只在 Mode::MOVE_CARTESIAN 下执行该任务。
     */
    std::future<SDKResult<void>> MoveCartesianPtp(const arm_controller_driver::Pose& target,
                                     const trajectory::TimeLimitedStrategy& strategy);

    /**
     * @brief 从当前位姿求笛卡尔逆解，再按显式运动学限值移动到目标位姿。
     * @param target 目标末端位姿。
     * @param strategy 运动学约束策略。
     * @return 完成 Future；get() 返回实际执行结果。位姿或运动学限值无效返回
     *         SDKError::INVALID_ARGUMENT；
     *         控制线程只在 Mode::MOVE_CARTESIAN 下执行该任务。
     */
    std::future<SDKResult<void>> MoveCartesianPtp(const arm_controller_driver::Pose& target,
                                     const trajectory::KinematicLimitedStrategy& strategy);

    /**
     * @brief 求笛卡尔逆解后，使用自碰撞避障策略移动到目标位姿。
     * @param target 目标末端位姿。
     * @param strategy 自碰撞避障策略；`DurationS() == 0.0` 时按
     *                 `Config::joint_collision_params` 的 `default_max_vel` 和
     *                 `default_max_acc` 自动时间参数化；大于 `0.0` 时直接按指定总时长生成轨迹，
     *                 优先满足指定时长，不再施加上述速度/加速度运动学限制。
     * @return 完成 Future；位姿或策略无效返回 SDKError::INVALID_ARGUMENT；
     *         Config 未提供避障 SRDF 返回 SDKError::INVALID_CONFIG；配置有效但未启动返回
     *         SDKError::NOT_STARTED；起点或目标自碰撞分别返回
     *         SDKError::START_STATE_IN_COLLISION、SDKError::GOAL_STATE_IN_COLLISION，
     *         规划超过总时间预算返回 SDKError::TRAJECTORY_TIMEOUT；
     *         控制线程只在 Mode::MOVE_CARTESIAN 下执行该任务。
     */
    std::future<SDKResult<void>> MoveCartesianPtp(const arm_controller_driver::Pose& target,
                                                  const trajectory::CollisionAvoidanceStrategy& strategy);

    /**
     * @brief 规划并执行一段笛卡尔直线轨迹。
     * @param target 位姿终点及本段末端线速度、角速度和加速度约束。
     * @return 完成 Future；get() 返回实际执行结果。目标无效返回 SDKError::INVALID_ARGUMENT；
     *         控制线程只在 Mode::MOVE_CARTESIAN 下执行该任务。
     * @note 直线计算器输出已带时间戳的关节轨迹，并负责其运动学约束。
     */
    std::future<SDKResult<void>> MoveCartesianLine(const arm_controller_driver::CartesianLineTrajectoryCalculatorTarget& target);

    /**
     * @brief 逐段规划并执行多段笛卡尔直线轨迹。
     * @param targets 每段终点及其末端速度和加速度约束。
     * @return 完成 Future；get() 返回实际执行结果。空目标无效返回 SDKError::INVALID_ARGUMENT；
     *         控制线程只在 Mode::MOVE_CARTESIAN 下执行该任务。
     * @note 每段都从最新反馈重新规划，上一段结束后立即开始下一段，不插入末点保持。
     */
    std::future<SDKResult<void>> MoveCartesianLine(
        const std::vector<arm_controller_driver::CartesianLineTrajectoryCalculatorTarget>& targets);

    /**
     * @brief 设置夹爪目标。
     * @param target 夹爪关节位置。
     * @return 完成 Future；get() 返回任务实际执行结果。参数无效返回 SDKError::INVALID_ARGUMENT；
     *         未启动返回 SDKError::NOT_STARTED；无夹爪配置返回 SDKError::INVALID_CONFIG；
     *         队列满返回 SDKError::QUEUE_FULL；读驱动失败返回 SDKError::READ_FAILED；
     *         写驱动失败返回 SDKError::WRITE_FAILED；夹爪计算器更新失败返回
     *         SDKError::GRIPPER_UPDATE_FAILED；队列清空或停止时返回 SDKError::TASK_CANCELLED。
     * @note 夹爪与机械臂模式独立；任务提交后立即返回，控制线程只下发夹爪命令，不重发已有机械臂目标。
     */
    std::future<SDKResult<void>> SetGripperTarget(double target);

    /**
     * @brief 切换到零力模式。
     * @return 完成 Future；get() 返回模式切换及保持命令下发的实际执行结果。
     * @note 等价于 SetMode(Mode::GRAVITY_COMPENSATION)。进入该模式后，控制线程每个周期
     *       通过 GravityCalculator 更新并下发机械臂重力补偿命令；夹爪控制不受影响。
     */
    std::future<SDKResult<void>> SwitchToZeroForceMode();

    /**
     * @brief 使用 Config 默认运动学限值移动到单个 6 关节目标。
     * @param target 6 个机械臂关节目标位置。
     * @return 完成 Future；get() 返回任务实际执行结果。参数错误、未启动、队列满或
     *         默认运动学限值关闭时返回一个已完成的失败 Future。
     * @note 队列在任务执行前被清空时，Future 返回 SDKError::TASK_CANCELLED。
     */
    std::future<SDKResult<void>> MoveJoint(const std::vector<double>& target);

    /**
     * @brief 使用 Config 默认运动学限值执行多点位移动。
     * @param waypoints 6 个机械臂关节的目标点序列。
     * @return 完成 Future；get() 返回实际执行结果。默认运动学限值关闭时返回
     *         SDKError::INVALID_CONFIG。
     */
    std::future<SDKResult<void>> MoveJoint(const std::vector<std::vector<double>>& waypoints);

    /**
     * @brief 使用时间约束移动到单个 6 关节目标。
     * @param target 6 个机械臂关节目标位置。
     * @param strategy 时间约束策略。
     * @return 完成 Future；get() 返回实际执行结果。移动时间无效返回 SDKError::INVALID_ARGUMENT。
     */
    std::future<SDKResult<void>> MoveJoint(const std::vector<double>& target, const trajectory::TimeLimitedStrategy& strategy);

    /**
     * @brief 使用时间约束执行多点位移动。
     * @param waypoints 6 个机械臂关节的目标点序列。
     * @param strategy 时间约束策略；总时长在各 waypoint 间均分。
     * @return 完成 Future；get() 返回实际执行结果。移动时间无效返回 SDKError::INVALID_ARGUMENT。
     */
    std::future<SDKResult<void>> MoveJoint(const std::vector<std::vector<double>>& waypoints,
                     const trajectory::TimeLimitedStrategy& strategy);

    /**
     * @brief 使用显式运动学限值移动到单个 6 关节目标。
     * @param target 6 个机械臂关节目标位置。
     * @param strategy 运动学约束策略。
     * @return 完成 Future；get() 返回实际执行结果。运动学限值无效返回 SDKError::INVALID_ARGUMENT。
     */
    std::future<SDKResult<void>> MoveJoint(const std::vector<double>& target, const trajectory::KinematicLimitedStrategy& strategy);

    /**
     * @brief 使用显式运动学限值执行多点位移动。
     * @param waypoints 6 个机械臂关节的目标点序列。
     * @param strategy 运动学约束策略。
     * @return 完成 Future；get() 返回实际执行结果。运动学限值无效返回 SDKError::INVALID_ARGUMENT。
     */
    std::future<SDKResult<void>> MoveJoint(const std::vector<std::vector<double>>& waypoints,
                     const trajectory::KinematicLimitedStrategy& strategy);

    /**
     * @brief 使用自碰撞避障策略移动到单个 6 关节目标。
     * @param target 6 个机械臂关节目标位置。
     * @param strategy 自碰撞避障策略；`DurationS() == 0.0` 时按
     *                 `Config::joint_collision_params` 的 `default_max_vel` 和
     *                 `default_max_acc` 自动时间参数化；大于 `0.0` 时直接按指定总时长生成轨迹，
     *                 优先满足指定时长，不再施加上述速度/加速度运动学限制。
     * @return 完成 Future；参数无效返回 SDKError::INVALID_ARGUMENT，未提供避障 SRDF 返回
     *         SDKError::INVALID_CONFIG，配置有效但未启动返回 SDKError::NOT_STARTED，起点或目标
     *         自碰撞分别返回 SDKError::START_STATE_IN_COLLISION、
     *         SDKError::GOAL_STATE_IN_COLLISION，规划超过总时间预算返回
     *         SDKError::TRAJECTORY_TIMEOUT；
     *         控制线程只在 Mode::MOVE_JOINT 下执行。
     */
    std::future<SDKResult<void>> MoveJoint(const std::vector<double>& target,
                                           const trajectory::CollisionAvoidanceStrategy& strategy);

    /**
     * @brief 使用自碰撞避障策略执行多点位移动。
     * @param waypoints 6 个机械臂关节的目标点序列。
     * @param strategy 自碰撞避障策略；`DurationS() == 0.0` 时按
     *                 `Config::joint_collision_params` 的 `default_max_vel` 和
     *                 `default_max_acc` 自动时间参数化；大于 `0.0` 时直接按指定总时长生成轨迹，
     *                 总时长在各 waypoint 间均分，优先满足指定时长，不再施加上述速度/加速度
     *                 运动学限制。
     * @return 完成 Future；参数无效返回 SDKError::INVALID_ARGUMENT，未提供避障 SRDF 返回
     *         SDKError::INVALID_CONFIG，配置有效但未启动返回 SDKError::NOT_STARTED，起点或目标
     *         自碰撞分别返回 SDKError::START_STATE_IN_COLLISION、
     *         SDKError::GOAL_STATE_IN_COLLISION，规划超过总时间预算返回
     *         SDKError::TRAJECTORY_TIMEOUT；
     *         控制线程只在 Mode::MOVE_JOINT 下执行。
     */
    std::future<SDKResult<void>> MoveJoint(const std::vector<std::vector<double>>& waypoints,
                                           const trajectory::CollisionAvoidanceStrategy& strategy);

    /**
     * @brief 使用 Config 默认运动学限值回零。
     * @return 完成 Future；get() 返回实际执行结果。默认运动学限值未启用返回
     *         SDKError::INVALID_CONFIG。
     * @note 任务执行期间强制使用 Mode::MOVE_JOINT，存在夹爪时同步回零夹爪至 0.0，结束后恢复进入前的模式。
     */
    std::future<SDKResult<void>> Homing();

    /**
     * @brief 使用时间约束回零。
     * @param strategy 时间约束策略。
     * @return 完成 Future；get() 返回实际执行结果。移动时间无效返回 SDKError::INVALID_ARGUMENT。
     * @note 任务执行期间强制使用 Mode::MOVE_JOINT，存在夹爪时同步回零夹爪至 0.0，结束后恢复进入前的模式。
     */
    std::future<SDKResult<void>> Homing(const trajectory::TimeLimitedStrategy& strategy);

    /**
     * @brief 使用显式运动学限值回零。
     * @param strategy 运动学约束策略。
     * @return 完成 Future；get() 返回实际执行结果。运动学限值无效返回 SDKError::INVALID_ARGUMENT。
     * @note 任务执行期间强制使用 Mode::MOVE_JOINT，存在夹爪时同步回零夹爪至 0.0，结束后恢复进入前的模式。
     */
    std::future<SDKResult<void>> Homing(const trajectory::KinematicLimitedStrategy& strategy);

    /**
     * @brief 使用自碰撞避障策略回零。
     * @param strategy 自碰撞避障策略；`DurationS() == 0.0` 时按
     *                 `Config::joint_collision_params` 的 `default_max_vel` 和
     *                 `default_max_acc` 自动时间参数化；大于 `0.0` 时直接按指定总时长生成轨迹，
     *                 优先满足指定时长，不再施加上述速度/加速度运动学限制。
     * @return 完成 Future；策略无效返回 SDKError::INVALID_ARGUMENT，未提供避障 SRDF 返回
     *         SDKError::INVALID_CONFIG，配置有效但未启动返回 SDKError::NOT_STARTED，起点或目标
     *         自碰撞分别返回 SDKError::START_STATE_IN_COLLISION、
     *         SDKError::GOAL_STATE_IN_COLLISION，规划超过总时间预算返回
     *         SDKError::TRAJECTORY_TIMEOUT。
     * @note 任务执行期间强制使用 Mode::MOVE_JOINT，存在夹爪时同步回零夹爪至 0.0。
     */
    std::future<SDKResult<void>> Homing(const trajectory::CollisionAvoidanceStrategy& strategy);

    /**
     * @brief 读取驱动最新状态。
     * @param out 输出关节状态。
     * @return 成功返回 SDKResult<void>::Ok()；未启动或仿真关窗返回 SDKError::NOT_STARTED；驱动读取失败返回 SDKError::READ_FAILED。
     *       仿真控制线程异常停止时，返回故障结果，直到显式 Stop 或重新启动。
     * @note 在调用者线程直接读驱动，结果写入 out。
     */
    SDKResult<void> GetJointStates(std::vector<arm_controller_driver::JointState>& out);

    /**
     * @brief 读取当前关节反馈并查询当前末端位姿。
     * @param out 输出当前末端位姿；失败时保持不变。
     * @return 成功返回 SDKResult<void>::Ok()；未启动返回 SDKError::NOT_STARTED；
     *         驱动读取错误返回 SDKError::READ_FAILED；运动学失败返回对应错误码。
     * @note 在调用者线程同步执行，不进入控制队列，也不要求处于 Mode::MOVE_CARTESIAN；
     *       复用控制线程点位计算器的正运动学接口。
     */
    SDKResult<void> GetEndPose(arm_controller_driver::Pose& out);

    /**
     * @brief 获取底层驱动生效的关节名列表。
     * @return 驱动打开后的关节名列表（顺序与状态反馈一致）；驱动未打开或关闭后返回空列表。
     */
    std::vector<std::string> JointNames() const;

    /**
     * @brief 获取当前控制器配置中的 URDF XML 字符串。
     * @return 构造控制器时传入的 Config::arm.urdf_xml 常引用。
     */
    const std::string& GetUrdfXml() const;

   private:
    friend SPAN_SDK_API SDKResult<void> ConfigureSimulationCamera(CameraParam&, const ArmController&, const std::string&);
    class Impl;
    // 隐藏驱动、计算器、控制线程和状态机细节的 PIMPL 实现
    std::unique_ptr<Impl> impl_;
};

}  // namespace xr
