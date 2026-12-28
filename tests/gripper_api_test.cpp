// 不依赖硬件的夹爪 API 流程：固定 7 关节配置、未启动错误码和配置透传。
#include <cstdio>
#include <cstring>
#include <chrono>
#include <limits>
#include <type_traits>
#include <vector>

#include <span_sdk/arm_controller.h>

namespace {

// 插值策略只用于重载选择；实现中没有虚函数表或继承体系。
static_assert(!std::is_polymorphic_v<xr::trajectory::TimeLimitedStrategy>,
              "time-limited strategy must remain a value type");
static_assert(!std::is_polymorphic_v<xr::trajectory::KinematicLimitedStrategy>,
              "kinematic-limited strategy must remain a value type");
static_assert(!std::is_polymorphic_v<xr::trajectory::CollisionAvoidanceStrategy>,
              "collision-avoidance strategy must remain a value type");
static_assert(static_cast<int>(arm_controller_driver::MotorStatus::kCommLost) == 0xFF,
              "arm_control v0.2.2 CommLost status must be preserved");
static_assert(static_cast<int>(arm_controller_driver::MotorStatus::kDeviceDisconnected) == 0xFE,
              "arm_control v0.2.2 DeviceDisconnected status must be preserved");
static_assert(static_cast<int>(arm_controller_driver::Error::kSafetyDeviceDisconnected) == 106,
              "arm_control v0.2.2 SafetyDeviceDisconnected error must be preserved");
static_assert(static_cast<int>(arm_controller_driver::Error::kStartStateInCollision) == 19 &&
                  static_cast<int>(arm_controller_driver::Error::kGoalStateInCollision) == 20 &&
                  static_cast<int>(arm_controller_driver::Error::kTrajectoryTimeout) == 21,
              "arm_control collision and timeout errors must be preserved");
static_assert(static_cast<std::uint32_t>(xr::SDKError::START_STATE_IN_COLLISION) ==
                      static_cast<std::uint32_t>(arm_controller_driver::Error::kStartStateInCollision) &&
                  static_cast<std::uint32_t>(xr::SDKError::GOAL_STATE_IN_COLLISION) ==
                      static_cast<std::uint32_t>(arm_controller_driver::Error::kGoalStateInCollision) &&
                  static_cast<std::uint32_t>(xr::SDKError::TRAJECTORY_TIMEOUT) ==
                      static_cast<std::uint32_t>(arm_controller_driver::Error::kTrajectoryTimeout),
              "SDKError driver codes must match arm_control error values");

bool Check(bool condition, const char* message)
{
    if (condition) return true;
    std::fprintf(stderr, "check failed: %s\n", message);
    return false;
}

bool IsOk(const xr::SDKResult<void>& result)
{
    return result.is_success && !result.error.has_value();
}

bool IsErr(const xr::SDKResult<void>& result, xr::SDKError expected)
{
    return !result.is_success && result.error == expected;
}

bool IsReadyErr(std::future<xr::SDKResult<void>> future, xr::SDKError expected)
{
    return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready &&
           IsErr(future.get(), expected);
}

}  // namespace

int main()
{
    // 验证 SDKResult<T> 通用模板和 SDKResult<void> 特化语义。
    const auto int_ok = xr::SDKResult<int>::Ok(42);
    if (!Check(int_ok.is_success && int_ok.data == 42 && !int_ok.error.has_value(),
               "SDKResult<int>::Ok must populate data without error")) return 1;
    const auto int_err = xr::SDKResult<int>::Err(xr::SDKError::INVALID_ARGUMENT);
    if (!Check(!int_err.is_success && !int_err.data.has_value() && int_err.error == xr::SDKError::INVALID_ARGUMENT,
               "SDKResult<int>::Err must populate error without data")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKResult<void>::Ok()), "OK") == 0,
               "ErrorInfo(SDKResult::Ok) must return OK")) return 1;

    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::QUEUE_FULL), "QUEUE_FULL") == 0,
               "ErrorInfo must map known error")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::TRAJECTORY_FAILED), "TRAJECTORY_FAILED") == 0,
               "ErrorInfo must map trajectory failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::READ_FAILED), "READ_FAILED") == 0,
               "ErrorInfo must map driver read failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::WRITE_FAILED), "WRITE_FAILED") == 0,
               "ErrorInfo must map driver write failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::RESET_IN_PROGRESS), "RESET_IN_PROGRESS") == 0,
               "ErrorInfo must map reset progress")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::RESET_FAILED), "RESET_FAILED") == 0,
               "ErrorInfo must map reset failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::JOINT_UNAVAILABLE), "JOINT_UNAVAILABLE") == 0,
               "ErrorInfo must map unavailable joint")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::START_STATE_IN_COLLISION),
                           "START_STATE_IN_COLLISION") == 0 &&
                   std::strcmp(xr::ErrorInfo(xr::SDKError::GOAL_STATE_IN_COLLISION),
                               "GOAL_STATE_IN_COLLISION") == 0 &&
                   std::strcmp(xr::ErrorInfo(xr::SDKError::TRAJECTORY_TIMEOUT),
                               "TRAJECTORY_TIMEOUT") == 0,
               "ErrorInfo must map collision and timeout errors")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::SAFETY_POSITION_TRACKING_LOST),
                           "SAFETY_POSITION_TRACKING_LOST") == 0,
               "ErrorInfo must map safety tracking failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::SAFETY_POSITION_LIMIT_EXCEEDED),
                           "SAFETY_POSITION_LIMIT_EXCEEDED") == 0,
               "ErrorInfo must map safety limit failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::SAFETY_MOTOR_FAULT), "SAFETY_MOTOR_FAULT") == 0,
               "ErrorInfo must map safety motor fault")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::SAFETY_COMMUNICATION_LOST),
                           "SAFETY_COMMUNICATION_LOST") == 0,
               "ErrorInfo must map safety communication failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::SAFETY_MODE_SWITCH_FAILED),
                           "SAFETY_MODE_SWITCH_FAILED") == 0,
               "ErrorInfo must map safety mode failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::SAFETY_DEVICE_DISCONNECTED),
                           "SAFETY_DEVICE_DISCONNECTED") == 0,
               "ErrorInfo must map safety device disconnection")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::TASK_CANCELLED), "TASK_CANCELLED") == 0,
               "ErrorInfo must map asynchronous task cancellation")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::SERVO_CARTESIAN_RESET_FAILED),
                           "SERVO_CARTESIAN_RESET_FAILED") == 0,
               "ErrorInfo must map servo Cartesian reset failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::SERVO_CARTESIAN_UPDATE_FAILED),
                           "SERVO_CARTESIAN_UPDATE_FAILED") == 0,
               "ErrorInfo must map servo Cartesian update failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::GRIPPER_UPDATE_FAILED),
                           "GRIPPER_UPDATE_FAILED") == 0,
               "ErrorInfo must map gripper update failure")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::SERVO_TARGET_SUPERSEDED),
                           "SERVO_TARGET_SUPERSEDED") == 0,
               "ErrorInfo must map superseded servo target")) return 1;
    if (!Check(std::strcmp(xr::ErrorInfo(static_cast<xr::SDKError>(0xFFFF)), "UNKNOWN") == 0,
               "ErrorInfo must map unknown error")) return 1;

    xr::Config config;
    config.arm_params.joint_names = {"arm_joint1", "arm_joint2", "arm_joint3",
                                     "arm_joint4", "arm_joint5", "arm_joint6"};
    config.arm_params.kp = {400, 400, 400, 66, 33, 30};
    config.arm_params.kd = {20, 20, 20, 0.8, 0.8, 1.0};
    config.gravity_params.joint_names = config.arm_params.joint_names;
    config.gripper_params.joint_name = "gripper";
    config.gripper_params.kp = 6.0;
    config.gripper_params.kd = 0.1;

    xr::ArmController arm(config);
    if (!Check(!arm.IsRunning(), "new controller must not be running")) return 1;
    if (!Check(arm.GetMode() == xr::Mode::IDLE, "new controller mode must be IDLE")) return 1;
    if (!Check(arm.JointNames().empty(), "joint names before start must be empty")) return 1;

    if (!Check(IsReadyErr(arm.SetMode(xr::Mode::MOVE_JOINT), xr::SDKError::NOT_STARTED),
               "set mode before start must return a ready NOT_STARTED Future")) return 1;
    if (!Check(IsReadyErr(arm.SetMode(xr::Mode::SERVO_JOINT), xr::SDKError::NOT_STARTED),
               "servo joint mode before start must return a ready NOT_STARTED Future")) return 1;
    if (!Check(IsReadyErr(arm.SetMode(xr::Mode::SERVO_CARTESIAN), xr::SDKError::NOT_STARTED),
               "servo Cartesian mode before start must return a ready NOT_STARTED Future")) return 1;
    if (!Check(IsReadyErr(arm.SetMode(xr::Mode::PASS_THROUGH), xr::SDKError::NOT_STARTED),
               "pass-through mode before start must return a ready NOT_STARTED Future")) return 1;
    if (!Check(IsErr(arm.ResetDriver(), xr::SDKError::NOT_STARTED),
               "reset driver before start must return NOT_STARTED")) return 1;
    if (!Check(IsReadyErr(arm.SwitchToZeroForceMode(), xr::SDKError::NOT_STARTED),
               "switch to zero force before start must return a ready NOT_STARTED Future")) return 1;
    if (!Check(IsReadyErr(arm.SetGripperTarget(0.0), xr::SDKError::NOT_STARTED),
               "gripper target before start must return a ready NOT_STARTED Future")) return 1;
    if (!Check(IsReadyErr(arm.SetGripperTarget(std::numeric_limits<double>::quiet_NaN()),
                          xr::SDKError::INVALID_ARGUMENT),
               "non-finite gripper target must return a ready INVALID_ARGUMENT Future")) return 1;
    if (!Check(IsReadyErr(arm.SetJointPosition(std::vector<double>(6, 0.0)), xr::SDKError::NOT_STARTED),
               "joint target before start must return a ready NOT_STARTED Future")) return 1;
    if (!Check(IsReadyErr(arm.SetJointPosition(std::vector<double>(7, 0.0)), xr::SDKError::INVALID_ARGUMENT),
               "invalid joint target count must return a ready INVALID_ARGUMENT Future")) return 1;
    arm_controller_driver::ActuatorCommand command;
    command.joint_name = "arm_joint1";
    if (!Check(IsReadyErr(arm.SetDriverCmd(command), xr::SDKError::NOT_STARTED),
               "driver command before start must return a ready NOT_STARTED Future")) return 1;
    command.joint_name.clear();
    if (!Check(IsReadyErr(arm.SetDriverCmd(command), xr::SDKError::INVALID_ARGUMENT),
               "driver command with empty joint name must return a ready INVALID_ARGUMENT Future")) return 1;
    if (!Check(IsErr(arm.MoveJoint({std::vector<double>(6, 0.0)}, xr::trajectory::TimeLimitedStrategy(0.1)).get(),
                     xr::SDKError::NOT_STARTED),
               "move before start must complete with NOT_STARTED"))
        return 1;
    if (!Check(IsErr(arm.MoveJoint(std::vector<double>(6, 0.0), xr::trajectory::TimeLimitedStrategy(0.1)).get(),
                     xr::SDKError::NOT_STARTED),
               "explicit time strategy before start must complete with NOT_STARTED"))
        return 1;
    if (!Check(IsReadyErr(arm.MoveJoint(std::vector<double>(6, 0.0)), xr::SDKError::NOT_STARTED),
               "default kinematic move before start must return a ready failed Future"))
        return 1;
    const std::vector<std::vector<double>> waypoints{std::vector<double>(6, 0.0),
                                                     std::vector<double>(6, 0.1)};
    if (!Check(IsErr(arm.MoveJoint(waypoints).get(), xr::SDKError::NOT_STARTED),
               "default multi-waypoint move before start must complete with NOT_STARTED"))
        return 1;
    if (!Check(IsErr(arm.MoveJoint(waypoints, xr::trajectory::TimeLimitedStrategy(0.2)).get(),
                     xr::SDKError::NOT_STARTED),
               "time-limited multi-waypoint move before start must complete with NOT_STARTED"))
        return 1;
    xr::trajectory::JointKinematicLimits valid_limits{
        config.arm_params.joint_names, config.max_vel, config.max_acc, config.max_jerk};
    const xr::trajectory::KinematicLimitedStrategy valid_kinematic_strategy(valid_limits);
    if (!Check(IsErr(arm.MoveJoint(std::vector<double>(6, 0.0), valid_kinematic_strategy).get(),
                     xr::SDKError::NOT_STARTED),
               "explicit kinematic strategy before start must complete with NOT_STARTED"))
        return 1;
    if (!Check(IsErr(arm.MoveJoint(waypoints, valid_kinematic_strategy).get(), xr::SDKError::NOT_STARTED),
               "kinematic multi-waypoint move before start must complete with NOT_STARTED"))
        return 1;
    xr::trajectory::JointKinematicLimits invalid_limits;
    invalid_limits.joint_names = config.arm_params.joint_names;
    if (!Check(IsErr(arm.MoveJoint(std::vector<double>(6, 0.0),
                                   xr::trajectory::KinematicLimitedStrategy(invalid_limits))
                         .get(),
                     xr::SDKError::INVALID_ARGUMENT),
               "invalid kinematic limits must be rejected"))
        return 1;
    if (!Check(IsErr(arm.Homing().get(), xr::SDKError::NOT_STARTED),
               "homing before start must complete with NOT_STARTED")) return 1;
    if (!Check(IsErr(arm.Homing(xr::trajectory::TimeLimitedStrategy(0.1)).get(), xr::SDKError::NOT_STARTED),
               "homing with strategy before start must complete with NOT_STARTED")) return 1;
    if (!Check(IsErr(arm.Homing(valid_kinematic_strategy).get(), xr::SDKError::NOT_STARTED),
               "homing with kinematic strategy before start must complete with NOT_STARTED")) return 1;
    const xr::trajectory::CollisionAvoidanceStrategy collision_strategy;
    if (!Check(IsReadyErr(arm.MoveJoint(std::vector<double>(6, 0.0), collision_strategy),
                          xr::SDKError::INVALID_CONFIG),
               "collision move without SRDF must return INVALID_CONFIG")) return 1;
    if (!Check(IsReadyErr(arm.MoveJoint(waypoints, collision_strategy), xr::SDKError::INVALID_CONFIG),
               "multi-waypoint collision move without SRDF must return INVALID_CONFIG")) return 1;
    if (!Check(IsReadyErr(arm.MoveCartesianPtp(arm_controller_driver::Pose{}, collision_strategy),
                          xr::SDKError::INVALID_CONFIG),
               "collision Cartesian move without SRDF must return INVALID_CONFIG")) return 1;
    if (!Check(IsReadyErr(arm.Homing(collision_strategy), xr::SDKError::INVALID_CONFIG),
               "collision homing without SRDF must return INVALID_CONFIG")) return 1;
    if (!Check(IsReadyErr(
                   arm.MoveJoint(std::vector<double>(6, 0.0),
                                 xr::trajectory::CollisionAvoidanceStrategy(-0.1)),
                   xr::SDKError::INVALID_ARGUMENT),
               "negative collision duration must return INVALID_ARGUMENT")) return 1;
    if (!Check(IsReadyErr(
                   arm.MoveJoint(std::vector<double>(6, 0.0),
                                 xr::trajectory::CollisionAvoidanceStrategy(
                                     std::numeric_limits<double>::quiet_NaN())),
                   xr::SDKError::INVALID_ARGUMENT),
               "non-finite collision duration must return INVALID_ARGUMENT")) return 1;
    if (!Check(IsOk(arm.Close()), "Close before Start must be idempotent")) return 1;

    xr::Config disabled_config = config;
    disabled_config.use_default_kinematic_limits = false;
    disabled_config.max_vel.clear();
    disabled_config.max_acc.clear();
    disabled_config.max_jerk.clear();
    xr::ArmController disabled_arm(disabled_config);
    if (!Check(IsErr(disabled_arm.MoveJoint(std::vector<double>(6, 0.0)).get(), xr::SDKError::INVALID_CONFIG),
               "default kinematic move must fail when default limits are disabled"))
        return 1;
    if (!Check(IsErr(disabled_arm.Homing().get(), xr::SDKError::INVALID_CONFIG),
               "default homing must fail when default limits are disabled"))
        return 1;
    if (!Check(IsErr(disabled_arm.MoveJoint(std::vector<double>(6, 0.0),
                                            xr::trajectory::TimeLimitedStrategy(0.1))
                     .get(),
                     xr::SDKError::NOT_STARTED),
               "explicit time strategy must ignore the default limit switch"))
        return 1;
    if (!Check(IsErr(disabled_arm.Homing(xr::trajectory::TimeLimitedStrategy(0.1)).get(),
                     xr::SDKError::NOT_STARTED),
               "explicit time-limited homing must ignore the default limit switch"))
        return 1;
    if (!Check(IsErr(disabled_arm.MoveJoint(std::vector<double>(6, 0.0),
                                            xr::trajectory::TimeLimitedStrategy(0.0))
                     .get(),
                     xr::SDKError::INVALID_ARGUMENT),
               "non-positive time-limited move duration must be rejected"))
        return 1;

    xr::Config short_names_config = config;
    short_names_config.arm_params.joint_names.resize(3);
    xr::ArmController short_names_arm(short_names_config);
    if (!Check(IsErr(short_names_arm.MoveJoint(std::vector<double>(6, 0.0), valid_kinematic_strategy).get(),
                     xr::SDKError::INVALID_CONFIG),
               "kinematic move must reject incomplete config joint names"))
        return 1;
    if (!Check(IsErr(short_names_arm.Homing(valid_kinematic_strategy).get(), xr::SDKError::INVALID_CONFIG),
               "kinematic homing must reject incomplete config joint names"))
        return 1;

    // 无夹爪模式下允许 gripper_params.joint_name 为空并通过 CheckConfig()，有夹爪型号时仍拒绝空夹爪名。
    xr::Config no_gripper_config = config;
    no_gripper_config.arm.arm = arm_controller_driver::ArmType::kSpanV2;
    no_gripper_config.arm.gripper = arm_controller_driver::GripperType::kNone;
    no_gripper_config.arm.interface_name = "no_can_iface";
    no_gripper_config.arm.urdf_xml = "<robot name=\"test\"/>";
    no_gripper_config.arm.log_path = "/tmp/span_sdk_gripper_api_test";
    no_gripper_config.log_dir = "/tmp/span_sdk_gripper_api_test/sdk";
    no_gripper_config.gripper_params.joint_name.clear();
    xr::ArmController no_gripper_arm(no_gripper_config);
    const auto no_gripper_start = no_gripper_arm.Start();
    if (!Check(!no_gripper_start.is_success && no_gripper_start.error != xr::SDKError::INVALID_CONFIG,
               "no-gripper config with empty gripper joint_name must pass CheckConfig"))
        return 1;

    xr::Config empty_gripper_name_config = no_gripper_config;
    empty_gripper_name_config.arm.gripper = arm_controller_driver::GripperType::kArtiXonGGripperV1;
    xr::ArmController empty_gripper_name_arm(empty_gripper_name_config);
    if (!Check(IsErr(empty_gripper_name_arm.Start(), xr::SDKError::INVALID_CONFIG),
               "configured gripper with empty gripper joint_name must return INVALID_CONFIG"))
        return 1;

    // Config::CombineUrdf 与 ArmController::GetUrdfXml：支持机械臂+夹爪、仅机械臂、失败保留原值及控制器读取。
    const std::string res_dir(SPAN_SDK_TEST_RESOURCE_DIR);
    const std::string hy_v2_urdf = res_dir + "/arm/SpanV2/SpanV2.urdf";
    const std::string gripper_urdf = res_dir + "/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.urdf";

    xr::Config combined_cfg = config;
    if (!Check(IsOk(combined_cfg.CombineUrdf(arm_controller_driver::ArmType::kSpanV2,
                                             hy_v2_urdf,
                                             arm_controller_driver::GripperType::kArtiXonGGripperV1,
                                             gripper_urdf)),
               "CombineUrdf(SpanV2, ArtiXonGGripperV1) must succeed"))
        return 1;
    if (!Check(combined_cfg.arm.arm == arm_controller_driver::ArmType::kSpanV2 &&
                   combined_cfg.arm.gripper == arm_controller_driver::GripperType::kArtiXonGGripperV1,
               "CombineUrdf must set arm and gripper types"))
        return 1;
    if (!Check(combined_cfg.arm.urdf_xml.find("<robot") != std::string::npos &&
                   combined_cfg.arm.urdf_xml.find("arm_base_link") != std::string::npos &&
                   combined_cfg.arm.urdf_xml.find("gripper_connector") != std::string::npos,
               "CombineUrdf(SpanV2, ArtiXonGGripperV1) must produce combined XML"))
        return 1;

    xr::ArmController combined_arm(combined_cfg);
    if (!Check(combined_arm.GetUrdfXml() == combined_cfg.arm.urdf_xml,
               "ArmController::GetUrdfXml must return configured URDF XML"))
        return 1;
    if (!Check(arm.GetUrdfXml().empty(),
               "ArmController::GetUrdfXml must return empty string when unset"))
        return 1;

    // 参数校验或拼接失败时必须保留原 Config 中的类型和 XML 不变。
    const std::string saved_xml = combined_cfg.arm.urdf_xml;
    if (!Check(IsErr(combined_cfg.CombineUrdf(static_cast<arm_controller_driver::ArmType>(99), hy_v2_urdf),
                     xr::SDKError::UNSUPPORTED_MODEL),
               "unknown ArmType must return UNSUPPORTED_MODEL"))
        return 1;
    if (!Check(IsErr(combined_cfg.CombineUrdf(arm_controller_driver::ArmType::kSpanV2,
                                              hy_v2_urdf,
                                              static_cast<arm_controller_driver::GripperType>(99),
                                              gripper_urdf),
                     xr::SDKError::UNSUPPORTED_MODEL),
               "unknown GripperType must return UNSUPPORTED_MODEL"))
        return 1;
    if (!Check(IsErr(combined_cfg.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, ""),
                     xr::SDKError::INVALID_ARGUMENT),
               "empty arm URDF path must return INVALID_ARGUMENT"))
        return 1;
    if (!Check(IsErr(combined_cfg.CombineUrdf(arm_controller_driver::ArmType::kSpanV2,
                                              hy_v2_urdf,
                                              arm_controller_driver::GripperType::kArtiXonGGripperV1,
                                              ""),
                     xr::SDKError::INVALID_ARGUMENT),
               "non-None GripperType with empty gripper path must return INVALID_ARGUMENT"))
        return 1;
    if (!Check(IsErr(combined_cfg.CombineUrdf(arm_controller_driver::ArmType::kSpanV2,
                                              hy_v2_urdf,
                                              arm_controller_driver::GripperType::kNone,
                                              gripper_urdf),
                     xr::SDKError::INVALID_ARGUMENT),
               "None GripperType with non-empty gripper path must return INVALID_ARGUMENT"))
        return 1;
    if (!Check(IsErr(combined_cfg.CombineUrdf(arm_controller_driver::ArmType::kSpanV2,
                                              hy_v2_urdf,
                                              arm_controller_driver::GripperType::kArtiXonGGripperV1,
                                              res_dir + "/gripper/ArtiXonGGripperV1/missing.urdf"),
                     xr::SDKError::MODEL_FAILED),
               "missing gripper URDF file must return MODEL_FAILED"))
        return 1;
    if (!Check(combined_cfg.arm.arm == arm_controller_driver::ArmType::kSpanV2 &&
                   combined_cfg.arm.gripper == arm_controller_driver::GripperType::kArtiXonGGripperV1 &&
                   combined_cfg.arm.urdf_xml == saved_xml,
               "failed CombineUrdf must preserve previous arm, gripper and urdf_xml"))
        return 1;

    // 支持仅传机械臂型号与路径（默认 GripperType::kNone 与空路径）以及显式传 GripperType::kNone。
    xr::Config arm_only_cfg = config;
    if (!Check(IsOk(arm_only_cfg.CombineUrdf(arm_controller_driver::ArmType::kSpanV2, hy_v2_urdf)),
               "CombineUrdf(SpanV2) arm-only default must succeed"))
        return 1;
    if (!Check(arm_only_cfg.arm.arm == arm_controller_driver::ArmType::kSpanV2 &&
                   arm_only_cfg.arm.gripper == arm_controller_driver::GripperType::kNone &&
                   arm_only_cfg.arm.urdf_xml.find("arm_base_link") != std::string::npos &&
                   arm_only_cfg.arm.urdf_xml.find("gripper_connector") == std::string::npos,
               "CombineUrdf arm-only must set None gripper and omit gripper_connector"))
        return 1;

    if (!Check(IsOk(arm_only_cfg.CombineUrdf(arm_controller_driver::ArmType::kSpanV2,
                                             hy_v2_urdf,
                                             arm_controller_driver::GripperType::kNone,
                                             "")),
               "CombineUrdf(SpanV2, None) must succeed"))
        return 1;
    if (!Check(arm_only_cfg.arm.arm == arm_controller_driver::ArmType::kSpanV2 &&
                   arm_only_cfg.arm.gripper == arm_controller_driver::GripperType::kNone &&
                   arm_only_cfg.arm.urdf_xml.find("gripper_connector") == std::string::npos,
               "CombineUrdf(SpanV2, None) must update arm type and keep no gripper"))
        return 1;

    std::printf("gripper_api_test passed\n");
    return 0;
}
