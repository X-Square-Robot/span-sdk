// 无硬件笛卡尔 API 测试：验证入队前校验、错误码和上游计算器的无硬件可用性。
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <span_sdk/arm_controller.h>
#include <armcontrol/urdf_combiner.h>
#include <armcontrol/motion/cartesian_calculator.h>
#include <armcontrol/motion/cartesian_line_trajectory_calculator.h>
#include <armcontrol/motion/cartesian_qp_calculator.h>
#include <armcontrol/motion/joint_trajectory_calculator.h>

namespace {

// 统一断言输出，失败时打印便于定位的说明。
bool Check(bool condition, const char* message)
{
    if (condition) return true;
    std::fprintf(stderr, "check failed: %s\n", message);
    return false;
}

// 构造满足 SDK 基础校验的测试配置；不连接 CAN，也不启动控制器。
xr::Config MakeConfig()
{
    xr::Config config;
    config.arm_params.joint_names = {"arm_joint1", "arm_joint2", "arm_joint3",
                                     "arm_joint4", "arm_joint5", "arm_joint6"};
    config.arm_params.kp = {400, 400, 400, 66, 33, 30};
    config.arm_params.kd = {20, 20, 20, 0.8, 0.8, 1.0};
    config.gravity_params.joint_names = config.arm_params.joint_names;
    config.gripper_params.joint_name = "gripper";
    config.gripper_params.kp = 6.0;
    config.gripper_params.kd = 0.1;
    return config;
}

// 构造全零关节反馈，用于无硬件验证模型 FK/IK 和直线规划。
std::vector<arm_controller_driver::JointState> MakeZeroState(const std::vector<std::string>& names)
{
    std::vector<arm_controller_driver::JointState> state;
    state.reserve(names.size());
    for (const std::string& name : names)
    {
        arm_controller_driver::JointState joint;
        joint.joint_name = name;
        joint.status = arm_controller_driver::MotorStatus::kEnabled;
        state.push_back(joint);
    }
    return state;
}

// 检查两个位姿是否完全相同，用于验证失败接口不修改出参。
bool SamePose(const arm_controller_driver::Pose& left, const arm_controller_driver::Pose& right)
{
    return left.x == right.x && left.y == right.y && left.z == right.z && left.qx == right.qx &&
           left.qy == right.qy && left.qz == right.qz && left.qw == right.qw;
}

// 构造一个满足 SDK 入队校验的直线目标；后续测试按需修改单个字段。
arm_controller_driver::CartesianLineTrajectoryCalculatorTarget MakeLineTarget()
{
    arm_controller_driver::CartesianLineTrajectoryCalculatorTarget target;
    target.z = 0.01;
    target.max_linear_velocity = 0.05;
    target.max_linear_acceleration = 0.1;
    target.max_angular_velocity = 0.2;
    target.max_angular_acceleration = 0.4;
    return target;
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
    if (!Check(std::strcmp(xr::ErrorInfo(xr::SDKError::TRAJECTORY_DISCONTINUOUS), "TRAJECTORY_DISCONTINUOUS") == 0,
               "ErrorInfo must map TRAJECTORY_DISCONTINUOUS"))
        return 1;
    if (!Check(static_cast<int>(xr::Mode::IDLE) == 0 && static_cast<int>(xr::Mode::MOVE_JOINT) == 1 &&
                   static_cast<int>(xr::Mode::MOVE_CARTESIAN) == 2 &&
                   static_cast<int>(xr::Mode::GRAVITY_COMPENSATION) == 3 &&
                   static_cast<int>(xr::Mode::SERVO_JOINT) == 4 &&
                   static_cast<int>(xr::Mode::SERVO_CARTESIAN) == 5 &&
                   static_cast<int>(xr::Mode::PASS_THROUGH) == 6,
               "mode numeric values must remain stable"))
        return 1;

    xr::Config config = MakeConfig();
    config.cartesian_qp_params.joint_names = config.arm_params.joint_names;
    config.cartesian_qp_params.period = 0.005;
    xr::ArmController arm(config);

    xr::Config invalid_qp_period = config;
    invalid_qp_period.arm.urdf_xml = "<robot name=\"invalid_qp_period\"/>";
    invalid_qp_period.cartesian_qp_params.period = 0.01;
    xr::ArmController invalid_period_arm(invalid_qp_period);
    if (!Check(IsErr(invalid_period_arm.Start(), xr::SDKError::INVALID_CONFIG),
               "Start must reject a QP period that differs from the control period"))
        return 1;

    arm_controller_driver::Pose unchanged_pose;
    unchanged_pose.x = 1.25;
    unchanged_pose.qw = 2.0;
    const arm_controller_driver::Pose expected_unchanged = unchanged_pose;
    if (!Check(IsErr(arm.GetEndPose(unchanged_pose), xr::SDKError::NOT_STARTED),
               "GetEndPose before Start must return NOT_STARTED"))
        return 1;
    if (!Check(SamePose(unchanged_pose, expected_unchanged),
               "failed GetEndPose must keep output unchanged"))
        return 1;

    if (!Check(IsReadyErr(arm.SetMode(xr::Mode::MOVE_CARTESIAN), xr::SDKError::NOT_STARTED),
               "set Cartesian mode before start must return a ready NOT_STARTED Future"))
        return 1;
    if (!Check(IsReadyErr(arm.SetMode(xr::Mode::SERVO_CARTESIAN), xr::SDKError::NOT_STARTED),
               "set servo Cartesian mode before start must return a ready NOT_STARTED Future"))
        return 1;
    if (!Check(IsReadyErr(arm.SetMode(xr::Mode::PASS_THROUGH), xr::SDKError::NOT_STARTED),
               "set pass-through mode before start must return a ready NOT_STARTED Future"))
        return 1;

    arm_controller_driver::Pose target;
    arm_controller_driver::Pose invalid_pose;
    invalid_pose.qw = 0.0;
    arm_controller_driver::Pose non_finite_pose;
    non_finite_pose.x = std::numeric_limits<double>::quiet_NaN();
    if (!Check(IsReadyErr(arm.SetCartesianPose(invalid_pose), xr::SDKError::INVALID_ARGUMENT),
               "SetCartesianPose must reject zero quaternion"))
        return 1;
    if (!Check(IsReadyErr(arm.SetCartesianPose(non_finite_pose), xr::SDKError::INVALID_ARGUMENT),
               "SetCartesianPose must reject non-finite pose"))
        return 1;
    if (!Check(IsReadyErr(arm.SetCartesianPose(target), xr::SDKError::NOT_STARTED),
               "valid SetCartesianPose before start must return a ready NOT_STARTED Future"))
        return 1;
    if (!Check(IsErr(arm.MoveCartesianPtp(invalid_pose).get(), xr::SDKError::INVALID_ARGUMENT),
               "zero quaternion must be rejected"))
        return 1;
    if (!Check(IsErr(arm.MoveCartesianPtp(target, xr::trajectory::TimeLimitedStrategy(0.0)).get(),
                     xr::SDKError::INVALID_ARGUMENT),
               "non-positive Cartesian move duration must be rejected"))
        return 1;
    if (!Check(IsErr(arm.MoveCartesianPtp(target, xr::trajectory::TimeLimitedStrategy(1.0)).get(),
                     xr::SDKError::NOT_STARTED),
               "valid Cartesian move before start must return NOT_STARTED"))
        return 1;
    if (!Check(IsErr(arm.MoveCartesianPtp(target).get(), xr::SDKError::NOT_STARTED),
               "default Cartesian move before start must return NOT_STARTED"))
        return 1;
    xr::trajectory::JointKinematicLimits valid_limits{
        config.arm_params.joint_names, config.max_vel, config.max_acc, config.max_jerk};
    const xr::trajectory::KinematicLimitedStrategy valid_kinematic_strategy(valid_limits);
    if (!Check(IsErr(arm.MoveCartesianPtp(target, valid_kinematic_strategy).get(), xr::SDKError::NOT_STARTED),
               "kinematic Cartesian move before start must return NOT_STARTED"))
        return 1;
    xr::trajectory::JointKinematicLimits invalid_limits;
    invalid_limits.joint_names = config.arm_params.joint_names;
    const xr::trajectory::KinematicLimitedStrategy invalid_kinematic_strategy(invalid_limits);
    if (!Check(IsErr(arm.MoveCartesianPtp(target, invalid_kinematic_strategy).get(),
                     xr::SDKError::INVALID_ARGUMENT),
               "invalid kinematic Cartesian limits must be rejected"))
        return 1;

    arm_controller_driver::CartesianLineTrajectoryCalculatorTarget line_target = MakeLineTarget();
    if (!Check(IsErr(arm.MoveCartesianLine(line_target).get(), xr::SDKError::NOT_STARTED),
               "valid Cartesian line before start must return NOT_STARTED"))
        return 1;
    line_target.duration = 0.5;
    if (!Check(IsErr(arm.MoveCartesianLine(line_target).get(), xr::SDKError::NOT_STARTED),
               "Cartesian line with positive duration before start must return NOT_STARTED"))
        return 1;
    line_target.duration = -0.1;
    if (!Check(IsErr(arm.MoveCartesianLine(line_target).get(), xr::SDKError::INVALID_ARGUMENT),
               "negative Cartesian line duration must be rejected"))
        return 1;
    line_target.duration = std::numeric_limits<double>::quiet_NaN();
    if (!Check(IsErr(arm.MoveCartesianLine(line_target).get(), xr::SDKError::INVALID_ARGUMENT),
               "non-finite Cartesian line duration must be rejected"))
        return 1;
    line_target = MakeLineTarget();
    line_target.max_linear_velocity = 0.0;
    if (!Check(IsErr(arm.MoveCartesianLine(line_target).get(), xr::SDKError::INVALID_ARGUMENT),
               "non-positive Cartesian line velocity must be rejected"))
        return 1;
    if (!Check(IsErr(arm.MoveCartesianLine(
                         std::vector<arm_controller_driver::CartesianLineTrajectoryCalculatorTarget>{})
                         .get(),
                     xr::SDKError::INVALID_ARGUMENT),
               "empty Cartesian line targets must be rejected"))
        return 1;

    xr::Config no_default_limits = config;
    no_default_limits.use_default_kinematic_limits = false;
    xr::ArmController no_default_arm(no_default_limits);
    if (!Check(IsReadyErr(no_default_arm.SetCartesianPose(target), xr::SDKError::NOT_STARTED),
               "disabled default limits must not reject SetCartesianPose"))
        return 1;
    if (!Check(IsErr(no_default_arm.MoveCartesianPtp(target).get(), xr::SDKError::INVALID_CONFIG),
               "disabled default limits must reject default MoveCartesianPtp"))
        return 1;

    const std::filesystem::path log_dir = "/tmp/span_sdk_cartesian_api_test";
    std::error_code cleanup_error;
    std::filesystem::remove_all(log_dir, cleanup_error);
    std::filesystem::create_directories(log_dir);

    std::string urdf_xml;
    if (!Check(arm_controller_driver::combine_urdf(SPAN_SDK_TEST_ARM_URDF, "", {}, {}, {}, urdf_xml) ==
                   arm_controller_driver::Error::kOk,
               "combine cartesian-test URDF"))
        return 1;

    arm_controller_driver::CartesianCalculator calculator;
    arm_controller_driver::CartesianCalculatorParams params;
    const arm_controller_driver::Error loaded =
        calculator.load(urdf_xml, params, (log_dir / "cartesian").string());
    if (!Check(loaded == arm_controller_driver::Error::kOk, "CartesianCalculator must load bundled URDF")) return 1;

    const std::vector<arm_controller_driver::JointState> state =
        MakeZeroState(config.arm_params.joint_names);
    arm_controller_driver::Pose current_pose;
    if (!Check(calculator.forward_kinematics({config.arm_params.joint_names, std::vector<double>(6, 0.0)},
                                             current_pose) == arm_controller_driver::Error::kOk,
               "CartesianCalculator forward kinematics must succeed"))
        return 1;
    arm_controller_driver::JointPositions solution;
    if (!Check(calculator.update(state, current_pose, solution) == arm_controller_driver::Error::kOk,
               "CartesianCalculator current-pose IK must succeed"))
        return 1;
    if (!Check(solution.joint_names == config.arm_params.joint_names && solution.positions.size() == 6,
               "Cartesian IK output must follow configured joint order"))
        return 1;

    arm_controller_driver::CartesianQpCalculator qp_calculator;
    if (!Check(qp_calculator.load(urdf_xml, config.cartesian_qp_params,
                                  (log_dir / "cartesian_qp").string()) == arm_controller_driver::Error::kOk,
               "CartesianQpCalculator must load bundled URDF"))
        return 1;
    arm_controller_driver::CartesianQpCalculatorOutput qp_output;
    if (!Check(qp_calculator.update(state, current_pose, qp_output) == arm_controller_driver::Error::kOk,
               "CartesianQpCalculator must accept the current pose"))
        return 1;
    if (!Check(qp_output.commands.size() == 6 &&
                   qp_output.commands.front().joint_name == config.arm_params.joint_names.front(),
               "CartesianQpCalculator must output direct joint commands"))
        return 1;
    if (!Check(qp_calculator.update(state, std::nullopt, qp_output) == arm_controller_driver::Error::kOk,
               "CartesianQpCalculator must keep following without per-cycle reset"))
        return 1;

    arm_controller_driver::CartesianLineTrajectoryCalculator line_calculator;
    arm_controller_driver::CartesianLineTrajectoryCalculatorParams line_params;
    line_params.max_total_solve_time = 1.0;
    if (!Check(line_calculator.load(urdf_xml, line_params, (log_dir / "line").string()) ==
                   arm_controller_driver::Error::kOk,
               "CartesianLineTrajectoryCalculator must load bundled URDF"))
        return 1;
    arm_controller_driver::CartesianLineTrajectoryCalculatorTarget planner_target{current_pose};
    planner_target.z += 0.01;
    planner_target.max_linear_velocity = 0.05;
    planner_target.max_linear_acceleration = 0.1;
    planner_target.max_angular_velocity = 0.2;
    planner_target.max_angular_acceleration = 0.4;
    arm_controller_driver::JointTrajectory trajectory;
    if (!Check(line_calculator.update(state, planner_target, trajectory) == arm_controller_driver::Error::kOk,
               "Cartesian line planning must succeed"))
        return 1;
    if (!Check(!trajectory.points.empty() && trajectory.joint_names == config.arm_params.joint_names,
               "Cartesian line output must contain configured joints"))
        return 1;
    if (!Check(std::isfinite(trajectory.points.front().time_from_start) &&
                   trajectory.points.front().time_from_start == 0.0 &&
                   trajectory.points.back().time_from_start > trajectory.points.front().time_from_start,
               "Cartesian line timestamps must start at zero and increase"))
        return 1;

    arm_controller_driver::JointTrajectoryCalculator joint_trajectory_calculator;
    arm_controller_driver::JointTrajectoryCalculatorParams joint_traj_params;
    joint_traj_params.period = 0.005;
    if (!Check(joint_trajectory_calculator.load("", joint_traj_params, (log_dir / "joint_traj").string()) ==
                   arm_controller_driver::Error::kOk,
               "JointTrajectoryCalculator must load without URDF"))
        return 1;
    arm_controller_driver::JointTrajectoryCalculatorTarget timed_target;
    timed_target.joint_names = config.arm_params.joint_names;
    timed_target.positions = {0.2, -0.1, 0.3, 0.0, 0.15, -0.25};
    timed_target.max_vel.assign(6, 1.0);
    timed_target.max_acc.assign(6, 1.0);
    timed_target.max_jerk.assign(6, 1.0);
    timed_target.duration = 0.25;
    arm_controller_driver::JointTrajectory timed_trajectory;
    if (!Check(joint_trajectory_calculator.update(state, timed_target, timed_trajectory) ==
                   arm_controller_driver::Error::kOk,
               "JointTrajectoryCalculator must plan quintic trajectory for specified duration"))
        return 1;
    if (!Check(!timed_trajectory.points.empty() &&
                   timed_trajectory.points.front().time_from_start == 0.0 &&
                   std::abs(timed_trajectory.points.back().time_from_start - 0.25) < 1e-9 &&
                   timed_trajectory.points.back().positions == timed_target.positions,
               "JointTrajectoryCalculator specified-duration trajectory must end at requested duration and target"))
        return 1;

    std::printf("cartesian_api_test passed\n");
    return 0;
}
