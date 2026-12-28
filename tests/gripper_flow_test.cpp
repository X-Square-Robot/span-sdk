// 硬件流程：Idle 拒绝目标，关节阻抗和零力模式都能控制第 7 个夹爪关节。
// 需要真实 CAN、机械臂 URDF 和夹爪 URDF，未设置环境变量时由 CTest 标记为 SKIP。
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <span_sdk/arm_controller.h>
#include <armcontrol/urdf_combiner.h>

namespace {

constexpr int kSkipReturnCode = 77;

bool Check(bool condition, const char* message)
{
    if (condition) return true;
    std::fprintf(stderr, "check failed: %s\n", message);
    return false;
}

bool ReadState(xr::ArmController& arm, std::vector<arm_controller_driver::JointState>& state)
{
    const xr::SDKResult<void> result = arm.GetJointStates(state);
    if (!result.is_success && result.error != xr::SDKError::LIMIT_EXCEEDED) return false;
    return state.size() == 7;
}

std::vector<double> Positions(const std::vector<arm_controller_driver::JointState>& state)
{
    std::vector<double> values;
    values.reserve(state.size());
    for (const arm_controller_driver::JointState& joint : state) values.push_back(joint.position);
    return values;
}

}  // namespace

int main()
{
    const char* can = std::getenv("SPAN_SDK_TEST_CAN");
    const char* arm_urdf = std::getenv("SPAN_SDK_TEST_ARM_URDF");
    const char* gripper_urdf = std::getenv("SPAN_SDK_TEST_GRIPPER_URDF");
    if (can == nullptr || arm_urdf == nullptr || gripper_urdf == nullptr)
    {
        std::printf("SKIP: set SPAN_SDK_TEST_CAN, SPAN_SDK_TEST_ARM_URDF and "
                    "SPAN_SDK_TEST_GRIPPER_URDF to run hardware flow test\n");
        return kSkipReturnCode;
    }

    std::string urdf_xml;
    const arm_controller_driver::UrdfConnection gripper_connection{
        "gripper_connector", "arm_link6", "gripper_base_link"};
    if (!Check(arm_controller_driver::combine_urdf(
                   arm_urdf, gripper_urdf, {}, gripper_connection, {}, urdf_xml) ==
                   arm_controller_driver::Error::kOk,
               "combine flow-test URDF"))
        return 1;

    xr::Config config;
    config.arm.urdf_xml = std::move(urdf_xml);
    config.arm.interface_name = can;
    config.arm.gripper = arm_controller_driver::GripperType::kArtiXonGGripperV1;
    config.arm.log_path = "/tmp/span_sdk_gripper_flow_test";
    config.arm_params.joint_names = {"arm_joint1", "arm_joint2", "arm_joint3",
                                     "arm_joint4", "arm_joint5", "arm_joint6"};
    config.arm_params.kp = {400, 400, 400, 66, 33, 30};
    config.arm_params.kd = {20, 20, 20, 0.8, 0.8, 1.0};
    config.gravity_params.joint_names = config.arm_params.joint_names;
    config.gripper_params.joint_name = "gripper";
    config.gripper_params.kp = 6.0;
    config.gripper_params.kd = 0.1;
    config.log_dir = "/tmp/span_sdk_gripper_flow_test/sdk";

    xr::ArmController arm(config);
    if (!Check(arm.Start().is_success, "start")) return 1;
    if (!Check(arm.GetMode() == xr::Mode::IDLE, "start must enter IDLE")) return 1;

    std::vector<arm_controller_driver::JointState> state;
    if (!Check(ReadState(arm, state), "read initial state")) return 1;
    if (!Check(arm.SetGripperTarget(state[6].position).get().is_success,
               "IDLE must accept gripper task into the queue")) return 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    if (!Check(arm.GetMode() == xr::Mode::IDLE,
               "gripper task must not change arm mode")) return 1;

    // 先进入关节伺服，验证完整 7 维目标和夹爪便捷接口。
    if (!Check(arm.SetMode(xr::Mode::SERVO_JOINT).get().is_success,
               "set SERVO_JOINT")) return 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if (!Check(ReadState(arm, state), "read state in SERVO_JOINT")) return 1;
    const std::vector<double> hold_target = Positions(state);
    const double gripper_target = hold_target[6] > 0.2 ? 0.0 : 0.3;
    if (!Check(arm.SetGripperTarget(gripper_target).get().is_success,
               "gripper target in SERVO_JOINT")) return 1;
    const std::vector<double> arm_target(hold_target.begin(), hold_target.begin() + 6);
    if (!Check(arm.SetJointPosition(arm_target).get().is_success,
               "6-joint target in SERVO_JOINT")) return 1;
    if (!Check(arm.SetJointPosition(std::vector<double>(7, 0.0)).get().error == xr::SDKError::INVALID_ARGUMENT,
               "7-joint target must be rejected")) return 1;
    if (!Check(arm.SetGripperTarget(std::numeric_limits<double>::quiet_NaN()).get().error ==
                   xr::SDKError::INVALID_ARGUMENT,
               "non-finite gripper target must be rejected")) return 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if (!Check(ReadState(arm, state), "read state after gripper and arm tasks")) return 1;
    if (!Check(std::abs(state[6].position - gripper_target) < 0.08,
               "arm task must preserve the latest gripper target")) return 1;

    // 零力下前 6 个机械臂关节重力补偿，第 7 个夹爪仍由阻抗计算器控制。
    if (!Check(arm.SwitchToZeroForceMode().get().is_success,
               "switch to zero force")) return 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if (!Check(ReadState(arm, state), "read state in GRAVITY_COMPENSATION")) return 1;
    if (!Check(arm.SetGripperTarget(state[6].position).get().is_success,
               "gripper target in GRAVITY_COMPENSATION")) return 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // 切回关节阻抗，验证完整流程仍可用。
    if (!Check(arm.SetMode(xr::Mode::MOVE_JOINT).get().is_success,
               "set MOVE_JOINT again")) return 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if (!Check(ReadState(arm, state), "read state after mode switch")) return 1;
    const std::vector<double> final_target = Positions(state);
    const std::vector<double> final_arm_target(final_target.begin(), final_target.begin() + 6);
    if (!Check(arm.MoveJoint(final_arm_target, xr::trajectory::TimeLimitedStrategy(0.2)).get().is_success,
               "interpolated 6-joint move in MOVE_JOINT")) return 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    if (!Check(arm.IsRunning(), "controller must still be running")) return 1;

    if (!Check(arm.Stop().is_success, "stop")) return 1;
    if (!Check(arm.Close().is_success, "close")) return 1;
    std::printf("gripper_flow_test passed\n");
    return 0;
}
