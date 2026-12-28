// 双臂共享世界回归：验证独立目标、自定义场景 MJCF、仿真相机出图、未启动侧保持、重复占用、单侧停止和重新绑定。
#include <span_sdk/arm_controller.h>
#include <span_sdk/camera.h>
#include <armcontrol/urdf_combiner.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <thread>

namespace {
using namespace std::chrono_literals;
using State = std::vector<arm_controller_driver::JointState>;

void Check(bool value, const char* what) {
  if (!value) throw std::runtime_error(what);
}

void Ok(const xr::SDKResult<void>& result, const char* what) {
  if (!result.is_success) throw std::runtime_error(std::string(what) + ": " + xr::ErrorInfo(result));
}

State Read(xr::ArmController& arm) {
  State state;
  Ok(arm.GetJointStates(state), "read");
  Check(state.size() == 7 && state[0].joint_name == "arm_joint1" && state[6].joint_name == "gripper", "arm mapping");
  return state;
}

// 只改变第一轴，其他轴从该侧当前反馈取初始值。
void Move(xr::ArmController& arm, double angle, double seconds) {
  const auto state = Read(arm);
  std::vector<double> target;
  for (std::size_t i = 0; i < 6; ++i) target.push_back(state[i].position);
  target[0] = angle;
  Ok(arm.MoveJoint(target, xr::trajectory::TimeLimitedStrategy(seconds)).get(), "move");
}

void WaitAxis(xr::ArmController& arm, double target) {
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (std::chrono::steady_clock::now() < deadline) {
    if (std::abs(Read(arm)[0].position - target) < 0.015) return;
    std::this_thread::sleep_for(10ms);
  }
  throw std::runtime_error("joint feedback missed target " + std::to_string(target));
}

void Exercise(const char* arm_path, const char* gripper_path) {
  xr::Config lc;
  lc.arm.gripper = arm_controller_driver::GripperType::kArtiXonGGripperV1;
  lc.arm.interface_name = "no_can";
  lc.simulation_viewer = false;  // 无头环境即可完整验收双臂物理、自定义场景与仿真相机。
  Check(arm_controller_driver::combine_urdf(arm_path, gripper_path, {}, {"gripper_connector", "arm_link6", "gripper_base_link"},
          {}, lc.arm.urdf_xml) == arm_controller_driver::Error::kOk, "combine URDF");
  auto rc = lc;
  Check(xr::ConfigureDualArmSimulation(lc, lc).error == xr::SDKError::INVALID_ARGUMENT, "alias accepted");
  Ok(xr::ConfigureDualArmSimulation(lc, rc), "bind pair");
  auto wrong_backend = lc;
  wrong_backend.simulation = false;
  xr::ArmController wrong(wrong_backend);
  Check(wrong.Start().error == xr::SDKError::SDK_START_FAILED, "dual binding selected CAN");

  xr::ArmController left(lc), right(rc), duplicate(lc);
  Ok(right.Start(), "right starts first");
  Ok(right.SetMode(xr::Mode::MOVE_JOINT).get(), "right mode");
  Move(right, -0.20, 0.65);
  WaitAxis(right, -0.20);
  Ok(left.Start(), "attach left to running scene");
  const auto parked = Read(left);
  Check(std::abs(parked[0].position) < 0.02 && std::abs(parked[1].position - 0.35) < 0.03, "idle arm drifted");
  Check(duplicate.Start().error == xr::SDKError::SDK_START_FAILED, "duplicate left accepted");

#ifdef SPAN_HAS_SIM_CAMERA
  // 验证统一 xr::Camera 接口在双臂仿真中按名称取帧和拍照。
  xr::CameraParam head_param;
  head_param.width = 320;
  head_param.height = 240;
  Ok(xr::ConfigureSimulationCamera(head_param, lc, "head_cam"), "bind sim head_cam");
  xr::Camera head_cam(head_param);
  Ok(head_cam.Open(), "open sim head_cam");
  xr::JpegFrameView frame;
  // 第一次异步冷启动即使不能立刻出图也不能阻塞轮询，失败时帧必须为空。
  const auto poll_start = std::chrono::steady_clock::now();
  const auto first = head_cam.TakeFrame(frame, 0ms);
  Check(std::chrono::steady_clock::now() - poll_start < 100ms, "camera poll blocked on rendering");
  Check(first.is_success || (first.error == xr::SDKError::CAMERA_TIMEOUT && frame.Empty()), "invalid poll result");
  Ok(head_cam.TakeFrame(frame, 3s), "retry timed frame");
  Check(frame.size > 100 && frame.data[0] == 0xFF, "retry returned empty frame");
  xr::SimCameraCalibration calibration;
  Ok(head_cam.TakeSimFrame(frame, calibration), "calibrated head frame");
  Check(frame.size > 100 && frame.data[0] == 0xFF && frame.data[1] == 0xD8, "valid JPEG");
  Check(calibration.width == 320 && calibration.height == 240 && calibration.sim_time > 0,
        "head calibration dimensions/time");
  // 主摄安装位姿由场景决定，准确数值在下方有独立参数的任务相机上验证。
  Check(calibration.k[0] > 0 && std::abs(calibration.k[2] - 159.5) < 0.001 &&
        std::abs(calibration.k[5] - 119.5) < 0.001, "head camera intrinsics");
  // 普通取帧超时后等待场景推进，再用另一台相机记录时间下界。
  // 同步标定帧必须拍在这个下界之后，不能复用先前的异步快照。
  xr::Camera reference(head_param);
  Ok(reference.Open(), "open reference camera");
  const auto poll = head_cam.TakeFrame(frame, 0ms);
  Check(poll.error == xr::SDKError::CAMERA_TIMEOUT || poll.is_success, "timed frame poll");
  std::this_thread::sleep_for(150ms);
  xr::SimCameraCalibration lower_bound;
  Ok(reference.TakeSimFrame(frame, lower_bound), "reference timestamp");
  Ok(head_cam.TakeSimFrame(frame, calibration), "fresh calibrated frame");
  Check(calibration.sim_time >= lower_bound.sim_time, "returned stale calibration after timed poll");
  const auto photo = std::filesystem::temp_directory_path() / "span_sdk_dual_sim_head.jpg";
  Ok(head_cam.TakePhoto(photo.string()), "take_photo sim head_cam");
  Check(std::filesystem::file_size(photo) > 100, "saved JPEG photo");
  std::filesystem::remove(photo);
  Ok(head_cam.Close(), "close sim head_cam");

  xr::CameraParam missing_param;
  Ok(xr::ConfigureSimulationCamera(missing_param, lc, "no_such_cam"), "bind missing cam");
  xr::Camera missing_cam(missing_param);
  Check(missing_cam.Open().error == xr::SDKError::CAMERA_NOT_FOUND, "missing sim cam rejected");

#endif
  Ok(left.SetMode(xr::Mode::MOVE_JOINT).get(), "left mode");
  Move(left, 0.26, 0.7);
  Move(right, -0.32, 0.8);
  WaitAxis(left, 0.26); WaitAxis(right, -0.32);
  Check(std::abs(Read(left)[0].position - 0.26) < 0.02, "right overwrote left");

  Move(right, 0.10, 0.8);
  Ok(left.Stop(), "stop left");
  WaitAxis(right, 0.10);
  Check(right.IsRunning(), "left stopped the world");
  Ok(left.Start(), "restart left");
  Check(std::abs(Read(left)[0].position - 0.26) < 0.03, "stopped arm did not hold position");
  Ok(left.Close(), "release left");
  Ok(duplicate.Start(), "rebind released left");
  Ok(right.Close(), "release right first");
  Ok(duplicate.SetMode(xr::Mode::MOVE_JOINT).get(), "new left mode");
  Move(duplicate, -0.10, 0.6);
  WaitAxis(duplicate, -0.10);
  Ok(duplicate.SetGripperTarget(0.1).get(), "gripper target");
  Ok(duplicate.SwitchToZeroForceMode().get(), "zero force");
  for (const auto deadline = std::chrono::steady_clock::now() + 1s;
       duplicate.GetMode() != xr::Mode::GRAVITY_COMPENSATION && std::chrono::steady_clock::now() < deadline;) {
    std::this_thread::sleep_for(5ms);
  }
  Check(duplicate.GetMode() == xr::Mode::GRAVITY_COMPENSATION, "zero force active");
  std::this_thread::sleep_for(20ms);
  Ok(duplicate.Stop(), "stop duplicate");
  Ok(duplicate.Close(), "close last arm");

  // 验证自定义双臂场景 MJCF 路径：1) 真实加载带工作台方块与自定义相机的任务场景；2) 非法路径报错。
  const auto custom_xml = std::filesystem::temp_directory_path() / "span_sdk_custom_dual_task.xml";
  {
    std::ofstream out(custom_xml);
    out << "<mujoco model=\"custom_dual_task\">\n"
        << "  <include file=\"" << SPAN_SIM_MODELS_DIR << "/assemblies/span_v2_dual_arm.xml\"/>\n"
        << "  <worldbody>\n"
        << "    <geom name=\"floor\" type=\"plane\" pos=\"0 0 0\" size=\"2 2 0.05\" contype=\"15\" conaffinity=\"15\"/>\n"
        << "    <camera name=\"task_cam\" fovy=\"55\" pos=\"1.1 0 0.8\" xyaxes=\"0 1 0 -0.5 0 0.866\"/>\n"
        << "    <body name=\"red_cube\" pos=\"0.8 0.15 0.025\">\n"
        << "      <freejoint name=\"red_cube_free\"/>\n"
        << "      <geom type=\"box\" size=\"0.022 0.022 0.022\" mass=\"0.05\" rgba=\"0.9 0.2 0.2 1\"/>\n"
        << "    </body>\n"
        << "  </worldbody>\n"
        << "  <actuator>\n"
        << "    <motor name=\"act_left_joint1\" joint=\"left/arm_joint1\" gear=\"1\" ctrlrange=\"-120 120\"/>\n"
        << "    <motor name=\"act_left_joint2\" joint=\"left/arm_joint2\" gear=\"1\" ctrlrange=\"-120 120\"/>\n"
        << "    <motor name=\"act_left_joint3\" joint=\"left/arm_joint3\" gear=\"1\" ctrlrange=\"-120 120\"/>\n"
        << "    <motor name=\"act_left_joint4\" joint=\"left/arm_joint4\" gear=\"1\" ctrlrange=\"-40 40\"/>\n"
        << "    <motor name=\"act_left_joint5\" joint=\"left/arm_joint5\" gear=\"1\" ctrlrange=\"-40 40\"/>\n"
        << "    <motor name=\"act_left_joint6\" joint=\"left/arm_joint6\" gear=\"1\" ctrlrange=\"-40 40\"/>\n"
        << "    <motor name=\"act_left_gripper\" joint=\"left/arm_gripper\" gear=\"1\" ctrlrange=\"-20 20\"/>\n"
        << "    <motor name=\"act_right_joint1\" joint=\"right/arm_joint1\" gear=\"1\" ctrlrange=\"-120 120\"/>\n"
        << "    <motor name=\"act_right_joint2\" joint=\"right/arm_joint2\" gear=\"1\" ctrlrange=\"-120 120\"/>\n"
        << "    <motor name=\"act_right_joint3\" joint=\"right/arm_joint3\" gear=\"1\" ctrlrange=\"-120 120\"/>\n"
        << "    <motor name=\"act_right_joint4\" joint=\"right/arm_joint4\" gear=\"1\" ctrlrange=\"-40 40\"/>\n"
        << "    <motor name=\"act_right_joint5\" joint=\"right/arm_joint5\" gear=\"1\" ctrlrange=\"-40 40\"/>\n"
        << "    <motor name=\"act_right_joint6\" joint=\"right/arm_joint6\" gear=\"1\" ctrlrange=\"-40 40\"/>\n"
        << "    <motor name=\"act_right_gripper\" joint=\"right/arm_gripper\" gear=\"1\" ctrlrange=\"-20 20\"/>\n"
        << "  </actuator>\n"
        << "</mujoco>\n";
  }
  xr::Config custom_l = lc, custom_r = rc;
  custom_l.simulation_arm.reset(); custom_r.simulation_arm.reset();
  Ok(xr::ConfigureDualArmSimulation(custom_l, custom_r, custom_xml.string()), "bind custom task scene");
  {
    xr::ArmController cl(custom_l), cr(custom_r);
    Ok(cl.Start(), "start custom left");
    Ok(cr.Start(), "start custom right");
    Ok(cl.SetMode(xr::Mode::MOVE_JOINT).get(), "custom left mode");
    Move(cl, 0.15, 0.5);
    WaitAxis(cl, 0.15);
#ifdef SPAN_HAS_SIM_CAMERA
    xr::CameraParam task_cam_param;
    task_cam_param.width = 320;
    task_cam_param.height = 240;
    Ok(xr::ConfigureSimulationCamera(task_cam_param, custom_l, "task_cam"), "bind custom task_cam");
    xr::Camera task_cam(task_cam_param);
    Ok(task_cam.Open(), "open custom task_cam");
    // 只有自定义场景在运行时，绑定到已经释放的默认场景不能取到它的同名主摄。
    xr::Camera inactive_camera(head_param);
    Check(inactive_camera.Open().error == xr::SDKError::NOT_STARTED, "explicit binding crossed scenes");
    xr::CameraParam unbound;
    unbound.device = "sim://head_cam";
    xr::Camera plain_camera(unbound);
    Check(plain_camera.Open().error == xr::SDKError::INVALID_CONFIG, "unbound camera selected a scene");

    // 同时开启另一台单臂。给两台各抓一帧，再直接关闭单臂；自定义场景仍应连续出图。
    auto single_cfg = lc;
    single_cfg.simulation_arm.reset();
    xr::ArmController single(single_cfg);
    xr::CameraParam wrist_param;
    Check(xr::ConfigureSimulationCamera(wrist_param, single, "left_wrist_cam").error == xr::SDKError::NOT_STARTED,
          "bound an unstarted controller");
    Ok(single.Start(), "start independent single arm");
    Ok(xr::ConfigureSimulationCamera(wrist_param, single, "left_wrist_cam"), "bind single wrist camera");
    xr::Camera wrist(wrist_param);
    Ok(wrist.Open(), "open single wrist");
    Ok(wrist.TakeSimFrame(frame, calibration), "single wrist image");
    const auto wrist_transform = calibration.world_from_camera;
    Ok(task_cam.TakeSimFrame(frame, calibration), "custom camera while single arm runs");
    Check(std::abs(calibration.k[0] - 120 / std::tan(55.0 * std::acos(-1.0) / 360)) < 0.001,
          "wrong task camera focal length");
    Check(wrist_transform != calibration.world_from_camera &&
          std::abs(calibration.world_from_camera[3] - 1.1) < 0.001 &&
          std::abs(calibration.world_from_camera[11] - 0.8) < 0.001, "wrong task camera transform");
    Ok(single.Close(), "destroy rendered single scene");
    Check(wrist.TakeSimFrame(frame, calibration).error == xr::SDKError::NOT_STARTED && frame.Empty(),
          "closed scene still served a frame");
    Ok(task_cam.TakeSimFrame(frame, calibration), "surviving scene still renders");
    Ok(task_cam.Close(), "close custom task_cam");
#endif
    Ok(cl.Close(), "close custom left");
    Ok(cr.Close(), "close custom right");
  }
  std::filesystem::remove(custom_xml);

  xr::Config bad_l = lc, bad_r = rc;
  bad_l.simulation_arm.reset(); bad_r.simulation_arm.reset();
  Ok(xr::ConfigureDualArmSimulation(bad_l, bad_r, "/tmp/nonexistent_dual_scene.xml"), "bind missing custom path");
  xr::ArmController bad_arm(bad_l);
  Check(bad_arm.Start().error == xr::SDKError::SDK_START_FAILED, "missing custom scene rejected");
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) return 2;
  try { Exercise(argv[1], argv[2]); }
  catch (const std::exception& e) { std::fprintf(stderr, "%s\n", e.what()); return 1; }
  return 0;
}
