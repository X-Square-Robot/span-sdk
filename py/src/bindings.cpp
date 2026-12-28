// span_sdk 的 Python 原生绑定，使用已加载的 arm_control 提供模型组合接口。
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <dlfcn.h>
#include <future>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <span_sdk/arm_controller.h>
#include <armcontrol/motor/arm_controller_driver.h>
#include <armcontrol/motion/arm_params.h>
#include <armcontrol/motion/arm_targets.h>
#include <span_sdk/camera.h>
#include <armcontrol/motor/command.h>
#include <armcontrol/urdf_combiner.h>
#include <span_sdk/config.h>
#include <span_sdk/jpeg_frame.h>
#include <span_sdk/result.h>
#include <span_sdk/trajectory.h>

namespace py = pybind11;

namespace {

using arm_controller_driver::ActuatorCommand;
using arm_controller_driver::ArmOptions;
using arm_controller_driver::CartesianCalculatorParams;
using arm_controller_driver::CartesianLineTrajectoryCalculatorParams;
using arm_controller_driver::CartesianLineTrajectoryCalculatorTarget;
using arm_controller_driver::CartesianQpCalculatorParams;
using arm_controller_driver::GravityCalculatorParams;
using arm_controller_driver::GripperImpedanceCalculatorParams;
using arm_controller_driver::JointCollisionTrajectoryCalculatorParams;
using arm_controller_driver::JointImpedanceCalculatorParams;
using arm_controller_driver::JointState;
using arm_controller_driver::Pose;
using arm_controller_driver::UrdfConnection;
using xr::ArmController;
using xr::Camera;
using xr::CameraParam;
using xr::Config;
using xr::JpegFrame;
using xr::SDKResult;
using xr::SDKError;
using xr::SimCameraCalibration;
using xr::trajectory::JointKinematicLimits;
using xr::trajectory::KinematicLimitedStrategy;
using xr::trajectory::CollisionAvoidanceStrategy;
using xr::trajectory::TimeLimitedStrategy;

// Python 信号检查间隔；既避免频繁争用 GIL，也让 Ctrl-C 能及时生效。
constexpr std::chrono::milliseconds kPythonSignalPollInterval{50};

// Python 统一返回结构，对应 SDK 标准化文档中的 SDKResult(is_success, data, error)。
struct PySDKResult
{
    bool is_success = false;
    py::object data = py::none();
    std::optional<SDKError> error;
};

// 将无业务数据的 C++ SDKResult<void> 转换为 Python SDKResult（需在持有 GIL 时调用）。
PySDKResult to_py_result(const SDKResult<void>& result)
{
    return PySDKResult{result.is_success, py::none(), result.error};
}

// 将携带业务数据的 C++ SDKResult<T> 转换为 Python SDKResult；失败时 data 固定为 None（需在持有 GIL 时调用）。
template <typename T>
PySDKResult to_py_result(SDKResult<T> result)
{
    if (!result.is_success || !result.data)
    {
        return PySDKResult{false, py::none(), result.error};
    }
    return PySDKResult{true, py::cast(std::move(*result.data)), std::nullopt};
}

// 将携带业务数据的结果转换为 Python SDKResult；失败时 data 固定为 None（需在持有 GIL 时调用）。
template <typename T>
PySDKResult to_py_result(const SDKResult<void>& result, T&& value)
{
    if (!result.is_success)
    {
        return PySDKResult{false, py::none(), result.error};
    }
    return PySDKResult{true, py::cast(std::forward<T>(value)), std::nullopt};
}

// Move 任务的 Python Future 包装；等待分段释放 GIL，并允许 Python 信号中断。
class PyMoveFuture
{
   public:
    explicit PyMoveFuture(std::future<SDKResult<void>> future) : future_(future.share()) {}

    bool done() const
    {
        return future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    }

    void wait() const { WaitReady(); }

    PySDKResult result() const
    {
        WaitReady();
        return to_py_result(future_.get());
    }

   private:
    void WaitReady() const
    {
        while (true)
        {
            std::future_status status;
            {
                const py::gil_scoped_release release;
                status = future_.wait_for(kPythonSignalPollInterval);
            }
            if (status == std::future_status::ready) return;
            if (PyErr_CheckSignals() != 0) throw py::error_already_set();
        }
    }

    std::shared_future<SDKResult<void>> future_;
};

// 在释放 GIL 后调用 C++ Move 接口，并统一包装为 Python Future。
template <typename Callable>
PyMoveFuture to_py_move_future(Callable&& callable)
{
    std::future<SDKResult<void>> future;
    {
        const py::gil_scoped_release release;
        future = callable();
    }
    return PyMoveFuture(std::move(future));
}

// 将上游 arm_controller_driver::Error 转换为无数据的 C++ SDKResult<void>。
SDKResult<void> from_driver_error(arm_controller_driver::Error error)
{
    if (error == arm_controller_driver::Error::kOk) return SDKResult<void>::Ok();
    return SDKResult<void>::Err(static_cast<SDKError>(static_cast<std::uint32_t>(error)));
}

std::string filesystem_path(const py::object& path)
{
    const py::object os_path = py::module_::import("os");
    return py::cast<std::string>(os_path.attr("fspath")(path));
}

JpegFrame jpeg_frame_from_bytes(const py::bytes& data)
{
    const std::string source = data;
    JpegFrame frame;
    frame.bytes.reserve(source.size());
    for (const char value : source)
    {
        frame.bytes.push_back(static_cast<std::uint8_t>(value));
    }
    return frame;
}

py::bytes jpeg_frame_bytes(const JpegFrame& frame)
{
    std::string bytes;
    bytes.reserve(frame.bytes.size());
    for (const std::uint8_t value : frame.bytes)
    {
        bytes.push_back(static_cast<char>(value));
    }
    return py::bytes(bytes);
}

void bind_camera(py::module_& module)
{
    py::class_<CameraParam>(module, "CameraParam",
                            "Parameters for the USB UVC camera.")
        .def(py::init([](std::string device, std::uint32_t width,
                         std::uint32_t height, std::uint32_t fps,
                         std::uint32_t buffer_count_for_linux,
                         std::string log_dir, bool enable_warmup,
                         std::uint32_t warmup_timeout_ms) {
                 return CameraParam{std::move(device), width, height, fps,
                                    buffer_count_for_linux, std::move(log_dir),
                                    enable_warmup, warmup_timeout_ms, {}};
             }),
             py::arg("device") = "",
             py::arg("width") = 640,
             py::arg("height") = 480,
             py::arg("fps") = 30,
             py::arg("buffer_count_for_linux") = 4,
             py::arg("log_dir") = "",
             py::arg("enable_warmup") = true,
             py::arg("warmup_timeout_ms") = 2000)
        .def("load_from_yaml",
             [](CameraParam& param, const py::object& camera_yaml_path) {
                 return to_py_result(param.LoadFromYaml(filesystem_path(camera_yaml_path)));
             },
             py::arg("camera_yaml_path"),
             "Incrementally load camera fields from the camera mapping of a schema_version 1 YAML.")
        .def_readwrite("device", &CameraParam::device)
        .def_readwrite("width", &CameraParam::width)
        .def_readwrite("height", &CameraParam::height)
        .def_readwrite("fps", &CameraParam::fps)
        .def_readwrite("buffer_count_for_linux",
                       &CameraParam::buffer_count_for_linux)
        .def_readwrite("log_dir", &CameraParam::log_dir)
        .def_readwrite("enable_warmup", &CameraParam::enable_warmup)
        .def_readwrite("warmup_timeout_ms", &CameraParam::warmup_timeout_ms);

    py::class_<JpegFrame>(module, "JpegFrame",
                          "An owned JPEG frame returned by Camera.take_frame().")
        .def(py::init<>())
        .def(py::init(&jpeg_frame_from_bytes), py::arg("data"))
        .def_property_readonly("bytes", &jpeg_frame_bytes)
        .def_property_readonly(
            "size", [](const JpegFrame& frame) { return frame.bytes.size(); })
        .def("__len__", [](const JpegFrame& frame) { return frame.bytes.size(); })
        .def("__bytes__", &jpeg_frame_bytes);

    // 标定属于本次取帧的快照。矩阵按行展开，不依赖 NumPy。
    py::class_<SimCameraCalibration>(module, "SimCameraCalibration")
        .def_readonly("width", &SimCameraCalibration::width)
        .def_readonly("height", &SimCameraCalibration::height)
        .def_readonly("sim_time", &SimCameraCalibration::sim_time)
        .def_readonly("k", &SimCameraCalibration::k)
        .def_readonly("world_from_camera", &SimCameraCalibration::world_from_camera);

    py::class_<Camera>(module, "Camera",
                       "USB UVC or simulation camera capture interface.")
        .def(py::init<CameraParam>(), py::arg("config"))
        .def("open",
             [](Camera& camera) {
                 SDKResult<void> result;
                 {
                     py::gil_scoped_release release;
                     result = camera.Open();
                 }
                 return to_py_result(result);
             })
        .def(
            "take_frame",
            [](Camera& camera, std::int64_t timeout_ms) {
                xr::JpegFrameView view;
                SDKResult<void> result;
                JpegFrame owned;
                {
                    py::gil_scoped_release release;
                    result = camera.TakeFrame(
                        view, std::chrono::milliseconds{timeout_ms});
                    if (result.is_success) owned = JpegFrame(view);
                }
                return to_py_result(result, std::move(owned));
            },
            py::arg("timeout_ms") = 1000,
            "Return SDKResult with data=JpegFrame on success. The borrowed C++ view is copied.")
        .def("take_sim_frame", [](Camera& camera) {
            // 在视图失效前复制 JPEG，返回的帧和标定可在下一次取图后继续使用。
            xr::JpegFrameView view;
            SimCameraCalibration calibration;
            SDKResult<void> result;
            JpegFrame owned;
            {
                py::gil_scoped_release release;
                result = camera.TakeSimFrame(view, calibration);
                if (result.is_success) owned = JpegFrame(view);
            }
            return to_py_result(result, std::make_pair(std::move(owned), calibration));
        }, "Return SDKResult with data=(JpegFrame, SimCameraCalibration) on success.")
        .def(
            "take_photo",
            [](Camera& camera, const py::object& save_path,
               std::int64_t timeout_ms) {
                const std::string path = filesystem_path(save_path);
                SDKResult<void> result;
                {
                    py::gil_scoped_release release;
                    result = camera.TakePhoto(
                        path, std::chrono::milliseconds{timeout_ms});
                }
                return to_py_result(result);
            },
            py::arg("save_path"), py::arg("timeout_ms") = 1000,
            "Acquire one frame and save it as JPEG. timeout_ms is in milliseconds.")
        .def("close",
             [](Camera& camera) {
                 SDKResult<void> result;
                 {
                     py::gil_scoped_release release;
                     result = camera.Close();
                 }
                 return to_py_result(result);
             })
        .def("__enter__",
             [](Camera& camera) -> Camera& { return camera; },
             py::return_value_policy::reference_internal)
        .def("__exit__",
             [](Camera& camera, const py::object&, const py::object&,
                const py::object&) {
                 const py::gil_scoped_release release;
                 [[maybe_unused]] const SDKResult<void> result = camera.Close();
                 return false;
             });
}

void bind_trajectory_types(py::module_& module)
{
    py::class_<TimeLimitedStrategy>(
        module, "TimeLimitedStrategy",
        "Move using a positive duration in seconds.")
        .def(py::init<double>(), py::arg("duration_s"))
        .def_property_readonly("duration_s",
                               &TimeLimitedStrategy::DurationS);

    py::class_<CollisionAvoidanceStrategy>(
        module, "CollisionAvoidanceStrategy",
        "自碰撞避障关节轨迹策略。duration_s == 0.0 时按 "
        "Config::joint_collision_params 中的 default_max_vel 和 default_max_acc 自动时间参数化；"
        "duration_s > 0.0 时直接按指定总时长生成轨迹（多点位 MoveJoint 按点数均分），"
        "优先满足指定时长，不再施加上述速度/加速度运动学限制。")
        .def(py::init<double>(), py::arg("duration_s") = 0.0)
        .def_property_readonly("duration_s", &CollisionAvoidanceStrategy::DurationS);

    py::class_<JointKinematicLimits>(module, "JointKinematicLimits",
                                    "Per-joint velocity, acceleration and jerk limits.")
        .def(py::init<>())
        .def_readwrite("joint_names", &JointKinematicLimits::joint_names)
        .def_readwrite("max_vel", &JointKinematicLimits::max_vel)
        .def_readwrite("max_acc", &JointKinematicLimits::max_acc)
        .def_readwrite("max_jerk", &JointKinematicLimits::max_jerk);

    py::class_<KinematicLimitedStrategy>(
        module, "KinematicLimitedStrategy",
        "Move using explicit per-joint kinematic limits.")
        .def(py::init<JointKinematicLimits>(), py::arg("limits"))
        .def_property_readonly(
            "limits",
            [](const KinematicLimitedStrategy& strategy) {
                return strategy.Limits();
            });
}

void bind_parameters(py::module_& module)
{
    py::class_<ArmOptions>(module, "ArmOptions",
                           "Driver options used by Config.arm.")
        .def(py::init([](arm_controller_driver::ArmType arm,
                         arm_controller_driver::GripperType gripper,
                         std::string interface_name,
                         int frequency_hz,
                         std::vector<std::string> joint_names,
                         std::string urdf_xml,
                         std::string log_path,
                         arm_controller_driver::LogLevel log_level,
                         bool log_to_console,
                         std::vector<bool> enable_protection,
                         std::vector<double> position_lower_limit_margin,
                         std::vector<double> position_upper_limit_margin,
                         std::vector<double> following_error_threshold,
                         std::vector<double> position_limit_recovery_tolerance,
                         int thread_priority,
                         std::vector<int> cpu_affinity) {
                 ArmOptions options;
                 options.arm = arm;
                 options.gripper = gripper;
                 options.interface_name = std::move(interface_name);
                 options.frequency_hz = frequency_hz;
                 options.joint_names = std::move(joint_names);
                 options.urdf_xml = std::move(urdf_xml);
                 options.log_path = std::move(log_path);
                 options.log_level = log_level;
                 options.log_to_console = log_to_console;
                 options.enable_protection = std::move(enable_protection);
                 options.position_lower_limit_margin = std::move(position_lower_limit_margin);
                 options.position_upper_limit_margin = std::move(position_upper_limit_margin);
                 options.following_error_threshold = std::move(following_error_threshold);
                 options.position_limit_recovery_tolerance =
                     std::move(position_limit_recovery_tolerance);
                 options.thread_priority = thread_priority;
                 options.cpu_affinity = std::move(cpu_affinity);
                 return options;
             }),
             py::arg("arm") = arm_controller_driver::ArmType::kSpanV2,
             py::arg("gripper") = arm_controller_driver::GripperType::kNone,
             py::arg("interface_name") = "",
             py::arg("frequency_hz") = 200,
             py::arg("joint_names") = std::vector<std::string>{},
             py::arg("urdf_xml") = "",
             py::arg("log_path") = "",
             py::arg("log_level") = arm_controller_driver::LogLevel::kInfo,
             py::arg("log_to_console") = true,
             py::arg("enable_protection") = std::vector<bool>{},
             py::arg("position_lower_limit_margin") = std::vector<double>{},
             py::arg("position_upper_limit_margin") = std::vector<double>{},
             py::arg("following_error_threshold") = std::vector<double>{},
             py::arg("position_limit_recovery_tolerance") = std::vector<double>{},
             py::arg("thread_priority") = 90,
             py::arg("cpu_affinity") = std::vector<int>{})
        .def_readwrite("arm", &ArmOptions::arm)
        .def_readwrite("gripper", &ArmOptions::gripper)
        .def_readwrite("interface_name", &ArmOptions::interface_name)
        .def_readwrite("frequency_hz", &ArmOptions::frequency_hz)
        .def_readwrite("joint_names", &ArmOptions::joint_names)
        .def_readwrite("urdf_xml", &ArmOptions::urdf_xml)
        .def_readwrite("log_path", &ArmOptions::log_path)
        .def_readwrite("log_level", &ArmOptions::log_level)
        .def_readwrite("log_to_console", &ArmOptions::log_to_console)
        .def_readwrite("enable_protection", &ArmOptions::enable_protection)
        .def_readwrite("position_lower_limit_margin",
                       &ArmOptions::position_lower_limit_margin)
        .def_readwrite("position_upper_limit_margin",
                       &ArmOptions::position_upper_limit_margin)
        .def_readwrite("following_error_threshold",
                       &ArmOptions::following_error_threshold)
        .def_readwrite("position_limit_recovery_tolerance",
                       &ArmOptions::position_limit_recovery_tolerance)
        .def_readwrite("thread_priority", &ArmOptions::thread_priority)
        .def_readwrite("cpu_affinity", &ArmOptions::cpu_affinity);

    py::class_<JointImpedanceCalculatorParams>(
        module, "JointImpedanceCalculatorParams",
        "Parameters for the six arm-joint impedance controller.")
        .def(py::init([](std::vector<std::string> joint_names,
                         std::vector<double> kp,
                         std::vector<double> kd) {
                 JointImpedanceCalculatorParams params;
                 params.joint_names = std::move(joint_names);
                 params.kp = std::move(kp);
                 params.kd = std::move(kd);
                 return params;
             }),
             py::arg("joint_names") =
                 std::vector<std::string>{"arm_joint1", "arm_joint2", "arm_joint3",
                                          "arm_joint4", "arm_joint5", "arm_joint6"},
             py::arg("kp") = std::vector<double>{400, 400, 400, 66, 33, 30},
             py::arg("kd") = std::vector<double>{5.0, 5.0, 5.0, 0.8, 0.8, 1.0})
        .def_readwrite("joint_names", &JointImpedanceCalculatorParams::joint_names)
        .def_readwrite("kp", &JointImpedanceCalculatorParams::kp)
        .def_readwrite("kd", &JointImpedanceCalculatorParams::kd);

    py::class_<CartesianCalculatorParams>(
        module, "CartesianCalculatorParams",
        "Parameters for Cartesian point-to-point inverse kinematics.")
        .def(py::init<>())
        .def_readwrite("joint_names", &CartesianCalculatorParams::joint_names)
        .def_readwrite("base_link", &CartesianCalculatorParams::base_link)
        .def_readwrite("ee_link", &CartesianCalculatorParams::ee_link)
        .def_readwrite("position_tolerance",
                       &CartesianCalculatorParams::position_tolerance)
        .def_readwrite("orientation_tolerance",
                       &CartesianCalculatorParams::orientation_tolerance)
        .def_readwrite("max_iterations",
                       &CartesianCalculatorParams::max_iterations)
        .def_readwrite("max_attempts",
                       &CartesianCalculatorParams::max_attempts)
        .def_readwrite("damping", &CartesianCalculatorParams::damping)
        .def_readwrite("max_joint_step",
                       &CartesianCalculatorParams::max_joint_step)
        .def_readwrite("initial_joint_limit_tolerance",
                       &CartesianCalculatorParams::initial_joint_limit_tolerance)
        .def_readwrite("max_solve_time",
                       &CartesianCalculatorParams::max_solve_time)
        .def_readwrite("position_threshold",
                       &CartesianCalculatorParams::position_threshold)
        .def_readwrite("orientation_threshold",
                       &CartesianCalculatorParams::orientation_threshold)
        .def_readwrite("initial_attempts",
                       &CartesianCalculatorParams::initial_attempts)
        .def_readwrite("initial_iterations",
                       &CartesianCalculatorParams::initial_iterations);

    py::class_<CartesianQpCalculatorParams>(
        module, "CartesianQpCalculatorParams",
        "Parameters for the real-time Cartesian QP controller.")
        .def(py::init<>())
        .def_readwrite("joint_names", &CartesianQpCalculatorParams::joint_names)
        .def_readwrite("kp", &CartesianQpCalculatorParams::kp)
        .def_readwrite("kd", &CartesianQpCalculatorParams::kd)
        .def_readwrite("base_link", &CartesianQpCalculatorParams::base_link)
        .def_readwrite("ee_link", &CartesianQpCalculatorParams::ee_link)
        .def_readwrite("period", &CartesianQpCalculatorParams::period)
        .def_readwrite("max_linear_velocity",
                       &CartesianQpCalculatorParams::max_linear_velocity)
        .def_readwrite("max_angular_velocity",
                       &CartesianQpCalculatorParams::max_angular_velocity)
        .def_readwrite("position_filter_alpha",
                       &CartesianQpCalculatorParams::position_filter_alpha)
        .def_readwrite("orientation_filter_alpha",
                       &CartesianQpCalculatorParams::orientation_filter_alpha)
        .def_readwrite("position_gain",
                       &CartesianQpCalculatorParams::position_gain)
        .def_readwrite("orientation_gain",
                       &CartesianQpCalculatorParams::orientation_gain)
        .def_readwrite("position_weight",
                       &CartesianQpCalculatorParams::position_weight)
        .def_readwrite("orientation_weight",
                       &CartesianQpCalculatorParams::orientation_weight)
        .def_readwrite("regularization_weight",
                       &CartesianQpCalculatorParams::regularization_weight)
        .def_readwrite("temporal_smoothing_weight",
                       &CartesianQpCalculatorParams::temporal_smoothing_weight)
        .def_readwrite("posture_target",
                       &CartesianQpCalculatorParams::posture_target)
        .def_readwrite("posture_gain",
                       &CartesianQpCalculatorParams::posture_gain)
        .def_readwrite("posture_weight",
                       &CartesianQpCalculatorParams::posture_weight)
        .def_readwrite("joint_lower_limit_margin",
                       &CartesianQpCalculatorParams::joint_lower_limit_margin)
        .def_readwrite("joint_upper_limit_margin",
                       &CartesianQpCalculatorParams::joint_upper_limit_margin)
        .def_readwrite("joint_limit_velocity_gain",
                       &CartesianQpCalculatorParams::joint_limit_velocity_gain)
        .def_readwrite("initial_joint_limit_tolerance",
                       &CartesianQpCalculatorParams::initial_joint_limit_tolerance);

    py::class_<JointCollisionTrajectoryCalculatorParams>(
        module, "JointCollisionTrajectoryCalculatorParams",
        "Parameters for collision-avoiding joint trajectory planning.")
        .def(py::init<>())
        .def_readwrite("joint_names",
                       &JointCollisionTrajectoryCalculatorParams::joint_names)
        .def_readwrite("srdf_xml",
                       &JointCollisionTrajectoryCalculatorParams::srdf_xml)
        .def_readwrite("default_max_vel",
                       &JointCollisionTrajectoryCalculatorParams::default_max_vel)
        .def_readwrite("default_max_acc",
                       &JointCollisionTrajectoryCalculatorParams::default_max_acc)
        .def_readwrite("default_max_jerk",
                       &JointCollisionTrajectoryCalculatorParams::default_max_jerk)
        .def_readwrite("period",
                       &JointCollisionTrajectoryCalculatorParams::period)
        .def_readwrite(
            "initial_joint_limit_tolerance",
            &JointCollisionTrajectoryCalculatorParams::initial_joint_limit_tolerance)
        .def_readwrite("max_solve_time",
                       &JointCollisionTrajectoryCalculatorParams::max_solve_time)
        .def_readwrite(
            "max_planning_attempts",
            &JointCollisionTrajectoryCalculatorParams::max_planning_attempts)
        .def_readwrite("totg_path_tolerance",
                       &JointCollisionTrajectoryCalculatorParams::totg_path_tolerance);

    py::class_<CartesianLineTrajectoryCalculatorParams,
               CartesianCalculatorParams>(
        module, "CartesianLineTrajectoryCalculatorParams",
        "Parameters for Cartesian line trajectory planning.")
        .def(py::init<>())
        .def_readwrite("period",
                       &CartesianLineTrajectoryCalculatorParams::period)
        .def_readwrite(
            "max_total_solve_time",
            &CartesianLineTrajectoryCalculatorParams::max_total_solve_time)
        .def_readwrite(
            "max_joint_velocity",
            &CartesianLineTrajectoryCalculatorParams::max_joint_velocity);

    py::class_<GravityCalculatorParams>(
        module, "GravityCalculatorParams",
        "Parameters for arm-joint gravity compensation.")
        .def(py::init([](std::vector<std::string> joint_names) {
                 GravityCalculatorParams params;
                 params.joint_names = std::move(joint_names);
                 return params;
             }),
             py::arg("joint_names") =
                 std::vector<std::string>{"arm_joint1", "arm_joint2", "arm_joint3",
                                          "arm_joint4", "arm_joint5", "arm_joint6"})
        .def_readwrite("joint_names", &GravityCalculatorParams::joint_names)
        .def_readwrite("virtual_wall_enable",
                       &GravityCalculatorParams::virtual_wall_enable)
        .def_readwrite("virtual_wall_lower_margin",
                       &GravityCalculatorParams::virtual_wall_lower_margin)
        .def_readwrite("virtual_wall_upper_margin",
                       &GravityCalculatorParams::virtual_wall_upper_margin)
        .def_readwrite("virtual_wall_stiffness",
                       &GravityCalculatorParams::virtual_wall_stiffness)
        .def_readwrite("virtual_wall_damping",
                       &GravityCalculatorParams::virtual_wall_damping)
        .def_readwrite("virtual_wall_max_torque",
                       &GravityCalculatorParams::virtual_wall_max_torque);

    py::class_<GripperImpedanceCalculatorParams>(
        module, "GripperImpedanceCalculatorParams",
        "Parameters for the gripper impedance controller.")
        .def(py::init([](std::string joint_name,
                         double kp,
                         double kd,
                         double integral_gain,
                         double integral_limit_lower,
                         double integral_limit_upper,
                         double torque_limit,
                         double holding_torque,
                         double holding_threshold,
                         double smooth_width,
                         double period) {
                 GripperImpedanceCalculatorParams params;
                 params.joint_name = std::move(joint_name);
                 params.kp = kp;
                 params.kd = kd;
                 params.joint_integral_gain = integral_gain;
                 params.joint_integral_limit_lower = integral_limit_lower;
                 params.joint_integral_limit_upper = integral_limit_upper;
                 params.joint_torque_limit = torque_limit;
                 params.holding_torque = holding_torque;
                 params.holding_torque_threshold = holding_threshold;
                 params.holding_torque_smooth_width = smooth_width;
                 params.period = period;
                 return params;
             }),
             py::arg("joint_name") = "gripper",
             py::arg("kp") = 4.0,
             py::arg("kd") = 0.15,
             py::arg("joint_integral_gain") = 100.0,
             py::arg("joint_integral_limit_lower") = -1.0,
             py::arg("joint_integral_limit_upper") = 0.0,
             py::arg("joint_torque_limit") = 2.5,
             py::arg("holding_torque") = -1.15,
             py::arg("holding_torque_threshold") = 0.05,
             py::arg("holding_torque_smooth_width") = 0.05,
             py::arg("period") = 0.005)
        .def_readwrite("joint_name", &GripperImpedanceCalculatorParams::joint_name)
        .def_readwrite("kp", &GripperImpedanceCalculatorParams::kp)
        .def_readwrite("kd", &GripperImpedanceCalculatorParams::kd)
        .def_readwrite("joint_integral_gain",
                       &GripperImpedanceCalculatorParams::joint_integral_gain)
        .def_readwrite("joint_integral_limit_lower",
                       &GripperImpedanceCalculatorParams::joint_integral_limit_lower)
        .def_readwrite("joint_integral_limit_upper",
                       &GripperImpedanceCalculatorParams::joint_integral_limit_upper)
        .def_readwrite("joint_torque_limit",
                       &GripperImpedanceCalculatorParams::joint_torque_limit)
        .def_readwrite("holding_torque",
                       &GripperImpedanceCalculatorParams::holding_torque)
        .def_readwrite("holding_torque_threshold",
                       &GripperImpedanceCalculatorParams::holding_torque_threshold)
        .def_readwrite("holding_torque_smooth_width",
                       &GripperImpedanceCalculatorParams::holding_torque_smooth_width)
        .def_readwrite("period", &GripperImpedanceCalculatorParams::period);
}

/**
 * @brief 注册组件 URDF 组合接口，并记录实现该接口的动态库路径。
 * @param module 接收绑定和库路径的 Python 原生模块。
 * @return 无。系统无法定位符号时保留空路径，由 Python 报告无法确定资源目录。
 */
void bind_urdf_combiner(py::module_& module)
{
    // ELF 和 Mach-O 均可从已解析的导出函数取得实际载入的库，无需记录构建前缀。
    Dl_info info{};
    const auto symbol = reinterpret_cast<const void*>(&arm_controller_driver::combine_urdf);
    module.attr("_armcontrol_common_library") =
        dladdr(symbol, &info) != 0 && info.dli_fname ? info.dli_fname : "";

    py::class_<UrdfConnection>(
        module, "UrdfConnection",
        "Fixed-joint connection used when combining component URDF files.")
        .def(py::init([](std::string joint_name, std::string parent_link,
                         std::string child_link,
                         std::array<double, 3> xyz,
                         std::array<double, 3> rpy) {
                 return UrdfConnection{std::move(joint_name),
                                       std::move(parent_link),
                                       std::move(child_link), xyz, rpy};
             }),
             py::arg("joint_name"), py::arg("parent_link"),
             py::arg("child_link"),
             py::arg("xyz") = std::array<double, 3>{0.0, 0.0, 0.0},
             py::arg("rpy") = std::array<double, 3>{0.0, 0.0, 0.0})
        .def_readwrite("joint_name", &UrdfConnection::joint_name)
        .def_readwrite("parent_link", &UrdfConnection::parent_link)
        .def_readwrite("child_link", &UrdfConnection::child_link)
        .def_readwrite("xyz", &UrdfConnection::xyz)
        .def_readwrite("rpy", &UrdfConnection::rpy);

    module.def(
        "combine_urdf",
        [](const py::object& arm_urdf_path,
           const py::object& end_effector_urdf_path,
           const std::vector<std::string>& sensor_urdf_paths,
           const UrdfConnection& end_effector_connection,
           const std::vector<UrdfConnection>& sensor_connections) {
            std::string urdf_xml;
            const arm_controller_driver::Error error =
                arm_controller_driver::combine_urdf(
                    filesystem_path(arm_urdf_path),
                    filesystem_path(end_effector_urdf_path),
                    sensor_urdf_paths, end_effector_connection,
                    sensor_connections, urdf_xml);
            return to_py_result(from_driver_error(error), std::move(urdf_xml));
        },
        py::arg("arm_urdf_path"),
        py::arg("end_effector_urdf_path") = py::str(""),
        py::arg("sensor_urdf_paths") = std::vector<std::string>{},
        py::arg("end_effector_connection") = UrdfConnection{},
        py::arg("sensor_connections") = std::vector<UrdfConnection>{},
        "Return SDKResult with data=urdf_xml for the combined arm_control URDF.");
}

// 绑定执行器命令类型，供 Python 构造和检查 JointState/ActuatorCommand 数据。
void bind_actuator_command(py::module_& module)
{
    py::class_<ActuatorCommand>(module, "ActuatorCommand",
                                "Command sent to one motor actuator.")
        .def(py::init([](std::string joint_name,
                         arm_controller_driver::ControlMode mode,
                         double position,
                         double velocity,
                         double torque,
                         double kp,
                         double kd) {
                 ActuatorCommand command;
                 command.joint_name = std::move(joint_name);
                 command.mode = mode;
                 command.position = position;
                 command.velocity = velocity;
                 command.torque = torque;
                 command.kp = kp;
                 command.kd = kd;
                 return command;
             }),
             py::arg("joint_name") = "",
             py::arg("mode") = arm_controller_driver::ControlMode::kMit,
             py::arg("position") = 0.0,
             py::arg("velocity") = 0.0,
             py::arg("torque") = 0.0,
             py::arg("kp") = 0.0,
             py::arg("kd") = 0.0)
        .def_readwrite("joint_name", &ActuatorCommand::joint_name)
        .def_readwrite("mode", &ActuatorCommand::mode)
        .def_readwrite("position", &ActuatorCommand::position)
        .def_readwrite("velocity", &ActuatorCommand::velocity)
        .def_readwrite("torque", &ActuatorCommand::torque)
        .def_readwrite("kp", &ActuatorCommand::kp)
        .def_readwrite("kd", &ActuatorCommand::kd);
}

void bind_data_types(py::module_& module)
{
    bind_camera(module);
    bind_trajectory_types(module);
    bind_parameters(module);
    bind_urdf_combiner(module);

    py::class_<Pose>(module, "Pose", "Cartesian end-effector pose.")
        .def(py::init([](double x, double y, double z, double qx, double qy,
                         double qz, double qw) {
                 return Pose{x, y, z, qx, qy, qz, qw};
             }),
             py::arg("x") = 0.0,
             py::arg("y") = 0.0,
             py::arg("z") = 0.0,
             py::arg("qx") = 0.0,
             py::arg("qy") = 0.0,
             py::arg("qz") = 0.0,
             py::arg("qw") = 1.0)
        .def_readwrite("x", &Pose::x)
        .def_readwrite("y", &Pose::y)
        .def_readwrite("z", &Pose::z)
        .def_readwrite("qx", &Pose::qx)
        .def_readwrite("qy", &Pose::qy)
        .def_readwrite("qz", &Pose::qz)
        .def_readwrite("qw", &Pose::qw);

    py::class_<CartesianLineTrajectoryCalculatorTarget, Pose>(
        module, "CartesianLineTrajectoryTarget",
        "Cartesian line endpoint with velocity and acceleration limits.")
        .def(py::init<>())
        .def_readwrite(
            "max_linear_velocity",
            &CartesianLineTrajectoryCalculatorTarget::max_linear_velocity)
        .def_readwrite(
            "max_linear_acceleration",
            &CartesianLineTrajectoryCalculatorTarget::max_linear_acceleration)
        .def_readwrite(
            "max_angular_velocity",
            &CartesianLineTrajectoryCalculatorTarget::max_angular_velocity)
        .def_readwrite(
            "max_angular_acceleration",
            &CartesianLineTrajectoryCalculatorTarget::max_angular_acceleration);

    py::class_<JointState>(module, "JointState",
                           "Measured state of one motor joint.")
        .def(py::init([](std::string joint_name, double position, double velocity,
                         double torque, arm_controller_driver::MotorStatus status) {
                 JointState state;
                 state.joint_name = std::move(joint_name);
                 state.position = position;
                 state.velocity = velocity;
                 state.torque = torque;
                 state.status = status;
                 return state;
             }),
             py::arg("joint_name") = "",
             py::arg("position") = 0.0,
             py::arg("velocity") = 0.0,
             py::arg("torque") = 0.0,
             py::arg("status") = arm_controller_driver::MotorStatus::kDisabled)
        .def_readwrite("joint_name", &JointState::joint_name)
        .def_readwrite("position", &JointState::position)
        .def_readwrite("velocity", &JointState::velocity)
        .def_readwrite("torque", &JointState::torque)
        .def_readwrite("status", &JointState::status);

    bind_actuator_command(module);

    py::class_<Config>(module, "Config", "ArmController construction parameters.")
        .def(py::init<>())
        .def_readwrite("arm", &Config::arm)
        .def_readwrite("thread_priority", &Config::thread_priority)
        .def_readwrite("cpu_affinity", &Config::cpu_affinity)
        .def_readwrite("arm_params", &Config::arm_params)
        .def_readwrite("cartesian_params", &Config::cartesian_params)
        .def_readwrite("cartesian_qp_params", &Config::cartesian_qp_params)
        .def_readwrite("cartesian_line_params", &Config::cartesian_line_params)
        .def_readwrite("gravity_params", &Config::gravity_params)
        .def_readwrite("gripper_params", &Config::gripper_params)
        .def_readwrite("joint_collision_params", &Config::joint_collision_params)
        .def_readwrite("home_positions", &Config::home_positions)
        .def_readwrite("use_default_kinematic_limits", &Config::use_default_kinematic_limits)
        .def_readwrite("max_vel", &Config::max_vel)
        .def_readwrite("max_acc", &Config::max_acc)
        .def_readwrite("max_jerk", &Config::max_jerk)
        .def_readwrite("simulation", &Config::simulation)
        .def_readwrite("simulation_viewer", &Config::simulation_viewer)
        .def_property(
            "simulation_model_path", [](const Config& config) { return config.simulation_model_path; },
            [](Config& config, const py::object& path) { config.simulation_model_path = filesystem_path(path); })
        .def_readwrite("log_dir", &Config::log_dir)
        .def(
            "set_thread_scheduling",
            [](Config& config, int arm_thread_priority, const std::vector<int>& arm_cpu_affinity,
               int sdk_thread_priority, const std::vector<int>& sdk_cpu_affinity) {
                return to_py_result(config.SetThreadScheduling(arm_thread_priority, arm_cpu_affinity,
                                                               sdk_thread_priority, sdk_cpu_affinity));
            },
            py::arg("arm_thread_priority"), py::arg("arm_cpu_affinity"), py::arg("sdk_thread_priority"),
            py::arg("sdk_cpu_affinity"), "同时设置驱动层与 SDK 控制线程的优先级和 CPU 亲和性。")
        .def(
            "combine_urdf",
            [](Config& config, arm_controller_driver::ArmType arm_type, const py::object& arm_urdf_path,
               arm_controller_driver::GripperType gripper_type, const py::object& gripper_urdf_path) {
                return to_py_result(config.CombineUrdf(
                    arm_type, filesystem_path(arm_urdf_path), gripper_type,
                    filesystem_path(gripper_urdf_path)));
            },
            py::arg("arm_type"), py::arg("arm_urdf_path"),
            py::arg("gripper_type") = arm_controller_driver::GripperType::kNone, py::arg("gripper_urdf_path") = "",
            "Combine arm/gripper URDFs and populate config.arm.")
        .def(
            "load_arm_control_from_yaml",
            [](Config& config, const py::object& arm_yaml_path, const py::object& gripper_yaml_path, int frequency_hz) {
                return to_py_result(config.LoadArmControlFromYaml(filesystem_path(arm_yaml_path),
                                                                  filesystem_path(gripper_yaml_path), frequency_hz));
            },
            py::arg("arm_yaml_path"), py::arg("gripper_yaml_path") = "", py::arg("frequency_hz") = 200,
            "Load arm and optional gripper calculator parameters from YAML.")
        .def(
            "load_sdk_from_yaml",
            [](Config& config, const py::object& sdk_yaml_path) {
                return to_py_result(config.LoadSdkFromYaml(filesystem_path(sdk_yaml_path)));
            },
            py::arg("sdk_yaml_path"), "Incrementally load SDK-layer fields from a schema_version 1 YAML mapping.");
}

void bind_controller(py::module_& module)
{
    py::class_<PyMoveFuture>(module, "MoveFuture",
                             "Future returned by asynchronous control operations.")
        .def("done", &PyMoveFuture::done)
        .def("wait", &PyMoveFuture::wait)
        .def("result", &PyMoveFuture::result);

    py::class_<ArmController>(module, "ArmController",
                              "span_sdk arm controller entry point.")
        .def(py::init<Config>(), py::arg("config"))
        .def("start",
             [](ArmController& arm) {
                 SDKResult<void> result;
                 {
                     py::gil_scoped_release release;
                     result = arm.Start();
                 }
                 return to_py_result(result);
             })
        .def("reset_driver",
             [](ArmController& arm) {
                 SDKResult<void> result;
                 {
                     py::gil_scoped_release release;
                     result = arm.ResetDriver();
                 }
                 return to_py_result(result);
             })
        .def("stop",
             [](ArmController& arm) {
                 SDKResult<void> result;
                 {
                     py::gil_scoped_release release;
                     result = arm.Stop();
                 }
                 return to_py_result(result);
             })
        .def("close",
             [](ArmController& arm) {
                 SDKResult<void> result;
                 {
                     py::gil_scoped_release release;
                     result = arm.Close();
                 }
                 return to_py_result(result);
             })
        .def("is_running", &ArmController::IsRunning)
        .def("get_mode", &ArmController::GetMode)
        .def("set_mode",
             [](ArmController& arm, xr::Mode mode) {
                 return to_py_move_future([&] { return arm.SetMode(mode); });
             },
             py::arg("mode"))
        .def("set_joint_position",
             [](ArmController& arm, const std::vector<double>& target) {
                 return to_py_move_future([&] { return arm.SetJointPosition(target); });
             },
             py::arg("target"))
        .def("set_cartesian_pose",
             [](ArmController& arm, const Pose& target) {
                 return to_py_move_future([&] { return arm.SetCartesianPose(target); });
             },
             py::arg("target"))
        .def("set_driver_cmd",
             [](ArmController& arm, const ActuatorCommand& command) {
                 return to_py_move_future([&] { return arm.SetDriverCmd(command); });
             },
             py::arg("command"))
        .def("set_gripper_target",
             [](ArmController& arm, double target) {
                 return to_py_move_future([&] { return arm.SetGripperTarget(target); });
             },
             py::arg("target"))
        .def("switch_to_zero_force_mode",
             [](ArmController& arm) {
                 return to_py_move_future([&] { return arm.SwitchToZeroForceMode(); });
             })
        .def("move_joint",
             [](ArmController& arm, const std::vector<double>& target) {
                 return to_py_move_future([&] { return arm.MoveJoint(target); });
             },
             py::arg("target"))
        .def("move_joint",
             [](ArmController& arm, const std::vector<std::vector<double>>& waypoints) {
                 return to_py_move_future([&] { return arm.MoveJoint(waypoints); });
             },
             py::arg("waypoints"))
        .def("move_joint",
             [](ArmController& arm, const std::vector<double>& target,
                const TimeLimitedStrategy& strategy) {
                 return to_py_move_future([&] { return arm.MoveJoint(target, strategy); });
             },
             py::arg("target"), py::arg("strategy"))
        .def("move_joint",
             [](ArmController& arm, const std::vector<std::vector<double>>& waypoints,
                const TimeLimitedStrategy& strategy) {
                 return to_py_move_future([&] { return arm.MoveJoint(waypoints, strategy); });
             },
             py::arg("waypoints"), py::arg("strategy"))
        .def("move_joint",
             [](ArmController& arm, const std::vector<double>& target,
                const KinematicLimitedStrategy& strategy) {
                 return to_py_move_future([&] { return arm.MoveJoint(target, strategy); });
             },
             py::arg("target"), py::arg("strategy"))
        .def("move_joint",
             [](ArmController& arm, const std::vector<std::vector<double>>& waypoints,
                const KinematicLimitedStrategy& strategy) {
                 return to_py_move_future([&] { return arm.MoveJoint(waypoints, strategy); });
             },
             py::arg("waypoints"), py::arg("strategy"))
        .def("move_joint",
             [](ArmController& arm, const std::vector<double>& target,
                const CollisionAvoidanceStrategy& strategy) {
                 return to_py_move_future([&] { return arm.MoveJoint(target, strategy); });
             },
             py::arg("target"), py::arg("strategy"))
        .def("move_joint",
             [](ArmController& arm, const std::vector<std::vector<double>>& waypoints,
                const CollisionAvoidanceStrategy& strategy) {
                 return to_py_move_future([&] { return arm.MoveJoint(waypoints, strategy); });
             },
             py::arg("waypoints"), py::arg("strategy"))
        .def("move_cartesian_ptp",
             [](ArmController& arm, const Pose& target) {
                 return to_py_move_future([&] { return arm.MoveCartesianPtp(target); });
             },
             py::arg("target"))
        .def("move_cartesian_ptp",
             [](ArmController& arm, const Pose& target, const TimeLimitedStrategy& strategy) {
                 return to_py_move_future([&] { return arm.MoveCartesianPtp(target, strategy); });
             },
             py::arg("target"), py::arg("strategy"))
        .def("move_cartesian_ptp",
             [](ArmController& arm, const Pose& target,
                const KinematicLimitedStrategy& strategy) {
                 return to_py_move_future([&] { return arm.MoveCartesianPtp(target, strategy); });
             },
             py::arg("target"), py::arg("strategy"))
        .def("move_cartesian_ptp",
             [](ArmController& arm, const Pose& target,
                const CollisionAvoidanceStrategy& strategy) {
                 return to_py_move_future([&] { return arm.MoveCartesianPtp(target, strategy); });
             },
             py::arg("target"), py::arg("strategy"))
        .def("move_cartesian_line",
             [](ArmController& arm, const CartesianLineTrajectoryCalculatorTarget& target) {
                 return to_py_move_future([&] { return arm.MoveCartesianLine(target); });
             },
             py::arg("target"))
        .def("move_cartesian_line",
             [](ArmController& arm,
                const std::vector<CartesianLineTrajectoryCalculatorTarget>& targets) {
                 return to_py_move_future([&] { return arm.MoveCartesianLine(targets); });
             },
             py::arg("targets"))
        .def("homing",
             [](ArmController& arm) {
                 return to_py_move_future([&] { return arm.Homing(); });
             })
        .def("homing",
             [](ArmController& arm, const TimeLimitedStrategy& strategy) {
                 return to_py_move_future([&] { return arm.Homing(strategy); });
             },
             py::arg("strategy"))
        .def("homing",
             [](ArmController& arm, const KinematicLimitedStrategy& strategy) {
                 return to_py_move_future([&] { return arm.Homing(strategy); });
             },
             py::arg("strategy"))
        .def("homing",
             [](ArmController& arm, const CollisionAvoidanceStrategy& strategy) {
                 return to_py_move_future([&] { return arm.Homing(strategy); });
             },
             py::arg("strategy"))
        .def(
            "get_joint_states",
            [](ArmController& arm) {
                std::vector<JointState> state;
                const SDKResult<void> result = arm.GetJointStates(state);
                return to_py_result(result, std::move(state));
            },
            "Return SDKResult with data=[JointState, ...] for the latest motor state.")
        .def(
            "get_end_pose",
            [](ArmController& arm) {
                Pose pose;
                const SDKResult<void> result = arm.GetEndPose(pose);
                return to_py_result(result, pose);
            },
            "Return SDKResult with data=Pose for the current end-effector pose.")
        .def("joint_names", &ArmController::JointNames)
        .def("get_urdf_xml", &ArmController::GetUrdfXml,
             "Return the configured URDF XML string.")
        .def("__enter__",
             [](ArmController& arm) -> ArmController& { return arm; },
             py::return_value_policy::reference_internal)
        .def("__exit__",
             [](ArmController& arm, const py::object&, const py::object&,
                const py::object&) {
                 const py::gil_scoped_release release;
                 [[maybe_unused]] const SDKResult<void> result = arm.Close();
                 return false;
             });
}

}  // namespace

PYBIND11_MODULE(_core, module)
{
    module.doc() = "Native pybind11 bindings for span_sdk.";
    module.attr("__version__") = SPAN_SDK_PY_VERSION;

    py::enum_<SDKError>(module, "SDKError", "Stable SDK error codes.")
        .value("INVALID_CONFIG", SDKError::INVALID_CONFIG)
        .value("ENDPOINT_BUSY", SDKError::ENDPOINT_BUSY)
        .value("OPEN_FAILED", SDKError::OPEN_FAILED)
        .value("UNSUPPORTED_ENDPOINT", SDKError::UNSUPPORTED_ENDPOINT)
        .value("NOT_STARTED", SDKError::NOT_STARTED)
        .value("MODEL_FAILED", SDKError::MODEL_FAILED)
        .value("IK_FAILED", SDKError::IK_FAILED)
        .value("LOG_FAILED", SDKError::LOG_FAILED)
        .value("LIMIT_EXCEEDED", SDKError::LIMIT_EXCEEDED)
        .value("START_FAILED", SDKError::START_FAILED)
        .value("INVALID_ARGUMENT", SDKError::INVALID_ARGUMENT)
        .value("UNSUPPORTED_MODEL", SDKError::UNSUPPORTED_MODEL)
        .value("MODE_SWITCH_FAILED", SDKError::MODE_SWITCH_FAILED)
        .value("TRAJECTORY_FAILED", SDKError::TRAJECTORY_FAILED)
        .value("TRAJECTORY_DISCONTINUOUS", SDKError::TRAJECTORY_DISCONTINUOUS)
        .value("RESET_IN_PROGRESS", SDKError::RESET_IN_PROGRESS)
        .value("RESET_FAILED", SDKError::RESET_FAILED)
        .value("JOINT_UNAVAILABLE", SDKError::JOINT_UNAVAILABLE)
        .value("START_STATE_IN_COLLISION", SDKError::START_STATE_IN_COLLISION)
        .value("GOAL_STATE_IN_COLLISION", SDKError::GOAL_STATE_IN_COLLISION)
        .value("TRAJECTORY_TIMEOUT", SDKError::TRAJECTORY_TIMEOUT)
        .value("SAFETY_POSITION_TRACKING_LOST", SDKError::SAFETY_POSITION_TRACKING_LOST)
        .value("SAFETY_POSITION_LIMIT_EXCEEDED", SDKError::SAFETY_POSITION_LIMIT_EXCEEDED)
        .value("SAFETY_MOTOR_FAULT", SDKError::SAFETY_MOTOR_FAULT)
        .value("SAFETY_COMMUNICATION_LOST", SDKError::SAFETY_COMMUNICATION_LOST)
        .value("SAFETY_MODE_SWITCH_FAILED", SDKError::SAFETY_MODE_SWITCH_FAILED)
        .value("SAFETY_DEVICE_DISCONNECTED", SDKError::SAFETY_DEVICE_DISCONNECTED)
        .value("SDK_ERROR_START", SDKError::SDK_ERROR_START)
        .value("NOT_IMPLEMENTED", SDKError::NOT_IMPLEMENTED)
        .value("QUEUE_FULL", SDKError::QUEUE_FULL)
        .value("CAMERA_NOT_FOUND", SDKError::CAMERA_NOT_FOUND)
        .value("CAMERA_UNSUPPORTED", SDKError::CAMERA_UNSUPPORTED)
        .value("CAMERA_TIMEOUT", SDKError::CAMERA_TIMEOUT)
        .value("CAMERA_IO_ERROR", SDKError::CAMERA_IO_ERROR)
        .value("CAMERA_BUSY", SDKError::CAMERA_BUSY)
        .value("READ_FAILED", SDKError::READ_FAILED)
        .value("WRITE_FAILED", SDKError::WRITE_FAILED)
        .value("SDK_START_FAILED", SDKError::SDK_START_FAILED)
        .value("CAMERA_PERMISSION_DENIED", SDKError::CAMERA_PERMISSION_DENIED)
        .value("TASK_CANCELLED", SDKError::TASK_CANCELLED)
        .value("SERVO_CARTESIAN_RESET_FAILED", SDKError::SERVO_CARTESIAN_RESET_FAILED)
        .value("SERVO_CARTESIAN_UPDATE_FAILED", SDKError::SERVO_CARTESIAN_UPDATE_FAILED)
        .value("GRIPPER_UPDATE_FAILED", SDKError::GRIPPER_UPDATE_FAILED)
        .value("SERVO_TARGET_SUPERSEDED", SDKError::SERVO_TARGET_SUPERSEDED)
        .value("ERROR", SDKError::ERROR)
        .value("UNKNOWN", SDKError::UNKNOWN);

    py::class_<PySDKResult>(module, "SDKResult",
                            "Unified SDK return value with is_success, data and error.")
        .def(py::init([](bool is_success, py::object data, std::optional<SDKError> error) {
                 return PySDKResult{is_success, std::move(data), error};
             }),
             py::arg("is_success") = false,
             py::arg("data") = py::none(),
             py::arg("error") = std::nullopt)
        .def_readwrite("is_success", &PySDKResult::is_success)
        .def_readwrite("data", &PySDKResult::data)
        .def_readwrite("error", &PySDKResult::error)
        .def("__bool__", [](const PySDKResult& result) { return result.is_success; })
        .def("__repr__", [](const PySDKResult& result) {
            const std::string data_repr = py::cast<std::string>(py::repr(result.data));
            const std::string error_repr =
                result.error ? ("SDKError." + std::string(xr::ErrorInfo(*result.error))) : "None";
            return std::string("SDKResult(is_success=") + (result.is_success ? "True" : "False") +
                   ", data=" + data_repr + ", error=" + error_repr + ")";
        });

    py::enum_<xr::Mode>(module, "Mode", "Arm controller mode.")
        .value("IDLE", xr::Mode::IDLE)
        .value("MOVE_JOINT", xr::Mode::MOVE_JOINT)
        .value("MOVE_CARTESIAN", xr::Mode::MOVE_CARTESIAN)
        .value("GRAVITY_COMPENSATION", xr::Mode::GRAVITY_COMPENSATION)
        .value("SERVO_JOINT", xr::Mode::SERVO_JOINT)
        .value("SERVO_CARTESIAN", xr::Mode::SERVO_CARTESIAN)
        .value("PASS_THROUGH", xr::Mode::PASS_THROUGH);

    py::enum_<arm_controller_driver::ArmType>(module, "ArmType")
        .value("SpanV1", arm_controller_driver::ArmType::kSpanV1)
        .value("SpanV2", arm_controller_driver::ArmType::kSpanV2)
        .value("JqlHyV2", arm_controller_driver::ArmType::kJqlHyV2);

    py::enum_<arm_controller_driver::GripperType>(module, "GripperType")
        .value("None_", arm_controller_driver::GripperType::kNone)
        .value("ArtiXonGGripperV1", arm_controller_driver::GripperType::kArtiXonGGripperV1);

    py::enum_<arm_controller_driver::LogLevel>(module, "LogLevel")
        .value("Verbose", arm_controller_driver::LogLevel::kVerbose)
        .value("Debug", arm_controller_driver::LogLevel::kDebug)
        .value("Info", arm_controller_driver::LogLevel::kInfo)
        .value("Warning", arm_controller_driver::LogLevel::kWarning)
        .value("Error", arm_controller_driver::LogLevel::kError)
        .value("Fatal", arm_controller_driver::LogLevel::kFatal);

    py::enum_<arm_controller_driver::ControlMode>(module, "ControlMode")
        .value("Mit", arm_controller_driver::ControlMode::kMit)
        .value("Torque", arm_controller_driver::ControlMode::kTorque);

    py::enum_<arm_controller_driver::MotorStatus>(module, "MotorStatus")
        .value("Disabled", arm_controller_driver::MotorStatus::kDisabled)
        .value("Enabled", arm_controller_driver::MotorStatus::kEnabled)
        .value("EncoderError", arm_controller_driver::MotorStatus::kEncoderError)
        .value("OverVoltage", arm_controller_driver::MotorStatus::kOverVoltage)
        .value("UnderVoltage", arm_controller_driver::MotorStatus::kUnderVoltage)
        .value("OverCurrent", arm_controller_driver::MotorStatus::kOverCurrent)
        .value("MosOverTemp", arm_controller_driver::MotorStatus::kMosOverTemp)
        .value("MotorOverTemp", arm_controller_driver::MotorStatus::kMotorOverTemp)
        .value("CommError", arm_controller_driver::MotorStatus::kCommError)
        .value("Overload", arm_controller_driver::MotorStatus::kOverload)
        .value("DeviceDisconnected", arm_controller_driver::MotorStatus::kDeviceDisconnected)
        .value("CommLost", arm_controller_driver::MotorStatus::kCommLost);

    bind_data_types(module);
    bind_controller(module);

    // 仿真会话和设备选择由 C++ SDK 管理，Python 只传入调用方的配置或控制器。
    module.def("configure_dual_arm_simulation",
               [](Config& left, Config& right, const py::object& model_path) {
                   return to_py_result(
                       xr::ConfigureDualArmSimulation(left, right, filesystem_path(model_path)));
               },
               py::arg("left"), py::arg("right"), py::arg("model_path") = "");
    module.def("configure_simulation_camera",
               [](CameraParam& param, const Config& source, const std::string& camera_name) {
                   return to_py_result(xr::ConfigureSimulationCamera(param, source, camera_name));
               },
               py::arg("param"), py::arg("source"), py::arg("camera_name"));
    module.def("configure_simulation_camera",
               [](CameraParam& param, const ArmController& source, const std::string& camera_name) {
                   return to_py_result(xr::ConfigureSimulationCamera(param, source, camera_name));
               },
               py::arg("param"), py::arg("source"), py::arg("camera_name"));

    module.def(
        "error_info",
        [](SDKError error) -> const char* { return xr::ErrorInfo(error); },
        py::arg("error"));
    module.def(
        "error_info",
        [](const PySDKResult& result) -> const char* {
            if (result.error) return xr::ErrorInfo(*result.error);
            return result.is_success ? "OK" : "UNKNOWN";
        },
        py::arg("result"));
}
