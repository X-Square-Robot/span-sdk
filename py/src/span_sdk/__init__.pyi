from pathlib import Path
from typing import ContextManager, Generic, Optional, TypeVar, Union, overload

_T = TypeVar("_T")

__version__: str
PACKAGE_DIR: Path
ARMCONTROL_DIR: Path
RESOURCE_DIR: Path
SIM_MODEL_DIR: Path

class SDKError:
    INVALID_CONFIG: SDKError
    ENDPOINT_BUSY: SDKError
    OPEN_FAILED: SDKError
    UNSUPPORTED_ENDPOINT: SDKError
    NOT_STARTED: SDKError
    MODEL_FAILED: SDKError
    IK_FAILED: SDKError
    LOG_FAILED: SDKError
    LIMIT_EXCEEDED: SDKError
    START_FAILED: SDKError
    INVALID_ARGUMENT: SDKError
    UNSUPPORTED_MODEL: SDKError
    MODE_SWITCH_FAILED: SDKError
    TRAJECTORY_FAILED: SDKError
    TRAJECTORY_DISCONTINUOUS: SDKError
    RESET_IN_PROGRESS: SDKError
    RESET_FAILED: SDKError
    JOINT_UNAVAILABLE: SDKError
    START_STATE_IN_COLLISION: SDKError
    GOAL_STATE_IN_COLLISION: SDKError
    TRAJECTORY_TIMEOUT: SDKError
    SAFETY_POSITION_TRACKING_LOST: SDKError
    SAFETY_POSITION_LIMIT_EXCEEDED: SDKError
    SAFETY_MOTOR_FAULT: SDKError
    SAFETY_COMMUNICATION_LOST: SDKError
    SAFETY_MODE_SWITCH_FAILED: SDKError
    SAFETY_DEVICE_DISCONNECTED: SDKError
    SDK_ERROR_START: SDKError
    NOT_IMPLEMENTED: SDKError
    QUEUE_FULL: SDKError
    CAMERA_NOT_FOUND: SDKError
    CAMERA_UNSUPPORTED: SDKError
    CAMERA_TIMEOUT: SDKError
    CAMERA_IO_ERROR: SDKError
    CAMERA_BUSY: SDKError
    READ_FAILED: SDKError
    WRITE_FAILED: SDKError
    SDK_START_FAILED: SDKError
    CAMERA_PERMISSION_DENIED: SDKError
    TASK_CANCELLED: SDKError
    SERVO_CARTESIAN_RESET_FAILED: SDKError
    SERVO_CARTESIAN_UPDATE_FAILED: SDKError
    GRIPPER_UPDATE_FAILED: SDKError
    SERVO_TARGET_SUPERSEDED: SDKError
    ERROR: SDKError
    UNKNOWN: SDKError
    name: str
    value: int
    def __int__(self) -> int: ...
    def __index__(self) -> int: ...

class SDKResult(Generic[_T]):
    is_success: bool
    data: Optional[_T]
    error: Optional[SDKError]
    def __init__(
        self,
        is_success: bool = False,
        data: Optional[_T] = None,
        error: Optional[SDKError] = None,
    ) -> None: ...
    def __bool__(self) -> bool: ...
    def __repr__(self) -> str: ...

class Mode:
    IDLE: Mode
    MOVE_JOINT: Mode
    MOVE_CARTESIAN: Mode
    GRAVITY_COMPENSATION: Mode
    SERVO_JOINT: Mode
    SERVO_CARTESIAN: Mode
    PASS_THROUGH: Mode
    name: str
    value: int
    def __int__(self) -> int: ...
    def __index__(self) -> int: ...

class MoveFuture:
    def done(self) -> bool: ...
    def wait(self) -> None: ...
    def result(self) -> SDKResult[None]: ...

class ArmType:
    SpanV1: ArmType
    SpanV2: ArmType
    JqlHyV2: ArmType
    name: str
    value: int

class GripperType:
    None_: GripperType
    ArtiXonGGripperV1: GripperType
    name: str
    value: int

class LogLevel:
    Verbose: LogLevel
    Debug: LogLevel
    Info: LogLevel
    Warning: LogLevel
    Error: LogLevel
    Fatal: LogLevel
    name: str
    value: int

class ControlMode:
    Mit: ControlMode
    Torque: ControlMode
    name: str
    value: int

class MotorStatus:
    Disabled: MotorStatus
    Enabled: MotorStatus
    EncoderError: MotorStatus
    OverVoltage: MotorStatus
    UnderVoltage: MotorStatus
    OverCurrent: MotorStatus
    MosOverTemp: MotorStatus
    MotorOverTemp: MotorStatus
    CommError: MotorStatus
    Overload: MotorStatus
    DeviceDisconnected: MotorStatus
    CommLost: MotorStatus
    name: str
    value: int

class TimeLimitedStrategy:
    @property
    def duration_s(self) -> float: ...
    def __init__(self, duration_s: float) -> None: ...

class CollisionAvoidanceStrategy:
    @property
    def duration_s(self) -> float: ...
    def __init__(self, duration_s: float = 0.0) -> None: ...

class JointKinematicLimits:
    joint_names: list[str]
    max_vel: list[float]
    max_acc: list[float]
    max_jerk: list[float]
    def __init__(self) -> None: ...

class KinematicLimitedStrategy:
    @property
    def limits(self) -> JointKinematicLimits: ...
    def __init__(self, limits: JointKinematicLimits) -> None: ...

class CameraParam:
    device: str
    width: int
    height: int
    fps: int
    buffer_count_for_linux: int
    log_dir: str
    enable_warmup: bool
    warmup_timeout_ms: int
    def __init__(
        self,
        device: str = "",
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        buffer_count_for_linux: int = 4,
        log_dir: str = "",
        enable_warmup: bool = True,
        warmup_timeout_ms: int = 2000,
    ) -> None: ...
    def load_from_yaml(
        self,
        camera_yaml_path: Union[str, Path],
    ) -> SDKResult[None]:
        """从 schema_version 1 的 SDK YAML 的 camera 映射增量加载相机字段。

        仅更新文件中显式出现的字段；未出现的字段、device 和仿真绑定保持不变。
        类型、结构或字段语义无效时返回 ``SDKError.INVALID_CONFIG``，路径为空时
        返回 ``SDKError.INVALID_ARGUMENT``，所有失败分支均保持原配置不变。
        """

class JpegFrame:
    @property
    def bytes(self) -> bytes: ...
    @property
    def size(self) -> int: ...
    def __init__(self) -> None: ...
    def __init__(self, data: bytes) -> None: ...
    def __len__(self) -> int: ...
    def __bytes__(self) -> bytes: ...

class SimCameraCalibration:
    @property
    def width(self) -> int: ...
    @property
    def height(self) -> int: ...
    @property
    def sim_time(self) -> float: ...
    @property
    def k(self) -> list[float]: ...
    @property
    def world_from_camera(self) -> list[float]: ...

class Camera(ContextManager["Camera"]):
    def __init__(self, config: CameraParam) -> None: ...
    def open(self) -> SDKResult[None]: ...
    def take_frame(self, timeout_ms: int = 1000) -> SDKResult[JpegFrame]: ...
    def take_sim_frame(
        self,
    ) -> SDKResult[tuple[JpegFrame, SimCameraCalibration]]: ...
    def take_photo(
        self, save_path: Union[str, Path], timeout_ms: int = 1000
    ) -> SDKResult[None]: ...
    def close(self) -> SDKResult[None]: ...
    def __enter__(self) -> Camera: ...
    def __exit__(self, exc_type: object, exc: object, traceback: object) -> bool: ...

class UrdfConnection:
    joint_name: str
    parent_link: str
    child_link: str
    xyz: list[float]
    rpy: list[float]
    def __init__(
        self,
        joint_name: str,
        parent_link: str,
        child_link: str,
        xyz: list[float] = ...,
        rpy: list[float] = ...,
    ) -> None: ...

class ArmOptions:
    arm: ArmType
    gripper: GripperType
    interface_name: str
    frequency_hz: int
    joint_names: list[str]
    urdf_xml: str
    log_path: str
    log_level: LogLevel
    log_to_console: bool
    enable_protection: list[bool]
    position_lower_limit_margin: list[float]
    position_upper_limit_margin: list[float]
    following_error_threshold: list[float]
    position_limit_recovery_tolerance: list[float]
    thread_priority: int
    cpu_affinity: list[int]
    def __init__(
        self,
        arm: ArmType = ArmType.SpanV2,
        gripper: GripperType = GripperType.None_,
        interface_name: str = "",
        frequency_hz: int = 200,
        joint_names: list[str] = ...,
        urdf_xml: str = "",
        log_path: str = "",
        log_level: LogLevel = LogLevel.Info,
        log_to_console: bool = True,
        enable_protection: list[bool] = ...,
        position_lower_limit_margin: list[float] = ...,
        position_upper_limit_margin: list[float] = ...,
        following_error_threshold: list[float] = ...,
        position_limit_recovery_tolerance: list[float] = ...,
        thread_priority: int = 90,
        cpu_affinity: list[int] = ...,
    ) -> None: ...

class JointImpedanceCalculatorParams:
    joint_names: list[str]
    kp: list[float]
    kd: list[float]
    def __init__(
        self,
        joint_names: list[str] = ...,
        kp: list[float] = ...,
        kd: list[float] = ...,
    ) -> None: ...

class CartesianCalculatorParams:
    joint_names: list[str]
    base_link: str
    ee_link: str
    position_tolerance: float
    orientation_tolerance: float
    max_iterations: int
    max_attempts: int
    damping: float
    max_joint_step: float
    initial_joint_limit_tolerance: float
    max_solve_time: float
    position_threshold: list[float]
    orientation_threshold: list[float]
    initial_attempts: list[int]
    initial_iterations: list[int]
    def __init__(self) -> None: ...

class CartesianQpCalculatorParams:
    joint_names: list[str]
    kp: list[float]
    kd: list[float]
    base_link: str
    ee_link: str
    period: float
    max_linear_velocity: float
    max_angular_velocity: float
    position_filter_alpha: float
    orientation_filter_alpha: float
    position_gain: float
    orientation_gain: float
    position_weight: float
    orientation_weight: float
    regularization_weight: float
    temporal_smoothing_weight: float
    posture_target: list[float]
    posture_gain: float
    posture_weight: float
    joint_lower_limit_margin: list[float]
    joint_upper_limit_margin: list[float]
    joint_limit_velocity_gain: float
    initial_joint_limit_tolerance: float
    def __init__(self) -> None: ...

class JointCollisionTrajectoryCalculatorParams:
    joint_names: list[str]
    srdf_xml: str
    default_max_vel: list[float]
    default_max_acc: list[float]
    default_max_jerk: list[float]
    period: float
    initial_joint_limit_tolerance: float
    max_solve_time: float
    max_planning_attempts: int
    totg_path_tolerance: float
    def __init__(self) -> None: ...

class CartesianLineTrajectoryCalculatorParams(CartesianCalculatorParams):
    period: float
    max_total_solve_time: float
    max_joint_velocity: float
    def __init__(self) -> None: ...

class GravityCalculatorParams:
    joint_names: list[str]
    virtual_wall_enable: bool
    virtual_wall_lower_margin: list[float]
    virtual_wall_upper_margin: list[float]
    virtual_wall_stiffness: list[float]
    virtual_wall_damping: list[float]
    virtual_wall_max_torque: list[float]
    def __init__(self, joint_names: list[str] = ...) -> None: ...

class GripperImpedanceCalculatorParams:
    joint_name: str
    kp: float
    kd: float
    joint_integral_gain: float
    joint_integral_limit_lower: float
    joint_integral_limit_upper: float
    joint_torque_limit: float
    holding_torque: float
    holding_torque_threshold: float
    holding_torque_smooth_width: float
    period: float
    def __init__(
        self,
        joint_name: str = "gripper",
        kp: float = 4.0,
        kd: float = 0.15,
        joint_integral_gain: float = 100.0,
        joint_integral_limit_lower: float = -1.0,
        joint_integral_limit_upper: float = 0.0,
        joint_torque_limit: float = 2.5,
        holding_torque: float = -1.15,
        holding_torque_threshold: float = 0.05,
        holding_torque_smooth_width: float = 0.05,
        period: float = 0.005,
    ) -> None: ...

class Pose:
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float
    def __init__(
        self,
        x: float = 0.0,
        y: float = 0.0,
        z: float = 0.0,
        qx: float = 0.0,
        qy: float = 0.0,
        qz: float = 0.0,
        qw: float = 1.0,
    ) -> None: ...

class CartesianLineTrajectoryTarget(Pose):
    max_linear_velocity: float
    max_linear_acceleration: float
    max_angular_velocity: float
    max_angular_acceleration: float
    def __init__(self) -> None: ...

class JointState:
    joint_name: str
    position: float
    velocity: float
    torque: float
    status: MotorStatus
    def __init__(
        self,
        joint_name: str = "",
        position: float = 0.0,
        velocity: float = 0.0,
        torque: float = 0.0,
        status: MotorStatus = MotorStatus.Disabled,
    ) -> None: ...

class ActuatorCommand:
    joint_name: str
    mode: ControlMode
    position: float
    velocity: float
    torque: float
    kp: float
    kd: float
    def __init__(
        self,
        joint_name: str = "",
        mode: ControlMode = ControlMode.Mit,
        position: float = 0.0,
        velocity: float = 0.0,
        torque: float = 0.0,
        kp: float = 0.0,
        kd: float = 0.0,
    ) -> None: ...

class Config:
    arm: ArmOptions
    thread_priority: int
    cpu_affinity: list[int]
    arm_params: JointImpedanceCalculatorParams
    cartesian_params: CartesianCalculatorParams
    cartesian_qp_params: CartesianQpCalculatorParams
    cartesian_line_params: CartesianLineTrajectoryCalculatorParams
    gravity_params: GravityCalculatorParams
    gripper_params: GripperImpedanceCalculatorParams
    joint_collision_params: JointCollisionTrajectoryCalculatorParams
    home_positions: list[float]
    use_default_kinematic_limits: bool
    max_vel: list[float]
    max_acc: list[float]
    max_jerk: list[float]
    simulation: bool
    simulation_viewer: bool
    simulation_model_path: Union[str, Path]
    log_dir: str
    def __init__(self) -> None: ...
    def set_thread_scheduling(
        self,
        arm_thread_priority: int,
        arm_cpu_affinity: list[int],
        sdk_thread_priority: int,
        sdk_cpu_affinity: list[int],
    ) -> SDKResult[None]:
        """同时设置驱动层与 SDK 控制线程的优先级和 CPU 亲和性。

        两组优先级均须位于 ``[0, 99]``，0 表示不提升 Linux ``SCHED_FIFO`` 优先级；核号不得小于 0。
        当 ``sdk_thread_priority > 0`` 时必须满足
        ``arm_thread_priority > sdk_thread_priority``，双方为 0 或仅驱动层启用
        实时调度则允许。参数非法时返回 ``SDKError.INVALID_ARGUMENT`` 并保持原配置不变。
        成功后，后续 :meth:`load_arm_control_from_yaml` 保留本次显式设置的驱动线程调度参数。
        """

    def combine_urdf(
        self,
        arm_type: ArmType,
        arm_urdf_path: Union[str, Path],
        gripper_type: GripperType = GripperType.None_,
        gripper_urdf_path: Union[str, Path] = "",
    ) -> SDKResult[None]:
        """拼接 URDF 并写入 ``arm.arm``、``arm.gripper`` 和 ``arm.urdf_xml``。

        推荐先调用本方法确定型号和 URDF，再调用 :meth:`load_arm_control_from_yaml`。若已通过
        :meth:`load_arm_control_from_yaml` 提交 YAML，传入的臂和夹爪型号必须与当前配置完全一致；
        不一致时返回 ``SDKError.INVALID_CONFIG``，不访问 URDF 文件，且保持原配置不变。
        """

    def load_arm_control_from_yaml(
        self,
        arm_yaml_path: Union[str, Path],
        gripper_yaml_path: Union[str, Path] = "",
        frequency_hz: int = 200,
    ) -> SDKResult[None]:
        """加载 YAML 参数并保留调用方已填写的运行时字段。

        推荐在 :meth:`combine_urdf` 之后调用。若已通过 :meth:`combine_urdf` 提交非空
        URDF，YAML 中的臂和夹爪型号必须与当前配置完全一致；不一致时返回
        ``SDKError.INVALID_CONFIG``，且保持原配置不变。本方法不要求 ``arm.urdf_xml``
        非空，也可单独调用或用于手动填写 URDF 后的配置。
        """

    def load_sdk_from_yaml(
        self,
        sdk_yaml_path: Union[str, Path],
    ) -> SDKResult[None]:
        """从 schema_version 1 的 SDK YAML 增量加载 SDK 层字段。

        仅更新文件中显式出现的字段；类型、结构或字段语义无效时返回
        ``SDKError.INVALID_CONFIG``，路径为空时返回 ``SDKError.INVALID_ARGUMENT``，
        所有失败分支均保持原配置不变。
        """


class ArmController(ContextManager["ArmController"]):
    def __init__(self, config: Config) -> None: ...
    def start(self) -> SDKResult[None]: ...
    def reset_driver(self) -> SDKResult[None]: ...
    def stop(self) -> SDKResult[None]: ...
    def close(self) -> SDKResult[None]: ...
    def is_running(self) -> bool: ...
    def get_mode(self) -> Mode: ...
    def set_mode(self, mode: Mode) -> MoveFuture: ...
    def set_joint_position(self, target: list[float]) -> MoveFuture: ...
    def set_cartesian_pose(self, target: Pose) -> MoveFuture: ...
    def set_driver_cmd(self, command: ActuatorCommand) -> MoveFuture: ...
    def set_gripper_target(self, target: float) -> MoveFuture: ...
    def switch_to_zero_force_mode(self) -> MoveFuture: ...
    @overload
    def move_joint(self, target: list[float]) -> MoveFuture: ...
    @overload
    def move_joint(self, waypoints: list[list[float]]) -> MoveFuture: ...
    @overload
    def move_joint(
        self, target: list[float], strategy: TimeLimitedStrategy
    ) -> MoveFuture: ...
    @overload
    def move_joint(
        self, waypoints: list[list[float]], strategy: TimeLimitedStrategy
    ) -> MoveFuture: ...
    @overload
    def move_joint(
        self, target: list[float], strategy: KinematicLimitedStrategy
    ) -> MoveFuture: ...
    @overload
    def move_joint(
        self, waypoints: list[list[float]], strategy: KinematicLimitedStrategy
    ) -> MoveFuture: ...
    @overload
    def move_joint(
        self, target: list[float], strategy: CollisionAvoidanceStrategy
    ) -> MoveFuture: ...
    @overload
    def move_joint(
        self, waypoints: list[list[float]], strategy: CollisionAvoidanceStrategy
    ) -> MoveFuture: ...
    @overload
    def move_cartesian_ptp(self, target: Pose) -> MoveFuture: ...
    @overload
    def move_cartesian_ptp(
        self, target: Pose, strategy: TimeLimitedStrategy
    ) -> MoveFuture: ...
    @overload
    def move_cartesian_ptp(
        self, target: Pose, strategy: KinematicLimitedStrategy
    ) -> MoveFuture: ...
    @overload
    def move_cartesian_ptp(
        self, target: Pose, strategy: CollisionAvoidanceStrategy
    ) -> MoveFuture: ...
    @overload
    def move_cartesian_line(
        self, target: CartesianLineTrajectoryTarget
    ) -> MoveFuture: ...
    @overload
    def move_cartesian_line(
        self, targets: list[CartesianLineTrajectoryTarget]
    ) -> MoveFuture: ...
    @overload
    def homing(self) -> MoveFuture: ...
    @overload
    def homing(self, strategy: TimeLimitedStrategy) -> MoveFuture: ...
    @overload
    def homing(self, strategy: KinematicLimitedStrategy) -> MoveFuture: ...
    @overload
    def homing(self, strategy: CollisionAvoidanceStrategy) -> MoveFuture: ...
    def get_joint_states(self) -> SDKResult[list[JointState]]: ...
    def get_end_pose(self) -> SDKResult[Pose]: ...
    def joint_names(self) -> list[str]: ...
    def get_urdf_xml(self) -> str: ...
    def __enter__(self) -> ArmController: ...
    def __exit__(self, exc_type: object, exc: object, traceback: object) -> bool: ...

@overload
def error_info(error: SDKError) -> str: ...
@overload
def error_info(result: SDKResult[object]) -> str: ...
def combine_urdf(
    arm_urdf_path: Union[str, Path],
    end_effector_urdf_path: Union[str, Path] = "",
    sensor_urdf_paths: list[str] = ...,
    end_effector_connection: UrdfConnection = ...,
    sensor_connections: list[UrdfConnection] = ...,
) -> SDKResult[str]: ...
def default_arm_urdf() -> Path: ...
def default_arm_config() -> Path: ...
def default_gripper_urdf() -> Path: ...
def default_gripper_config() -> Path: ...
def default_sdk_config() -> Path: ...
def default_camera_config() -> Path: ...
def default_sim_model() -> Path: ...
def default_dual_sim_model() -> Path: ...
def default_dual_arm_model() -> Path: ...
def default_urdf_xml() -> str: ...
def load_urdf_xml(
    arm_urdf_path: Union[str, Path],
    end_effector_urdf_path: Union[str, Path] = "",
) -> str: ...


def configure_dual_arm_simulation(
    left: Config, right: Config, model_path: Union[str, Path] = ""
) -> SDKResult[None]: ...
def configure_simulation_camera(
    param: CameraParam, source: Union[Config, ArmController], camera_name: str
) -> SDKResult[None]: ...
