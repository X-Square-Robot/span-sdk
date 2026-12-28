"""加载 span_sdk 的 Python 绑定，并从实际加载的 arm_control 所在前缀读取模型。"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Union

# 由系统动态链接器解析扩展依赖，wheel 内的相对运行路径指向配套动态库。
from . import _core
from ._version import __version__
from ._core import (
    ActuatorCommand,
    ArmController,
    ArmOptions,
    ArmType,
    Camera,
    CameraParam,
    CartesianCalculatorParams,
    CartesianLineTrajectoryCalculatorParams,
    CartesianLineTrajectoryTarget,
    CartesianQpCalculatorParams,
    CollisionAvoidanceStrategy,
    Config,
    ControlMode,
    GravityCalculatorParams,
    GripperImpedanceCalculatorParams,
    GripperType,
    JpegFrame,
    JointCollisionTrajectoryCalculatorParams,
    JointKinematicLimits,
    JointImpedanceCalculatorParams,
    JointState,
    KinematicLimitedStrategy,
    LogLevel,
    Mode,
    MotorStatus,
    MoveFuture,
    Pose,
    SDKResult,
    SDKError,
    SimCameraCalibration,
    TimeLimitedStrategy,
    UrdfConnection,
    combine_urdf,
    configure_dual_arm_simulation,
    configure_simulation_camera,
    error_info,
)


def _loaded_armcontrol_root() -> Path:
    """从动态链接器实际载入的库路径推断安装前缀，无法推断时报告实际库路径。"""

    library = _core._armcontrol_common_library
    if library:
        # 搜索目录或库文件均可能是符号链接，接受装载路径及其规范路径。
        path = Path(library)
        for candidate in (path.absolute(), path.resolve()):
            # 标准布局下库位于 <prefix>/lib/，上一级即安装前缀。
            if candidate.parent.name == "lib":
                return candidate.parent.parent.resolve()
    raise ImportError(
        f"Cannot locate arm_control resources from the loaded library {library!r}."
    )


PACKAGE_DIR = Path(__file__).resolve().parent
ARMCONTROL_DIR = _loaded_armcontrol_root()
RESOURCE_DIR = ARMCONTROL_DIR / "share" / "armcontrol" / "resource"
SIM_MODEL_DIR = PACKAGE_DIR / "share" / "sim" / "models"
_DEFAULT_SIM_ARM = "span_v2"
_SCENES_DIR = SIM_MODEL_DIR / "scenes"
_ASSEMBLIES_DIR = SIM_MODEL_DIR / "assemblies"


def _default_urdf(component: str, model: str) -> Path:
    """根据组件与型号返回 URDF 路径，资源缺失时报告实际文件路径。"""

    path = RESOURCE_DIR / component / model / f"{model}.urdf"
    if not path.is_file():
        raise FileNotFoundError(f"arm_control model not found: {path}")
    return path


def default_arm_urdf() -> Path:
    """返回配套 arm_control 的 SpanV2 机械臂组件 URDF，资源缺失时抛出 FileNotFoundError。"""

    return _default_urdf("arm", "SpanV2")


def default_gripper_urdf() -> Path:
    """返回配套 arm_control 的 ArtiXonGGripperV1 夹爪 URDF，资源缺失时抛出 FileNotFoundError。"""

    return _default_urdf("gripper", "ArtiXonGGripperV1")


def default_arm_config() -> Path:
    """返回配套 arm_control 的 SpanV2 YAML 配置路径。"""

    return RESOURCE_DIR / "arm" / "SpanV2" / "params.yaml"


def default_gripper_config() -> Path:
    """返回配套 arm_control 的默认夹爪 YAML 配置路径。"""

    return RESOURCE_DIR / "gripper" / "ArtiXonGGripperV1" / "params.yaml"


def default_sdk_config() -> Path:
    """返回 wheel 自带的 SDK 默认配置 ``sdk_config.yaml`` 路径。"""

    return PACKAGE_DIR / "share" / "span_sdk" / "sdk_config.yaml"


def default_camera_config() -> Path:
    """返回 wheel 内包含 camera 配置的 ``sdk_config.yaml`` 路径。"""

    return default_sdk_config()


def default_sim_model() -> Path:
    """返回包内默认单臂 MuJoCo 仿真场景 MJCF 路径。"""

    return _SCENES_DIR / f"{_DEFAULT_SIM_ARM}.xml"


def default_dual_sim_model() -> Path:
    """返回包内默认双臂 MuJoCo 仿真场景 MJCF 路径。"""

    return _SCENES_DIR / f"{_DEFAULT_SIM_ARM}_dual.xml"


def default_dual_arm_model() -> Path:
    """返回包内默认双臂本体（无地板与执行器，便于 MjSpec 组合）MJCF 路径。"""

    return _ASSEMBLIES_DIR / f"{_DEFAULT_SIM_ARM}_dual_arm.xml"


def load_urdf_xml(
    arm_urdf_path: Union[str, Path],
    end_effector_urdf_path: Union[str, Path] = "",
) -> str:
    """组合机械臂和末端组件 URDF，返回可直接写入 Config.arm.urdf_xml 的 XML。"""

    res = combine_urdf(
        os.fspath(arm_urdf_path),
        os.fspath(end_effector_urdf_path),
        end_effector_connection=UrdfConnection(
            joint_name="gripper_connector",
            parent_link="arm_link6",
            child_link="gripper_base_link",
        ),
    )
    if not res.is_success:
        message = error_info(res)
        code = int(res.error) if res.error is not None else 0
        raise RuntimeError(f"combine_urdf 失败: {message} (0x{code:04X})")
    return res.data


def default_urdf_xml() -> str:
    """使用配套 arm_control 默认机械臂和夹爪资源生成组合 URDF XML。"""

    return load_urdf_xml(default_arm_urdf(), default_gripper_urdf())


__all__ = [
    "ActuatorCommand",
    "ArmController",
    "ArmOptions",
    "ArmType",
    "ARMCONTROL_DIR",
    "Camera",
    "CameraParam",
    "CartesianCalculatorParams",
    "CartesianLineTrajectoryCalculatorParams",
    "CartesianLineTrajectoryTarget",
    "CartesianQpCalculatorParams",
    "CollisionAvoidanceStrategy",
    "Config",
    "ControlMode",
    "GravityCalculatorParams",
    "GripperImpedanceCalculatorParams",
    "GripperType",
    "JpegFrame",
    "JointCollisionTrajectoryCalculatorParams",
    "JointKinematicLimits",
    "JointImpedanceCalculatorParams",
    "JointState",
    "KinematicLimitedStrategy",
    "LogLevel",
    "Mode",
    "MotorStatus",
    "MoveFuture",
    "PACKAGE_DIR",
    "Pose",
    "RESOURCE_DIR",
    "SDKResult",
    "SIM_MODEL_DIR",
    "SDKError",
    "SimCameraCalibration",
    "TimeLimitedStrategy",
    "UrdfConnection",
    "combine_urdf",
    "configure_dual_arm_simulation",
    "configure_simulation_camera",
    "default_arm_urdf",
    "default_arm_config",
    "default_camera_config",
    "default_dual_arm_model",
    "default_dual_sim_model",
    "default_gripper_urdf",
    "default_gripper_config",
    "default_sdk_config",
    "default_sim_model",
    "default_urdf_xml",
    "error_info",
    "load_urdf_xml",
]
