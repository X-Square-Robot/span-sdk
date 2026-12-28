from __future__ import annotations

import importlib.metadata
from itertools import permutations
import os
import signal
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

import span_sdk as sdk


class SDKResultTestCase(unittest.TestCase):
    """绑定和仿真用例共用的 SDKResult 断言。"""

    def assert_ok(self, result: sdk.SDKResult[object]) -> None:
        self.assertIsInstance(result, sdk.SDKResult)
        self.assertTrue(result.is_success)
        self.assertTrue(bool(result))
        self.assertIsNone(result.error)

    def assert_err(
        self, result: sdk.SDKResult[object], expected: sdk.SDKError
    ) -> None:
        self.assertIsInstance(result, sdk.SDKResult)
        self.assertFalse(result.is_success)
        self.assertFalse(bool(result))
        self.assertIsNone(result.data)
        self.assertEqual(result.error, expected)


def config_snapshot(config: sdk.Config) -> tuple[object, ...]:
    """提取 URDF/YAML 提交可能修改的关键字段，用于验证失败调用保持配置不变。"""

    return (
        config.arm.arm,
        config.arm.gripper,
        config.arm.interface_name,
        config.arm.log_path,
        config.arm.frequency_hz,
        config.arm.urdf_xml,
        tuple(config.arm.joint_names),
        tuple(config.arm.enable_protection),
        tuple(config.arm.position_lower_limit_margin),
        tuple(config.arm.position_upper_limit_margin),
        tuple(config.arm.following_error_threshold),
        tuple(config.arm.position_limit_recovery_tolerance),
        tuple(config.arm_params.joint_names),
        tuple(config.arm_params.kp),
        tuple(config.arm_params.kd),
        config.gripper_params.joint_name,
        config.gripper_params.kp,
        config.gripper_params.kd,
        config.gripper_params.period,
        config.cartesian_qp_params.period,
        tuple(config.joint_collision_params.joint_names),
        config.joint_collision_params.srdf_xml,
        config.joint_collision_params.period,
        config.arm.thread_priority,
        tuple(config.arm.cpu_affinity),
        config.thread_priority,
        tuple(config.cpu_affinity),
    )


_ARM_FIELDS = (
    "arm",
    "gripper",
    "interface_name",
    "frequency_hz",
    "joint_names",
    "urdf_xml",
    "log_path",
    "log_level",
    "log_to_console",
    "enable_protection",
    "position_lower_limit_margin",
    "position_upper_limit_margin",
    "following_error_threshold",
    "position_limit_recovery_tolerance",
    "thread_priority",
    "cpu_affinity",
)

_CONFIG_PARAMETER_FIELDS = (
    (
        "arm_params",
        ("joint_names", "kp", "kd"),
    ),
    (
        "cartesian_params",
        (
            "joint_names",
            "base_link",
            "ee_link",
            "position_tolerance",
            "orientation_tolerance",
            "max_iterations",
            "max_attempts",
            "damping",
            "max_joint_step",
            "initial_joint_limit_tolerance",
            "max_solve_time",
            "position_threshold",
            "orientation_threshold",
            "initial_attempts",
            "initial_iterations",
        ),
    ),
    (
        "cartesian_qp_params",
        (
            "joint_names",
            "kp",
            "kd",
            "base_link",
            "ee_link",
            "period",
            "max_linear_velocity",
            "max_angular_velocity",
            "position_filter_alpha",
            "orientation_filter_alpha",
            "position_gain",
            "orientation_gain",
            "position_weight",
            "orientation_weight",
            "regularization_weight",
            "temporal_smoothing_weight",
            "posture_target",
            "posture_gain",
            "posture_weight",
            "joint_lower_limit_margin",
            "joint_upper_limit_margin",
            "joint_limit_velocity_gain",
            "initial_joint_limit_tolerance",
        ),
    ),
    (
        "cartesian_line_params",
        (
            "joint_names",
            "base_link",
            "ee_link",
            "position_tolerance",
            "orientation_tolerance",
            "max_iterations",
            "max_attempts",
            "damping",
            "max_joint_step",
            "initial_joint_limit_tolerance",
            "max_solve_time",
            "position_threshold",
            "orientation_threshold",
            "initial_attempts",
            "initial_iterations",
            "period",
            "max_total_solve_time",
            "max_joint_velocity",
        ),
    ),
    (
        "gravity_params",
        (
            "joint_names",
            "virtual_wall_enable",
            "virtual_wall_lower_margin",
            "virtual_wall_upper_margin",
            "virtual_wall_stiffness",
            "virtual_wall_damping",
            "virtual_wall_max_torque",
        ),
    ),
    (
        "gripper_params",
        (
            "joint_name",
            "kp",
            "kd",
            "joint_integral_gain",
            "joint_integral_limit_lower",
            "joint_integral_limit_upper",
            "joint_torque_limit",
            "holding_torque",
            "holding_torque_threshold",
            "holding_torque_smooth_width",
            "period",
        ),
    ),
    (
        "joint_collision_params",
        (
            "joint_names",
            "srdf_xml",
            "default_max_vel",
            "default_max_acc",
            "default_max_jerk",
            "period",
            "initial_joint_limit_tolerance",
            "max_solve_time",
            "max_planning_attempts",
            "totg_path_tolerance",
        ),
    ),
)


def sdk_config_snapshot(config: sdk.Config) -> tuple[object, ...]:
    """提取由 SDK YAML 管理的全部 11 个字段，验证精确增量和失败回滚。"""

    return (
        tuple(config.home_positions),
        config.use_default_kinematic_limits,
        tuple(config.max_vel),
        tuple(config.max_acc),
        tuple(config.max_jerk),
        config.log_dir,
        config.thread_priority,
        tuple(config.cpu_affinity),
        config.simulation,
        config.simulation_model_path,
        config.simulation_viewer,
    )


def _object_snapshot(obj: object, fields: tuple[str, ...]) -> tuple[object, ...]:
    """按字段名提取 Python 绑定对象，并把数组转成不可变元组用于比较。"""

    values = []
    for field in fields:
        value = getattr(obj, field)
        values.append(tuple(value) if isinstance(value, list) else value)
    return tuple(values)


def non_sdk_config_snapshot(config: sdk.Config) -> tuple[object, ...]:
    """提取全部公开 arm 与计算器字段，验证 SDK YAML 不触碰其他配置层。"""

    values = [_object_snapshot(config.arm, _ARM_FIELDS)]
    for attribute, fields in _CONFIG_PARAMETER_FIELDS:
        values.append(_object_snapshot(getattr(config, attribute), fields))
    return tuple(values)


def full_config_snapshot(config: sdk.Config) -> tuple[object, ...]:
    """组合 SDK 层与非 SDK 层的公开状态，用于调用顺序一致性断言。"""

    return sdk_config_snapshot(config), non_sdk_config_snapshot(config)


def make_sdk_incremental_baseline() -> sdk.Config:
    """构造所有字段均带哨兵值的配置，供增量加载测试确认未写字段不被覆盖。"""

    config = sdk.Config()
    config.arm.interface_name = "keep_can"
    config.arm.frequency_hz = 321
    config.arm.joint_names = ["keep_arm_joint"]
    config.arm.thread_priority = 40
    config.arm.cpu_affinity = [2, 3]
    config.arm_params.joint_names = ["keep_impedance_joint"]
    config.arm_params.kp = [1.25]
    config.arm_params.kd = [0.25]
    config.cartesian_params.max_iterations = 17
    config.cartesian_qp_params.position_gain = 33.0
    config.cartesian_line_params.max_total_solve_time = 4.0
    config.gravity_params.virtual_wall_enable = True
    config.gripper_params.joint_name = "keep_gripper"
    config.joint_collision_params.max_planning_attempts = 7
    config.home_positions = [0.01, 0.02, 0.03, 0.04, 0.05, 0.06]
    config.use_default_kinematic_limits = True
    config.max_vel = [0.6] * 6
    config.max_acc = [1.2] * 6
    config.max_jerk = [6.0] * 6
    config.log_dir = "keep_sdk_log"
    config.thread_priority = 55
    config.cpu_affinity = [1, 4]
    config.simulation = False
    config.simulation_model_path = "keep_model.xml"
    config.simulation_viewer = False
    return config


class BindingApiTest(SDKResultTestCase):
    def test_default_types_and_nested_config(self) -> None:
        config = sdk.Config()
        config.arm.interface_name = "can1"
        config.arm.gripper = sdk.GripperType.ArtiXonGGripperV1
        config.arm.urdf_xml = sdk.default_urdf_xml()
        config.arm_params.joint_names = [
            "shoulder",
            "arm_joint2",
            "arm_joint3",
            "arm_joint4",
            "arm_joint5",
            "arm_joint6",
        ]
        config.home_positions = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        config.cartesian_params.joint_names = list(config.arm_params.joint_names)
        config.cartesian_params.max_solve_time = 0.25
        config.cartesian_qp_params.joint_names = list(config.arm_params.joint_names)
        config.cartesian_qp_params.period = 1.0 / config.arm.frequency_hz
        config.cartesian_qp_params.max_linear_velocity = 1.5
        config.cartesian_qp_params.posture_weight = 0.01
        config.cartesian_line_params.max_total_solve_time = 2.0
        config.use_default_kinematic_limits = True
        config.max_vel = [0.4, 0.4, 0.4, 0.5, 0.5, 0.5]

        self.assertEqual(config.arm.interface_name, "can1")
        self.assertEqual(config.arm.gripper, sdk.GripperType.ArtiXonGGripperV1)
        self.assertEqual(config.arm_params.joint_names[0], "shoulder")
        self.assertEqual(len(config.home_positions), 6)
        self.assertEqual(config.cartesian_params.max_solve_time, 0.25)
        self.assertIsInstance(
            config.cartesian_qp_params, sdk.CartesianQpCalculatorParams
        )
        self.assertEqual(config.cartesian_qp_params.max_linear_velocity, 1.5)
        self.assertEqual(config.cartesian_qp_params.posture_weight, 0.01)
        self.assertEqual(
            config.cartesian_qp_params.period, 1.0 / config.arm.frequency_hz
        )
        self.assertEqual(config.cartesian_line_params.max_total_solve_time, 2.0)
        self.assertEqual(config.max_vel[0], 0.4)
        self.assertEqual(
            sdk.__version__,
            importlib.metadata.version("span-sdk"),
        )
        self.assertEqual(sdk._core.__version__, sdk.__version__)
        self.assertTrue(sdk.default_arm_urdf().is_file())
        self.assertTrue(sdk.default_gripper_urdf().is_file())
        self.assertIn("<robot", config.arm.urdf_xml)
        self.assertIn('name="arm_base_link"', config.arm.urdf_xml)
        self.assertIn('name="gripper_base_link"', config.arm.urdf_xml)

    def test_urdf_combiner(self) -> None:
        connection = sdk.UrdfConnection(
            joint_name="gripper_connector",
            parent_link="arm_link6",
            child_link="gripper_base_link",
            xyz=[0.0, 0.0, 0.01],
            rpy=[0.0, 0.0, 0.0],
        )
        res = sdk.combine_urdf(
            sdk.default_arm_urdf(),
            sdk.default_gripper_urdf(),
            end_effector_connection=connection,
        )
        self.assert_ok(res)
        self.assertIsInstance(res.data, str)
        self.assertIn("<robot", res.data)
        self.assertEqual(connection.xyz, [0.0, 0.0, 0.01])

        missing_res = sdk.combine_urdf("/tmp/span_sdk_missing_arm.urdf")
        self.assertFalse(missing_res.is_success)
        self.assertIsNone(missing_res.data)
        self.assertIsNotNone(missing_res.error)

    def test_config_combine_urdf_and_get_urdf_xml(self) -> None:
        combined_cfg = sdk.Config()
        self.assert_ok(
            combined_cfg.combine_urdf(
                sdk.ArmType.SpanV2,
                sdk.default_arm_urdf(),
                sdk.GripperType.ArtiXonGGripperV1,
                sdk.default_gripper_urdf(),
            )
        )
        self.assertEqual(combined_cfg.arm.arm, sdk.ArmType.SpanV2)
        self.assertEqual(combined_cfg.arm.gripper, sdk.GripperType.ArtiXonGGripperV1)
        self.assertIn("<robot", combined_cfg.arm.urdf_xml)
        self.assertIn("gripper_connector", combined_cfg.arm.urdf_xml)

        combined_arm = sdk.ArmController(combined_cfg)
        self.assertEqual(combined_arm.get_urdf_xml(), combined_cfg.arm.urdf_xml)
        empty_arm = sdk.ArmController(sdk.Config())
        self.assertEqual(empty_arm.get_urdf_xml(), "")

        saved_xml = combined_cfg.arm.urdf_xml
        self.assert_err(
            combined_cfg.combine_urdf(sdk.ArmType.SpanV2, ""),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        self.assert_err(
            combined_cfg.combine_urdf(
                sdk.ArmType.SpanV2,
                sdk.default_arm_urdf(),
                sdk.GripperType.ArtiXonGGripperV1,
                "",
            ),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        self.assert_err(
            combined_cfg.combine_urdf(
                sdk.ArmType.SpanV2,
                sdk.default_arm_urdf(),
                sdk.GripperType.None_,
                sdk.default_gripper_urdf(),
            ),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        missing_res = combined_cfg.combine_urdf(
            sdk.ArmType.SpanV2,
            "/tmp/span_sdk_missing_arm.urdf",
        )
        self.assertFalse(missing_res.is_success)
        self.assertEqual(combined_cfg.arm.arm, sdk.ArmType.SpanV2)
        self.assertEqual(combined_cfg.arm.gripper, sdk.GripperType.ArtiXonGGripperV1)
        self.assertEqual(combined_cfg.arm.urdf_xml, saved_xml)

        arm_only = sdk.Config()
        self.assert_ok(
            arm_only.combine_urdf(
                sdk.ArmType.SpanV2,
                sdk.default_arm_urdf(),
                sdk.GripperType.None_,
                "",
            )
        )
        self.assertEqual(arm_only.arm.arm, sdk.ArmType.SpanV2)
        self.assertEqual(arm_only.arm.gripper, sdk.GripperType.None_)
        self.assertNotIn("gripper_connector", arm_only.arm.urdf_xml)

    def test_config_load_arm_control_from_yaml(self) -> None:
        config = sdk.Config()
        config.arm.interface_name = "can_test"
        config.arm.log_path = "/tmp/span_sdk_py_arm_control"
        config.arm.urdf_xml = '<robot name="keep"/>'
        self.assertTrue(sdk.default_arm_config().is_file())
        self.assertTrue(sdk.default_gripper_config().is_file())
        self.assert_ok(
            config.load_arm_control_from_yaml(
                sdk.default_arm_config(),
                sdk.default_gripper_config(),
                250,
            )
        )
        self.assertEqual(config.arm.interface_name, "can_test")
        self.assertEqual(config.arm.log_path, "/tmp/span_sdk_py_arm_control")
        self.assertEqual(config.arm.urdf_xml, '<robot name="keep"/>')
        self.assertEqual(config.arm.frequency_hz, 250)
        self.assertAlmostEqual(config.cartesian_qp_params.period, 0.004)
        self.assertEqual(config.arm_params.kp[3:], [240.0, 250.0, 230.0])
        self.assertEqual(config.arm_params.kd[3:], [1.2, 1.4, 1.3])
        self.assertEqual(config.gripper_params.joint_name, "gripper")
        self.assertIn("<robot", config.joint_collision_params.srdf_xml)

        arm = sdk.ArmController(config)
        try:
            strategy = sdk.CollisionAvoidanceStrategy()
            self.assert_err(
                arm.move_joint([0.0] * 6, strategy).result(),
                sdk.SDKError.NOT_STARTED,
            )
            self.assert_err(
                arm.homing(strategy).result(),
                sdk.SDKError.NOT_STARTED,
            )
        finally:
            arm.close()

        saved_xml = config.arm.urdf_xml
        self.assert_err(
            config.load_arm_control_from_yaml(sdk.default_arm_config(), "", 500),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        self.assertEqual(config.arm.frequency_hz, 250)
        self.assertEqual(config.arm.urdf_xml, saved_xml)

        arm_only = sdk.Config()
        self.assert_ok(arm_only.load_arm_control_from_yaml(sdk.default_arm_config(), "", 200))
        self.assertEqual(arm_only.arm.gripper, sdk.GripperType.None_)
        self.assertEqual(arm_only.gripper_params.joint_name, "")

    def test_default_sdk_config(self) -> None:
        """验证 wheel 内的默认 YAML 覆盖全部 SDK 字段并匹配 Config 默认值。"""

        expected_path = (
            sdk.PACKAGE_DIR / "share" / "span_sdk" / "sdk_config.yaml"
        )
        self.assertEqual(sdk.default_sdk_config(), expected_path)
        self.assertIn("default_sdk_config", sdk.__all__)
        self.assertEqual(sdk.default_camera_config(), expected_path)
        self.assertIn("default_camera_config", sdk.__all__)
        self.assertTrue(expected_path.is_file())
        self.assertGreater(expected_path.stat().st_size, 0)

        config = sdk.Config()
        self.assert_ok(config.load_sdk_from_yaml(expected_path))
        self.assertEqual(
            sdk_config_snapshot(config),
            sdk_config_snapshot(sdk.Config()),
        )

        camera_param = sdk.CameraParam(device="/dev/keep")
        self.assert_ok(camera_param.load_from_yaml(expected_path))
        defaults = sdk.CameraParam()
        self.assertEqual(camera_param.device, "/dev/keep")
        self.assertEqual(camera_param.width, defaults.width)
        self.assertEqual(camera_param.height, defaults.height)
        self.assertEqual(camera_param.fps, defaults.fps)
        self.assertEqual(
            camera_param.buffer_count_for_linux,
            defaults.buffer_count_for_linux,
        )
        self.assertEqual(camera_param.log_dir, defaults.log_dir)
        self.assertEqual(camera_param.enable_warmup, True)
        self.assertEqual(camera_param.warmup_timeout_ms, 2000)

    def test_camera_param_load_from_yaml(self) -> None:
        """验证 CameraParam YAML 增量加载、原子失败和字段范围校验。"""

        def snapshot(param: sdk.CameraParam) -> tuple[object, ...]:
            return (
                param.device,
                param.width,
                param.height,
                param.fps,
                param.buffer_count_for_linux,
                param.log_dir,
                param.enable_warmup,
                param.warmup_timeout_ms,
            )

        with tempfile.TemporaryDirectory() as temporary_directory:
            directory = Path(temporary_directory)
            incremental_path = directory / "camera_incremental.yaml"
            incremental_path.write_text(
                "schema_version: 1\n"
                "camera:\n"
                "  width: 320\n"
                "  height: 240\n"
                "  fps: 60\n"
                "  buffer_count_for_linux: 6\n"
                "  log_dir: camera_yaml_log\n"
                "  enable_warmup: false\n"
                "  warmup_timeout_ms: 0\n",
                encoding="utf-8",
            )
            param = sdk.CameraParam(
                device="/dev/keep",
                width=1280,
                height=720,
                fps=15,
                buffer_count_for_linux=3,
                log_dir="keep_log",
                enable_warmup=True,
                warmup_timeout_ms=5000,
            )
            self.assert_ok(param.load_from_yaml(incremental_path))
            self.assertEqual(
                snapshot(param),
                (
                    "/dev/keep",
                    320,
                    240,
                    60,
                    6,
                    "camera_yaml_log",
                    False,
                    0,
                ),
            )

            empty_path = directory / "camera_empty.yaml"
            empty_path.write_text(
                "schema_version: 1\ncamera: {}\n",
                encoding="utf-8",
            )
            before_empty = snapshot(param)
            self.assert_ok(param.load_from_yaml(empty_path))
            self.assertEqual(snapshot(param), before_empty)

            invalid_cases = (
                ("malformed", "schema_version: [\n"),
                ("missing_camera", "schema_version: 1\n"),
                ("unknown_key", "schema_version: 1\ncamera:\n  extra: 1\n"),
                (
                    "duplicate_key",
                    "schema_version: 1\ncamera:\n  width: 320\n  width: 640\n",
                ),
                (
                    "quoted_bool",
                    'schema_version: 1\ncamera:\n  enable_warmup: "true"\n',
                ),
                ("zero_width", "schema_version: 1\ncamera:\n  width: 0\n"),
                (
                    "zero_warmup_timeout",
                    "schema_version: 1\ncamera:\n"
                    "  enable_warmup: true\n  warmup_timeout_ms: 0\n",
                ),
            )
            for name, text in invalid_cases:
                invalid_path = directory / f"camera_invalid_{name}.yaml"
                invalid_path.write_text(text, encoding="utf-8")
                before_invalid = snapshot(param)
                self.assert_err(
                    param.load_from_yaml(invalid_path),
                    sdk.SDKError.INVALID_CONFIG,
                )
                self.assertEqual(snapshot(param), before_invalid)

            self.assert_err(
                param.load_from_yaml(""),
                sdk.SDKError.INVALID_ARGUMENT,
            )
            before_missing = snapshot(param)
            self.assert_err(
                param.load_from_yaml(directory / "missing.yaml"),
                sdk.SDKError.INVALID_CONFIG,
            )
            self.assertEqual(snapshot(param), before_missing)

    def test_config_load_sdk_from_yaml(self) -> None:
        """验证 SDK YAML 的全量加载、精确增量、空映射和无操作语义。"""

        with tempfile.TemporaryDirectory() as temporary_directory:
            directory = Path(temporary_directory)
            incremental_path = directory / "incremental.yaml"
            incremental_path.write_text(
                "schema_version: 1\n"
                "sdk:\n"
                "  home_positions: [0.2, 0.3, 0.4, 0.5, 0.6, 0.7]\n"
                "  log_dir: partial_sdk_log\n"
                "  simulation: true\n"
                "  simulation_model_path: partial_model.xml\n"
                "  simulation_viewer: true\n",
                encoding="utf-8",
            )

            config = make_sdk_incremental_baseline()
            non_sdk_before = non_sdk_config_snapshot(config)
            self.assert_ok(config.load_sdk_from_yaml(incremental_path))
            self.assertEqual(
                config.home_positions,
                [0.2, 0.3, 0.4, 0.5, 0.6, 0.7],
            )
            self.assertEqual(config.log_dir, "partial_sdk_log")
            self.assertTrue(config.simulation)
            self.assertEqual(
                config.simulation_model_path,
                "partial_model.xml",
            )
            self.assertTrue(config.simulation_viewer)
            self.assertTrue(config.use_default_kinematic_limits)
            self.assertEqual(config.max_vel, [0.6] * 6)
            self.assertEqual(config.max_acc, [1.2] * 6)
            self.assertEqual(config.max_jerk, [6.0] * 6)
            self.assertEqual(config.thread_priority, 55)
            self.assertEqual(config.cpu_affinity, [1, 4])
            self.assertEqual(
                non_sdk_config_snapshot(config),
                non_sdk_before,
            )

            empty_path = directory / "empty.yaml"
            empty_path.write_text(
                "schema_version: 1\nsdk: {}\n",
                encoding="utf-8",
            )
            before_empty = full_config_snapshot(config)
            self.assert_ok(config.load_sdk_from_yaml(empty_path))
            self.assertEqual(full_config_snapshot(config), before_empty)
            invalid_current = make_sdk_incremental_baseline()
            invalid_current.thread_priority = 100
            before_empty_invalid = full_config_snapshot(invalid_current)
            self.assert_ok(invalid_current.load_sdk_from_yaml(empty_path))
            self.assertEqual(
                full_config_snapshot(invalid_current),
                before_empty_invalid,
            )

            full_path = directory / "full.yaml"
            full_path.write_text(
                "schema_version: 1\n"
                "sdk:\n"
                "  home_positions: [0.11, 0.22, 0.33, 0.44, 0.55, 0.66]\n"
                "  use_default_kinematic_limits: false\n"
                "  max_vel: [-0.5, 0.0]\n"
                "  max_acc: [1.5]\n"
                "  max_jerk: [2.5, -3.5]\n"
                "  log_dir: full_sdk_log\n"
                "  thread_priority: 99\n"
                "  cpu_affinity: [0, 7]\n"
                "  simulation: true\n"
                "  simulation_model_path: full_model.xml\n"
                "  simulation_viewer: false\n",
                encoding="utf-8",
            )
            full_config = make_sdk_incremental_baseline()
            full_non_sdk_before = non_sdk_config_snapshot(full_config)
            self.assert_ok(full_config.load_sdk_from_yaml(full_path))
            self.assertEqual(
                sdk_config_snapshot(full_config),
                (
                    (0.11, 0.22, 0.33, 0.44, 0.55, 0.66),
                    False,
                    (-0.5, 0.0),
                    (1.5,),
                    (2.5, -3.5),
                    "full_sdk_log",
                    99,
                    (0, 7),
                    True,
                    "full_model.xml",
                    False,
                ),
            )
            self.assertEqual(
                non_sdk_config_snapshot(full_config),
                full_non_sdk_before,
            )

    def test_config_load_sdk_from_yaml_rejects_invalid_inputs(self) -> None:
        """验证结构、类型和语义错误返回稳定错误码且原子回滚。"""

        invalid_cases = (
            ("malformed", "schema_version: [\n"),
            ("non_map", "- schema_version: 1\n"),
            ("missing_schema", "sdk: {}\n"),
            ("schema_type", "schema_version: one\nsdk: {}\n"),
            ("quoted_schema", 'schema_version: "1"\nsdk: {}\n'),
            ("schema_version", "schema_version: 2\nsdk: {}\n"),
            ("missing_sdk", "schema_version: 1\n"),
            ("unknown_top", "schema_version: 1\nsdk: {}\nextra: 1\n"),
            ("unknown_sdk", "schema_version: 1\nsdk:\n  extra: 1\n"),
            (
                "duplicate_top",
                "schema_version: 1\nschema_version: 1\nsdk: {}\n",
            ),
            (
                "duplicate_sdk",
                "schema_version: 1\nsdk:\n"
                "  log_dir: first\n  log_dir: second\n",
            ),
            ("null_field", "schema_version: 1\nsdk:\n  simulation: null\n"),
            ("bool_type", "schema_version: 1\nsdk:\n  simulation: []\n"),
            (
                "quoted_bool",
                'schema_version: 1\nsdk:\n  simulation: "true"\n',
            ),
            (
                "integer_type",
                "schema_version: 1\nsdk:\n  thread_priority: fast\n",
            ),
            (
                "quoted_integer",
                'schema_version: 1\nsdk:\n  thread_priority: "80"\n',
            ),
            (
                "numeric_string",
                "schema_version: 1\nsdk:\n  log_dir: 123\n",
            ),
            (
                "array_null",
                "schema_version: 1\nsdk:\n  cpu_affinity: [0, null]\n",
            ),
            (
                "home_length",
                "schema_version: 1\nsdk:\n"
                "  home_positions: [0.1, 0.2, 0.3, 0.4, 0.5]\n",
            ),
            (
                "home_nan",
                "schema_version: 1\nsdk:\n"
                "  home_positions: [0.1, .nan, 0.3, 0.4, 0.5, 0.6]\n",
            ),
            (
                "max_vel_nonpositive",
                "schema_version: 1\nsdk:\n"
                "  max_vel: [0.5, 0.0, 0.5, 0.5, 0.5, 0.5]\n",
            ),
            (
                "priority_range",
                "schema_version: 1\nsdk:\n  thread_priority: 100\n",
            ),
            (
                "negative_cpu",
                "schema_version: 1\nsdk:\n  cpu_affinity: [0, -1]\n",
            ),
        )

        with tempfile.TemporaryDirectory() as temporary_directory:
            directory = Path(temporary_directory)
            for index, (label, text) in enumerate(invalid_cases):
                with self.subTest(case=label):
                    path = directory / f"invalid-{index}.yaml"
                    path.write_text(text, encoding="utf-8")
                    config = make_sdk_incremental_baseline()
                    before = full_config_snapshot(config)
                    self.assert_err(
                        config.load_sdk_from_yaml(path),
                        sdk.SDKError.INVALID_CONFIG,
                    )
                    self.assertEqual(full_config_snapshot(config), before)

            config = make_sdk_incremental_baseline()
            before = full_config_snapshot(config)
            self.assert_err(
                config.load_sdk_from_yaml(directory / "missing.yaml"),
                sdk.SDKError.INVALID_CONFIG,
            )
            self.assertEqual(full_config_snapshot(config), before)
            self.assert_err(
                config.load_sdk_from_yaml(""),
                sdk.SDKError.INVALID_ARGUMENT,
            )
            self.assertEqual(full_config_snapshot(config), before)
            self.assert_err(
                config.load_sdk_from_yaml(sdk.default_arm_config()),
                sdk.SDKError.INVALID_CONFIG,
            )
            self.assertEqual(full_config_snapshot(config), before)

    def test_config_load_sdk_from_yaml_interactions(self) -> None:
        """验证 SDK、运控、URDF 和调度入口按任意先后顺序组合均不破坏状态。"""

        with tempfile.TemporaryDirectory() as temporary_directory:
            directory = Path(temporary_directory)
            sdk_yaml = directory / "interaction.yaml"
            sdk_yaml.write_text(
                "schema_version: 1\n"
                "sdk:\n"
                "  home_positions: [0.15, 0.25, 0.35, 0.45, 0.55, 0.65]\n"
                "  log_dir: interaction_sdk_log\n"
                "  simulation_viewer: false\n",
                encoding="utf-8",
            )

            arm_yaml_path = sdk.default_arm_config()
            scheduling_text = arm_yaml_path.read_text(encoding="utf-8")
            scheduling_text = scheduling_text.replace(
                "  thread_priority: 90\n",
                "  thread_priority: 40\n",
                1,
            ).replace(
                "  cpu_affinity: []\n",
                "  cpu_affinity: [2, 3]\n",
                1,
            )
            srdf_line = next(
                line
                for line in scheduling_text.splitlines(keepends=True)
                if line.startswith("    srdf_path: ")
            )
            srdf_relative = srdf_line.split(":", 1)[1].strip()
            srdf_absolute = (arm_yaml_path.parent / srdf_relative).resolve()
            scheduling_text = scheduling_text.replace(
                srdf_line,
                f"    srdf_path: {srdf_absolute}\n",
                1,
            )
            scheduling_yaml = directory / "scheduling.yaml"
            scheduling_yaml.write_text(scheduling_text, encoding="utf-8")

            operations = ("sdk", "arm", "urdf", "scheduling")
            expected = sdk.Config()
            self.assert_ok(expected.load_sdk_from_yaml(sdk_yaml))
            self.assert_ok(
                expected.load_arm_control_from_yaml(
                    arm_yaml_path,
                    sdk.default_gripper_config(),
                    200,
                )
            )
            self.assert_ok(
                expected.combine_urdf(
                    sdk.ArmType.SpanV2,
                    sdk.default_arm_urdf(),
                    sdk.GripperType.ArtiXonGGripperV1,
                    sdk.default_gripper_urdf(),
                )
            )
            self.assert_ok(
                expected.set_thread_scheduling(90, [0], 80, [1])
            )

            for order in permutations(operations):
                with self.subTest(order=order):
                    config = sdk.Config()
                    for operation in order:
                        if operation == "sdk":
                            self.assert_ok(
                                config.load_sdk_from_yaml(sdk_yaml)
                            )
                        elif operation == "arm":
                            self.assert_ok(
                                config.load_arm_control_from_yaml(
                                    arm_yaml_path,
                                    sdk.default_gripper_config(),
                                    200,
                                )
                            )
                        elif operation == "urdf":
                            self.assert_ok(
                                config.combine_urdf(
                                    sdk.ArmType.SpanV2,
                                    sdk.default_arm_urdf(),
                                    sdk.GripperType.ArtiXonGGripperV1,
                                    sdk.default_gripper_urdf(),
                                )
                            )
                        else:
                            self.assert_ok(
                                config.set_thread_scheduling(
                                    90,
                                    [0],
                                    80,
                                    [1],
                                )
                            )

                    self.assertEqual(
                        full_config_snapshot(config),
                        full_config_snapshot(expected),
                    )
                    # 成功组合仍须保留 URDF 与 YAML 的提交状态，以拒绝后续型号错配。
                    self.assert_err(
                        config.load_arm_control_from_yaml(
                            arm_yaml_path,
                            "",
                            200,
                        ),
                        sdk.SDKError.INVALID_CONFIG,
                    )
                    self.assert_err(
                        config.combine_urdf(
                            sdk.ArmType.SpanV2,
                            sdk.default_arm_urdf(),
                            sdk.GripperType.None_,
                            "",
                        ),
                        sdk.SDKError.INVALID_CONFIG,
                    )
                    # 显式调度状态必须在任一顺序下保留，不能被随后加载的运控 YAML 覆盖。
                    self.assert_ok(
                        config.load_arm_control_from_yaml(
                            scheduling_yaml,
                            sdk.default_gripper_config(),
                            200,
                        )
                    )
                    self.assertEqual(config.arm.thread_priority, 90)
                    self.assertEqual(config.arm.cpu_affinity, [0])
                    self.assertEqual(config.thread_priority, 80)
                    self.assertEqual(config.cpu_affinity, [1])

    def test_config_thread_scheduling_fields_and_validation(self) -> None:
        """验证驱动/SDK 调度字段的默认值、读写、合法性约束及失败原子性。"""

        config = sdk.Config()
        self.assertEqual(config.arm.thread_priority, 90)
        self.assertEqual(config.thread_priority, 80)
        self.assertEqual(config.arm.cpu_affinity, [])
        self.assertEqual(config.cpu_affinity, [])

        config.arm.thread_priority = 85
        config.arm.cpu_affinity = [0]
        config.thread_priority = 75
        config.cpu_affinity = [1, 2]
        self.assertEqual(config.arm.thread_priority, 85)
        self.assertEqual(config.arm.cpu_affinity, [0])
        self.assertEqual(config.thread_priority, 75)
        self.assertEqual(config.cpu_affinity, [1, 2])

        self.assert_ok(
            config.set_thread_scheduling(90, [0, 2], 80, [1, 3])
        )
        before = (
            config.arm.thread_priority,
            list(config.arm.cpu_affinity),
            config.thread_priority,
            list(config.cpu_affinity),
        )
        invalid_calls = (
            (-1, [], 80, []),
            (100, [], 80, []),
            (90, [], -1, []),
            (90, [], 100, []),
            (90, [-1], 80, []),
            (90, [], 80, [0, -1]),
            (80, [], 80, []),
            (70, [], 80, []),
            (0, [], 10, []),
        )
        for arguments in invalid_calls:
            with self.subTest(arguments=arguments):
                self.assert_err(
                    config.set_thread_scheduling(*arguments),
                    sdk.SDKError.INVALID_ARGUMENT,
                )
                self.assertEqual(
                    (
                        config.arm.thread_priority,
                        list(config.arm.cpu_affinity),
                        config.thread_priority,
                        list(config.cpu_affinity),
                    ),
                    before,
                )

        self.assert_ok(config.set_thread_scheduling(0, [], 0, []))
        self.assertEqual(config.arm.thread_priority, 0)
        self.assertEqual(config.thread_priority, 0)
        self.assertEqual(config.arm.cpu_affinity, [])
        self.assertEqual(config.cpu_affinity, [])

        self.assert_ok(config.set_thread_scheduling(80, [3], 0, [2, 4]))
        self.assertEqual(config.arm.thread_priority, 80)
        self.assertEqual(config.arm.cpu_affinity, [3])
        self.assertEqual(config.thread_priority, 0)
        self.assertEqual(config.cpu_affinity, [2, 4])

        self.assert_ok(config.set_thread_scheduling(80, [], 0, []))
        self.assertEqual(config.arm.cpu_affinity, [])
        self.assertEqual(config.cpu_affinity, [])

    def test_config_thread_scheduling_yaml_interaction(self) -> None:
        """验证 YAML 默认加载值及显式调度设置在两种调用顺序下均按约定生效。"""

        arm_config_path = sdk.default_arm_config()
        yaml_text = arm_config_path.read_text(encoding="utf-8")
        priority_line = "  thread_priority: 90\n"
        affinity_line = "  cpu_affinity: []\n"
        self.assertIn(priority_line, yaml_text)
        self.assertIn(affinity_line, yaml_text)
        yaml_text = yaml_text.replace(priority_line, "  thread_priority: 40\n", 1)
        yaml_text = yaml_text.replace(affinity_line, "  cpu_affinity: [2, 3]\n", 1)
        srdf_line = next(line for line in yaml_text.splitlines(keepends=True) if line.startswith("    srdf_path: "))
        srdf_relative_path = srdf_line.split(":", 1)[1].strip()
        # 临时 YAML 位于其他目录，需把资源文件中的相对 SRDF 路径改为源资源目录下的绝对路径。
        srdf_absolute_path = (arm_config_path.parent / srdf_relative_path).resolve()
        yaml_text = yaml_text.replace(srdf_line, f"    srdf_path: {srdf_absolute_path}\n", 1)

        with tempfile.TemporaryDirectory() as temporary_directory:
            yaml_path = Path(temporary_directory) / "scheduling.yaml"
            yaml_path.write_text(yaml_text, encoding="utf-8")

            loaded_first = sdk.Config()
            self.assert_ok(loaded_first.load_arm_control_from_yaml(yaml_path, "", 200))
            self.assertEqual(loaded_first.arm.thread_priority, 40)
            self.assertEqual(loaded_first.arm.cpu_affinity, [2, 3])
            self.assertEqual(loaded_first.thread_priority, 80)
            self.assertEqual(loaded_first.cpu_affinity, [])

            self.assert_ok(
                loaded_first.set_thread_scheduling(70, [4], 30, [5])
            )
            self.assertEqual(loaded_first.arm.thread_priority, 70)
            self.assertEqual(loaded_first.arm.cpu_affinity, [4])
            self.assertEqual(loaded_first.thread_priority, 30)
            self.assertEqual(loaded_first.cpu_affinity, [5])
            self.assert_ok(loaded_first.load_arm_control_from_yaml(yaml_path, "", 200))
            self.assertEqual(loaded_first.arm.thread_priority, 70)
            self.assertEqual(loaded_first.arm.cpu_affinity, [4])
            self.assertEqual(loaded_first.thread_priority, 30)
            self.assertEqual(loaded_first.cpu_affinity, [5])

            set_first = sdk.Config()
            self.assert_ok(
                set_first.set_thread_scheduling(65, [6], 25, [7])
            )
            self.assert_ok(set_first.load_arm_control_from_yaml(yaml_path, "", 200))
            self.assertEqual(set_first.arm.thread_priority, 65)
            self.assertEqual(set_first.arm.cpu_affinity, [6])
            self.assertEqual(set_first.thread_priority, 25)
            self.assertEqual(set_first.cpu_affinity, [7])

    def test_config_combine_urdf_before_load_arm_control_from_yaml(self) -> None:
        """先组合 URDF 再加载 YAML 时，带夹爪和无夹爪均应成功。"""

        cases = (
            (
                "with gripper",
                sdk.ArmType.SpanV2,
                sdk.default_arm_urdf(),
                sdk.GripperType.ArtiXonGGripperV1,
                sdk.default_gripper_urdf(),
                sdk.default_arm_config(),
                sdk.default_gripper_config(),
                7,
            ),
            (
                "without gripper",
                sdk.ArmType.SpanV2,
                sdk.default_arm_urdf(),
                sdk.GripperType.None_,
                "",
                sdk.default_arm_config(),
                "",
                6,
            ),
        )

        for (
            label,
            arm_type,
            arm_urdf,
            gripper_type,
            gripper_urdf,
            arm_yaml,
            gripper_yaml,
            expected_joint_count,
        ) in cases:
            with self.subTest(case=label):
                config = sdk.Config()
                self.assert_ok(
                    config.combine_urdf(
                        arm_type,
                        arm_urdf,
                        gripper_type,
                        gripper_urdf,
                    )
                )
                self.assert_ok(
                    config.load_arm_control_from_yaml(arm_yaml, gripper_yaml, 200)
                )
                self.assertEqual(config.arm.arm, arm_type)
                self.assertEqual(config.arm.gripper, gripper_type)
                self.assertIn("<robot", config.arm.urdf_xml)
                self.assertEqual(
                    len(config.arm.joint_names), expected_joint_count
                )
                if label == "with gripper":
                    before = config_snapshot(config)
                    self.assert_err(
                        config.load_arm_control_from_yaml(
                            sdk.default_arm_config(),
                            "",
                            200,
                        ),
                        sdk.SDKError.INVALID_CONFIG,
                    )
                    self.assertEqual(config_snapshot(config), before)

    def test_config_model_consistency_rejection_keeps_config(self) -> None:
        """两种调用顺序都应在模型错配时返回 INVALID_CONFIG，并保持原配置不变。"""

        combined = sdk.Config()
        self.assert_ok(
            combined.combine_urdf(
                sdk.ArmType.SpanV2,
                sdk.default_arm_urdf(),
                sdk.GripperType.ArtiXonGGripperV1,
                sdk.default_gripper_urdf(),
            )
        )

        before = config_snapshot(combined)
        self.assert_err(
            combined.load_arm_control_from_yaml(sdk.default_arm_config(), "", 200),
            sdk.SDKError.INVALID_CONFIG,
        )
        self.assertEqual(config_snapshot(combined), before)

        loaded = sdk.Config()
        self.assert_ok(
            loaded.load_arm_control_from_yaml(
                sdk.default_arm_config(),
                sdk.default_gripper_config(),
                200,
            )
        )

        before = config_snapshot(loaded)
        self.assert_err(
            loaded.combine_urdf(
                sdk.ArmType.SpanV2,
                sdk.default_arm_urdf(),
                sdk.GripperType.None_,
                "",
            ),
            sdk.SDKError.INVALID_CONFIG,
        )
        self.assertEqual(config_snapshot(loaded), before)

        self.assert_ok(
            loaded.combine_urdf(
                sdk.ArmType.SpanV2,
                sdk.default_arm_urdf(),
                sdk.GripperType.ArtiXonGGripperV1,
                sdk.default_gripper_urdf(),
            )
        )
        self.assertEqual(loaded.arm.arm, sdk.ArmType.SpanV2)
        self.assertEqual(loaded.arm.gripper, sdk.GripperType.ArtiXonGGripperV1)
        self.assertEqual(len(loaded.arm.joint_names), 7)
        self.assertIn("gripper_connector", loaded.arm.urdf_xml)

    def test_result_helpers(self) -> None:
        self.assertFalse(hasattr(sdk, "Result"))
        self.assertFalse(hasattr(sdk, "SdkError"))
        self.assertFalse(hasattr(sdk, "result_Info"))
        self.assertFalse(hasattr(sdk, "result_info"))
        self.assertFalse(hasattr(sdk.SDKError, "OK"))
        self.assertFalse(hasattr(sdk.SDKError, "MONITOR_IO_FAILED"))
        self.assertFalse(hasattr(sdk, "DEFAULT_MONITOR_CAPACITY"))
        self.assertFalse(hasattr(sdk, "MonitorData"))
        ok_res = sdk.SDKResult(True, {"k": 1}, None)
        self.assertTrue(ok_res.is_success)
        self.assertEqual(ok_res.data, {"k": 1})
        self.assertIsNone(ok_res.error)
        self.assertEqual(sdk.error_info(ok_res), "OK")
        self.assertIn("is_success=True", repr(ok_res))

        err_res = sdk.SDKResult(False, None, sdk.SDKError.QUEUE_FULL)
        self.assertFalse(err_res.is_success)
        self.assertIsNone(err_res.data)
        self.assertEqual(err_res.error, sdk.SDKError.QUEUE_FULL)
        self.assertEqual(sdk.error_info(err_res), "QUEUE_FULL")
        superseded_res = sdk.SDKResult(
            True, None, sdk.SDKError.SERVO_TARGET_SUPERSEDED
        )
        self.assertTrue(superseded_res.is_success)
        self.assertEqual(
            sdk.error_info(superseded_res), "SERVO_TARGET_SUPERSEDED"
        )

        self.assertEqual(sdk.error_info(sdk.SDKError.CAMERA_TIMEOUT), "CAMERA_TIMEOUT")
        self.assertEqual(sdk.error_info(sdk.SDKError.QUEUE_FULL), "QUEUE_FULL")
        self.assertEqual(sdk.error_info(sdk.SDKError.CAMERA_BUSY), "CAMERA_BUSY")
        self.assertEqual(
            sdk.error_info(sdk.SDKError.TRAJECTORY_FAILED),
            "TRAJECTORY_FAILED",
        )
        self.assertEqual(
            sdk.error_info(sdk.SDKError.TRAJECTORY_DISCONTINUOUS),
            "TRAJECTORY_DISCONTINUOUS",
        )
        self.assertEqual(sdk.error_info(sdk.SDKError.READ_FAILED), "READ_FAILED")
        self.assertEqual(sdk.error_info(sdk.SDKError.WRITE_FAILED), "WRITE_FAILED")
        self.assertEqual(
            sdk.error_info(sdk.SDKError.SDK_START_FAILED), "SDK_START_FAILED"
        )
        self.assertEqual(
            sdk.error_info(sdk.SDKError.CAMERA_PERMISSION_DENIED),
            "CAMERA_PERMISSION_DENIED",
        )
        for error_name in (
            "RESET_IN_PROGRESS",
            "RESET_FAILED",
            "JOINT_UNAVAILABLE",
            "START_STATE_IN_COLLISION",
            "GOAL_STATE_IN_COLLISION",
            "TRAJECTORY_TIMEOUT",
            "SAFETY_POSITION_TRACKING_LOST",
            "SAFETY_POSITION_LIMIT_EXCEEDED",
            "SAFETY_MOTOR_FAULT",
            "SAFETY_COMMUNICATION_LOST",
            "SAFETY_MODE_SWITCH_FAILED",
            "SAFETY_DEVICE_DISCONNECTED",
            "TASK_CANCELLED",
            "SERVO_CARTESIAN_RESET_FAILED",
            "SERVO_CARTESIAN_UPDATE_FAILED",
            "GRIPPER_UPDATE_FAILED",
            "SERVO_TARGET_SUPERSEDED",
        ):
            self.assertEqual(
                sdk.error_info(getattr(sdk.SDKError, error_name)),
                error_name,
            )
        self.assertEqual(int(sdk.SDKError.SAFETY_DEVICE_DISCONNECTED), 0x6A)
        self.assertEqual(int(sdk.SDKError.START_STATE_IN_COLLISION), 0x13)
        self.assertEqual(int(sdk.SDKError.GOAL_STATE_IN_COLLISION), 0x14)
        self.assertEqual(int(sdk.SDKError.TRAJECTORY_TIMEOUT), 0x15)
        self.assertEqual(int(sdk.SDKError.QUEUE_FULL), 0x1003)

    def test_arm_control_v031_types(self) -> None:
        self.assertEqual(
            [
                int(sdk.Mode.IDLE),
                int(sdk.Mode.MOVE_JOINT),
                int(sdk.Mode.MOVE_CARTESIAN),
                int(sdk.Mode.GRAVITY_COMPENSATION),
                int(sdk.Mode.SERVO_JOINT),
                int(sdk.Mode.SERVO_CARTESIAN),
                int(sdk.Mode.PASS_THROUGH),
            ],
            [0, 1, 2, 3, 4, 5, 6],
        )
        options = sdk.ArmOptions(
            arm=sdk.ArmType.SpanV2,
            enable_protection=[True, True, True, True, True, True, False],
            position_lower_limit_margin=[-0.01] * 7,
            position_upper_limit_margin=[0.01] * 7,
            following_error_threshold=[0.4] * 7,
            position_limit_recovery_tolerance=[0.02] * 7,
            thread_priority=80,
            cpu_affinity=[0, 1],
        )

        self.assertEqual(options.arm, sdk.ArmType.SpanV2)
        self.assertEqual(options.enable_protection[-1], False)
        self.assertEqual(options.position_lower_limit_margin[0], -0.01)
        self.assertEqual(options.position_upper_limit_margin[0], 0.01)
        self.assertEqual(options.following_error_threshold[0], 0.4)
        self.assertEqual(options.position_limit_recovery_tolerance[0], 0.02)
        self.assertEqual(options.thread_priority, 80)
        self.assertEqual(options.cpu_affinity, [0, 1])
        self.assertEqual(sdk.MotorStatus.DeviceDisconnected.value, 0xFE)
        self.assertEqual(sdk.MotorStatus.CommLost.value, 0xFF)

        gravity = sdk.GravityCalculatorParams()
        self.assertFalse(gravity.virtual_wall_enable)
        gravity.virtual_wall_enable = True
        gravity.virtual_wall_lower_margin = [0.1] * 6
        gravity.virtual_wall_upper_margin = [0.2] * 6
        gravity.virtual_wall_stiffness = [30.0] * 6
        gravity.virtual_wall_damping = [2.0] * 6
        gravity.virtual_wall_max_torque = [8.0] * 6
        self.assertTrue(gravity.virtual_wall_enable)
        self.assertEqual(gravity.virtual_wall_lower_margin[0], 0.1)
        self.assertEqual(gravity.virtual_wall_upper_margin[0], 0.2)
        self.assertEqual(gravity.virtual_wall_stiffness[0], 30.0)
        self.assertEqual(gravity.virtual_wall_damping[0], 2.0)
        self.assertEqual(gravity.virtual_wall_max_torque[0], 8.0)

        collision = sdk.JointCollisionTrajectoryCalculatorParams()
        self.assertEqual(len(collision.joint_names), 6)
        collision.srdf_xml = "<robot/>"
        collision.default_max_vel = [0.4] * 6
        collision.max_planning_attempts = 7
        collision.totg_path_tolerance = 0.002
        self.assertEqual(collision.srdf_xml, "<robot/>")
        self.assertEqual(collision.default_max_vel[0], 0.4)
        self.assertEqual(collision.max_planning_attempts, 7)
        self.assertEqual(collision.totg_path_tolerance, 0.002)

    def test_controller_without_hardware(self) -> None:
        config = sdk.Config()
        arm = sdk.ArmController(config)

        self.assertFalse(arm.is_running())
        self.assertEqual(arm.get_mode(), sdk.Mode.IDLE)
        self.assertEqual(arm.joint_names(), [])
        self.assert_err(arm.reset_driver(), sdk.SDKError.NOT_STARTED)
        self.assertFalse(hasattr(arm, "start_monitor"))
        self.assertFalse(hasattr(arm, "stop_monitor"))
        self.assertFalse(hasattr(arm, "draw_picture"))
        self.assertFalse(hasattr(arm, "current_mode"))
        self.assertFalse(hasattr(arm, "set_joint_target"))
        self.assertFalse(hasattr(arm, "move_cartesian"))
        self.assertFalse(hasattr(arm, "state"))
        self.assertFalse(hasattr(arm, "get_endpose"))
        self.assertFalse(hasattr(arm, "open_camera"))
        self.assertFalse(hasattr(arm, "take_photo"))
        self.assertFalse(hasattr(arm, "close_camera"))
        mode_future = arm.set_mode(sdk.Mode.MOVE_JOINT)
        self.assertIsInstance(mode_future, sdk.MoveFuture)
        self.assertTrue(mode_future.done())
        self.assert_err(mode_future.result(), sdk.SDKError.NOT_STARTED)
        self.assert_err(
            arm.set_mode(sdk.Mode.SERVO_JOINT).result(), sdk.SDKError.NOT_STARTED
        )
        self.assert_err(
            arm.set_mode(sdk.Mode.SERVO_CARTESIAN).result(), sdk.SDKError.NOT_STARTED
        )
        self.assert_err(
            arm.set_mode(sdk.Mode.PASS_THROUGH).result(), sdk.SDKError.NOT_STARTED
        )
        zero_force_future = arm.switch_to_zero_force_mode()
        self.assertIsInstance(zero_force_future, sdk.MoveFuture)
        self.assertTrue(zero_force_future.done())
        self.assert_err(zero_force_future.result(), sdk.SDKError.NOT_STARTED)
        gripper_future = arm.set_gripper_target(0.0)
        self.assertIsInstance(gripper_future, sdk.MoveFuture)
        self.assertTrue(gripper_future.done())
        self.assert_err(gripper_future.result(), sdk.SDKError.NOT_STARTED)
        self.assert_err(
            arm.set_gripper_target(float("nan")).result(),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        joint_future = arm.set_joint_position([0.0] * 6)
        self.assertIsInstance(joint_future, sdk.MoveFuture)
        self.assertTrue(joint_future.done())
        self.assert_err(joint_future.result(), sdk.SDKError.NOT_STARTED)
        command = sdk.ActuatorCommand(joint_name="arm_joint1")
        cmd_future = arm.set_driver_cmd(command)
        self.assertIsInstance(cmd_future, sdk.MoveFuture)
        self.assertTrue(cmd_future.done())
        self.assert_err(cmd_future.result(), sdk.SDKError.NOT_STARTED)
        command.joint_name = ""
        self.assert_err(
            arm.set_driver_cmd(command).result(), sdk.SDKError.INVALID_ARGUMENT
        )
        future = arm.move_joint([0.0] * 6)
        self.assertIsInstance(future, sdk.MoveFuture)
        self.assertTrue(future.done())
        future.wait()
        self.assert_err(future.result(), sdk.SDKError.NOT_STARTED)
        self.assert_err(
            arm.move_joint([[0.0] * 6]).result(),
            sdk.SDKError.NOT_STARTED,
        )
        self.assert_err(
            arm.move_joint(
                [0.0] * 6,
                sdk.TimeLimitedStrategy(0.1),
            ).result(),
            sdk.SDKError.NOT_STARTED,
        )
        self.assert_err(
            arm.move_joint(
                [[0.0] * 6],
                sdk.TimeLimitedStrategy(0.1),
            ).result(),
            sdk.SDKError.NOT_STARTED,
        )
        limits = sdk.JointKinematicLimits()
        limits.joint_names = list(sdk.Config().arm_params.joint_names)
        limits.max_vel = [0.5] * 6
        limits.max_acc = [1.0] * 6
        limits.max_jerk = [5.0] * 6
        self.assert_err(
            arm.move_joint(
                [0.0] * 6, sdk.KinematicLimitedStrategy(limits)
            ).result(),
            sdk.SDKError.NOT_STARTED,
        )
        self.assert_err(
            arm.move_joint(
                [[0.0] * 6],
                sdk.KinematicLimitedStrategy(limits),
            ).result(),
            sdk.SDKError.NOT_STARTED,
        )
        with self.assertRaises(TypeError):
            arm.move_joint([0.0] * 6, 0.1)
        with self.assertRaises(TypeError):
            arm.homing(3.0)
        self.assert_err(arm.homing().result(), sdk.SDKError.NOT_STARTED)
        self.assert_err(
            arm.homing(sdk.TimeLimitedStrategy(0.1)).result(),
            sdk.SDKError.NOT_STARTED,
        )
        self.assert_err(
            arm.homing(sdk.KinematicLimitedStrategy(limits)).result(),
            sdk.SDKError.NOT_STARTED,
        )
        collision = sdk.CollisionAvoidanceStrategy()
        self.assertEqual(collision.duration_s, 0.0)
        self.assert_err(
            arm.move_joint([0.0] * 6, collision).result(),
            sdk.SDKError.INVALID_CONFIG,
        )
        self.assert_err(
            arm.move_joint([[0.0] * 6], collision).result(),
            sdk.SDKError.INVALID_CONFIG,
        )
        self.assert_err(
            arm.move_cartesian_ptp(sdk.Pose(), collision).result(),
            sdk.SDKError.INVALID_CONFIG,
        )
        self.assert_err(
            arm.homing(collision).result(),
            sdk.SDKError.INVALID_CONFIG,
        )
        self.assert_err(
            arm.move_joint(
                [0.0] * 6, sdk.CollisionAvoidanceStrategy(-0.1)
            ).result(),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        pose_future = arm.set_cartesian_pose(sdk.Pose())
        self.assertIsInstance(pose_future, sdk.MoveFuture)
        self.assertTrue(pose_future.done())
        self.assert_err(
            pose_future.result(),
            sdk.SDKError.NOT_STARTED,
        )
        self.assert_err(
            arm.move_cartesian_ptp(sdk.Pose()).result(),
            sdk.SDKError.NOT_STARTED,
        )
        self.assert_err(
            arm.move_cartesian_ptp(
                sdk.Pose(),
                sdk.TimeLimitedStrategy(1.0),
            ).result(),
            sdk.SDKError.NOT_STARTED,
        )
        self.assert_err(
            arm.move_cartesian_ptp(
                sdk.Pose(),
                sdk.KinematicLimitedStrategy(limits),
            ).result(),
            sdk.SDKError.NOT_STARTED,
        )
        self.assert_err(
            arm.move_cartesian_line(
                sdk.CartesianLineTrajectoryTarget()
            ).result(),
            sdk.SDKError.NOT_STARTED,
        )
        self.assert_err(arm.get_joint_states(), sdk.SDKError.NOT_STARTED)
        self.assert_err(arm.get_end_pose(), sdk.SDKError.NOT_STARTED)
        close_res = arm.close()
        self.assert_ok(close_res)
        self.assertIsNone(close_res.data)

    def test_trajectory_types_and_cartesian_validation(self) -> None:
        timed = sdk.TimeLimitedStrategy(2.5)
        self.assertEqual(timed.duration_s, 2.5)

        limits = sdk.JointKinematicLimits()
        limits.joint_names = list(sdk.Config().arm_params.joint_names)
        limits.max_vel = [0.5] * 6
        limits.max_acc = [1.0] * 6
        limits.max_jerk = [5.0] * 6
        kinematic = sdk.KinematicLimitedStrategy(limits)
        self.assertEqual(kinematic.limits.max_jerk[0], 5.0)

        target = sdk.CartesianLineTrajectoryTarget()
        target.z = 0.01
        self.assertEqual(target.qw, 1.0)
        target.max_linear_velocity = 0.1
        target.max_linear_acceleration = 0.2
        target.max_angular_velocity = 0.3
        target.max_angular_acceleration = 0.4
        self.assertEqual(target.z, 0.01)
        self.assertEqual(target.max_angular_acceleration, 0.4)

        arm = sdk.ArmController(sdk.Config())
        invalid_pose = sdk.Pose(qw=0.0)
        self.assert_err(
            arm.set_cartesian_pose(invalid_pose).result(),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        self.assert_err(
            arm.move_cartesian_ptp(invalid_pose).result(),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        self.assert_err(
            arm.move_cartesian_ptp(
                sdk.Pose(), sdk.TimeLimitedStrategy(0.0)
            ).result(),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        self.assert_err(
            arm.move_cartesian_line([]).result(),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        target.max_linear_velocity = 0.0
        self.assert_err(
            arm.move_cartesian_line(target).result(),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        arm.close()

    def test_disabled_default_limits_reject_cartesian(self) -> None:
        config = sdk.Config()
        config.use_default_kinematic_limits = False
        arm = sdk.ArmController(config)
        try:
            self.assert_err(
                arm.move_joint([0.0] * 6).result(),
                sdk.SDKError.INVALID_CONFIG,
            )
            self.assert_err(
                arm.move_joint([[0.0] * 6]).result(),
                sdk.SDKError.INVALID_CONFIG,
            )
            self.assert_err(
                arm.set_cartesian_pose(sdk.Pose()).result(),
                sdk.SDKError.NOT_STARTED,
            )
            self.assert_err(
                arm.move_cartesian_ptp(sdk.Pose()).result(),
                sdk.SDKError.INVALID_CONFIG,
            )
            self.assert_err(arm.homing().result(), sdk.SDKError.INVALID_CONFIG)
        finally:
            arm.close()

    def test_qp_period_must_match_control_frequency(self) -> None:
        config = sdk.Config()
        config.arm.urdf_xml = '<robot name="invalid_qp_period"/>'
        config.cartesian_qp_params.period = 0.01
        arm = sdk.ArmController(config)
        try:
            self.assert_err(arm.start(), sdk.SDKError.INVALID_CONFIG)
        finally:
            arm.close()

    def test_camera_errors_and_pathlike(self) -> None:
        config = sdk.CameraParam(
            log_dir="/tmp/span_sdk_py_camera_api_test",
        )
        self.assertEqual(config.device, "")
        self.assertEqual(config.log_dir, "/tmp/span_sdk_py_camera_api_test")
        self.assertTrue(config.enable_warmup)
        self.assertEqual(config.warmup_timeout_ms, 2000)
        disabled_warmup = sdk.CameraParam(
            enable_warmup=False,
            warmup_timeout_ms=0,
            log_dir="/tmp/span_sdk_py_camera_api_test",
        )
        self.assertFalse(disabled_warmup.enable_warmup)
        self.assertEqual(disabled_warmup.warmup_timeout_ms, 0)
        with self.assertRaises(TypeError):
            sdk.CameraParam(width=-1)
        camera = sdk.Camera(config)

        self.assert_err(camera.take_frame(), sdk.SDKError.NOT_STARTED)

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "photo.jpg"
            self.assert_err(camera.take_photo(path), sdk.SDKError.NOT_STARTED)
            self.assertFalse(path.exists())

        self.assert_err(camera.take_photo(""), sdk.SDKError.INVALID_ARGUMENT)
        self.assert_err(
            camera.take_photo("/tmp/not-created.jpg", timeout_ms=-1),
            sdk.SDKError.INVALID_ARGUMENT,
        )
        self.assert_ok(camera.close())

        invalid_config = sdk.CameraParam(
            width=0,
            log_dir="/tmp/span_sdk_py_camera_api_test",
        )
        invalid = sdk.Camera(invalid_config)
        self.assert_err(invalid.open(), sdk.SDKError.INVALID_CONFIG)

        missing_config = sdk.CameraParam(
            device="/dev/video_not_exists",
            log_dir="/tmp/span_sdk_py_camera_api_test",
        )
        missing = sdk.Camera(missing_config)
        # macOS 在检查设备 ID 之前必须先取得系统相机权限；无权访问的 Python
        # 进程会返回 CAMERA_PERMISSION_DENIED，而 Linux 可直接返回设备不存在。
        expected_open_errors = {sdk.SDKError.CAMERA_NOT_FOUND}
        if sys.platform == "darwin":
            expected_open_errors.add(sdk.SDKError.CAMERA_PERMISSION_DENIED)
        missing_res = missing.open()
        self.assertFalse(missing_res.is_success)
        self.assertIn(missing_res.error, expected_open_errors)
        self.assert_ok(missing.close())

        if sys.platform.startswith("linux"):
            invalid_warmup_config = sdk.CameraParam(
                device="/dev/video_not_exists",
                enable_warmup=True,
                warmup_timeout_ms=0,
                log_dir="/tmp/span_sdk_py_camera_api_test",
            )
            invalid_warmup = sdk.Camera(invalid_warmup_config)
            self.assert_err(
                invalid_warmup.open(),
                sdk.SDKError.INVALID_CONFIG,
            )

    def test_context_manager_closes(self) -> None:
        with sdk.ArmController(sdk.Config()) as arm:
            self.assertFalse(arm.is_running())
        self.assertFalse(arm.is_running())

    def test_camera_context_manager(self) -> None:
        config = sdk.CameraParam(
            log_dir="/tmp/span_sdk_py_camera_context_test",
        )
        with sdk.Camera(config) as camera:
            self.assert_err(
                camera.take_frame(timeout_ms=0),
                sdk.SDKError.NOT_STARTED,
            )

    def test_jpeg_frame_owns_bytes(self) -> None:
        payload = b"\xFF\xD8\xFF\xD9"
        frame = sdk.JpegFrame(payload)
        self.assertEqual(frame.size, len(payload))
        self.assertEqual(len(frame), len(payload))
        self.assertEqual(frame.bytes, payload)
        self.assertEqual(bytes(frame), payload)

    def test_struct_constructors(self) -> None:
        pose = sdk.Pose(z=0.25, qw=1.0)
        state = sdk.JointState("joint", 1.0, 2.0, 3.0, sdk.MotorStatus.Enabled)
        command = sdk.ActuatorCommand(
            joint_name="joint",
            mode=sdk.ControlMode.Mit,
            position=0.5,
            kp=40.0,
            kd=1.0,
        )
        self.assertEqual(pose.z, 0.25)
        self.assertEqual(state.joint_name, "joint")
        self.assertEqual(state.status, sdk.MotorStatus.Enabled)
        self.assertEqual(command.joint_name, "joint")
        self.assertEqual(command.position, 0.5)

class DualSimulationTest(SDKResultTestCase):
    """从 Python 安装包启动共享场景，核验两侧反馈和相机帧寿命。"""

    def setUp(self) -> None:
        self.left_cfg, self.right_cfg = sdk.Config(), sdk.Config()
        for cfg in (self.left_cfg, self.right_cfg):
            cfg.simulation_viewer = False
            cfg.arm.gripper = sdk.GripperType.ArtiXonGGripperV1
            cfg.arm.urdf_xml = sdk.default_urdf_xml()
        status = sdk.configure_dual_arm_simulation(self.left_cfg, self.right_cfg)
        if status.error == sdk.SDKError.UNSUPPORTED_ENDPOINT:
            self.skipTest("此 SDK 构建未启用双臂仿真")
        self.assertTrue(status.is_success)
        self.left, self.right = sdk.ArmController(self.left_cfg), sdk.ArmController(self.right_cfg)
        for arm in (self.left, self.right):
            self.addCleanup(arm.close)
            self.assertTrue(arm.start().is_success)
            self.assertEqual(len(arm.joint_names()), 7)

    def test_independent_motion(self) -> None:
        """同一场景下给两臂下发相反的目标，等实际反馈同时到位。"""
        arms = (self.left, self.right)
        goals = (0.20, -0.15)
        for arm, goal in zip(arms, goals):
            self.assertTrue(arm.set_mode(sdk.Mode.MOVE_JOINT).result().is_success)
            res = arm.get_joint_states()
            self.assertTrue(res.is_success)
            state = res.data
            assert state is not None
            self.assertEqual(len(state), 7)
            target = [joint.position for joint in state[:6]]
            target[0] = goal
            self.assertTrue(
                arm.move_joint(
                    target, sdk.TimeLimitedStrategy(0.6)
                ).result().is_success
            )
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            values = []
            for arm in arms:
                res = arm.get_joint_states()
                self.assertTrue(res.is_success)
                assert res.data is not None
                values.append(res.data[0].position)
            if all(abs(value - goal) < 0.01 for value, goal in zip(values, goals)):
                break
            time.sleep(0.02)
        else:
            self.fail(f"双臂未到目标 {goals}，最后读数 {values}")

    def test_move_future_cancelled_by_stop(self) -> None:
        """停止控制线程后，尚未完成的 MoveFuture 必须返回取消错误。"""
        arm = self.left
        self.assertTrue(arm.set_mode(sdk.Mode.MOVE_JOINT).result().is_success)
        state = arm.get_joint_states()
        self.assertTrue(state.is_success)
        assert state.data is not None
        target = [joint.position for joint in state.data[:6]]
        target[0] += 0.1
        future = arm.move_joint(target, sdk.TimeLimitedStrategy(5.0))
        self.assertTrue(arm.stop().is_success)
        self.assertTrue(future.done())
        self.assert_err(future.result(), sdk.SDKError.TASK_CANCELLED)

    def test_async_set_commands_and_results(self) -> None:
        """set_joint_position、set_cartesian_pose、set_driver_cmd 和 set_gripper_target 应返回异步实际结果。"""
        arm = self.left
        state = arm.get_joint_states()
        self.assertTrue(state.is_success)
        assert state.data is not None
        joints = [joint.position for joint in state.data[:6]]

        # IDLE 模式下拒绝机械臂设置指令，但夹爪目标独立于机械臂模式仍应成功。
        self.assert_err(
            arm.set_joint_position(joints).result(), sdk.SDKError.MODE_SWITCH_FAILED
        )
        self.assert_err(
            arm.set_cartesian_pose(sdk.Pose()).result(),
            sdk.SDKError.MODE_SWITCH_FAILED,
        )
        self.assert_err(
            arm.set_driver_cmd(sdk.ActuatorCommand(joint_name="arm_joint1")).result(),
            sdk.SDKError.MODE_SWITCH_FAILED,
        )
        self.assert_ok(arm.set_gripper_target(state.data[6].position).result())

        # MOVE_JOINT 只接受轨迹移动；普通关节目标由 SERVO_JOINT 执行。
        self.assert_ok(arm.set_mode(sdk.Mode.MOVE_JOINT).result())
        self.assert_err(
            arm.set_joint_position(joints).result(), sdk.SDKError.MODE_SWITCH_FAILED
        )
        self.assert_ok(arm.set_mode(sdk.Mode.SERVO_JOINT).result())
        self.assert_ok(arm.set_joint_position(joints).result())

        # SERVO_CARTESIAN 下 set_cartesian_pose 返回同周期伺服执行结果。
        pose_res = arm.get_end_pose()
        self.assertTrue(pose_res.is_success)
        assert pose_res.data is not None
        self.assert_ok(arm.set_mode(sdk.Mode.SERVO_CARTESIAN).result())
        self.assert_ok(arm.set_cartesian_pose(pose_res.data).result())

        # PASS_THROUGH 下有效命令返回成功，未知关节名返回 WRITE_FAILED。
        self.assert_ok(arm.set_mode(sdk.Mode.PASS_THROUGH).result())
        cmd_futures = [
            arm.set_driver_cmd(
                sdk.ActuatorCommand(
                    joint_name=joint.joint_name,
                    position=joint.position,
                    kp=6.0 if joint.joint_name == "gripper" else 100.0,
                    kd=0.1 if joint.joint_name == "gripper" else 1.0,
                )
            )
            for joint in state.data
        ]
        for fut in cmd_futures:
            self.assert_ok(fut.result())
        self.assert_err(
            arm.set_driver_cmd(sdk.ActuatorCommand(joint_name="unknown_joint")).result(),
            sdk.SDKError.WRITE_FAILED,
        )

        # 零力模式切换返回异步结果。
        self.assert_ok(arm.switch_to_zero_force_mode().result())
        self.assertEqual(arm.get_mode(), sdk.Mode.GRAVITY_COMPENSATION)

        # 长轨迹执行期间停止控制线程，队列中未执行的指令必须返回 TASK_CANCELLED。
        self.assert_ok(arm.set_mode(sdk.Mode.MOVE_JOINT).result())
        target = list(joints)
        target[0] += 0.1
        blocking_move = arm.move_joint(target, sdk.TimeLimitedStrategy(5.0))
        cancelled_joint = arm.set_joint_position(target)
        cancelled_pose = arm.set_cartesian_pose(pose_res.data)
        cancelled_cmd = arm.set_driver_cmd(sdk.ActuatorCommand(joint_name="arm_joint1"))
        cancelled_gripper = arm.set_gripper_target(state.data[6].position)
        cancelled_mode = arm.set_mode(sdk.Mode.IDLE)
        cancelled_zero_force = arm.switch_to_zero_force_mode()
        self.assert_ok(arm.stop())
        self.assert_err(blocking_move.result(), sdk.SDKError.TASK_CANCELLED)
        self.assert_err(cancelled_joint.result(), sdk.SDKError.TASK_CANCELLED)
        self.assert_err(cancelled_pose.result(), sdk.SDKError.TASK_CANCELLED)
        self.assert_err(cancelled_cmd.result(), sdk.SDKError.TASK_CANCELLED)
        self.assert_err(cancelled_gripper.result(), sdk.SDKError.TASK_CANCELLED)
        self.assert_err(cancelled_mode.result(), sdk.SDKError.TASK_CANCELLED)
        self.assert_err(cancelled_zero_force.result(), sdk.SDKError.TASK_CANCELLED)

    def test_move_future_interrupt(self) -> None:
        """等待运动完成时，SIGINT 不应被推迟到轨迹结束。"""
        arm = self.left
        self.assertTrue(arm.set_mode(sdk.Mode.MOVE_JOINT).result().is_success)
        state = arm.get_joint_states()
        self.assertTrue(state.is_success)
        assert state.data is not None
        target = [joint.position for joint in state.data[:6]]
        target[0] += 0.05
        future = arm.move_joint(target, sdk.TimeLimitedStrategy(5.0))
        timer = threading.Timer(0.2, lambda: os.kill(os.getpid(), signal.SIGINT))
        started = time.monotonic()
        timer.start()
        try:
            with self.assertRaises(KeyboardInterrupt):
                future.result()
        finally:
            timer.cancel()
            self.assertTrue(arm.stop().is_success)
        self.assertLess(time.monotonic() - started, 2.0)

    def test_calibrated_images(self) -> None:
        """分别用配对配置和实际控制器绑定相机，读取独立拥有的 JPEG 和标定。"""
        transforms = []
        for source, name in ((self.left_cfg, "head_cam"), (self.right, "right/wrist_cam")):
            param = sdk.CameraParam(width=320, height=240)
            status = sdk.configure_simulation_camera(param, source, name)
            if status.error == sdk.SDKError.CAMERA_UNSUPPORTED:
                self.skipTest("此 SDK 构建未启用仿真相机")
            self.assertTrue(status.is_success)
            with sdk.Camera(param) as camera:
                self.assertTrue(camera.open().is_success)
                res = camera.take_sim_frame()
                self.assertTrue(res.is_success)
                assert res.data is not None
                frame, cal = res.data
            self.assertTrue(frame.bytes.startswith(b"\xff\xd8"))
            self.assertTrue(frame.bytes.endswith(b"\xff\xd9"))
            self.assertEqual((cal.width, cal.height), (320, 240))
            self.assertGreater(cal.sim_time, 0)
            self.assertEqual(len(cal.k), 9)
            self.assertEqual(len(cal.world_from_camera), 16)
            transforms.append(cal.world_from_camera)
        self.assertNotEqual(*transforms)

    def test_bundled_sim_models_and_path_config(self) -> None:
        """仿真安装包应随包携带默认 MJCF 模型，且 Config.simulation_model_path 支持 Path。"""
        models = (sdk.default_sim_model(), sdk.default_dual_sim_model(), sdk.default_dual_arm_model())
        self.assertEqual([p.name for p in models], ["span_v2.xml", "span_v2_dual.xml", "span_v2_dual_arm.xml"])
        for path in models:
            self.assertTrue(path.is_file(), f"缺少随包仿真模型: {path}")
        cfg = sdk.Config()
        cfg.simulation_model_path = sdk.default_dual_sim_model()
        self.assertEqual(cfg.simulation_model_path, str(sdk.default_dual_sim_model()))


if __name__ == "__main__":
    unittest.main()
