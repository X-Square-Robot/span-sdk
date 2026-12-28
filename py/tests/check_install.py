"""不连接硬件，验证安装的 Python 包加载 wheel 自带的 SDK 和配套的 arm_control。"""

from __future__ import annotations

import hashlib
import os
import site
import subprocess
import sys
import sysconfig
from pathlib import Path

import span_sdk as sdk


def loaded_libraries() -> list[Path]:
    """返回当前 Python 进程已加载的相关动态库。

    Linux 从 ``/proc/self/maps`` 读取映射文件；macOS 没有 ``/proc``，改用
    ``lsof`` 查询当前进程打开的动态库。查询失败或没有相关库时返回空列表，
    由主流程给出统一错误。
    """

    prefixes = (
        "libspan_sdk.",
        "libmujoco.",
        "libarmcontrol_common.",
        "libarmcontrol_placo.",
        "libmotor.",
        "libmotion.",
        "libjsoncpp.",
        "libyaml-cpp.",
        "libpinocchio",
    )
    paths = set()
    if sys.platform == "darwin":
        completed = subprocess.run(
            ["lsof", "-Fn", "-p", str(os.getpid())],
            check=False,
            capture_output=True,
            text=True,
        )
        for line in completed.stdout.splitlines():
            if not line.startswith("n/"):
                continue
            path = Path(line[1:])
            if path.name.startswith(prefixes):
                paths.add(path)
    else:
        for line in Path("/proc/self/maps").read_text().splitlines():
            # 第六列是完整映射路径，安装前缀可以包含空格。
            fields = line.split(maxsplit=5)
            if len(fields) < 6 or not fields[-1].startswith("/"):
                continue
            path = Path(fields[-1])
            if path.name.startswith(prefixes):
                paths.add(path)
    return sorted(paths)


def sha256(path: Path) -> str:
    """计算文件 SHA-256。"""

    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main() -> int:
    """核对本解释器的安装路径、实际加载的库与模型，成功返回 0，错用依赖时抛出异常。"""

    install_roots = {
        Path(value).resolve()
        for key in ("purelib", "platlib")
        if (value := sysconfig.get_paths().get(key))
    }
    user_site = site.getusersitepackages()
    if site.ENABLE_USER_SITE and user_site:
        install_roots.add(Path(user_site).resolve())

    package_path = sdk.PACKAGE_DIR.resolve()

    print(f"当前解释器: {sys.executable}")
    print(f"当前是否使用虚拟环境: {sys.prefix != sys.base_prefix}")
    for root in sorted(install_roots):
        print(f"可用 site-packages: {root}")
    print(f"Python 包版本: {sdk.__version__}")
    print(f"Python 包路径: {sdk.PACKAGE_DIR}")
    print(f"arm_control 目录: {sdk.ARMCONTROL_DIR}")
    print(f"资源目录: {sdk.RESOURCE_DIR}")

    uses_installed_package = any(
        package_path.is_relative_to(root) for root in install_roots
    )
    if not uses_installed_package:
        print(
            "警告: 当前导入的包不是当前 Python 环境的安装包。"
            "请检查 PYTHONPATH，或重新激活虚拟环境。"
        )

    control_root = sdk.ARMCONTROL_DIR.resolve()
    bundled_root = package_path / "third_party" / "armcontrol"
    if bundled_root.exists():
        raise RuntimeError(f"arm_control 应随 wheel 一起安装，而不是嵌套在 third_party: {bundled_root}")
    # wheel 自带依赖层时前缀就是包目录；其余情况必须是包外的外部前缀。
    if control_root.is_relative_to(package_path) and control_root != package_path:
        raise RuntimeError(f"arm_control 应由包根目录或外部前缀提供: {control_root}")
    # 标准安装布局把模型放在 <prefix>/share/armcontrol/resource。
    if sdk.RESOURCE_DIR != control_root / "share" / "armcontrol" / "resource":
        raise RuntimeError(f"模型目录与 arm_control 前缀不一致: {sdk.RESOURCE_DIR}")
    if not sdk.RESOURCE_DIR.is_dir():
        raise RuntimeError(f"资源目录不存在: {sdk.RESOURCE_DIR}")

    for urdf in (sdk.default_arm_urdf(), sdk.default_gripper_urdf()):
        if not urdf.is_file() or urdf.stat().st_size == 0:
            raise RuntimeError(f"URDF 不存在或为空: {urdf}")
        print(f"URDF 可用: {urdf}")
    default_sdk_config = sdk.default_sdk_config()
    if not default_sdk_config.is_file() or default_sdk_config.stat().st_size == 0:
        raise RuntimeError(f"SDK 默认配置不存在或为空: {default_sdk_config}")
    sdk_config_result = sdk.Config().load_sdk_from_yaml(default_sdk_config)
    if not sdk_config_result.is_success:
        raise RuntimeError(
            f"SDK 默认配置加载失败: {sdk.error_info(sdk_config_result)}"
        )
    print(f"SDK 默认配置可用: {default_sdk_config}")
    default_camera_config = sdk.default_camera_config()
    if not default_camera_config.is_file() or default_camera_config.stat().st_size == 0:
        raise RuntimeError(f"相机默认配置不存在或为空: {default_camera_config}")
    camera_param = sdk.CameraParam(device="/dev/keep")
    camera_config_result = camera_param.load_from_yaml(default_camera_config)
    if not camera_config_result.is_success:
        raise RuntimeError(
            f"相机默认配置加载失败: {sdk.error_info(camera_config_result)}"
        )
    if (
        camera_param.device != "/dev/keep"
        or camera_param.width != 640
        or camera_param.height != 480
        or camera_param.fps != 30
        or camera_param.buffer_count_for_linux != 4
        or not camera_param.enable_warmup
        or camera_param.warmup_timeout_ms != 2000
    ):
        raise RuntimeError("相机默认配置字段与 CameraParam 默认值不一致")
    print(f"相机默认配置可用: {default_camera_config}")
    urdf_xml = sdk.default_urdf_xml()
    if "<robot" not in urdf_xml:
        raise RuntimeError("组合 URDF XML 内容无效")
    print(f"组合 URDF XML 长度: {len(urdf_xml)}")

    arm = sdk.ArmController(sdk.Config())
    try:
        names = arm.joint_names()
        print(f"启动前关节名: {names}")
        if names:
            raise RuntimeError(f"启动前预期空关节名列表，实际为 {names}")
        print(f"控制器运行状态: {arm.is_running()}")
        pose_result = arm.get_end_pose()
        print(
            f"末端位姿接口状态检查: {sdk.error_info(pose_result)}, "
            f"pose={pose_result.data}"
        )
        if arm.set_cartesian_pose(sdk.Pose()).result().error != sdk.SDKError.NOT_STARTED:
            raise RuntimeError("未启动时 set_cartesian_pose 预期返回 NOT_STARTED")
    finally:
        arm.close()

    timed = sdk.TimeLimitedStrategy(1.0)
    cartesian_target = sdk.CartesianLineTrajectoryTarget()
    print(
        f"轨迹策略检查: duration_s={timed.duration_s}, "
        f"cartesian_line_velocity={cartesian_target.max_linear_velocity}"
    )

    camera = sdk.Camera(
        sdk.CameraParam(log_dir="/tmp/span_sdk_py_install_check/camera")
    )
    try:
        frame_result = camera.take_frame()
        print(
            f"独立相机接口状态检查: {sdk.error_info(frame_result)}, "
            f"frame={frame_result.data}"
        )
    finally:
        camera.close()

    print("当前进程加载的动态库:")
    libraries = loaded_libraries()
    if not libraries:
        raise RuntimeError("当前进程没有记录相关动态库")
    for library in libraries:
        detail = (
            f" sha256={sha256(library)}"
            if library.name in ("libspan_sdk.so", "libspan_sdk.dylib")
            else ""
        )
        print(f"  {library}{detail}")

    # 逐项核对映射文件，避免系统中另一份同名动态库让迁移测试误通过。
    suffix = ".dylib" if sys.platform == "darwin" else ".so"
    expected_libraries = (
        package_path / "lib" / f"libspan_sdk{suffix}",
        control_root / "lib" / f"libarmcontrol_common{suffix}",
        control_root / "lib" / f"libarmcontrol_placo{suffix}",
        control_root / "lib" / f"libmotor{suffix}",
        control_root / "lib" / f"libmotion{suffix}",
    )
    mapped = {library.resolve() for library in libraries}
    # 在未设置 DYLD_LIBRARY_PATH 的独立环境中，仿真 wheel 应使用自己的 MuJoCo。
    if sys.platform == "darwin" and sdk.default_sim_model().is_file():
        runtimes = list((package_path / "lib").glob("libmujoco.*dylib"))
        if len(runtimes) != 1 or runtimes[0].is_symlink() or runtimes[0].resolve() not in mapped:
            raise RuntimeError(f"未加载 wheel 内唯一的 MuJoCo 动态库: {runtimes}")
    for expected in expected_libraries:
        if expected.resolve() not in mapped:
            raise RuntimeError(f"当前进程未加载预期的动态库: {expected}")

    if not uses_installed_package:
        raise RuntimeError(
            "检查未通过: 当前导入路径不是当前环境的 site-packages。"
        )

    print("安装检查通过。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
