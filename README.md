# span_sdk

六轴机械臂的 C++17 SDK，带 Python 绑定。支持 Ubuntu 24.04（x86_64、aarch64）和 Apple Silicon macOS。

- 关节运动：点位、路径和回零，可按时间或运动学约束
- 笛卡尔运动：位姿跟随、点到点和直线
- 夹爪开合，以及重力补偿下的零力拖动
- 读取关节状态和末端位姿
- 相机取帧和拍照。Linux 使用 V4L2，macOS 使用 AVFoundation，与机械臂控制分开
- 单臂和双臂仿真
- Python 绑定的导入名为 `span_sdk`

## 仿真依赖

默认 SDK 不含仿真。启用 `-DBUILD_SIM=ON` 时，将配套的 `span-mujoco` 与 SDK 放在同一父目录，或用 `-DSPAN_SIM_SOURCE_DIR=/path/to/span-mujoco` 指定位置。支持完整仓库和独立公开源码包。

默认单臂、双臂场景分别为 `models/scenes/span_v2.xml` 和 `models/scenes/span_v2_dual.xml`。完整仓库的 `models/` 位于 `public/` 下。升级时请同步更新两份源码，用新目录重新构建。

### macOS 仿真依赖

请使用从官方源码构建的 MuJoCo 动态库（`-DMUJOCO_BUILD_MACOS_FRAMEWORKS=OFF`）和同版本的窗口源码。
仿真版 SDK 安装时复制实际链接的 MuJoCo 动态库，Python wheel 将它放入 `span_sdk/lib/`，无需为 MuJoCo 设置 `DYLD_LIBRARY_PATH`。
请保留 SDK 所需的系统依赖，并用 `brew install glfw jpeg-turbo` 准备窗口和仿真相机依赖。

## CANable 驱动

Linux 使用 CANable/gs_usb 时，源码包提供部署脚本：仓库克隆执行 `public/scripts/canable_gs_usb/install.sh`，源码包执行 `scripts/canable_gs_usb/install.sh`。用法、接口映射和检查命令见同目录 `README.md`。macOS 无需安装驱动。

## 构建依赖

Ubuntu 24.04 上，在只含一组同版本、同架构安装包的目录中执行 `sudo apt install ./armcontrol-*.deb ./span_sdk-*.deb`。`span-sdk` 依赖同版本的 `arm-control`，apt 会自动安装下游 C++ 编译所需的开发包，包括 `libeigen3-dev`、`liburdfdom-dev`、`libyaml-cpp-dev` 和 Boost 开发包。

Apple Silicon 上的 macOS wheel 适用于 CPython 3.12。

## SDK 配置

安装包在 `share/span_sdk/sdk_config.yaml` 提供与 `xr::Config` 及 `xr::CameraParam` 默认值一致的配置，
文件顶层允许 `schema_version: 1`、`sdk:` 和 `camera:` 映射。CMake 包导出其路径 `span_sdk_DEFAULT_CONFIG`，
Python 通过 `span_sdk.default_sdk_config()` 或 `span_sdk.default_camera_config()` 取得 wheel 内同一文件。
C++ 与 Python 分别用
`Config::LoadSdkFromYaml(...)`、`Config.load_sdk_from_yaml(...)` 增量加载 `sdk:` 中显式出现的 11 个字段：
`home_positions`、`use_default_kinematic_limits`、`max_vel`、`max_acc`、`max_jerk`、`log_dir`、
`thread_priority`、`cpu_affinity`、`simulation`、`simulation_model_path` 和 `simulation_viewer`。
未出现的字段及驱动、计算器、URDF 和仿真绑定状态保持不变；`sdk: {}` 是无操作的成功加载。

相机参数通过 `CameraParam::LoadFromYaml(...)`、`CameraParam.load_from_yaml(...)` 加载同一文件的 `camera:`
映射，只覆盖显式出现的 `width`、`height`、`fps`、`buffer_count_for_linux`、`log_dir`、`enable_warmup` 和
`warmup_timeout_ms`；`device` 和仿真绑定保持调用方当前值。`camera: {}` 是无操作的成功加载。

接口严格拒绝未知键、重复键、`null`、错误类型和非法字段值，只有全部校验通过才原子提交。空路径返回
`INVALID_ARGUMENT`，文件、结构、类型或字段语义错误返回 `INVALID_CONFIG`，失败均不修改原配置。
`Config::LoadArmControlFromYaml(...)` 与 `Config.load_arm_control_from_yaml(...)` 则继续加载 arm_control
随附的机械臂和夹爪 YAML，两个入口可以任意顺序组合。
