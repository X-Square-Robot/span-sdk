# SDK 安装自检

本工程随 SDK 安装在 `share/span_sdk/test/`。它用 C++17 编译公开头文件、链接 SDK 和外部 arm_control，读取 `span_sdk_DEFAULT_CONFIG` 指向的 `share/span_sdk/sdk_config.yaml` 验证 SDK 层默认配置，再从外部前缀读取 SpanV2、ArtiXonGGripperV1 两个 URDF 并检查组合结果。运行自检无需连接机械臂、CAN 或相机。

先准备配套的 arm_control 和匹配的平台库。arm_control 安装前缀应含 `lib/cmake/armcontrol/armcontrolConfig.cmake`、`include/armcontrol/`、`lib/` 和 `share/armcontrol/resource/`。Ubuntu 24.04 使用匹配本机架构的安装树，macOS Tahoe 使用 Apple Silicon 原生安装树。完整包（tar.gz、zip）已自带依赖层，无需另行准备。

以下用 `<SDK前缀>` 表示 SDK 安装树根目录，完整包的依赖层与 SDK 在同一前缀，可在任意可写目录运行这些命令。CMake 从 `share/span_sdk/test/` 向上定位 SDK，并从同一前缀解析 arm_control。

```bash
cmake -S "<SDK前缀>/share/span_sdk/test" -B build-consumer -DCMAKE_BUILD_TYPE=Release
cmake --build build-consumer --parallel
ctest --test-dir build-consumer --output-on-failure
```

成功时 CTest 显示 `100% tests passed`。依赖层装在其他前缀时，再用 `-DCMAKE_PREFIX_PATH=<依赖前缀>` 指定。

自检通过 `find_package(armcontrol CONFIG REQUIRED)` 导入上游包，把 `armcontrol::motion` 作为 SDK 动态库的接口依赖。应用链接 `span_sdk` 即可获得 `motion`、`motor`、`common` 及其头文件目录。自检默认使用 CMake 包导出的 `armcontrol_RESOURCE_DIR` 读取模型。若要在运行时覆盖模型位置，可设置 `ARMCONTROL_ROOT` 指向含 `resource/` 的安装前缀。CMake 接入示例见 SDK 的 `README.md`。
