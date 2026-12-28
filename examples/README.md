# C++ 示例

本目录是 span_sdk 的 C++ 示例工程，既可以随 SDK 源码一起构建，也可以作为独立 CMake 工程，对接已经安装好的 SDK。SDK 总体说明见 [../README.md](../README.md)。

| 示例 | 用途 |
| --- | --- |
| `impedance_move` | 阻抗模式下的关节运动 |
| `zero_force` | 零力拖动 |
| `gripper` | 夹爪开合 |
| `cartesian`、`cartesian_line` | 末端点位运动与直线运动 |
| `camera` | 相机抓帧 |
| `double_arm` | 双臂加相机 |
| `passthrough` | 透传控制 |
| `monitor` | 状态监控，输出 JSON，可用 `monitor.html` 查看 |
| `record_and_replay` | 录制与回放 |

`camera` 和 `double_arm` 示例会先加载 SDK 默认配置中的 `camera:` 映射，再覆盖设备 ID、日志目录等
运行期参数。

独立构建时，CMake 按下面的顺序定位 SDK：

1. 环境变量 `SPAN_SDK_ROOT`，用于 tar.gz 解压目录或自行安装的前缀。
2. `CMAKE_PREFIX_PATH`。
3. 系统默认路径，比如 deb 装到的 `/usr`。

SDK 的 CMake 包会通过 `find_dependency(armcontrol)` 一并找到依赖层，`armcontrol_RESOURCE_DIR` 给出模型目录。配置输出会打印实际找到的两个位置，可据此核对：

```text
-- span_sdk  : <前缀>/lib/cmake/span_sdk
-- armcontrol: <前缀>/share/armcontrol/resource
```

独立构建时不包含 `simulation/` 下的仿真示例，它们需要 SDK 构建树的私有头文件，只能按第 2 种方式随 SDK 一起构建。

请在 SDK 源码仓库中检出与安装包版本匹配的标签，进入 `examples/` 目录执行以下命令。二进制安装包不含示例源码。

## 1. 通过 deb 安装 arm_control 与 span_sdk

适用于 Ubuntu。下载同一版本、同一平台的两个 deb 及其 `.sha256`，校验后一起安装。`span-sdk` 依赖同版本的 `arm-control`，单装会被 dpkg 拒绝。

```bash
sha256sum -c ./*.deb.sha256
sudo apt install ./armcontrol-<版本>-<提交>-ubuntu24.04-linux-x86_64.deb \
                 ./span_sdk-<版本>-<提交>-ubuntu24.04-linux-x86_64.deb
```

两个包都按系统惯例装到 `/usr`，位于 CMake 和动态加载器的默认搜索路径中，因此不需要设置任何环境变量：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/gripper --can can1
```

`build/` 中直接生成各示例的可执行文件。如果配置时 `span_sdk` 指向的不是 `/usr/lib/cmake/span_sdk`，说明环境里的 `SPAN_SDK_ROOT` 或 `CMAKE_PREFIX_PATH` 指向了其他安装，先 `unset` 再重新配置。

## 2. 从源码编译全部组件，再编译示例

先准备平台开发库，再从源码构建依赖层（logger、coal、pinocchio、ompl、arm_control）和 SDK。平台开发库见 [从源码构建](../README.md#从源码构建)。下面把依赖层和 SDK 共用的安装前缀记为 `$SPAN_SDK_ROOT`，例如 `export SPAN_SDK_ROOT="$PWD/install"`。在包含依赖层脚本的完整仓库中，可以在仓库根用 `bash scripts/build_deps.sh "$SPAN_SDK_ROOT"` 一次构建全部依赖。

在 SDK 源码根目录（`examples/` 的上一级）编译、测试 SDK，并把它装进依赖层所在的同一个前缀：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$SPAN_SDK_ROOT"
cmake --build build -j
ctest --test-dir build --output-on-failure
cmake --install build --prefix "$SPAN_SDK_ROOT"
```

SDK 默认开启 `SPAN_SDK_BUILD_EXAMPLES`，这一步已经在 `build/examples/` 中生成全部示例，可以直接运行，比如 `./build/examples/gripper --can can1`。如果启用了 `-DBUILD_SIM=ON`，仿真示例也会生成在 `build/examples/simulation/` 中。

如果要像应用工程那样对接安装好的 SDK，就回到本目录独立构建（`SPAN_SDK_ROOT` 已在上面导出）：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/gripper --can can1
```

依赖层和 SDK 装在同一个前缀，得到的就是与 tar.gz 完整产品相同的安装树。`libspan_sdk` 只会在自己所在的目录里找依赖库。如果依赖层和 SDK 分别装在两个前缀，就把两个前缀都写进 `CMAKE_PREFIX_PATH`（用分号分隔），运行前还要把依赖层的 `lib/` 加进 `LD_LIBRARY_PATH`。否则依赖库会找不到；如果系统里另外装过 deb，还可能误加载 `/usr/lib` 下的另一个版本。

## 3. 解压 tar.gz 二进制包

下载本平台的 `span_sdk-<版本>-<提交>-<平台>.tar.gz` 及其 `.sha256`。这个包是完整产品，同一棵树里自带 arm_control、logger 以及 coal、pinocchio、ompl 等依赖。包内没有额外的顶层目录，解压出来就是安装前缀，可放在任意目录：

```bash
sha256sum -c span_sdk-*.tar.gz.sha256        # macOS 用 shasum -a 256 -c
export SPAN_SDK_ROOT="$PWD/span_sdk"
mkdir -p "$SPAN_SDK_ROOT"
tar -xzf span_sdk-*.tar.gz -C "$SPAN_SDK_ROOT"
```

然后在本目录构建：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/gripper --can can1
```

构建树中的可执行文件会把 `$SPAN_SDK_ROOT/lib` 写进运行路径，`libspan_sdk` 再按自身位置找到同目录的依赖层，所以运行时不需要设置 `LD_LIBRARY_PATH`。如果把安装树移到别处，就更新 `SPAN_SDK_ROOT` 并重新配置一个新的构建目录。

目标机还需要依赖层用到的系统运行库：

- Ubuntu：`libboost-filesystem1.83.0`、`libboost-serialization1.83.0`、`liburdfdom-model4.0`、`liburdfdom-world4.0`、`libconsole-bridge1.0`、`libtinyxml2-10`、`libassimp5`、`liboctomap1.9t64`（即 deb 声明的依赖）。
- macOS：Homebrew 的 `boost`、`tinyxml2`、`urdfdom`、`assimp`、`octomap` 和 `libusb`（从源码配置 CMake 工程时还需 `eigen@3`，并将 `$(brew --prefix eigen@3)` 放入 `CMAKE_PREFIX_PATH`）。

## 常见问题

- **`Could not find a package configuration file provided by "span_sdk"`**：SDK 前缀没有被找到。检查 `SPAN_SDK_ROOT` 或 `CMAKE_PREFIX_PATH` 指向的目录下是否有 `lib/cmake/span_sdk/span_sdkConfig.cmake`。
- **`Could not find a package configuration file provided by "armcontrol"`**：SDK 找到了，但依赖层没有找到。deb 用户确认 `arm-control` 已安装；从源码构建时确认依赖层前缀也在 `CMAKE_PREFIX_PATH` 中。
- **运行时报 `error while loading shared libraries`**：可执行文件来自另一台机器，或者安装树在构建后被移动过。在当前环境重新配置并构建，或者把 SDK 前缀的 `lib/` 加入 `LD_LIBRARY_PATH`（macOS 为 `DYLD_LIBRARY_PATH`）。
