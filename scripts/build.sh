#!/usr/bin/env bash
# 面向公开 SDK 源码包的目录内构建脚本。
#
# 前提：armcontrol 已通过 deb 安装到系统前缀，或通过 tar 解压到指定前缀；
# 本脚本只读取 public/ 内的源码，不依赖仓库外层的 deps/、scripts/ 或产线文件。
# 用法：./scripts/build.sh [选项]

set -euo pipefail

# 解析脚本位置，保证从任意目录调用都能定位到 public/ 根目录。
script_dir="$(cd -P -- "$(dirname -- "$0")" && pwd -P)"
public_root="$(cd -P -- "$script_dir/.." && pwd -P)"
cd "$public_root"

platform="$(uname -s)"
arch="$(uname -m)"

build_dir="$public_root/build"
install_prefix="$public_root/install"
examples_build_dir="$public_root/examples/build"

# armcontrol 可以来自环境变量或命令行参数；deb 默认安装在 /usr。
armcontrol_prefix="${ARM_CONTROL_PREFIX:-}"
do_configure=0
do_build=0
do_install=0
do_examples=0
do_python=0
do_sim=0
action_selected=0

# MuJoCo 仿真相关参数仅在 --sim 模式下传递给 CMake。
span_sim_source=""
mujoco_root=""
mujoco_include_dir=""
mujoco_library=""
mujoco_viewer_dir=""

usage() {
  cat <<'USAGE'
用法: ./scripts/build.sh [选项]

面向只拿到 span-sdk public/ 源码的用户。脚本使用系统或指定前缀中的
armcontrol 构建 C++ SDK，并可按需编译 examples、安装 Python 绑定。
默认只构建 C++ SDK；examples 和 Python 绑定分别由 -e/-p 显式启用。
脚本不会安装系统依赖，也不会使用仓库外层的 deps/、scripts/ 目录。

选项:
  -c, --cmake                配置 C++ SDK（Release）
  -b, --build                编译 C++ SDK
  -i, --install              安装 C++ SDK 到 --install-prefix（默认 ./install）
  -e, --examples             编译 examples；配合 --sim 时改为在 SDK 构建树内
                             编译（包含 simulation 示例）
  -p, --python               安装后用当前 Python 执行 pip install
      --sim                  开启 MuJoCo 仿真后端（BUILD_SIM=ON）
      --span-sim-source PATH 指定 span-mujoco 源码目录；不指定时由 SDK 查找
      --mujoco-root PATH     指定 MuJoCo 安装目录
      --mujoco-include-dir PATH
                             指定 MuJoCo 头文件目录（macOS 拆分安装）
      --mujoco-library PATH  指定 MuJoCo 动态库（macOS 拆分安装）
      --mujoco-viewer-dir PATH
                             指定 MuJoCo viewer 源码目录（macOS 拆分安装）
      --armcontrol-prefix PATH
                             指定 armcontrol 安装前缀（或设置 ARM_CONTROL_PREFIX）
      --install-prefix PATH  C++ SDK 安装前缀，默认 ./install

环境变量:
  ARM_CONTROL_PREFIX         armcontrol 安装前缀；deb 安装到 /usr 时可省略
  SPAN_SDK_PYTHON            --python 使用的解释器，默认 python3
  CMAKE_PREFIX_PATH          已有的 CMake 搜索路径会被保留并追加

不带 -c/-b/-i 时默认依次执行配置、编译、安装；单独使用 -e/-p 时也会先完成
默认构建和安装。示例:
  ./scripts/build.sh
  ./scripts/build.sh -c -b -i --examples
  ./scripts/build.sh --python
  ./scripts/build.sh --armcontrol-prefix "$HOME/opt/armcontrol" --python --examples
  ./scripts/build.sh --sim --span-sim-source "$HOME/src/span-mujoco" --mujoco-root "$HOME/opt/mujoco-3.8.1" --examples
  ./scripts/build.sh --sim --span-sim-source "$HOME/src/span-mujoco" --mujoco-root "$HOME/opt/mujoco-3.8.1" --examples --python
USAGE
}

fail() {
  printf 'build.sh: %s\n' "$*" >&2
  exit 1
}

run() {
  printf '+'
  printf ' %q' "$@"
  printf '\n'
  "$@"
}

# 解析命令行。保留旧版 -c/-b/-i 的用法，便于已有文档和脚本迁移。
while (($# > 0)); do
  case "$1" in
    -c|--cmake)
      do_configure=1
      action_selected=1
      shift
      ;;
    -b|--build)
      do_build=1
      action_selected=1
      shift
      ;;
    -i|--install)
      do_install=1
      action_selected=1
      shift
      ;;
    -e|--examples)
      do_examples=1
      shift
      ;;
    -p|--python)
      do_python=1
      shift
      ;;
    --sim)
      do_sim=1
      shift
      ;;
    --span-sim-source)
      [[ $# -ge 2 ]] || fail "--span-sim-source 需要一个路径"
      span_sim_source="$2"
      shift 2
      ;;
    --span-sim-source=*)
      span_sim_source="${1#*=}"
      shift
      ;;
    --mujoco-root)
      [[ $# -ge 2 ]] || fail "--mujoco-root 需要一个路径"
      mujoco_root="$2"
      shift 2
      ;;
    --mujoco-root=*)
      mujoco_root="${1#*=}"
      shift
      ;;
    --mujoco-include-dir)
      [[ $# -ge 2 ]] || fail "--mujoco-include-dir 需要一个路径"
      mujoco_include_dir="$2"
      shift 2
      ;;
    --mujoco-include-dir=*)
      mujoco_include_dir="${1#*=}"
      shift
      ;;
    --mujoco-library)
      [[ $# -ge 2 ]] || fail "--mujoco-library 需要一个路径"
      mujoco_library="$2"
      shift 2
      ;;
    --mujoco-library=*)
      mujoco_library="${1#*=}"
      shift
      ;;
    --mujoco-viewer-dir)
      [[ $# -ge 2 ]] || fail "--mujoco-viewer-dir 需要一个路径"
      mujoco_viewer_dir="$2"
      shift 2
      ;;
    --mujoco-viewer-dir=*)
      mujoco_viewer_dir="${1#*=}"
      shift
      ;;
    --armcontrol-prefix)
      [[ $# -ge 2 ]] || fail "--armcontrol-prefix 需要一个路径"
      armcontrol_prefix="$2"
      shift 2
      ;;
    --armcontrol-prefix=*)
      armcontrol_prefix="${1#*=}"
      shift
      ;;
    --install-prefix)
      [[ $# -ge 2 ]] || fail "--install-prefix 需要一个路径"
      install_prefix="$2"
      shift 2
      ;;
    --install-prefix=*)
      install_prefix="${1#*=}"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      fail "未知选项: $1（使用 --help 查看用法）"
      ;;
  esac
done

# -e/-p 等附加动作只表示在构建安装后继续执行；没有显式选择构建步骤时使用默认流程。
if ((action_selected == 0)); then
  do_configure=1
  do_build=1
  do_install=1
fi

# 仿真参数只在 --sim 下有意义，避免用户漏传 --sim 后误以为已经启用仿真。
if [[ $do_sim -eq 0 ]]; then
  if [[ -n $span_sim_source || -n $mujoco_root || -n $mujoco_include_dir || -n $mujoco_library || -n $mujoco_viewer_dir ]]; then
    fail "使用 --span-sim-source 或 --mujoco-* 时必须同时指定 --sim"
  fi
fi
if [[ -n $span_sim_source && ! -d $span_sim_source ]]; then
  fail "span-mujoco 源码目录不存在: $span_sim_source"
fi

# 开启仿真时，examples 必须在 SDK 构建树内编译，独立 examples 工程不包含 simulation/。
intree_examples=0
if ((do_sim && do_examples)); then
  intree_examples=1
fi

if [[ $do_examples -eq 1 && ! -d "$public_root/examples" ]]; then
  fail "当前源码中没有 examples/ 目录"
fi

# 自定义安装路径若为相对路径，统一按 public 根目录解析，避免后续 Python 构建切换工作目录后失效。
if [[ $install_prefix != /* ]]; then
  install_prefix="$public_root/$install_prefix"
fi

# 只有配置、示例或 Python 构建才需要查找 armcontrol；单独重编或重装已有构建目录时不强制要求。
need_armcontrol=0
if ((do_configure || do_examples || do_python)); then
  need_armcontrol=1
fi

if ((need_armcontrol || ${#armcontrol_prefix} > 0)); then
  if [[ -z $armcontrol_prefix ]]; then
    # deb 安装通常落在 /usr，也兼容手工安装到 /usr/local 的情况。
    for candidate in /usr /usr/local; do
      if [[ -f "$candidate/share/armcontrol/resource/arm/SpanV2/SpanV2.urdf" ]]; then
        armcontrol_prefix="$candidate"
        break
      fi
    done
  fi

  [[ -n $armcontrol_prefix ]] || fail \
    "未找到 armcontrol。deb 安装通常位于 /usr；tar 包请通过 --armcontrol-prefix 或 ARM_CONTROL_PREFIX 指定前缀"
  [[ -d $armcontrol_prefix ]] || fail "armcontrol 前缀不存在: $armcontrol_prefix"

  armcontrol_prefix="$(cd -P -- "$armcontrol_prefix" && pwd -P)"
  [[ -f "$armcontrol_prefix/share/armcontrol/resource/arm/SpanV2/SpanV2.urdf" ]] || fail \
    "armcontrol 缺少 SpanV2 模型资源: $armcontrol_prefix/share/armcontrol/resource/arm/SpanV2/SpanV2.urdf"
  [[ -f "$armcontrol_prefix/share/armcontrol/resource/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.urdf" ]] || fail \
    "armcontrol 缺少 ArtiXonGGripperV1 模型资源: $armcontrol_prefix/share/armcontrol/resource/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.urdf"

  # 按优先级拼接搜索路径，保留用户已经配置的路径。
  prefix_list=""
  add_prefix() {
    local path="$1"
    [[ -n $path && -d $path ]] || return 0
    if [[ -z $prefix_list ]]; then
      prefix_list="$path"
    else
      prefix_list="$prefix_list:$path"
    fi
  }

  if [[ $platform == Darwin ]]; then
    # 官方支持 Apple Silicon；Homebrew 的 eigen@3 是 keg-only，需要显式加入搜索路径。
    [[ $arch == arm64 ]] || fail "macOS 官方构建仅支持 Apple Silicon（arm64）"
    if command -v brew >/dev/null 2>&1; then
      brew_prefix="$(brew --prefix 2>/dev/null || true)"
      eigen_prefix="$(brew --prefix eigen@3 2>/dev/null || true)"
      if [[ -z $eigen_prefix || ! -d $eigen_prefix ]]; then
        eigen_prefix="$(brew --prefix eigen 2>/dev/null || true)"
      fi
      add_prefix "$eigen_prefix"
      add_prefix "$brew_prefix"
    fi
  fi
  add_prefix "$armcontrol_prefix"
  if [[ -n ${CMAKE_PREFIX_PATH:-} ]]; then
    if [[ -z $prefix_list ]]; then
      prefix_list="$CMAKE_PREFIX_PATH"
    else
      prefix_list="$prefix_list:$CMAKE_PREFIX_PATH"
    fi
  fi
  export CMAKE_PREFIX_PATH="$prefix_list"
fi

# 让后续 CMake 消费方（examples、Python 构建）看到本次 SDK 前缀。
export SPAN_SDK_ROOT="$install_prefix"

# 检查本次动作需要的工具是否可用。
if ((do_configure || do_build || do_install || do_examples)); then
  command -v cmake >/dev/null 2>&1 || fail "未找到 cmake，请先安装 CMake >= 3.21"
fi
if ((do_python)); then
  python_bin="${SPAN_SDK_PYTHON:-python3}"
  command -v "$python_bin" >/dev/null 2>&1 || fail "未找到 Python 解释器: $python_bin"
fi

# 1. 配置。公开工程不负责构建依赖层，armcontrol 由用户预先安装。
if ((do_configure)); then
  # 显式写入 ON/OFF，避免切换仿真开关后 CMake 缓存保留上一次的值。
  build_sim_value=OFF
  sdk_examples_value=OFF
  if ((do_sim)); then
    build_sim_value=ON
  fi
  if ((intree_examples)); then
    sdk_examples_value=ON
  fi

  cmake_args=(
    -S "$public_root"
    -B "$build_dir"
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_INSTALL_PREFIX="$install_prefix"
    -DSPAN_SDK_BUILD_TESTS=OFF
    -DSPAN_SDK_BUILD_EXAMPLES="$sdk_examples_value"
    -DBUILD_SIM="$build_sim_value"
  )

  # 以下参数只在开启仿真时传入；CMake 也会按约定自动查找同级的 span-mujoco。
  if ((do_sim)); then
    if [[ -n $span_sim_source ]]; then
      cmake_args+=("-DSPAN_SIM_SOURCE_DIR=$span_sim_source")
    fi
    if [[ -n $mujoco_root ]]; then
      cmake_args+=("-DMUJOCO_ROOT=$mujoco_root")
    fi
    if [[ -n $mujoco_include_dir ]]; then
      cmake_args+=("-DMUJOCO_INCLUDE_DIR=$mujoco_include_dir")
    fi
    if [[ -n $mujoco_library ]]; then
      cmake_args+=("-DMUJOCO_LIBRARY=$mujoco_library")
    fi
    if [[ -n $mujoco_viewer_dir ]]; then
      cmake_args+=("-DMUJOCO_VIEWER_DIR=$mujoco_viewer_dir")
    fi
  fi

  if [[ $platform == Darwin ]]; then
    cmake_args+=(
      -DCMAKE_OSX_ARCHITECTURES=arm64
      -DBoost_USE_DEBUG_RUNTIME=OFF
    )
  fi
  run cmake "${cmake_args[@]}"
fi

# 2. 编译。
if ((do_build)); then
  run cmake --build "$build_dir" --config Release --parallel
fi

# 3. 安装 SDK。
if ((do_install)); then
  run cmake --install "$build_dir" --config Release --component sdk --prefix "$install_prefix"
fi

# 普通 standalone examples 和 Python 构建都依赖已安装的 SDK；仿真 examples 在构建树内生成。
if ((do_python)) || ((do_examples && !do_sim)); then
  [[ -f "$install_prefix/lib/cmake/span_sdk/span_sdkConfig.cmake" ]] || fail \
    "未找到已安装的 SDK: $install_prefix/lib/cmake/span_sdk/span_sdkConfig.cmake。请先执行 -c -b -i"
fi

# 4. 编译示例。非仿真模式使用独立的 examples 工程；仿真模式已在 SDK 构建树内编译。
if ((do_examples && !do_sim)); then
  example_args=(
    -S "$public_root/examples"
    -B "$examples_build_dir"
    -DCMAKE_BUILD_TYPE=Release
  )
  if [[ $platform == Darwin ]]; then
    example_args+=(-DCMAKE_OSX_ARCHITECTURES=arm64)
  fi
  run cmake "${example_args[@]}"
  run cmake --build "$examples_build_dir" --config Release --parallel
fi

# 5. 安装 Python 绑定。pip 会安装构建隔离环境中的 scikit-build-core 等依赖。
if ((do_python)); then
  python_bin="${SPAN_SDK_PYTHON:-python3}"
  run "$python_bin" -m pip install --force-reinstall --no-cache-dir "$public_root"
fi

if ((do_install || do_examples || do_python)); then
  printf '\nSDK 安装前缀: %s\n' "$install_prefix"
  if ((do_examples)); then
    if ((intree_examples)); then
      printf '仿真示例目录: %s\n' "$build_dir/examples/simulation"
    else
      printf '示例目录: %s\n' "$examples_build_dir"
    fi
  fi
  printf '后续 C++ / CMake 工程可设置:\n'
  printf '  export SPAN_SDK_ROOT=%q\n' "$install_prefix"
  if [[ -n ${CMAKE_PREFIX_PATH:-} ]]; then
    printf '  export CMAKE_PREFIX_PATH=%q\n' "$CMAKE_PREFIX_PATH"
  fi
fi
