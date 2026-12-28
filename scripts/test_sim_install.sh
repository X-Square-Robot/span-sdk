#!/usr/bin/env bash
# 验证 SDK 组件的重装、升级与仿真库归属。所有安装写入私有目录，
# 使用 install_manifest_sdk.txt 独立记录本测试的安装文件。
set -euo pipefail
cmake=$1
build=$2
libdir=$3
libexecdir=$4
# 多配置生成器不传 --config 会按 Debug 安装。
config=${5:-Release}
work=$(mktemp -d)
work=$(cd -P -- "$work" && pwd -P)
trap 'rm -rf "$work"' EXIT
prefix=$work/sdk
install_sdk() {
  "$cmake" --install "$build" --config "$config" --component sdk --prefix "$prefix" >"$work/install.log" ||
    { cat "$work/install.log" >&2; return 1; }
}

install_sdk
# 即使开发机上仍有源码和构建目录，交付库也不能依赖这些模型和窗口的绝对路径。
test -f "$prefix/$libdir/libspan_sdk.so"
for asset in "${@:6}"; do
  if [[ -n $asset ]] && LC_ALL=C grep -aFq -- "$asset" "$prefix/$libdir/libspan_sdk.so"; then
    echo "SDK contains build-time asset path: $asset" >&2
    exit 1
  fi
done
viewer=$prefix/$libexecdir/span_sdk/span_mujoco_viewer_process
models=$prefix/share/sim/models
manifest=$prefix/share/span_sdk-sim-files.txt
test -x "$viewer"
test -f "$models/scenes/span_v2.xml"
test -f "$models/assemblies/span_v2_dual_arm.xml"
test -f "$models/scenes/span_v2_dual.xml"
test -f "$models/arm/SpanV2/SpanV2.xml"
test -f "$models/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.xml"
# 升级时清除清单登记的旧模型，保留用户文件。
legacy=$models/desktop_g
mkdir -p "$legacy/meshes"
touch "$legacy/meshes/old.STL" "$legacy/user.xml"
printf '\nshare/sim/models/desktop_g/meshes/old.STL\n' >> "$manifest"
install_sdk
test -x "$viewer"
test ! -e "$legacy/meshes"
test -f "$legacy/user.xml"
# 用新建的测试文件替换目录项。即使已安装的库是绝对链接，也不会跟随它写入。
runtime_dir=$(cd -P -- "$prefix/$libdir" && pwd -P)
[[ $runtime_dir == "$prefix" || $runtime_dir == "$prefix/"* ]]
shopt -s nullglob
libraries=("$runtime_dir"/libmujoco.so* "$runtime_dir"/libglfw.so*)
(( ${#libraries[@]} > 0 ))
library=${libraries[0]}
relative=${library#"$prefix/"}
grep -Fxq "$relative" "$manifest"
cp -a "$library" "$work/original"

# 普通库和链接分别模拟升级；可复用已有文件名，但测试数据总是写到新文件里。
for candidate in "${libraries[@]}"; do
  if [[ ! -L $candidate && -f $candidate ]]; then
    cp "$candidate" "$work/expected-runtime"
    printf 'old SDK bytes\n' > "$work/old-bytes"
    mv -fT "$work/old-bytes" "$candidate"
    install_sdk
    cmp "$candidate" "$work/expected-runtime"
    break
  fi
done
old_library=$runtime_dir/libmujoco.so.0
while [[ -e $old_library || -L $old_library ]]; do old_library+=.0; done
printf 'old SDK runtime\n' > "$work/obsolete-runtime"
ln -T "$work/obsolete-runtime" "$old_library"
# 旧清单允许 ./ 开头。标记冲突时，外部库仍须保留，SDK 自有的过期库应被删除。
retained_library=$old_library.0
while [[ -e $retained_library || -L $retained_library ]]; do retained_library+=.0; done
ln -T "$work/obsolete-runtime" "$retained_library"
awk -v entry="$relative" '{print ($0 == entry ? "./" $0 : $0)}' "$manifest" > "$work/old-manifest"
old_relative=${old_library#"$prefix/"}
retained_relative=${retained_library#"$prefix/"}
printf './%s\n./%s\n=./%s\n' "$old_relative" "$retained_relative" "$retained_relative" >> "$work/old-manifest"
mv -fT "$work/old-manifest" "$manifest"
ln -s "${old_library##*/}" "$work/old-link"
mv -fT "$work/old-link" "$library"
install_sdk
if [[ -L $work/original ]]; then
  [[ $(readlink "$library") == "$(readlink "$work/original")" ]]
else
  cmp "$library" "$work/original"
fi
cmp "$retained_library" "$work/obsolete-runtime"
test ! -e "$old_library"
install_sdk
grep -Fxq "$relative" "$manifest"

# 同名但不同的外部库必须保留；相同的库可复用，重复安装也不得取得所有权。
prefix=$work/shared
library=$prefix/$relative
mkdir -p "$(dirname "$library")"
printf 'external runtime\n' > "$library"
if install_sdk 2>"$work/conflict.log"; then exit 1; fi
grep -q 'Simulation runtime conflict' "$work/conflict.log"
grep -Fxq 'external runtime' "$library"
rm "$library"
cp -a "$work/original" "$library"
install_sdk
install_sdk
grep -Fxq "=$relative" "$prefix/share/span_sdk-sim-files.txt"

# 在真实安装入口制造普通文件与目录的冲突，必须在写 SDK 前就发现。
for dir in "share/sim/models/assemblies" "$libexecdir/span_sdk"; do
  prefix=$(mktemp -d "$work/preflight.XXXXXX")
  mkdir -p "$(dirname "$prefix/$dir")"
  touch "$prefix/$dir"
  if install_sdk 2>"$work/preflight.log"; then exit 1; fi
  grep -q 'Not an install directory' "$work/preflight.log"
  test ! -e "$prefix/$libdir/libspan_sdk.so"
done

# 单独运行只读预检，验证嵌套目录与文件链接都会被检查。
# 测试不通过这些链接执行任何安装或清理操作。
scripts=$(cd "$(dirname "$0")" && pwd)
cat > "$work/check.cmake" <<'CMAKE'
cmake_minimum_required(VERSION 3.21)
include("${scripts}/../cmake/check_install_path.cmake")
check_install_file("${root}" "${root}/viewer/program")
check_sim_model_files("${root}" "${source}" "${root}/models" shipped)
if(NOT shipped STREQUAL "README.md;arm/mesh/part.STL;scenes/arm.xml")
    message(FATAL_ERROR "Unexpected model delivery list: ${shipped}")
endif()
CMAKE
mkdir -p "$work/assets/"{arm/mesh,scenes,experimental} "$work/check/models/arm" "$work/check/viewer" "$work/outside"
touch "$work/assets/"{README.md,arm/mesh/part.STL,scenes/arm.xml,experimental/custom.xml,MUJOCO_LOG.TXT,arm/run.log} "$work/outside/empty"
"$cmake" "-Dscripts=$scripts" "-Droot=$work/check" "-Dsource=$work/assets" -P "$work/check.cmake"
for path in viewer/program models/arm/mesh models/arm/mesh/part.STL; do
  target=$work/outside/empty
  if [[ $path == models/arm/mesh ]]; then target=$work/outside; fi
  mkdir -p "$(dirname "$work/check/$path")"
  ln -s "$target" "$work/check/$path"
  if "$cmake" "-Dscripts=$scripts" "-Droot=$work/check" "-Dsource=$work/assets" -P "$work/check.cmake" >"$work/check.log" 2>&1; then
    echo "Expected preflight rejection: $path" >&2
    exit 1
  fi
  grep -Eq 'outside prefix|Expected regular install file' "$work/check.log"
  rm "$work/check/$path"
done
