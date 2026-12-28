# 构建 SDK C++ 示例，运控头文件和动态库随 span_sdk 的公开依赖传递。支持两种用法：
#
# 1. 独立工程（cmake -S examples）：用 find_package 对接已安装的 SDK。 tar.gz 解压或自行 cmake
#    --install 的前缀通过环境变量 SPAN_SDK_ROOT 或 CMAKE_PREFIX_PATH 指定；deb 装到 /usr
#    时什么都不用设。 找不到 span_sdk 或 armcontrol 时配置失败。
# 2. 被 SDK 工程 add_subdirectory：直接链接构建树中的 span_sdk，并在 BUILD_SIM 时构建仿真示例。
#
# 公用参数和模型路径也提供给需要直接组合 URDF 的透传示例。
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(examples_standalone ON)
else()
  set(examples_standalone OFF)
endif()

if(examples_standalone)
  # 上限 3.27 启用 CMP0144：find_package 直接认 SPAN_SDK_ROOT，新版 CMake 不再告警。
  cmake_minimum_required(VERSION 3.21...3.27)
  project(span_sdk_examples LANGUAGES CXX)

  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
  # 被 SDK 工程引入时由上层统一设置警告，独立构建时在这里补上。
  add_compile_options(-Wall -Wextra)

  # tar.gz 解压或自建安装前缀：export SPAN_SDK_ROOT=<前缀>；完整产品把依赖层装在同一前缀， span_sdk 包内的
  # find_dependency(armcontrol) 也从这里解析。deb 装到 /usr 时位于默认搜索路径。
  if(DEFINED ENV{SPAN_SDK_ROOT} AND NOT "$ENV{SPAN_SDK_ROOT}" STREQUAL "")
    list(PREPEND CMAKE_PREFIX_PATH "$ENV{SPAN_SDK_ROOT}")
  endif()
  # macOS 上 Homebrew 不提供 debug 版 Boost，必须在首次 find_package 前按 release 运行时匹配。
  if(APPLE)
    set(Boost_USE_DEBUG_RUNTIME
        OFF
        CACHE BOOL "按 release 运行时匹配 Boost，Homebrew 不提供 debug 版")
  endif()
  find_package(span_sdk CONFIG REQUIRED)
  message(STATUS "span_sdk  : ${span_sdk_DIR}")
  message(STATUS "armcontrol: ${armcontrol_RESOURCE_DIR}")
endif()

add_library(examples_common STATIC common.cpp)
target_link_libraries(examples_common PUBLIC span_sdk::span_sdk)
target_include_directories(examples_common PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_definitions(
  examples_common
  PUBLIC SPAN_SDK_ARMCONTROL_RESOURCE_DIR="${armcontrol_RESOURCE_DIR}"
         SPAN_SDK_DEFAULT_CONFIG="${span_sdk_DEFAULT_CONFIG}")

set(examples
    impedance_move
    zero_force
    gripper
    cartesian
    cartesian_line
    camera
    double_arm
    passthrough
    monitor
    record_and_replay)

# 独立构建时把已安装 SDK 的库目录写进构建树 RPATH，示例不设 LD_LIBRARY_PATH 也能直接运行； 依赖层与 SDK
# 同前缀，libspan_sdk 再按自身位置加载它们。构建树模式由 CMake 自动处理。
set(sdk_libdir "")
if(examples_standalone)
  get_target_property(sdk_location span_sdk::span_sdk IMPORTED_LOCATION)
  if(NOT sdk_location)
    get_target_property(sdk_location span_sdk::span_sdk
                        IMPORTED_LOCATION_RELEASE)
  endif()
  if(sdk_location)
    get_filename_component(sdk_libdir "${sdk_location}" DIRECTORY)
  endif()
endif()

foreach(example IN LISTS examples)
  add_executable(${example} ${example}.cpp)
  target_link_libraries(${example} PRIVATE examples_common)
  if(sdk_libdir)
    set_target_properties(${example} PROPERTIES BUILD_RPATH "${sdk_libdir}")
  endif()
endforeach()

# 仿真专用示例按实际模型生成，产物保持在 examples/simulation/ 下。它们需要 SDK 构建树的私有头， 只在被 SDK 工程引入时构建。
if(NOT examples_standalone AND BUILD_SIM)
  set(sim_demos single_arm_sim)
  if(dual_scene)
    list(APPEND sim_demos dual_arm_sim)
  endif()
  foreach(demo IN LISTS sim_demos)
    add_executable(${demo} simulation/${demo}.cpp simulation/sim_feedback.cpp)
    target_link_libraries(${demo} PRIVATE examples_common)
    set_target_properties(
      ${demo} PROPERTIES RUNTIME_OUTPUT_DIRECTORY
                         "${CMAKE_CURRENT_BINARY_DIR}/simulation")
  endforeach()
  if(dual_scene)
    # 双臂示例查询窗口关闭状态，只有该程序需要仿真实现的私有头。
    target_include_directories(
      dual_arm_sim
      PRIVATE "${PROJECT_SOURCE_DIR}/src" "${SPAN_SIM_SOURCE_DIR}/include"
              "${MUJOCO_INCLUDE_DIR}")
  endif()
endif()
