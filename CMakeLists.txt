# 开源 SDK 工程：构建 C++17 共享库 span_sdk，依赖来自已安装的 CMake 包。
cmake_minimum_required(VERSION 3.21)
project(span_sdk VERSION 0.1.0)

# 构建树使用源码中的 SDK 默认配置；安装包改用导出配置里的安装位置。
set(span_sdk_DEFAULT_CONFIG "${PROJECT_SOURCE_DIR}/sdk_config.yaml")

# Homebrew 的 Boost 只有 release 运行时，须在 find_package 前关闭 debug 匹配。
if(APPLE)
  set(Boost_USE_DEBUG_RUNTIME
      OFF
      CACHE BOOL "按 release 运行时匹配 Boost")
endif()

find_package(armcontrol REQUIRED)
find_package(logger REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
find_package(Threads REQUIRED)

include(GNUInstallDirs)
set(CMAKE_INSTALL_DEFAULT_COMPONENT_NAME sdk)
option(BUILD_SIM "构建 MuJoCo 仿真后端" OFF)
option(SPAN_SDK_BUILD_EXAMPLES "构建 SDK 示例" ON)
option(SPAN_SDK_BUILD_TESTS "构建并注册 SDK 测试" ON)

if(APPLE)
  # 相机和可选 viewer 使用 Objective-C++17。
  enable_language(OBJCXX)
  set(CMAKE_OBJCXX_STANDARD 17)
  set(CMAKE_OBJCXX_STANDARD_REQUIRED ON)
endif()

add_library(
  span_sdk SHARED
  src/arm_controller.cpp
  src/arm_controller_impl.cpp
  src/arm_controller_impl.h
  src/arm_io.cpp
  src/config.cpp
  src/dual_simulation.cpp
  src/camera_dispatch.cpp
  src/camera_sim.cpp
  src/jpeg_writer.cpp
  src/result.cpp
  src/sdk_log.cpp)
# 与安装导出的目标同名，示例在构建树内和对接已安装 SDK 时都链接 span_sdk::span_sdk。
add_library(span_sdk::span_sdk ALIAS span_sdk)

target_compile_features(span_sdk PUBLIC cxx_std_17)
target_compile_options(span_sdk PRIVATE -Wall -Wextra)
target_include_directories(
  span_sdk
  PUBLIC "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
         "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
  PRIVATE src)
# SDK 头文件暴露运控类型；motion 公开传递 motor、common 及其头文件。
target_link_libraries(
  span_sdk
  PUBLIC armcontrol::motion
  PRIVATE x2robot::logger Threads::Threads yaml-cpp::yaml-cpp)

if(APPLE)
  set(loader_dir "@loader_path")
  target_sources(span_sdk PRIVATE src/camera_macos.mm)
  set_target_properties(span_sdk PROPERTIES OBJCXX_VISIBILITY_PRESET hidden)
  target_compile_options(span_sdk
                         PRIVATE "$<$<COMPILE_LANGUAGE:OBJCXX>:-fobjc-arc>")
  target_link_libraries(
    span_sdk
    PRIVATE "-framework AVFoundation" "-framework CoreGraphics"
            "-framework CoreMedia" "-framework CoreVideo"
            "-framework Foundation" "-framework ImageIO")
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  set(loader_dir "$ORIGIN")
  target_sources(span_sdk PRIVATE src/camera_linux.cpp)
  # 隐藏静态 logger 符号。
  target_link_options(span_sdk PRIVATE "LINKER:--exclude-libs,ALL")
else()
  message(
    FATAL_ERROR "span_sdk: unsupported camera platform ${CMAKE_SYSTEM_NAME}")
endif()
# 安装后按库自身位置加载；构建树使用导入库的实际位置。
set_target_properties(
  span_sdk
  PROPERTIES CXX_VISIBILITY_PRESET hidden
             VISIBILITY_INLINES_HIDDEN ON
             INSTALL_RPATH "${loader_dir}")
if(BUILD_SIM)
  include(cmake/sdk_simulation.cmake)
endif()
include(cmake/sdk_install.cmake)

# 这里的警告设置只传给 SDK 自己的示例和测试。
add_compile_options(-Wall -Wextra)
if(SPAN_SDK_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()
if(SPAN_SDK_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
