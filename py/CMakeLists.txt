# 从已安装的 SDK 与 arm_control 构建扩展；wheel 只收录 SDK 自己的头文件、库和资源。
cmake_minimum_required(VERSION 3.21...3.27)
project(span_sdk_py LANGUAGES CXX)

# 独立执行 CMake 时没有 scikit-build-core 提供的发行版本。
if(NOT DEFINED SKBUILD_PROJECT_VERSION_FULL)
  set(SKBUILD_PROJECT_VERSION_FULL "0.0.0")
endif()

# pip 和直接执行 CMake 均优先使用 -D，再读取环境。未指定时允许标准包前缀， 以及 SDK 源码根目录下的
# install/；显式前缀缺库则配置失败。
set(SPAN_SDK_ROOT
    ""
    CACHE PATH "SDK 安装前缀")
if(NOT SPAN_SDK_ROOT)
  set(SPAN_SDK_ROOT "$ENV{SPAN_SDK_ROOT}")
endif()
if(SPAN_SDK_ROOT)
  set(sdk_search PATHS "${SPAN_SDK_ROOT}" NO_DEFAULT_PATH)
else()
  set(sdk_search HINTS "${CMAKE_CURRENT_SOURCE_DIR}/../install")
endif()

# Homebrew 的 Boost 只有 release 运行时，必须在第一次 find_package 前指定，
# 否则 BoostConfig 会把 boost_python 判为「没有合适的构建变体」。
if(APPLE)
  set(Boost_USE_DEBUG_RUNTIME
      OFF
      CACHE BOOL "按 release 运行时匹配 Boost，Homebrew 不提供 debug 版")
endif()

# SDK 包通过 find_dependency 一并引入 armcontrol。
find_package(span_sdk CONFIG REQUIRED ${sdk_search})
# execute_process 在配置阶段运行。直接读取导入目标在本次配置下的实际库路径。
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  get_target_property(_sdk_library span_sdk::span_sdk LOCATION)
endif()
# span_sdk_DIR 指向 <prefix>/lib/cmake/span_sdk，上溯三级即安装前缀。
cmake_path(GET span_sdk_DIR PARENT_PATH sdk_lib_dir)
cmake_path(GET sdk_lib_dir PARENT_PATH sdk_libdir_root)
cmake_path(GET sdk_libdir_root PARENT_PATH sdk_root)
# 完整产品把依赖层装在同一前缀，find_dependency 也从这里解析。
list(APPEND CMAKE_PREFIX_PATH "${sdk_root}")

# 只打包 SDK 的头文件；默认模型由外部前缀交付，缺文件时在构建扩展前报告。
set(sdk_headers
    arm_controller.h
    camera.h
    config.h
    jpeg_frame.h
    result.h
    trajectory.h)
list(TRANSFORM sdk_headers PREPEND "${sdk_root}/include/span_sdk/")
foreach(required_path IN
        ITEMS ${sdk_headers} "${armcontrol_RESOURCE_DIR}/arm/SpanV2/SpanV2.urdf"
              "${armcontrol_RESOURCE_DIR}/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.urdf"
              "${span_sdk_DEFAULT_CONFIG}")
  if(NOT EXISTS "${required_path}")
    message(
      FATAL_ERROR
        "Required file not found: ${required_path}. Check the SDK and arm_control installations."
    )
  endif()
endforeach()

# 绑定另外使用 dladdr 定位模型根；头文件和库由 SDK 包目标传递。
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 2.12 CONFIG REQUIRED)
pybind11_add_module(_core MODULE NO_EXTRAS src/bindings.cpp)
target_link_libraries(_core PRIVATE span_sdk::span_sdk ${CMAKE_DL_LIBS})
target_compile_options(_core PRIVATE -Wall -Wextra -Wpedantic -Wconversion
                                     -Wsign-conversion)
target_compile_definitions(
  _core PRIVATE "SPAN_SDK_PY_VERSION=\"${SKBUILD_PROJECT_VERSION_FULL}\"")

# wheel 内只记录相对的 SDK 库目录。
if(APPLE)
  set(loader_dir "@loader_path")
else()
  set(loader_dir "$ORIGIN")
endif()
set_target_properties(
  _core
  PROPERTIES CXX_VISIBILITY_PRESET hidden
             VISIBILITY_INLINES_HIDDEN ON
             INTERPROCEDURAL_OPTIMIZATION OFF
             INSTALL_RPATH "${loader_dir}/lib"
             INSTALL_RPATH_USE_LINK_PATH FALSE)
install(TARGETS _core LIBRARY DESTINATION span_sdk)
install(IMPORTED_RUNTIME_ARTIFACTS span_sdk::span_sdk LIBRARY DESTINATION
        span_sdk/lib)
# wheel 自带运行期依赖：arm_control、Placo、pinocchio、coal 和 ompl 等共享库与 SDK 库同目录，
# 各库的 RUNPATH 都是 $ORIGIN / @loader_path，装完即可 import，不需要外部前缀。
# 只收带版本号的 SONAME：install 会把符号链接复制成实体文件，无版本别名会和
# 目标文件重复，白白把 wheel 撑大一倍。
cmake_path(GET armcontrol_RESOURCE_DIR PARENT_PATH _armcontrol_share)
cmake_path(GET _armcontrol_share PARENT_PATH _armcontrol_share_root)
cmake_path(GET _armcontrol_share_root PARENT_PATH _armcontrol_prefix)
install(
  DIRECTORY "${_armcontrol_prefix}/lib/"
  DESTINATION span_sdk/lib
  FILES_MATCHING
  PATTERN "libarmcontrol_common*"
  PATTERN "libarmcontrol_placo*"
  PATTERN "libmotion*"
  PATTERN "libmotor*"
  PATTERN "libjsoncpp.so.*"
  PATTERN "libjsoncpp*.[0-9]*.dylib"
  PATTERN "libyaml-cpp.so.*"
  PATTERN "libyaml-cpp*.[0-9]*.dylib"
  PATTERN "liblogger.so.*"
  PATTERN "liblogger.[0-9]*.dylib"
  PATTERN "libpinocchio*.so.*"
  PATTERN "libpinocchio*.[0-9]*.dylib"
  PATTERN "libcoal.so.*"
  PATTERN "libcoal*.[0-9]*.dylib"
  PATTERN "libompl.so.*"
  PATTERN "libompl*.[0-9]*.dylib")
# 默认模型也随 wheel 交付，运行时不依赖 ARM_CONTROL_ROOT。
install(DIRECTORY "${armcontrol_RESOURCE_DIR}/"
        DESTINATION span_sdk/share/armcontrol/resource)
# C++ 安装清单是本次构建的能力来源；不从复用前缀里猜测或收集旧文件。
set(_sim_manifest "${sdk_root}/share/span_sdk-sim-files.txt")
if(EXISTS "${_sim_manifest}")
  file(STRINGS "${_sim_manifest}" _sim_files)
endif()
if(_sim_files)
  # 保留 SDK 安装清单中的窗口程序位置，让运行路径与 C++ 编译时的相对路径一致。
  set(_viewer "${_sim_files}")
  list(FILTER _viewer INCLUDE REGEX "(^|/)span_mujoco_viewer_process$")
  list(LENGTH _viewer _viewer_count)
  if(NOT _viewer_count EQUAL 1)
    message(
      FATAL_ERROR
        "Expected one viewer executable in the simulation install manifest: ${_viewer}"
    )
  endif()
  # wheel 将符号链接展开为实体文件。只装 SDK 和窗口实际需要的 SONAME，避免同一 ELF 重复打包。
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    execute_process(
      COMMAND "${CMAKE_OBJDUMP}" -p "${_sdk_library}" "${sdk_root}/${_viewer}"
      OUTPUT_VARIABLE _dynamic_info COMMAND_ERROR_IS_FATAL ANY)
    string(REGEX MATCHALL "NEEDED[ \t]+lib(mujoco|glfw)[.]so[^ \t\n\r]*"
                 _needed "${_dynamic_info}")
    list(TRANSFORM _needed REPLACE "^NEEDED[ \t]+" "")
  elseif(APPLE)
    # 旧版仿真安装清单缺少 MuJoCo。提前报错，避免构建出只能在原开发机导入的 wheel。
    set(_mujoco_files "${_sim_files}")
    list(FILTER _mujoco_files INCLUDE REGEX "/libmujoco([.][0-9]+)*[.]dylib$")
    list(LENGTH _mujoco_files _mujoco_count)
    if(NOT _mujoco_count EQUAL 1)
      message(
        FATAL_ERROR
          "Expected one MuJoCo dylib in ${_sim_manifest}. Reinstall the simulation SDK before building the wheel."
      )
    endif()
  endif()
  foreach(_file IN LISTS _sim_files)
    string(REGEX REPLACE "^=" "" _file "${_file}")
    get_filename_component(_dir "${_file}" DIRECTORY)
    get_filename_component(_name "${_file}" NAME)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND _name MATCHES
                                              "^lib(mujoco|glfw)[.]so")
      if(_name IN_LIST _needed)
        get_filename_component(_real "${sdk_root}/${_file}" REALPATH)
        install(
          FILES "${_real}"
          DESTINATION "span_sdk/${_dir}"
          RENAME "${_name}")
        list(REMOVE_ITEM _needed "${_name}")
      endif()
    elseif(_file STREQUAL _viewer)
      install(PROGRAMS "${sdk_root}/${_file}" DESTINATION "span_sdk/${_dir}")
    else()
      install(FILES "${sdk_root}/${_file}" DESTINATION "span_sdk/${_dir}")
    endif()
  endforeach()
  if(_needed)
    message(
      FATAL_ERROR
        "SDK simulation runtime missing required libraries: ${_needed}")
  endif()
endif()
install(
  DIRECTORY src/span_sdk/
  DESTINATION span_sdk
  FILES_MATCHING
  PATTERN "*.py"
  PATTERN "*.pyi"
  PATTERN "py.typed")
install(FILES ${sdk_headers} DESTINATION span_sdk/include)
install(FILES "${span_sdk_DEFAULT_CONFIG}"
        DESTINATION span_sdk/share/span_sdk)
