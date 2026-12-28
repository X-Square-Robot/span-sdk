# 显式指定的源码目录优先，其次使用环境变量，默认查找同级 span-mujoco 仓库。
set(SPAN_SIM_SOURCE_DIR
    "$ENV{SPAN_SIM_SOURCE_DIR}"
    CACHE PATH "span-mujoco 源码目录")
if(NOT SPAN_SIM_SOURCE_DIR)
  set(sdk_root "${PROJECT_SOURCE_DIR}")
  if(PROJECT_SOURCE_DIR MATCHES "/public$")
    cmake_path(GET sdk_root PARENT_PATH sdk_root)
  endif()
  set(SPAN_SIM_SOURCE_DIR "${sdk_root}/../span-mujoco")
endif()
cmake_path(ABSOLUTE_PATH SPAN_SIM_SOURCE_DIR NORMALIZE)
# 同时接受内部仓库根目录和只包含公开工程的源码包。
if(EXISTS "${SPAN_SIM_SOURCE_DIR}/public/CMakeLists.txt")
  set(SPAN_SIM_SOURCE_DIR "${SPAN_SIM_SOURCE_DIR}/public")
endif()
if(NOT EXISTS "${SPAN_SIM_SOURCE_DIR}/CMakeLists.txt")
  message(
    FATAL_ERROR
      "SPAN_SIM_SOURCE_DIR is not a span-mujoco source tree: ${SPAN_SIM_SOURCE_DIR}"
  )
endif()
set(sim_models "${SPAN_SIM_SOURCE_DIR}/models")
set(single_scene "${sim_models}/scenes/span_v2.xml")
if(NOT EXISTS "${single_scene}")
  message(FATAL_ERROR "BUILD_SIM requires the SpanV2 scene: ${single_scene}")
endif()

# 仿真源码的静态库要链入 SDK 动态库；局部设置 PIC 并关闭上游 GTest，不影响 SDK 的 CTest。 仿真源码、MuJoCo 或 viewer
# 的编译依赖缺失时，配置会报告相应错误。
function(add_sim_backend)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  set(BUILD_TESTING OFF)
  add_subdirectory("${SPAN_SIM_SOURCE_DIR}"
                   "${PROJECT_BINARY_DIR}/span_mujoco" EXCLUDE_FROM_ALL)
endfunction()
add_sim_backend()
set(sim_viewer_target span_mujoco_viewer_process)
if(NOT TARGET ${sim_viewer_target})
  message(
    FATAL_ERROR "BUILD_SIM requires span-mujoco with the native viewer process")
endif()
get_target_property(has_viewer_status sim_robot SPAN_SIM_VIEWER_EXIT_STATUS)
if(NOT has_viewer_status)
  message(
    FATAL_ERROR "Update span-mujoco: this SDK needs viewer exit status support."
  )
endif()
target_link_libraries(span_sdk PRIVATE sim_robot ${CMAKE_DL_LIBS})

# 构建目录可直接运行。资源放在库旁，模型或窗口单独更新时也要同步，无需重新链接 SDK。
set(build_assets "$<TARGET_FILE_DIR:span_sdk>/span_sim")
add_custom_target(
  span_sim_assets
  COMMAND "${CMAKE_COMMAND}" -E copy_directory "${sim_models}"
          "${build_assets}/models"
  COMMAND "${CMAKE_COMMAND}" -E copy_if_different
          "$<TARGET_FILE:${sim_viewer_target}>" "${build_assets}/"
  VERBATIM)
add_dependencies(span_sdk span_sim_assets)

# 日志宏使用 __FILE__，仅保留相对源码路径。
include(CheckCXXCompilerFlag)
check_cxx_compiler_flag("-fmacro-prefix-map=src=." SPAN_HAS_MACRO_PREFIX_MAP)
if(SPAN_HAS_MACRO_PREFIX_MAP)
  target_compile_options(span_sdk
                         PRIVATE "-fmacro-prefix-map=${PROJECT_SOURCE_DIR}=.")
endif()

# 单臂是基本能力；双臂需要模型文件，相机需要同时具备离屏标定和 JPEG 编码。
get_target_property(dual_scene sim_robot SPAN_SIM_DUAL_SCENE)
if(EXISTS "${dual_scene}")
  cmake_path(GET dual_scene FILENAME dual_scene_name)
  target_compile_definitions(span_sdk
                             PRIVATE SPAN_DUAL_MODEL="${dual_scene_name}")
else()
  set(dual_scene "")
  message(STATUS "span-mujoco provides single-arm simulation only")
endif()
get_target_property(sim_has_camera_api sim_robot SPAN_SIM_CALIBRATED_CAMERA)
find_package(JPEG QUIET)
if(JPEG_FOUND AND sim_has_camera_api)
  target_link_libraries(span_sdk PRIVATE JPEG::JPEG)
  target_compile_definitions(span_sdk PRIVATE SPAN_HAS_SIM_CAMERA)
endif()

# 安装资源随前缀迁移。接受前缀内的绝对 lib、libexec，并转为 --prefix 和 DESTDIR 可用的相对目录。
foreach(dir LIBDIR LIBEXECDIR)
  file(RELATIVE_PATH relative "${CMAKE_INSTALL_PREFIX}"
       "${CMAKE_INSTALL_FULL_${dir}}")
  if(relative MATCHES "^[.][.](/|$)" OR IS_ABSOLUTE "${relative}")
    message(
      FATAL_ERROR
        "Simulation install directory outside prefix: ${CMAKE_INSTALL_FULL_${dir}}"
    )
  elseif(relative STREQUAL "")
    set(relative ".")
  endif()
  set(CMAKE_INSTALL_${dir} "${relative}")
endforeach()
set(viewer_dir "${CMAKE_INSTALL_FULL_LIBEXECDIR}/span_sdk")
file(RELATIVE_PATH sdk_to_models "${CMAKE_INSTALL_FULL_LIBDIR}"
     "${CMAKE_INSTALL_PREFIX}/share/sim/models/scenes")
file(RELATIVE_PATH sdk_to_viewer "${CMAKE_INSTALL_FULL_LIBDIR}" "${viewer_dir}")
file(RELATIVE_PATH viewer_to_lib "${viewer_dir}" "${CMAKE_INSTALL_FULL_LIBDIR}")
cmake_path(GET single_scene FILENAME single_scene_name)
target_compile_definitions(
  span_sdk
  PRIVATE
    SPAN_WITH_MUJOCO
    SPAN_INSTALLED_MODELS="${sdk_to_models}"
    SPAN_INSTALLED_VIEWER_DIR="${sdk_to_viewer}"
    SPAN_SIM_MODEL="${single_scene_name}"
    SPAN_SIM_VIEWER="$<TARGET_FILE_NAME:${sim_viewer_target}>")
set_property(
  TARGET ${sim_viewer_target}
  APPEND
  PROPERTY INSTALL_RPATH "${loader_dir}/${viewer_to_lib}")

# Linux 安装包同时交付运行库的真实文件及 SONAME 链接。GLFW 的导入目标通常只在仿真子目录可见， 在本目录加载同一份包后，由 CMake
# 按所选配置解析库目录；安装时再枚举对应的 .so 文件。
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  if(MUJOCO_LIBRARY)
    cmake_path(GET MUJOCO_LIBRARY PARENT_PATH mujoco_libdir)
    list(APPEND _sim_runtime_libraries "${mujoco_libdir}/libmujoco.so*")
  endif()
  if(glfw3_DIR AND NOT TARGET glfw)
    find_package(glfw3 CONFIG REQUIRED)
  endif()
  if(TARGET glfw)
    list(APPEND _sim_runtime_libraries "$<TARGET_FILE_DIR:glfw>/libglfw.so*")
  endif()
elseif(APPLE)
  # 解析 libmujoco.dylib 链接，只复制本次选中的实体库，保留其签名。
  file(REAL_PATH "${MUJOCO_LIBRARY}" _sim_mujoco_dylib)
  cmake_path(GET _sim_mujoco_dylib FILENAME _mujoco_name)
  find_program(SPAN_OTOOL otool REQUIRED)
  execute_process(COMMAND "${SPAN_OTOOL}" -D "${_sim_mujoco_dylib}"
                  OUTPUT_VARIABLE _mujoco_id COMMAND_ERROR_IS_FATAL ANY)
  # SDK 和窗口分别通过 @loader_path 和相对路径寻找安装目录中的同一份库。
  string(FIND "\n${_mujoco_id}\n" "\n@rpath/${_mujoco_name}\n" _id_index)
  if(_id_index EQUAL -1 OR NOT _mujoco_name MATCHES "^libmujoco([.][0-9]+)*[.]dylib$")
    message(
      FATAL_ERROR "Expected @rpath/${_mujoco_name} in ${_sim_mujoco_dylib}. "
                  "Build MuJoCo with -DMUJOCO_BUILD_MACOS_FRAMEWORKS=OFF.")
  endif()
endif()
