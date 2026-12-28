# 声明 SDK 组件的安装内容。预检脚本分别从配置和目标取得目录与文件名，安装时才读取真实前缀。
set(prepare_install "${CMAKE_CURRENT_BINARY_DIR}/prepare_sdk_install")
configure_file("${CMAKE_CURRENT_LIST_DIR}/prepare_sdk_install.cmake.in"
               "${prepare_install}.cmake" @ONLY)
file(
  GENERATE
  OUTPUT "${prepare_install}-$<CONFIG>.cmake"
  INPUT "${prepare_install}.cmake")
install(SCRIPT "${prepare_install}-$<CONFIG>.cmake")
install(
  TARGETS span_sdk
  EXPORT span_sdkTargets
  LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}")

# 导出 CMake 包，使用方用 find_package(span_sdk CONFIG) 直接拿到目标， 不必再手写 imported
# target。位置与 arm_control 一致，均为 lib/cmake/<包名>。
include(CMakePackageConfigHelpers)
set(span_sdk_cmake_dir "${CMAKE_INSTALL_LIBDIR}/cmake/span_sdk")
configure_package_config_file(
  "${PROJECT_SOURCE_DIR}/cmake/span_sdkConfig.cmake.in"
  "${CMAKE_CURRENT_BINARY_DIR}/span_sdkConfig.cmake"
  INSTALL_DESTINATION "${span_sdk_cmake_dir}")
# 同一主版本内保持接口兼容。
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/span_sdkConfigVersion.cmake"
  VERSION "${PROJECT_VERSION}"
  COMPATIBILITY SameMajorVersion)
install(
  EXPORT span_sdkTargets
  NAMESPACE span_sdk::
  DESTINATION "${span_sdk_cmake_dir}")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/span_sdkConfig.cmake"
              "${CMAKE_CURRENT_BINARY_DIR}/span_sdkConfigVersion.cmake"
        DESTINATION "${span_sdk_cmake_dir}")

# 从这里截取 CMake 原生清单中属于仿真的条目；关闭仿真时也要清理同前缀旧版登记的资源。
install(CODE [[set(_before_sim "${CMAKE_INSTALL_MANIFEST_FILES}")]])
if(BUILD_SIM)
  install(TARGETS ${sim_viewer_target}
          RUNTIME DESTINATION "${CMAKE_INSTALL_LIBEXECDIR}/span_sdk")
  # 按预检确认的清单逐个安装，保留模型引用的相对目录。
  install(
    CODE [[
    foreach(_model IN LISTS _sim_model_files)
      get_filename_component(_dir "${_model}" DIRECTORY)
      file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/sim/models/${_dir}"
           TYPE FILE FILES "${_sim_model_source}/${_model}")
    endforeach()
  ]])
endif()
install(SCRIPT "${CMAKE_CURRENT_LIST_DIR}/update_sim_install.cmake")

# 默认交付公开头文件和可从安装树直接构建的消费自检。
# 文档在仓库根 docs/，只给研发看。public/ 里先不要放 docs，这里也不安装。
install(DIRECTORY include/ DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(FILES "${span_sdk_DEFAULT_CONFIG}" DESTINATION share/span_sdk)
install(FILES README.md DESTINATION .)
install(
  DIRECTORY tests/package_consumer/
  DESTINATION share/span_sdk/test
  FILES_MATCHING
  PATTERN "CMakeLists.txt"
  PATTERN "main.cpp"
  PATTERN "README.md")
