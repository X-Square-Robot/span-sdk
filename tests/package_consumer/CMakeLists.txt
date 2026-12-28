# 随 SDK 安装到 share/span_sdk/test；从独立的构建目录编译并运行无硬件自检。 SDK 和 arm_control 都导出 CMake
# 包，配置时用 CMAKE_PREFIX_PATH 指向前缀即可。
cmake_minimum_required(VERSION 3.21...3.27)
project(span_sdk_test LANGUAGES CXX)

# 显式 SDK 前缀优先，其次从本工程位置向上三层取安装树根，再查环境变量。
set(sdk_root "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
if(NOT SPAN_SDK_PACKAGE_DIR AND EXISTS "${sdk_root}/lib")
  set(SPAN_SDK_PACKAGE_DIR "${sdk_root}")
elseif(NOT SPAN_SDK_PACKAGE_DIR)
  set(SPAN_SDK_PACKAGE_DIR "$ENV{SPAN_SDK_ROOT}")
endif()
if(SPAN_SDK_PACKAGE_DIR)
  set(sdk_search PATHS "${SPAN_SDK_PACKAGE_DIR}" NO_DEFAULT_PATH)
  # 完整产品把依赖层装在同一前缀，find_dependency 也从这里解析。
  list(APPEND CMAKE_PREFIX_PATH "${SPAN_SDK_PACKAGE_DIR}")
endif()

# SDK 包通过 find_dependency 一并引入 armcontrol，这里只需找到 SDK。
if(APPLE)
  set(Boost_USE_DEBUG_RUNTIME
      OFF
      CACHE BOOL "按 release 运行时匹配 Boost，Homebrew 不提供 debug 版")
endif()
find_package(span_sdk CONFIG REQUIRED ${sdk_search})

add_executable(span_sdk_test main.cpp)
target_link_libraries(span_sdk_test PRIVATE span_sdk::span_sdk)
target_compile_options(span_sdk_test PRIVATE -Wall -Wextra)
target_compile_definitions(
  span_sdk_test
  PRIVATE "ARMCONTROL_RESOURCE_DIR=\"${armcontrol_RESOURCE_DIR}\""
          "SPAN_SDK_DEFAULT_CONFIG=\"${span_sdk_DEFAULT_CONFIG}\"")
if(NOT CMAKE_GENERATOR MATCHES "Ninja") # Ninja 把 test 目标保留给 CTest。
  set_target_properties(span_sdk_test PROPERTIES OUTPUT_NAME test)
endif()

# 清单记录本次 SDK 安装的仿真文件；= 标记安装前已有的运行库，仍须随包交付。 span_sdk_DIR 指向
# <prefix>/lib/cmake/span_sdk，上溯三级即安装前缀。
cmake_path(GET span_sdk_DIR PARENT_PATH sdk_lib_dir)
cmake_path(GET sdk_lib_dir PARENT_PATH sdk_libdir_root)
cmake_path(GET sdk_libdir_root PARENT_PATH sdk_root)
set(manifest "${sdk_root}/share/span_sdk-sim-files.txt")
if(EXISTS "${manifest}")
  file(STRINGS "${manifest}" files)
  list(TRANSFORM files REPLACE "^=" "")
  foreach(file IN LISTS files)
    if(NOT EXISTS "${sdk_root}/${file}")
      message(FATAL_ERROR "SDK simulation artifact missing: ${file}")
    endif()
  endforeach()
endif()

# SDK 的间接依赖可位于另一前缀，CTest 用真实导入目标为系统加载器选库。
if(APPLE)
  set(loader DYLD_LIBRARY_PATH)
else()
  set(loader LD_LIBRARY_PATH)
endif()
string(
  JOIN
  ":"
  test_path
  "$<TARGET_FILE_DIR:span_sdk::span_sdk>"
  "$<TARGET_FILE_DIR:armcontrol::motion>"
  "$<TARGET_FILE_DIR:armcontrol::motor>"
  "$<TARGET_FILE_DIR:armcontrol::common>"
  $ENV{${loader}})
enable_testing()
add_test(NAME test COMMAND span_sdk_test)
set_tests_properties(test PROPERTIES ENVIRONMENT "${loader}=${test_path}")
