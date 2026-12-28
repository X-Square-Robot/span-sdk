# 注册纯软件测试和可按环境启用的设备流程测试，保留原有 CTest 名称。
foreach(
  test IN
  ITEMS spsc_queue
        config_api
        gripper_api
        cartesian_api
        gripper_flow
        camera_api
        camera_flow)
  set(target span_sdk_${test}_test)
  add_executable(${target} ${test}_test.cpp)
  add_test(NAME ${target} COMMAND ${target})
  if(test STREQUAL "spsc_queue")
    # 队列仅依赖内部头文件和线程库，独立于硬件和运控库运行。
    target_compile_features(${target} PRIVATE cxx_std_17)
    target_include_directories(${target} PRIVATE "${PROJECT_SOURCE_DIR}/src")
    target_link_libraries(${target} PRIVATE Threads::Threads)
  else()
    target_link_libraries(${target} PRIVATE span_sdk)
  endif()
endforeach()

# 保存接口为 SDK 私有符号，测试直接编译对应实现，使用合成帧验证写入，无需相机。
target_sources(span_sdk_camera_api_test
               PRIVATE "${PROJECT_SOURCE_DIR}/src/jpeg_writer.cpp")
target_include_directories(span_sdk_camera_api_test
                           PRIVATE "${PROJECT_SOURCE_DIR}/src")
target_link_libraries(span_sdk_camera_api_test PRIVATE x2robot::logger)

set(arm_urdf "${armcontrol_RESOURCE_DIR}/arm/SpanV2/SpanV2.urdf")

# 相机启动预热和周期取帧稳定性基准程序，需要真实相机，手动运行，不注册为 CTest。
add_executable(bench_camera bench_camera.cpp)
target_link_libraries(bench_camera PRIVATE span_sdk)

# 多相机并发开流与周期拍照稳定性基准程序（1~3 路自由组合），手动运行，不注册为 CTest。
add_executable(bench_multi_camera bench_multi_camera.cpp)
target_link_libraries(bench_multi_camera PRIVATE span_sdk)

target_compile_definitions(span_sdk_cartesian_api_test
                           PRIVATE SPAN_SDK_TEST_ARM_URDF="${arm_urdf}")
target_compile_definitions(span_sdk_camera_api_test
                           PRIVATE SPAN_SDK_DEFAULT_CONFIG="${span_sdk_DEFAULT_CONFIG}")
target_compile_definitions(
  span_sdk_config_api_test
  PRIVATE SPAN_SDK_TEST_RESOURCE_DIR="${armcontrol_RESOURCE_DIR}"
          SPAN_SDK_ARMCONTROL_RESOURCE_DIR="${armcontrol_RESOURCE_DIR}"
          SPAN_SDK_DEFAULT_CONFIG="${span_sdk_DEFAULT_CONFIG}")
target_sources(span_sdk_config_api_test
               PRIVATE "${PROJECT_SOURCE_DIR}/examples/common.cpp")
target_include_directories(span_sdk_config_api_test
                           PRIVATE "${PROJECT_SOURCE_DIR}/examples")
target_compile_definitions(
  span_sdk_gripper_api_test
  PRIVATE SPAN_SDK_TEST_RESOURCE_DIR="${armcontrol_RESOURCE_DIR}")

# 纯软件异步控制测试：直接编译控制器源码并链接桩 ArmIo，验证控制线程异步返回值。
add_executable(
  span_sdk_control_async_test
  control_async_test.cpp
  "${PROJECT_SOURCE_DIR}/src/arm_controller.cpp"
  "${PROJECT_SOURCE_DIR}/src/arm_controller_impl.cpp"
  "${PROJECT_SOURCE_DIR}/src/config.cpp"
  "${PROJECT_SOURCE_DIR}/src/result.cpp"
  "${PROJECT_SOURCE_DIR}/src/sdk_log.cpp")
target_compile_features(span_sdk_control_async_test PRIVATE cxx_std_17)
target_include_directories(span_sdk_control_async_test
                           PRIVATE "${PROJECT_SOURCE_DIR}/include"
                                   "${PROJECT_SOURCE_DIR}/src")
target_link_libraries(span_sdk_control_async_test
                      PRIVATE armcontrol::motion x2robot::logger Threads::Threads
                              yaml-cpp::yaml-cpp)
target_compile_definitions(
  span_sdk_control_async_test
  PRIVATE SPAN_SDK_TEST_RESOURCE_DIR="${armcontrol_RESOURCE_DIR}")
add_test(NAME span_sdk_control_async_test COMMAND span_sdk_control_async_test)

# 缺少明确指定的设备时，流程测试向 CTest 返回跳过码。
set_tests_properties(span_sdk_gripper_flow_test span_sdk_camera_flow_test
                     PROPERTIES SKIP_RETURN_CODE 77)

if(BUILD_SIM)
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND _sim_runtime_libraries)
    # 传入当前配置，脚本用 --config 安装，避免多配置生成器落到 Debug。
    add_test(
      NAME sim_install
      COMMAND
        bash "${PROJECT_SOURCE_DIR}/scripts/test_sim_install.sh"
        "${CMAKE_COMMAND}" "${CMAKE_BINARY_DIR}" "${CMAKE_INSTALL_LIBDIR}"
        "${CMAKE_INSTALL_LIBEXECDIR}" "$<CONFIG>" "${single_scene}" "${dual_scene}"
        "$<TARGET_FILE:${sim_viewer_target}>")
  endif()
  # 仿真目标按模型和取帧能力选择，传入依赖安装树中的真实 URDF。
  set(sim_tests sim_backend)
  if(dual_scene)
    list(APPEND sim_tests dual_sim_backend)
  endif()
  foreach(test IN LISTS sim_tests)
    set(target ${test}_test)
    add_executable(${target} ${test}_test.cpp)
    target_link_libraries(${target} PRIVATE span_sdk)
    target_compile_definitions(
      ${target} PRIVATE SPAN_SIM_MODELS_DIR="${SPAN_SIM_SOURCE_DIR}/models")
    if(JPEG_FOUND AND sim_has_camera_api)
      target_compile_definitions(${target} PRIVATE SPAN_HAS_SIM_CAMERA)
    endif()
    add_test(
      NAME ${test}
      COMMAND ${target} "${arm_urdf}"
              "${armcontrol_RESOURCE_DIR}/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.urdf")
    set_tests_properties(${test} PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 30)
  endforeach()
endif()
