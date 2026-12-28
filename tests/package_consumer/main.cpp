// 安装自检使用 SDK 的公开符号和外部 arm_control 的默认模型，全程无需设备。
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

#include <armcontrol/urdf_combiner.h>
#include <span_sdk/arm_controller.h>
#include <span_sdk/config.h>

/**
 * @brief 使用运控包导出的模型目录验证组合接口，运行时可用 ARMCONTROL_ROOT 指定另一前缀。
 * @return SDK 状态文本和生成的 URDF 均有效时为 0，校验失败时为 1。
 */
int main()
{
    // SDKResult 与 ErrorInfo 是 SDK 自己导出的符号，先确认公开接口可用。
    const auto ok = xr::SDKResult<void>::Ok();
    if (!ok.is_success || ok.error.has_value()) return 1;
    if (std::strcmp(xr::ErrorInfo(xr::SDKError::QUEUE_FULL), "QUEUE_FULL") != 0) return 1;
    xr::Config config;
    if (!config.LoadSdkFromYaml(SPAN_SDK_DEFAULT_CONFIG).is_success)
    {
        std::cerr << "Could not load the SDK default config: " << SPAN_SDK_DEFAULT_CONFIG << '\n';
        return 1;
    }
    const char* root = std::getenv("ARMCONTROL_ROOT");
    const std::string resources = root != nullptr && *root != '\0'
        ? std::string(root) + "/share/armcontrol/resource/" : ARMCONTROL_RESOURCE_DIR "/";
    const arm_controller_driver::UrdfConnection connection{"gripper_connector", "arm_link6", "gripper_base_link"};
    std::string urdf_xml;
    const auto result = arm_controller_driver::combine_urdf(
        resources + "arm/SpanV2/SpanV2.urdf", resources + "gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.urdf",
        {}, connection, {}, urdf_xml);
    if (result != arm_controller_driver::Error::kOk || urdf_xml.find("<robot") == std::string::npos)
    {
        std::cerr << "Could not combine the arm_control models in " << resources << '\n';
        return 1;
    }
    return 0;
}
