#include "common.h"
#include <cstdio>
#include <cstring>
#include <ctime>

namespace example {

std::string DefaultSdkConfigPath()
{
    return SPAN_SDK_DEFAULT_CONFIG;
}

std::string DefaultCameraConfigPath()
{
    return SPAN_SDK_DEFAULT_CONFIG;
}

bool ParseArguments(int argc, char** argv, ArgumentMap& arguments)
{
    arguments.clear();
    for (int index = 1; index < argc; ++index)
    {
        const std::string option = argv[index];
        if (option.rfind("--", 0) != 0)
        {
            std::fprintf(stderr, "argument error: unexpected positional argument: %s\n", option.c_str());
            return false;
        }
        const std::string key = option.substr(2);
        if (key.empty())
        {
            std::fprintf(stderr, "argument error: empty option name\n");
            return false;
        }
        if (key == "help")
        {
            arguments[key] = "";
            continue;
        }
        if (index + 1 >= argc || std::strncmp(argv[index + 1], "--", 2) == 0)
        {
            std::fprintf(stderr, "argument error: missing value for %s\n", option.c_str());
            return false;
        }
        if (!arguments.emplace(key, argv[++index]).second)
        {
            std::fprintf(stderr, "argument error: duplicate option: %s\n", option.c_str());
            return false;
        }
    }
    return true;
}

std::string DefaultArmUrdfPath()
{
    return std::string(SPAN_SDK_ARMCONTROL_RESOURCE_DIR) + "/arm/SpanV2/SpanV2.urdf";
}

std::string DefaultArmConfigPath(arm_controller_driver::ArmType arm_type)
{
    if (arm_type == arm_controller_driver::ArmType::kSpanV2)
        return std::string(SPAN_SDK_ARMCONTROL_RESOURCE_DIR) + "/arm/SpanV2/params.yaml";
    if (arm_type == arm_controller_driver::ArmType::kJqlHyV2)
        return std::string(SPAN_SDK_ARMCONTROL_RESOURCE_DIR) + "/arm/JqlHyV2/params.yaml";
    return {};
}

std::string DefaultGripperUrdfPath()
{
    return std::string(SPAN_SDK_ARMCONTROL_RESOURCE_DIR) + "/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.urdf";
}

std::string DefaultGripperConfigPath(arm_controller_driver::GripperType gripper_type)
{
    if (gripper_type == arm_controller_driver::GripperType::kArtiXonGGripperV1)
        return std::string(SPAN_SDK_ARMCONTROL_RESOURCE_DIR) + "/gripper/ArtiXonGGripperV1/params.yaml";
    return {};
}

void PrintState(const std::vector<arm_controller_driver::JointState>& state)
{
    const auto now = std::chrono::system_clock::now();
    const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
    const std::time_t time = std::chrono::system_clock::to_time_t(now);
    std::tm local_time{};
    localtime_r(&time, &local_time);
    char timestamp[32]{};
    std::strftime(timestamp, sizeof(timestamp), "%Y-%m-%d %H:%M:%S", &local_time);

    std::printf("state [%s.%03lld]:", timestamp, static_cast<long long>(milliseconds.count()));
    for (const auto& joint : state)
    {
        std::printf(" %s=%.3f", joint.joint_name.c_str(), joint.position);
    }
    std::printf("\n");
    std::fflush(stdout);
}

void LoopFor(std::chrono::milliseconds duration, const std::function<void()>& callback)
{
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline)
    {
        callback();
    }
}

}  // namespace example
