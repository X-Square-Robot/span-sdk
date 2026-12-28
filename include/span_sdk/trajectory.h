#pragma once

/**
 * @file trajectory.h
 * @brief 机械臂轨迹插值策略。
 *
 * 策略类型只用于选择具体接口重载，不构成继承体系，也不参与运行时分派。
 */

#include <string>
#include <utility>
#include <vector>

namespace xr::trajectory {

/**
 * @brief 时间约束插值策略。
 */
class TimeLimitedStrategy
{
   public:
    /**
     * @brief 构造时间约束策略。
     * @param duration_s 期望移动时间，单位秒，必须大于 0。
     */
    explicit TimeLimitedStrategy(double duration_s) : duration_s_(duration_s) {}

    // 返回期望移动时间，单位秒。
    double DurationS() const noexcept { return duration_s_; }

   private:
    double duration_s_;
};

/**
 * @brief 自碰撞避障轨迹规划策略。
 *
 * `DurationS() == 0.0` 时，规划器按 `Config::joint_collision_params` 中的
 * `default_max_vel` 和 `default_max_acc` 自动进行时间参数化。
 * `DurationS() > 0.0` 时，规划器直接按指定总时长生成轨迹（多点位 `MoveJoint()`
 * 按点数均分），优先满足指定时长，不再施加上述速度/加速度运动学限制。
 */
class CollisionAvoidanceStrategy
{
   public:
    /**
     * @brief 构造自碰撞避障策略。
     * @param duration_s 轨迹总时长（秒）。`0.0` 表示按 `Config::joint_collision_params`
     *                   中的 `default_max_vel` 和 `default_max_acc` 自动时间参数化；
     *                   大于 `0.0` 表示直接按指定总时长生成轨迹，优先满足该时长，
     *                   不再施加上述速度/加速度运动学限制；多点位 `MoveJoint()` 会按点数均分。
     */
    explicit CollisionAvoidanceStrategy(double duration_s = 0.0) : duration_s_(duration_s) {}

    /**
     * @brief 返回避障轨迹的期望总时长。
     * @return 总时长（秒）；`0.0` 表示按默认速度和加速度自动时间参数化，正数表示指定总时长。
     */
    double DurationS() const noexcept { return duration_s_; }

   private:
    double duration_s_ = 0.0;
};

/**
 * @brief 关节运动学限值。
 */
struct JointKinematicLimits
{
    // 受控关节名
    std::vector<std::string> joint_names;
    // 各关节最大速度，顺序与 joint_names 一致
    std::vector<double> max_vel;
    // 各关节最大加速度，顺序与 joint_names 一致
    std::vector<double> max_acc;
    // 各关节最大加加速度，顺序与 joint_names 一致
    std::vector<double> max_jerk;
};

/**
 * @brief 运动学约束插值策略。
 */
class KinematicLimitedStrategy
{
   public:
    /**
     * @brief 构造运动学约束策略。
     * @param limits 关节运动学限值。
     */
    explicit KinematicLimitedStrategy(JointKinematicLimits limits)
        : limits_(std::move(limits))
    {
    }

    // 返回关节运动学限值。
    const JointKinematicLimits& Limits() const noexcept { return limits_; }

   private:
    JointKinematicLimits limits_;
};

}  // namespace xr::trajectory
