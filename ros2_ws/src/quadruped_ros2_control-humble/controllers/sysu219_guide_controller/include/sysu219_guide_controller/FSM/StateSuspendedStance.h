#pragma once

#include <array>
#include <atomic>
#include <mutex>
#include <optional>
#include <vector>

#include <controller_common/FSM/FSMState.h>
#include <std_msgs/msg/int8.hpp>
#include "sysu219_guide_controller/common/mathTypes.h"

struct CtrlComponent;

class StateSuspendedStance final : public FSMState {
public:
    StateSuspendedStance(CtrlInterfaces& io, CtrlComponent& component,
                         const std::vector<std::string>& joint_names);
    bool prepareEntry(const std::array<double, 12>& stand);
    void acceptZeroKey(bool enabled);
    bool consumeZeroKey();
    void enter() override;
    void run(const rclcpp::Time& time, const rclcpp::Duration& period) override;
    void exit() override;
    FSMStateName checkChange() override;

private:
    enum class Stage { Align, Lift, Hold, Lower, Restore, Done, Fault };
    enum class ZeroKey { Blocked, Idle, Pressed };
    struct Snapshot {
        int64_t ros_ns;
        Stage stage;
        int pair;
        double shift, lift, height, yaw;
        Vec12 q, dq, effort, command, fixed_stand, kp, kd;
        Eigen::Matrix<double, 10, 1> imu;
        Vec34 nominal_foot_heading, target_foot_body, measured_foot_body;
    };

    Vec34 feetInBody(const Vec12& q) const;
    bool solve(const Vec34& feet, Vec12& q) const;
    bool feedbackValid(double max_joint_speed) const;
    bool commandSafe(const Vec12& q, double dt) const;
    bool measuredPairDown() const;
    void startStage(Stage stage);
    void capture(const rclcpp::Time& time);
    void saveSnapshot();

    CtrlComponent& component_;
    const std::vector<std::string> joint_names_;
    Eigen::Matrix3d body_to_heading_ = Eigen::Matrix3d::Identity();
    Vec12 stand_, command_, start_command_, kp_, kd_;
    Vec34 nominal_, start_feet_;
    Stage stage_ = Stage::Done;
    int pair_ = 0, requested_pair_ = 0;
    double elapsed_ = 0, height_ = 0, yaw_ = 0, lift_ = 0, start_lift_ = 0;
    double shift_ = 0, requested_shift_ = 0, start_shift_ = 0, shift_elapsed_ = 0;
    bool aligned_ = false, returning_ = false;

    std::atomic<bool> active_{false}, snapshot_requested_{false};
    std::atomic<ZeroKey> zero_key_{ZeroKey::Blocked};
    std::atomic<int> shift_steps_{0};
    std::mutex snapshot_mutex_;
    std::optional<Snapshot> pending_snapshot_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr key_sub_;
    rclcpp::TimerBase::SharedPtr save_timer_;
};
