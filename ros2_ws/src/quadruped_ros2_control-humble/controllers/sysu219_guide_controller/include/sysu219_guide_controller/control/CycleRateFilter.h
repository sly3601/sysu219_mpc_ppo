#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace sysu219_guide_controller {

// Adaptive low-pass for cycle rates in world XY (m/s) and yaw (rad/s).
// The two planar components share one cutoff, so the filter treats every direction alike.
class CycleRateFilter {
public:
    void reset() { previous_ns_ = -1; }

    Eigen::Vector3d update(const Eigen::Vector3d& rate, std::int64_t time_ns) {
        const auto previous_ns = previous_ns_;
        previous_ns_ = time_ns;
        if (previous_ns < 0 || time_ns <= previous_ns) {
            previous_rate_ = filtered_rate_ = rate;
            derivative_.setZero();
            return rate;
        }

        const double dt = static_cast<double>(time_ns - previous_ns) * 1.0e-9;
        const auto alpha = [dt](double cutoff_hz) { return -std::expm1(-2.0 * kPi * cutoff_hz * dt); };
        derivative_ += alpha(0.8) * ((rate - previous_rate_) / dt - derivative_);
        previous_rate_ = rate;

        const double linear_cutoff = std::min(6.0, 0.40 + 10.0 * derivative_.head<2>().norm());
        const double yaw_cutoff = std::min(6.0, 0.40 + 0.20 * (180.0 / kPi) * std::abs(derivative_.z()));
        filtered_rate_.head<2>() += alpha(linear_cutoff) * (rate.head<2>() - filtered_rate_.head<2>());
        filtered_rate_.z() += alpha(yaw_cutoff) * (rate.z() - filtered_rate_.z());
        return filtered_rate_;
    }

private:
    static constexpr double kPi = 3.14159265358979323846;
    std::int64_t previous_ns_ = -1;
    Eigen::Vector3d previous_rate_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d derivative_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d filtered_rate_ = Eigen::Vector3d::Zero();
};

}  // namespace sysu219_guide_controller
