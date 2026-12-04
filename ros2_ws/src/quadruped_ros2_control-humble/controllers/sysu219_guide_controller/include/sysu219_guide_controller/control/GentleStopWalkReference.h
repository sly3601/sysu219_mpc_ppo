#pragma once

#include "sysu219_guide_controller/control/LocalGaitReference.h"
#include "sysu219_guide_controller/gait/WaveGenerator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace sysu219_guide_controller {

class GentleStopWalkReference {
public:
    explicit GentleStopWalkReference(bool hold_swing_apex = true)
        : reference_(-0.01, /*direct_command=*/true, hold_swing_apex) {}

    void reset() {
        reference_.reset();
        command_.setZero();
        stop_origin_.setZero();
        stop_requested_ = true;
        stop_elapsed_ = stop_duration_ = 1;
        gait_scale_ = 0.0;
        swing_activity_.fill(0.0);
        preview_contacts_.fill(1);
    }

    // Advance once per policy tick; policy_ns is on the 20 ms episode grid.
    std::array<float, 26> step(const Eigen::Vector3d& requested, const WaveGenerator& wave,
                               std::int64_t policy_ns) {
        if (policy_ns > 0) advanceCommand(requested);

        const double gait_speed = std::hypot(command_.head<2>().norm(), 0.35 * command_.z());
        const double ratio = std::min(gait_speed / 0.10, 1.0);
        const double activity = ratio * ratio * (3.0 - 2.0 * ratio) * gait_scale_;
        const int swing_steps = static_cast<int>(std::lround(wave.get_t_swing() / kPolicyPeriod));
        const bool allow_liftoff = !stop_requested_ || stop_duration_ - stop_elapsed_ >= swing_steps;

        const auto current = wave.sampleSynchronizedTrot(policy_ns);
        const auto next = wave.sampleSynchronizedTrot(policy_ns + kPolicyPeriodNs);
        // Horizontal targets always follow the analytic phase and the effective command.
        auto result = reference_.stepSynchronized(command_, current.cycle, next.contact, next.phase,
                                                   kPolicyPeriod, wave.get_t_stance(), wave.get_t_swing());
        result[0] *= static_cast<float>(activity);
        result[1] *= static_cast<float>(activity);
        constexpr float nominal_z = static_cast<float>(LocalGaitReference::nominalZ());
        // Training advances the world gait at reset, so its latched swing state
        // uses the same one-tick lookahead as these foot targets.
        for (std::size_t leg = 0; leg < swing_activity_.size(); ++leg) {
            const bool liftoff = current.contact[leg] && !next.contact[leg] && allow_liftoff && activity > 0.0;
            const bool support = next.contact[leg] || (preview_contacts_[leg] && !liftoff);
            if (liftoff) swing_activity_[leg] = activity;
            if (support) swing_activity_[leg] = 0.0;
            preview_contacts_[leg] = support;

            const float lift_scale = static_cast<float>(std::sqrt(swing_activity_[leg]));
            const auto z = 4 + 3 * leg;
            const auto vz = 16 + 3 * leg;
            result[z] = nominal_z + lift_scale * (result[z] - nominal_z);
            result[vz] *= lift_scale;
        }
        return result;
    }

    const Eigen::Vector3d& command() const { return command_; }
    const std::array<int, 4>& previewContacts() const { return preview_contacts_; }

private:
    void advanceCommand(const Eigen::Vector3d& requested) {
        if ((requested.array() == 0.0).all()) {
            if (!stop_requested_) {
                stop_origin_ = command_;
                const Eigen::Vector3d limits(0.30, 0.25, 0.30);
                const double speed = std::min(stop_origin_.cwiseAbs().cwiseQuotient(limits).maxCoeff(), 1.0);
                stop_duration_ = static_cast<int>(std::ceil(kShortStopSteps + (kFullStopSteps - kShortStopSteps) * speed));
                stop_elapsed_ = 0;
            }
            stop_elapsed_ = std::min(stop_elapsed_ + 1, stop_duration_);
            const double fraction = static_cast<double>(stop_elapsed_) / stop_duration_;
            const double remainder = 1.0 - fraction;
            gait_scale_ = remainder * remainder * remainder * (1.0 + 3.0 * fraction + 6.0 * fraction * fraction);
            command_ = gait_scale_ * stop_origin_;
            stop_requested_ = true;
        } else {
            const double max_step = 0.45 * kPolicyPeriod;
            for (Eigen::Index axis = 0; axis < command_.size(); ++axis)
                command_[axis] += std::clamp(requested[axis] - command_[axis], -max_step, max_step);
            gait_scale_ = 1.0;
            stop_requested_ = false;
        }
    }

    static constexpr double kPolicyPeriod = 0.020;
    static constexpr std::int64_t kPolicyPeriodNs = 20'000'000;
    static constexpr int kShortStopSteps = 18, kFullStopSteps = 70;
    LocalGaitReference reference_;
    Eigen::Vector3d command_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d stop_origin_ = Eigen::Vector3d::Zero();
    bool stop_requested_ = true;
    int stop_elapsed_ = 1, stop_duration_ = 1;
    double gait_scale_ = 0.0;
    std::array<double, 4> swing_activity_{};
    std::array<int, 4> preview_contacts_{1, 1, 1, 1};
};

}  // namespace sysu219_guide_controller
