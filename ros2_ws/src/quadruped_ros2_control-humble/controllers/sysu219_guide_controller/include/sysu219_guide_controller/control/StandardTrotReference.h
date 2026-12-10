#pragma once

#include "sysu219_guide_controller/control/LocalGaitReference.h"
#include "sysu219_guide_controller/gait/WaveGenerator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace sysu219_guide_controller {

class StandardTrotReference {
public:
    void reset() {
        reference_.reset();
        direct_reference_.reset();
        preview_contacts_.fill(1);
        corrective_swing_.fill(false);
        was_moving_ = false;
        recovery_steps_left_ = 0;
        recovery_deadline_ns_ = 0;
        last_motion_.setZero();
        recovery_command_.setZero();
        posture_offset_m_ = 0.0;
        policy_command_.setZero();
        phase_safe_walk_ = false;
        prepare_samples_ = 0;
        settle_samples_ = kSettleSamples;
        settle_anchor_ = reference_.standingReference();
    }

    // Advance the reference at the same 50 Hz as actor inference.
    std::array<float, 26> step(const Eigen::Vector3d& requested_command, const WaveGenerator& wave,
                               std::int64_t policy_ns,
                               double heading_com_x = std::numeric_limits<double>::quiet_NaN(),
                               bool settle_ready = false, double joint_error_rad = 0.0,
                               bool experience_trot = false) {
        const auto current = wave.sampleSynchronizedTrot(policy_ns);
        const auto next = wave.sampleSynchronizedTrot(policy_ns + kPolicyPeriodNs);
        if (experience_trot) advanceMotionCommand(requested_command);
        const auto& command = experience_trot ? policy_command_ : requested_command;
        const bool moving = (command.array() != 0.0).any();
        if (experience_trot) {
            if (!requested_command.isZero(0.0)) last_motion_ = requested_command;
            if (moving || policy_ns > recovery_deadline_ns_) recovery_steps_left_ = 0;
            if (!moving && was_moving_) {
                recovery_steps_left_ = 2;
                recovery_deadline_ns_ = policy_ns + 1'500'000'000;
            }
            was_moving_ = moving;
        }
        const bool all_support = std::all_of(preview_contacts_.begin(), preview_contacts_.end(),
                                             [](int value) { return value != 0; });
        if (recovery_steps_left_ == 2 && all_support && settle_ready && joint_error_rad <= 0.10)
            recovery_steps_left_ = 0;
        const bool recovery_liftoff_allowed = experience_trot && recovery_steps_left_ > 0 &&
            !moving && all_support && settle_ready;
        auto& planner = experience_trot ? direct_reference_ : reference_;
        const auto nominal = planner.standingReference();

        bool active = moving;
        bool recovery_liftoff = false;
        for (std::size_t leg = 0; leg < preview_contacts_.size(); ++leg) {
            // While stopped, finish any existing swing but do not lift the next pair.
            const bool previous_support = preview_contacts_[leg] != 0;
            const bool support = next.contact[leg] || (previous_support &&
                !((moving || recovery_liftoff_allowed) && current.contact[leg]));
            if (previous_support && !support) {
                corrective_swing_[leg] = recovery_liftoff_allowed;
                recovery_liftoff |= corrective_swing_[leg];
            } else if (support) {
                corrective_swing_[leg] = false;
            }
            preview_contacts_[leg] = support;
            active = active || !support;
        }
        if (recovery_liftoff) --recovery_steps_left_;
        recovery_command_.setZero();
        if (!moving && std::any_of(corrective_swing_.begin(), corrective_swing_.end(),
                                   [](bool value) { return value; })) {
            const double divisor = std::max({1.0, last_motion_.head<2>().norm() / 0.018,
                                             std::abs(last_motion_.z()) / 0.04});
            recovery_command_ = last_motion_ / divisor;
        }
        const auto& reference_command = recovery_command_.isZero(0.0) ? command : recovery_command_;
        auto result = planner.stepSynchronized(reference_command, current.cycle, next.contact, next.phase,
                                               kPolicyPeriod, wave.get_t_stance(), wave.get_t_swing());
        for (std::size_t leg = 0; leg < preview_contacts_.size(); ++leg) {
            const std::size_t index = 3 * leg;
            if (preview_contacts_[leg]) {
                result[4 + index] = nominal[4 + index];
                result[16 + index] = 0.f;
            } else if (corrective_swing_[leg]) {
                result[2 + index] = nominal[2 + index];
                result[3 + index] = nominal[3 + index];
                result[4 + index] = nominal[4 + index] + 0.5f * (result[4 + index] - nominal[4 + index]);
                result[14 + index] = result[15 + index] = 0.f;
                result[16 + index] *= 0.5f;
            }
        }
        if (!active) result = nominal;
        if (experience_trot) addPostureOffset(result, moving, heading_com_x);
        return result;
    }

    std::array<float, 26> stepPhaseSafe(
        const Eigen::Vector3d& command, const WaveGenerator& wave, std::int64_t policy_ns,
        double heading_com_x, bool settle_ready, double joint_error_rad,
        const std::array<double, 4>& normal_load) {
        const auto current = wave.sampleSynchronizedTrot(policy_ns);
        const auto next = wave.sampleSynchronizedTrot(policy_ns + kPolicyPeriodNs);
        const bool moving = !command.isZero(0.0);
        const bool loaded = std::all_of(normal_load.begin(), normal_load.end(),
                                       [](double force) { return force >= kSupportLoadN; });
        prepare_samples_ = moving && loaded ? std::min(prepare_samples_ + 1, kPrepareSamples) : 0;
        if (!moving && phase_safe_walk_) {
            recovery_steps_left_ = 1;
            recovery_deadline_ns_ = policy_ns + 1'500'000'000;
        }
        if (moving || policy_ns > recovery_deadline_ns_) recovery_steps_left_ = 0;

        const bool planned_support = std::all_of(preview_contacts_.begin(), preview_contacts_.end(),
                                                 [](int value) { return value != 0; });
        std::array<bool, 4> lift{};
        int lift_count = 0;
        double retained_force = 0.0, total_force = 0.0;
        for (std::size_t leg = 0; leg < lift.size(); ++leg) {
            lift[leg] = current.contact[leg] && !next.contact[leg];
            lift_count += lift[leg];
            total_force += normal_load[leg];
            if (!lift[leg]) retained_force += normal_load[leg];
        }
        const bool first_window = planned_support && loaded && lift_count == 2 &&
                                  retained_force >= 0.45 * total_force;
        phase_safe_walk_ = moving && (phase_safe_walk_ || (first_window && prepare_samples_ >= kPrepareSamples));
        policy_command_.setZero();
        if (phase_safe_walk_) {
            policy_command_ = command;
            last_motion_ = command;
        }
        const bool can_recheck = !moving && planned_support && loaded && settle_ready &&
                                 settle_samples_ == kSettleSamples;
        if (can_recheck && joint_error_rad <= 0.10) recovery_steps_left_ = 0;
        const bool recovery_start = can_recheck && first_window && recovery_steps_left_ > 0;
        if (recovery_start) --recovery_steps_left_;

        const auto nominal = reference_.standingReference();
        auto result = reference_.stepSynchronized(command, current.cycle, next.contact, next.phase,
                                                   kPolicyPeriod, wave.get_t_stance(), wave.get_t_swing());
        bool swing = false, corrective_swing = false;
        for (std::size_t leg = 0; leg < lift.size(); ++leg) {
            const bool was_support = preview_contacts_[leg] != 0;
            const bool liftoff = was_support && lift[leg] && (phase_safe_walk_ || recovery_start);
            const bool support = next.contact[leg] || (was_support && !liftoff);
            if (liftoff) corrective_swing_[leg] = recovery_start;
            if (support) corrective_swing_[leg] = false;
            preview_contacts_[leg] = support;
            swing |= !support;
            corrective_swing |= corrective_swing_[leg];
            const std::size_t index = 3 * leg;
            if (support) {
                result[4 + index] = nominal[4 + index];
                result[16 + index] = 0.f;
            } else if (corrective_swing_[leg]) {
                result[2 + index] = nominal[2 + index];
                result[3 + index] = nominal[3 + index];
                result[4 + index] = nominal[4 + index] + 0.5f * (result[4 + index] - nominal[4 + index]);
                result[14 + index] = result[15 + index] = 0.f;
                result[16 + index] *= 0.5f;
            }
        }
        recovery_command_.setZero();
        if (corrective_swing) {
            const double divisor = std::max({1.0, last_motion_.head<2>().norm() / 0.018,
                                             std::abs(last_motion_.z()) / 0.04});
            recovery_command_ = last_motion_ / divisor;
        }

        if (phase_safe_walk_ || swing || (!loaded && settle_samples_ < kSettleSamples)) {
            settle_anchor_ = result;
            settle_samples_ = 0;
        } else {
            result = nominal;
            settle_samples_ = std::min(settle_samples_ + 1, kSettleSamples);
            const double q = static_cast<double>(settle_samples_) / kSettleSamples;
            const double r = 1.0 - q;
            for (std::size_t leg = 0; leg < lift.size(); ++leg) {
                for (std::size_t axis = 0; axis < 2; ++axis) {
                    const auto p = 2 + 3 * leg + axis;
                    const auto v = 14 + 3 * leg + axis;
                    const double offset = settle_anchor_[p] - nominal[p];
                    const double velocity = settle_anchor_[v];
                    result[p] += static_cast<float>(r * r * ((1.0 + 2.0 * q) * offset + kSettleTime * q * velocity));
                    result[v] = static_cast<float>(r * ((1.0 - 3.0 * q) * velocity - 6.0 / kSettleTime * q * offset));
                }
            }
        }
        addPostureOffset(result, moving, heading_com_x);
        return result;
    }

    const std::array<int, 4>& previewContacts() const { return preview_contacts_; }
    const Eigen::Vector3d& recoveryCommand() const { return recovery_command_; }
    const Eigen::Vector3d& policyCommand() const { return policy_command_; }

private:
    void advanceMotionCommand(const Eigen::Vector3d& requested) {
        constexpr double kPlanarAcceleration = 0.50;  // m/s²
        constexpr double kYawAcceleration = 0.75;  // rad/s²
        const Eigen::Vector3d delta = requested - policy_command_;
        const double remaining_time = std::max(delta.head<2>().norm() / kPlanarAcceleration,
                                               std::abs(delta.z()) / kYawAcceleration);
        if (remaining_time <= kPolicyPeriod) {
            policy_command_ = requested;
        } else {
            policy_command_ += (kPolicyPeriod / remaining_time) * delta;
        }
    }

    void addPostureOffset(std::array<float, 26>& result, bool moving, double heading_com_x) {
        const double desired = moving && std::isfinite(heading_com_x)
            ? std::clamp(reference_.nominalMidpointX() - heading_com_x, -0.035, 0.035) : 0.0;
        const double gain = -std::expm1(-kPolicyPeriod / 0.16);
        const double max_step = kPolicyPeriod * 0.12;
        double next_offset = posture_offset_m_ +
            std::clamp((desired - posture_offset_m_) * gain, -max_step, max_step);
        if (!moving && std::abs(next_offset) < 1.0e-5) next_offset = 0.0;
        const double velocity = (next_offset - posture_offset_m_) / kPolicyPeriod;
        posture_offset_m_ = next_offset;
        for (std::size_t leg = 0; leg < preview_contacts_.size(); ++leg) {
            result[2 + 3 * leg] -= static_cast<float>(posture_offset_m_);
            result[14 + 3 * leg] -= static_cast<float>(velocity);
        }
    }

    static constexpr double kPolicyPeriod = 0.020;
    static constexpr std::int64_t kPolicyPeriodNs = 20'000'000;
    static constexpr int kPrepareSamples = 6;
    static constexpr int kSettleSamples = 10;
    static constexpr double kSettleTime = kSettleSamples * kPolicyPeriod;
    static constexpr double kSupportLoadN = 15.0;
    static constexpr double kNominalXOffset = -0.01;  // Training removes the legacy forward offset.
    LocalGaitReference reference_{kNominalXOffset};
    LocalGaitReference direct_reference_{kNominalXOffset, true};
    std::array<int, 4> preview_contacts_{1, 1, 1, 1};
    std::array<bool, 4> corrective_swing_{};
    bool was_moving_ = false;
    int recovery_steps_left_ = 0;
    std::int64_t recovery_deadline_ns_ = 0;
    Eigen::Vector3d last_motion_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d recovery_command_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d policy_command_ = Eigen::Vector3d::Zero();
    double posture_offset_m_ = 0.0;
    bool phase_safe_walk_ = false;
    int prepare_samples_ = 0;
    int settle_samples_ = kSettleSamples;
    std::array<float, 26> settle_anchor_{};
};

}  // namespace sysu219_guide_controller
