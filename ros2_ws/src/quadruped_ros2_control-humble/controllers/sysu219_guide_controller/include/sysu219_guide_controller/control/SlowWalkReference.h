#pragma once

#include "sysu219_guide_controller/control/LocalGaitReference.h"
#include "sysu219_guide_controller/gait/WaveGenerator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace sysu219_guide_controller {

class SlowWalkReference {
public:
    void reset() {
        reference_.reset();
        command_.setZero();
        activity_ = 0.f;
        swing_activity_.fill(0.f);
        preview_contacts_.fill(1);
    }

    std::array<float, 26> step(const Eigen::Vector3d& requested_command,
                               const WaveGenerator& wave, std::int64_t elapsed_ns, double interval,
                               bool omni_walking = false) {
        // Windows starts the reference at rest and begins slewing after its first policy step.
        if (elapsed_ns > 0) {
            const double max_step = kCommandSlew * interval;
            for (Eigen::Index axis = 0; axis < command_.size(); ++axis) {
                command_[axis] += std::clamp(requested_command[axis] - command_[axis], -max_step, max_step);
            }
        }
        const double planar_speed = command_.head<2>().norm();
        const double gait_speed = omni_walking ? std::hypot(planar_speed, 0.35 * command_.z()) : planar_speed;
        const double ratio = std::min(gait_speed / kFullActivitySpeed, 1.0);
        activity_ = static_cast<float>(ratio * ratio * (3.0 - 2.0 * ratio));

        const auto current = wave.sampleSynchronizedTrot(elapsed_ns);
        const auto next = wave.sampleSynchronizedTrot(elapsed_ns + kPolicyPeriodNs);
        auto result = reference_.stepSynchronized(command_, current.cycle, next.contact, next.phase,
                                                  interval, wave.get_t_stance(), wave.get_t_swing());
        result[0] *= activity_;
        result[1] *= activity_;
        constexpr float nominal_z = static_cast<float>(LocalGaitReference::nominalZ());
        for (std::size_t leg = 0; leg < swing_activity_.size(); ++leg) {
            if (next.contact[leg]) {
                swing_activity_[leg] = 0.f;
            } else if (current.contact[leg] && preview_contacts_[leg]) {
                // The amplitude is captured at lift-off and held through touchdown.
                swing_activity_[leg] = activity_;
            }
            preview_contacts_[leg] = next.contact[leg] || swing_activity_[leg] == 0.f;
            const auto z = 4 + 3 * leg;
            const auto vz = 16 + 3 * leg;
            result[z] = nominal_z + swing_activity_[leg] * (result[z] - nominal_z);
            result[vz] *= swing_activity_[leg];
        }
        return result;
    }

    // Effective contact at the lookahead stamp, in FR/FL/RR/RL order.
    const std::array<int, 4>& previewContacts() const { return preview_contacts_; }
    float activity() const { return activity_; }

private:
    static constexpr double kCommandSlew = 0.45;  // m/s²
    static constexpr double kFullActivitySpeed = 0.10;  // m/s
    static constexpr std::int64_t kPolicyPeriodNs = 20'000'000;
    LocalGaitReference reference_{-0.01};  // Slow walk uses the unbiased FIXEDSTAND foot centers.
    Eigen::Vector3d command_ = Eigen::Vector3d::Zero();
    float activity_ = 0.f;
    std::array<float, 4> swing_activity_{};
    std::array<int, 4> preview_contacts_{1, 1, 1, 1};
};

}  // namespace sysu219_guide_controller
