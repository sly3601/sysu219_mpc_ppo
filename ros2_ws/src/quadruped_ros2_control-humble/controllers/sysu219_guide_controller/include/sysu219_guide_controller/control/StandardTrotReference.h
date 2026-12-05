#pragma once

#include "sysu219_guide_controller/control/LocalGaitReference.h"
#include "sysu219_guide_controller/gait/WaveGenerator.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace sysu219_guide_controller {

class StandardTrotReference {
public:
    void reset() {
        reference_.reset();
        preview_contacts_.fill(1);
    }

    // Advance the local command filter at the same 50 Hz as actor inference.
    std::array<float, 26> step(const Eigen::Vector3d& command, const WaveGenerator& wave,
                               std::int64_t policy_ns) {
        const auto current = wave.sampleSynchronizedTrot(policy_ns);
        const auto next = wave.sampleSynchronizedTrot(policy_ns + kPolicyPeriodNs);
        const bool moving = (command.array() != 0.0).any();
        auto result = reference_.stepSynchronized(command, current.cycle, next.contact, next.phase,
                                                   kPolicyPeriod, wave.get_t_stance(), wave.get_t_swing());

        bool active = moving;
        for (std::size_t leg = 0; leg < preview_contacts_.size(); ++leg) {
            // While stopped, finish any existing swing but do not lift the next pair.
            const bool support = next.contact[leg] || (preview_contacts_[leg] && !(moving && current.contact[leg]));
            preview_contacts_[leg] = support;
            active = active || !support;
            if (support) {
                result[4 + 3 * leg] = static_cast<float>(LocalGaitReference::nominalZ());
                result[16 + 3 * leg] = 0.f;
            }
        }
        return active ? result : reference_.standingReference();
    }

    const std::array<int, 4>& previewContacts() const { return preview_contacts_; }

private:
    static constexpr double kPolicyPeriod = 0.020;
    static constexpr std::int64_t kPolicyPeriodNs = 20'000'000;
    LocalGaitReference reference_{-0.01};  // Training removes the legacy forward offset.
    std::array<int, 4> preview_contacts_{1, 1, 1, 1};
};

}  // namespace sysu219_guide_controller
