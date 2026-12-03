#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace sysu219_guide_controller {

class SlowWalkObservationHistory {
public:
    static constexpr std::size_t kFrameWidth = 49;
    static constexpr std::size_t kFrameCount = 30;
    static constexpr std::array<std::int64_t, 3> kInputShape{1, kFrameCount, kFrameWidth};
    using Frame = std::array<float, kFrameWidth>;
    using Buffer = std::array<float, kFrameCount * kFrameWidth>;

    Buffer& buffer() noexcept { return history_; }
    void reset() noexcept { seeded_ = false; }

    // Keep the ONNX input contiguous, with the newest frame in the final row.
    void append(const Frame& frame) {
        if (!std::all_of(frame.begin(), frame.end(), [](float value) { return std::isfinite(value); }))
            throw std::runtime_error("Nonfinite slow-walk history observation");
        if (!seeded_) {
            for (std::size_t row = 0; row < kFrameCount; ++row)
                std::copy(frame.begin(), frame.end(), history_.begin() + row * kFrameWidth);
            seeded_ = true;
        } else {
            std::copy(history_.begin() + kFrameWidth, history_.end(), history_.begin());
            std::copy(frame.begin(), frame.end(), history_.end() - kFrameWidth);
        }
    }

private:
    Buffer history_{};
    bool seeded_ = false;
};

}  // namespace sysu219_guide_controller
