#pragma once

#include <array>
#include <memory>
#include <string>

namespace cpu_monitor {

class FootLoadMonitor {
public:
    explicit FootLoadMonitor(const std::string& base_frame);
    ~FootLoadMonitor();

    // Quasi-static force magnitude in N, ordered FR / FL / RR / RL. NaN is unavailable.
    std::array<double, 4> sample();

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace cpu_monitor
