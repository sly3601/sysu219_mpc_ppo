#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace sysu219::ppo {

struct ImuMount {
    Eigen::Matrix3d rotation_body_from_imu = Eigen::Matrix3d::Identity();
    Eigen::Vector3d position_imu_in_body = Eigen::Vector3d::Zero();
};

struct ImuSampleTiming {
    double rx_sequence = 0.0;
    double device_time_us = std::numeric_limits<double>::quiet_NaN();
    double rx_steady_s = std::numeric_limits<double>::quiet_NaN();
    double frame_tag = 0.0;
};

class BodyOriginSpecificForce {
public:
    void reset() noexcept {
        has_previous_gyro_ = false;
        has_previous_timing_ = false;
    }

    Eigen::Vector3d update(const ImuMount& mount, const Eigen::Vector3d& gyro_in_imu,
                           const Eigen::Vector3d& specific_force_in_imu, double host_dt,
                           const ImuSampleTiming* timing = nullptr) {
        if (!std::isfinite(host_dt) || host_dt <= 0.0)
            throw std::runtime_error("Invalid host interval for the IMU lever correction");
        if (!gyro_in_imu.allFinite() || !specific_force_in_imu.allFinite())
            throw std::runtime_error("Invalid measurement for the IMU lever correction");
        if (timing && (!std::isfinite(timing->rx_sequence) || timing->rx_sequence <= 0.0))
            throw std::runtime_error("No valid hardware IMU sample for the IMU lever correction");

        // The hardware driver holds the sensor values until a new serial packet.
        // Keep the correction from that packet, too.
        if (timing && has_previous_timing_ && timing->rx_sequence == previous_timing_.rx_sequence)
            return corrected_force_;

        double sample_dt = 0.0;
        if (timing) {
            if (has_previous_timing_ && timing->rx_sequence > previous_timing_.rx_sequence)
                sample_dt = sampleInterval(previous_timing_, *timing);
        } else if (has_previous_gyro_ && !has_previous_timing_) {
            sample_dt = host_dt;
        }

        const Eigen::Vector3d gyro = mount.rotation_body_from_imu * gyro_in_imu;
        Eigen::Vector3d angular_acceleration = Eigen::Vector3d::Zero();
        if (sample_dt > 0.0)
            angular_acceleration = (gyro - previous_gyro_) / sample_dt;

        // The accelerometer already measures specific force. Remove the two
        // rigid-body acceleration terms between the base origin and the sensor.
        const auto& lever = mount.position_imu_in_body;
        const Eigen::Vector3d corrected = mount.rotation_body_from_imu * specific_force_in_imu
            - angular_acceleration.cross(lever) - gyro.cross(gyro.cross(lever));
        if (!corrected.allFinite())
            throw std::runtime_error("Invalid corrected IMU specific force");
        corrected_force_ = corrected;
        previous_gyro_ = gyro;
        has_previous_gyro_ = true;
        has_previous_timing_ = timing != nullptr;
        if (timing) previous_timing_ = *timing;
        return corrected_force_;
    }

private:
    static constexpr double kMinSampleIntervalS = 0.0005;
    static constexpr double kMaxSampleIntervalS = 0.050;

    static bool usableSampleInterval(double dt) noexcept {
        return dt >= kMinSampleIntervalS && dt <= kMaxSampleIntervalS;
    }

    static double sampleInterval(const ImuSampleTiming& old, const ImuSampleTiming& next) noexcept {
        const bool same_frame_format = old.frame_tag == next.frame_tag &&
            (next.frame_tag == 0x83 || next.frame_tag == 0x91);
        if (same_frame_format && std::isfinite(old.device_time_us) && std::isfinite(next.device_time_us) &&
            old.device_time_us >= 0.0 && next.device_time_us >= 0.0) {
            const double device_dt = (next.device_time_us - old.device_time_us) * 1.0e-6;
            // A long gap or a clock reset starts a new derivative history.
            if (device_dt >= kMinSampleIntervalS)
                return usableSampleInterval(device_dt) ? device_dt : 0.0;
            if (device_dt < 0.0) {
                if (next.frame_tag != 0x91) return 0.0;
                // HI91 may carry milliseconds of day or a 32-bit millisecond counter.
                const double daily_dt = device_dt + 86'400.0;
                if (usableSampleInterval(daily_dt)) return daily_dt;
                const double counter_dt = device_dt + 4'294'967.296;
                return usableSampleInterval(counter_dt) ? counter_dt : 0.0;
            }
        }
        // When no usable device stamp is available, use packet receipt times.
        // Ignore receipt times that are too tightly bunched for the frame count.
        const double rx_dt = next.rx_steady_s - old.rx_steady_s;
        return usableSampleInterval(rx_dt) &&
            rx_dt >= (next.rx_sequence - old.rx_sequence) * kMinSampleIntervalS ? rx_dt : 0.0;
    }

    Eigen::Vector3d previous_gyro_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d corrected_force_ = Eigen::Vector3d::Zero();
    ImuSampleTiming previous_timing_{};
    bool has_previous_gyro_ = false;
    bool has_previous_timing_ = false;
};

}  // namespace sysu219::ppo
