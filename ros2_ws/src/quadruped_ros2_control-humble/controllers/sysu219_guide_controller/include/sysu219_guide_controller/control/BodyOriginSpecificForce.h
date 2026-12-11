#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace sysu219::ppo {

struct ImuMount {
    Eigen::Matrix3d rotation_body_from_imu = Eigen::Matrix3d::Identity();
    Eigen::Vector3d position_imu_in_body = Eigen::Vector3d::Zero();
};

class BodyOriginSpecificForce {
public:
    void reset() noexcept { has_previous_gyro_ = false; }

    Eigen::Vector3d update(const ImuMount& mount, const Eigen::Vector3d& gyro_in_imu,
                           const Eigen::Vector3d& specific_force_in_imu, double dt) {
        if (!std::isfinite(dt) || dt <= 0.0)
            throw std::runtime_error("Invalid host interval for the IMU lever correction");

        const Eigen::Vector3d gyro = mount.rotation_body_from_imu * gyro_in_imu;
        Eigen::Vector3d angular_acceleration = Eigen::Vector3d::Zero();
        if (has_previous_gyro_)
            angular_acceleration = (gyro - previous_gyro_) / dt;
        previous_gyro_ = gyro;
        has_previous_gyro_ = true;

        // The accelerometer already measures specific force. Remove the two
        // rigid-body acceleration terms between the base origin and the sensor.
        const auto& lever = mount.position_imu_in_body;
        return mount.rotation_body_from_imu * specific_force_in_imu
            - angular_acceleration.cross(lever) - gyro.cross(gyro.cross(lever));
    }

private:
    Eigen::Vector3d previous_gyro_ = Eigen::Vector3d::Zero();
    bool has_previous_gyro_ = false;
};

}  // namespace sysu219::ppo
