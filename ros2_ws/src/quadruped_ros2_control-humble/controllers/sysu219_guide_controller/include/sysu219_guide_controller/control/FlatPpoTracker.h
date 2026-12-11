#pragma once

#include "sysu219_guide_controller/control/SmoothGaitReference.h"
#include "sysu219_guide_controller/control/BodyAttitudeTrim.hpp"

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <memory>
#include <string>

struct CtrlInterfaces;
class WaveGenerator;
namespace sysu219::wbc { class FloatingBaseModel; }
namespace sysu219::ppo { struct ImuMount; }

// Construct during controller activation. Body axes: x forward, y left, z up.
// footB columns and contacts use ROS gait leg order FR, FL, RR, RL.
class FlatPpoTracker {
public:
    enum class Mode { FlatMpc, FootTrackingMpc, PureGait, SmoothGait, LocalGait, HybridGait };
    static constexpr double kHybridLateralSpeedLimit = 0.12;
    static constexpr double kStandardTrotPlanarSpeedLimit = 0.20;
    explicit FlatPpoTracker(CtrlInterfaces& interfaces, Mode mode, const std::string& model_name = {});
    ~FlatPpoTracker();
    static Eigen::Vector3d boundCommand(const Eigen::Vector3d& command);
    bool ready() const;
    bool didInfer() const;  // Last successful step computed a fresh actor output.
    bool readFreshMotionCommand(Eigen::Vector3d& command) const;
    bool readFilteredHorizontalVelocity(Eigen::Vector2d& headingVelocity) const;
    bool readHistoryVelocityComparison(Eigen::Vector2d& inekf, Eigen::Vector2d& estimate,
                                       double& requestedVx) const;
    bool usesEqualHybridPhases() const;
    bool usesSlowWalk() const;
    bool acceptsMixedWalkCommand() const;
    bool usesOneSecondWalk() const;
    bool usesStandardTrot() const;
    bool usesLevelStandardTrot() const;
    bool usesExperienceTrot() const;
    bool usesDiagonalHistoryNoTrim() const;
    bool usesImmediateKeyRelease() const;
    // The v3 phase-safe path still needs support loads when the Kp boost is off.
    bool usesLoadedStanceKp() const;
    bool loadedStanceKpBoostEnabled() const;
    double attitudeTrimGainLimit() const;
    // Fresh, load-confirmed world-vertical forces in ROS FR/FL/RR/RL order.
    void setSupportNormalLoads(const std::array<double, 4>& normal_load) noexcept;
    bool readAttitudeTrimInput(double yaw_rate, bool hardware,
        sysu219_guide_controller::BodyAttitudeTrim::Input& input) const;
    void writeAttitudeTrimEffort(const sysu219_guide_controller::BodyAttitudeTrim::FeetMatrix& effort);
    // Command interfaces in FR/FL/RR/RL order, hip/thigh/calf per leg.
    std::array<double, 12> appliedJointKp() const;
    const std::array<int, 4>& plannedContactPreview() const;
    double hybridLateralSpeedLimit() const;
    void reset();
    // A false return leaves all motor interfaces untouched. The enclosing FSM
    // must take over on this tick. A reset starts a fresh standing transition.
    bool step(double dt, const Eigen::Vector3d& measuredVelocityBody,
              const Eigen::Vector3d& commandBody, const Eigen::Matrix<double, 3, 4>& footB,
              const Eigen::Matrix<int, 4, 1>& contacts, double gaitCycle = 0.0);
    bool stepSmooth(double dt, const Eigen::Vector3d& measuredVelocityBody,
                    const Eigen::Vector3d& commandBody, const SmoothGaitReference::Measurement& measurement);
    bool stepLocal(double dt, const Eigen::Vector3d& commandBody);
    bool stepHybrid(double dt, const Eigen::Vector3d& commandBody, const Eigen::Vector3d& positionWorld,
                    const Eigen::Vector3d& velocityWorld, double yawWorld,
                    std::int64_t gaitElapsedNs, const WaveGenerator& wave,
                    sysu219::wbc::FloatingBaseModel* geometry = nullptr,
                    const sysu219::ppo::ImuMount* imu_mount = nullptr);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
