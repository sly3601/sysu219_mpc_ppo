#include "FootLoadMonitor.hpp"

#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>
#include <vector>

namespace cpu_monitor {
namespace {

using Clock = std::chrono::steady_clock;
constexpr auto kMaxSampleAge = std::chrono::milliseconds(500);
constexpr double kGravity = 9.81;
constexpr double kUnavailable = std::numeric_limits<double>::quiet_NaN();
constexpr std::array<const char*, 4> kFeet{"FR_foot", "FL_foot", "RR_foot", "RL_foot"};
constexpr char kImuFrame[] = "imu_link";

struct Leg {
    explicit Leg(KDL::Chain leg_chain)
        : chain(std::move(leg_chain)),
          jacobian_solver(chain),
          gravity_solvers{KDL::ChainIdSolver_RNE(chain, KDL::Vector(1.0, 0.0, 0.0)),
                          KDL::ChainIdSolver_RNE(chain, KDL::Vector(0.0, 1.0, 0.0)),
                          KDL::ChainIdSolver_RNE(chain, KDL::Vector(0.0, 0.0, 1.0))},
          external_wrenches(chain.getNrOfSegments(), KDL::Wrench::Zero()) {
        std::size_t index = 0;
        for (const auto& segment : chain.segments) {
            const auto& joint = segment.getJoint();
            if (joint.getType() != KDL::Joint::Fixed) joint_names[index++] = joint.getName();
        }
    }

    void update(const sensor_msgs::msg::JointState& state) {
        valid = false;
        for (std::size_t joint = 0; joint < joint_names.size(); ++joint) {
            const auto match = std::find(state.name.begin(), state.name.end(), joint_names[joint]);
            if (match == state.name.end()) return;
            const auto index = static_cast<std::size_t>(std::distance(state.name.begin(), match));
            if (index >= state.position.size() || index >= state.effort.size() ||
                !std::isfinite(state.position[index]) || !std::isfinite(state.effort[index])) return;
            position(joint) = state.position[index];
            measured_tau(joint) = state.effort[index];
        }
        valid = true;
    }

    double verticalForce(const Eigen::Vector3d& gravity_in_base) {
        if (!valid || jacobian_solver.JntToJac(position, jacobian) < 0) return kUnavailable;
        const Eigen::Matrix3d jt = jacobian.data.topRows<3>().transpose();
        if (!jt.allFinite()) return kUnavailable;
        const Eigen::JacobiSVD<Eigen::Matrix3d> decomposition(jt, Eigen::ComputeFullU | Eigen::ComputeFullV);
        const auto& singular_values = decomposition.singularValues();
        // Same conditioning limits as the workspace's offline static force estimate.
        if (!singular_values.allFinite() || singular_values(2) < 0.015 ||
            singular_values(0) >= 100.0 * singular_values(2)) return kUnavailable;

        // Gravity torque is linear in the gravity vector. The fixed-axis solvers
        // keep their workspaces allocated once, even as the robot tilts.
        Eigen::Vector3d rhs = -measured_tau;
        for (std::size_t axis = 0; axis < gravity_solvers.size(); ++axis) {
            if (gravity_solvers[axis].CartToJnt(position, zero_motion, zero_motion,
                                              external_wrenches, gravity_tau) < 0) return kUnavailable;
            rhs += gravity_in_base(axis) * gravity_tau.data;
        }
        // Static balance: gravity demand = measured actuator torque + J^T ground force.
        const Eigen::Vector3d force = decomposition.solve(rhs);
        // Project onto world up expressed in the base frame.
        return force.allFinite() ? -force.dot(gravity_in_base) / kGravity : kUnavailable;
    }

    KDL::Chain chain;
    KDL::ChainJntToJacSolver jacobian_solver;
    std::array<KDL::ChainIdSolver_RNE, 3> gravity_solvers;
    KDL::Wrenches external_wrenches;
    KDL::JntArray position{3}, zero_motion{3}, gravity_tau{3};
    KDL::Jacobian jacobian{3};
    std::array<std::string, 3> joint_names;
    Eigen::Vector3d measured_tau = Eigen::Vector3d::Zero();
    bool valid = false;
};

}  // namespace

class FootLoadMonitor::Impl {
public:
    explicit Impl(const std::string& base_frame)
        : base_frame_(base_frame), context_(std::make_shared<rclcpp::Context>()) {
        rclcpp::InitOptions init_options;
        init_options.shutdown_on_signal = false;
        context_->init(0, nullptr, init_options);
        rclcpp::NodeOptions options;
        options.context(context_).use_global_arguments(false).enable_rosout(false)
            .start_parameter_services(false).start_parameter_event_publisher(false);
        node_ = std::make_shared<rclcpp::Node>("sysu219_foot_load_monitor", options);

        const auto sensor_qos = rclcpp::SensorDataQoS(rclcpp::KeepLast(1));
        joints_ = node_->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", sensor_qos, [this](const sensor_msgs::msg::JointState& state) {
                if (!model_ready_) return;
                for (auto& leg : legs_) leg->update(state);
                joint_sample_ = Clock::now();
            });
        imu_ = node_->create_subscription<sensor_msgs::msg::Imu>(
            "/imu_sensor_broadcaster/imu", sensor_qos, [this](const sensor_msgs::msg::Imu& state) {
                imu_sample_ = {};
                if (state.header.frame_id != kImuFrame || state.orientation_covariance[0] < 0.0) return;
                const auto& q = state.orientation;
                Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
                const double norm = orientation.norm();
                if (!std::isfinite(norm) || norm < 0.5 || norm > 1.5) return;
                orientation.coeffs() /= norm;
                gravity_in_imu_ = orientation.conjugate() * Eigen::Vector3d(0.0, 0.0, -kGravity);
                imu_sample_ = Clock::now();
            });
        description_ = node_->create_subscription<std_msgs::msg::String>(
            "/robot_description", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::String& state) { loadModel(state.data); });

        rclcpp::ExecutorOptions executor_options;
        executor_options.context = context_;
        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
        executor_->add_node(node_);
    }

    std::array<double, 4> sample() {
        executor_->spin_some();
        if (model_ready_) description_.reset();

        std::array<double, 4> result;
        result.fill(kUnavailable);
        const auto now = Clock::now();
        if (!model_ready_ || now - joint_sample_ > kMaxSampleAge || now - imu_sample_ > kMaxSampleAge)
            return result;

        const Eigen::Vector3d gravity_in_base = imu_to_base_ * gravity_in_imu_;
        for (std::size_t leg = 0; leg < legs_.size(); ++leg)
            result[leg] = legs_[leg]->verticalForce(gravity_in_base);
        return result;
    }

private:
    void loadModel(const std::string& description) {
        if (model_ready_) return;
        KDL::Tree tree;
        if (!kdl_parser::treeFromString(description, tree)) return;

        KDL::Chain imu_chain;
        if (!tree.getChain(base_frame_, kImuFrame, imu_chain) || imu_chain.getNrOfJoints() != 0) return;
        KDL::Frame imu_transform;
        KDL::ChainFkSolverPos_recursive imu_fk(imu_chain);
        if (imu_fk.JntToCart(KDL::JntArray(0), imu_transform) < 0) return;
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column)
                imu_to_base_(row, column) = imu_transform.M(row, column);

        for (std::size_t leg = 0; leg < legs_.size(); ++leg) {
            KDL::Chain chain;
            if (!tree.getChain(base_frame_, kFeet[leg], chain) || chain.getNrOfJoints() != 3) return;
            legs_[leg] = std::make_unique<Leg>(std::move(chain));
        }
        model_ready_ = true;
    }

    std::string base_frame_;
    std::array<std::unique_ptr<Leg>, kFeet.size()> legs_;
    Eigen::Matrix3d imu_to_base_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d gravity_in_imu_ = Eigen::Vector3d::Zero();
    Clock::time_point joint_sample_{}, imu_sample_{};
    bool model_ready_ = false;
    rclcpp::Context::SharedPtr context_;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

FootLoadMonitor::FootLoadMonitor(const std::string& base_frame)
    : impl_(std::make_unique<Impl>(base_frame)) {}

FootLoadMonitor::~FootLoadMonitor() = default;

std::array<double, 4> FootLoadMonitor::sample() {
    return impl_->sample();
}

}  // namespace cpu_monitor
