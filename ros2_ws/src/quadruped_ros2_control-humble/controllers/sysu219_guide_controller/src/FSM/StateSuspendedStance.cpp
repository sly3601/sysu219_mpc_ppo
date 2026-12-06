#include "sysu219_guide_controller/FSM/StateSuspendedStance.h"

#include "sysu219_guide_controller/control/CtrlComponent.h"
#include "sysu219_guide_controller/robot/QuadrupedRobot.h"

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <stdexcept>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kPitchDeg = -3.4;  // Nose-up positive. In FLU, +Ry rotates the nose down.
constexpr double kFootRadius = 0.020;
constexpr double kLift = 0.070;
constexpr double kPressStep = 0.003;
constexpr double kShiftLimit = 0.040;
constexpr double kShiftSpeed = 0.014;
constexpr double kJointSpeed = 0.55;
constexpr double kJointMargin = 0.035;
constexpr double kMoveSeconds = 3.0;
constexpr int kPairs[2][2] = {{0, 3}, {1, 2}};  // FR+RL, FL+RR.

double blend(double u) {
    u = std::clamp(u, 0.0, 1.0);
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}

template<typename Vector>
void writeVector(std::ostream& out, const Vector& v) {
    out << '[';
    for (Eigen::Index i = 0; i < v.size(); ++i) {
        if (i) out << ',';
        if (std::isfinite(v(i))) out << v(i);
        else out << "null";
    }
    out << ']';
}

void writeFeet(std::ostream& out, const Vec34& feet) {
    out << '[';
    for (int leg = 0; leg < 4; ++leg) {
        if (leg) out << ',';
        writeVector(out, feet.col(leg));
    }
    out << ']';
}

std::filesystem::path snapshotDirectory() {
    namespace fs = std::filesystem;
    fs::path prefix = ament_index_cpp::get_package_prefix("sysu219_guide_controller");
    for (; prefix != prefix.root_path(); prefix = prefix.parent_path()) {
        if (prefix.filename() == "install") {
            // Both merged and isolated colcon layouts have this ancestor.
            const auto workspace = fs::canonical(prefix.parent_path());
            const bool has_source = fs::is_directory(workspace / "src") ||
                fs::is_directory(workspace / "ros2_ws" / "src");
            if (!has_source ||
                workspace == "/tmp" || workspace.string().rfind("/tmp/", 0) == 0)
                break;
            const auto destination = workspace / "log" / "suspended_stance";
            // Validate the ancestor before creating the child. Reject redirects out of the workspace.
            if (fs::is_symlink(workspace / "log") || fs::is_symlink(destination))
                break;
            fs::create_directories(destination);
            if (fs::canonical(destination) == destination) return destination;
            break;
        }
    }
    throw std::runtime_error("could not locate a colcon workspace for the pose snapshot");
}
}  // namespace

StateSuspendedStance::StateSuspendedStance(CtrlInterfaces& io, CtrlComponent& component,
                                         const std::vector<std::string>& joint_names)
    : FSMState(FSMStateName::SUSPENDEDSTANCE, "suspended stance test", io),
      component_(component), joint_names_(joint_names) {
    key_sub_ = io.node->create_subscription<std_msgs::msg::Int8>(
        "/suspended_stance_test/key", 10, [this](const std_msgs::msg::Int8& msg) {
            if (msg.data == '0') {
                auto idle = ZeroKey::Idle;
                zero_key_.compare_exchange_strong(idle, ZeroKey::Pressed);
                return;
            }
            if (!active_.load()) return;
            if (msg.data == 'q') snapshot_requested_.store(true);
            if (msg.data == 'w') shift_steps_.fetch_add(1);
            if (msg.data == 's') shift_steps_.fetch_sub(1);
        });
    save_timer_ = io.node->create_wall_timer(std::chrono::milliseconds(100), [this] { saveSnapshot(); });
}

void StateSuspendedStance::acceptZeroKey(bool enabled) {
    if (!enabled) {
        zero_key_.store(ZeroKey::Blocked);
        return;
    }
    auto blocked = ZeroKey::Blocked;
    zero_key_.compare_exchange_strong(blocked, ZeroKey::Idle);
}

bool StateSuspendedStance::consumeZeroKey() {
    auto pressed = ZeroKey::Pressed;
    return zero_key_.compare_exchange_strong(pressed, ZeroKey::Idle);
}

Vec34 StateSuspendedStance::feetInBody(const Vec12& q) const {
    Vec34 feet;
    KDL::JntArray joints(3);
    for (int leg = 0; leg < 4; ++leg) {
        joints.data = q.segment<3>(3 * leg);
        const auto p = component_.robot_model_->calcPEe2B_four_feet(leg, joints).p;
        feet.col(leg) = Vec3(p.x(), p.y(), p.z());
    }
    return feet;
}

bool StateSuspendedStance::feedbackValid(double max_joint_speed) const {
    const auto& io = ctrl_interfaces_;
    for (int j = 0; j < 12; ++j) {
        const double q = io.joint_position_state_interface_[j].get().get_value();
        const double dq = io.joint_velocity_state_interface_[j].get().get_value();
        if (!std::isfinite(q) || !std::isfinite(dq) || std::abs(dq) > max_joint_speed ||
            std::abs(q - command_(j)) > 0.23) return false;
    }
    Eigen::Matrix<double, 10, 1> imu;
    for (int i = 0; i < 10; ++i) imu(i) = io.imu_state_interface_[i].get().get_value();
    const double norm = imu.head<4>().norm();
    return imu.allFinite() && norm > 0.9 && norm < 1.1;
}

bool StateSuspendedStance::prepareEntry(const std::array<double, 12>& stand) {
    const auto& io = ctrl_interfaces_;
    const auto logger = io.node->get_logger();
    if (!io.node->get_parameter("suspended_stance_test_enabled").as_bool()) {
        RCLCPP_WARN(logger, "[SUSPENDED_STANCE] disabled; enable only after securing the suspension");
        return false;
    }
    if (!component_.robot_model_ || joint_names_.size() != 12 ||
        io.joint_position_state_interface_.size() != 12 ||
        io.joint_velocity_state_interface_.size() != 12 ||
        io.joint_effort_state_interface_.size() != 12 ||
        io.joint_position_command_interface_.size() != 12 ||
        io.joint_velocity_command_interface_.size() != 12 ||
        io.joint_torque_command_interface_.size() != 12 ||
        io.joint_kp_command_interface_.size() != 12 ||
        io.joint_kd_command_interface_.size() != 12 ||
        io.imu_state_interface_.size() < 10)
        return false;
    for (int leg = 0; leg < 4; ++leg) {
        constexpr const char* prefixes[] = {"FR_", "FL_", "RR_", "RL_"};
        if (joint_names_[3 * leg] != std::string(prefixes[leg]) + "hip_joint" ||
            joint_names_[3 * leg + 1] != std::string(prefixes[leg]) + "thigh_joint" ||
            joint_names_[3 * leg + 2] != std::string(prefixes[leg]) + "calf_joint") return false;
    }
    for (int j = 0; j < 12; ++j) {
        stand_(j) = stand[j];
        command_(j) = io.joint_position_command_interface_[j].get().get_value();
        kp_(j) = io.joint_kp_command_interface_[j].get().get_value();
        kd_(j) = io.joint_kd_command_interface_[j].get().get_value();
    }
    const auto& robot = *component_.robot_model_;
    if (!stand_.allFinite() || !command_.allFinite() || !kp_.allFinite() || !kd_.allFinite() ||
        (stand_ - command_).cwiseAbs().maxCoeff() > 0.025 ||
        (stand_.array() <= robot.joint_lower_.array() + kJointMargin).any() ||
        (stand_.array() >= robot.joint_upper_.array() - kJointMargin).any() ||
        kp_.minCoeff() <= 0 || kd_.minCoeff() <= 0 || !feedbackValid(0.25)) {
        RCLCPP_WARN(logger, "[SUSPENDED_STANCE] wait for fixed stand and stable feedback, then press 0");
        return false;
    }
    const auto& imu = io.imu_state_interface_;
    const Eigen::Quaterniond q(imu[0].get().get_value(), imu[1].get().get_value(),
                              imu[2].get().get_value(), imu[3].get().get_value());
    const Vec3 forward = q.normalized() * Vec3::UnitX();
    yaw_ = std::atan2(forward.y(), forward.x());
    body_to_heading_ = Eigen::AngleAxisd(-kPitchDeg * kPi / 180.0, Vec3::UnitY()).toRotationMatrix();

    // Level the factory footprint at its natural standing pitch, retaining the geometry and mean height.
    const Vec34 stand_feet = feetInBody(stand_);
    const Vec3 front_to_rear = 0.5 * (stand_feet.col(0) + stand_feet.col(1) -
                                      stand_feet.col(2) - stand_feet.col(3));
    if (!stand_feet.allFinite() || front_to_rear.x() < 0.15) return false;
    const double natural_pitch = std::atan2(front_to_rear.z(), front_to_rear.x());
    nominal_ = Eigen::AngleAxisd(natural_pitch, Vec3::UnitY()).toRotationMatrix() * stand_feet;
    height_ = kFootRadius - nominal_.row(2).mean();
    nominal_.row(2).setConstant(kFootRadius - height_);
    start_feet_ = body_to_heading_ * feetInBody(command_);
    return start_feet_.allFinite();
}

bool StateSuspendedStance::solve(const Vec34& feet, Vec12& q) const {
    auto& robot = *component_.robot_model_;
    q = command_;
    for (int iter = 0; iter < 6; ++iter) {
        const Vec34 error = feet - feetInBody(q);
        if (!error.allFinite()) return false;
        if (error.cwiseAbs().maxCoeff() < 2e-6) return true;
        Vec4 sigma;
        const Vec12 step = robot.getQd(q, error, &sigma);
        if (!step.allFinite() || !sigma.allFinite() || sigma.minCoeff() < 0.015) return false;
        q += step / std::max(1.0, step.cwiseAbs().maxCoeff() / 0.04);
        if ((q.array() <= robot.joint_lower_.array() + kJointMargin).any() ||
            (q.array() >= robot.joint_upper_.array() - kJointMargin).any()) return false;
    }
    return false;
}

bool StateSuspendedStance::commandSafe(const Vec12& q, double dt) const {
    const auto& robot = *component_.robot_model_;
    return q.allFinite() &&
        (q.array() > robot.joint_lower_.array() + kJointMargin).all() &&
        (q.array() < robot.joint_upper_.array() - kJointMargin).all() &&
        ((q - command_).cwiseAbs().array() <=
            robot.joint_velocity_limit_.array().min(kJointSpeed) * dt + 1e-5).all();
}

bool StateSuspendedStance::measuredPairDown() const {
    for (const int leg : kPairs[pair_]) {
        for (int j = 3 * leg; j < 3 * leg + 3; ++j) {
            const double q = ctrl_interfaces_.joint_position_state_interface_[j].get().get_value();
            const double dq = ctrl_interfaces_.joint_velocity_state_interface_[j].get().get_value();
            if (std::abs(q - command_(j)) > 0.075 || std::abs(dq) > 0.15) return false;
        }
    }
    return true;
}

void StateSuspendedStance::startStage(Stage stage) {
    stage_ = stage;
    elapsed_ = 0.0;
    start_lift_ = lift_;
    start_command_ = command_;
}

void StateSuspendedStance::enter() {
    ctrl_interfaces_.control_inputs_.command = 0;
    pair_ = requested_pair_ = 0;
    shift_ = requested_shift_ = start_shift_ = shift_elapsed_ = lift_ = 0.0;
    aligned_ = returning_ = false;
    shift_steps_.store(0);
    snapshot_requested_.store(false);
    startStage(Stage::Align);
    active_.store(true);
    RCLCPP_INFO(ctrl_interfaces_.node->get_logger(), "[SUSPENDED_STANCE] aligning, then lifting FR+RL");
}

void StateSuspendedStance::exit() {
    active_.store(false);
    shift_steps_.store(0);
    snapshot_requested_.store(false);
}

FSMStateName StateSuspendedStance::checkChange() {
    const auto key = ctrl_interfaces_.control_inputs_.command;
    if (key == 1) return FSMStateName::PASSIVE;
    if (key == 2 && !returning_) {
        returning_ = true;
        start_shift_ = shift_;
        requested_shift_ = 0;
        shift_elapsed_ = 0;
        startStage(aligned_ ? Stage::Lower : Stage::Restore);
    }
    if (consumeZeroKey() && !returning_) requested_pair_ = 1 - requested_pair_;
    if (key != 0 && ctrl_interfaces_.control_inputs_.command == key)
        ctrl_interfaces_.control_inputs_.command = 0;
    return stage_ == Stage::Done ? FSMStateName::FIXEDSTAND : FSMStateName::SUSPENDEDSTANCE;
}

void StateSuspendedStance::run(const rclcpp::Time& time, const rclcpp::Duration& period) {
    const double dt = std::min(period.seconds(), 0.020);
    if (!std::isfinite(dt) || dt <= 0.0 || stage_ == Stage::Done) return;
    if (stage_ == Stage::Fault || !feedbackValid(1.5)) {
        if (!returning_ && stage_ != Stage::Fault) {
            startStage(Stage::Fault);
            RCLCPP_WARN(ctrl_interfaces_.node->get_logger(),
                "[SUSPENDED_STANCE] feedback invalid, holding last command; 2 returns once feedback is valid");
        }
        capture(time);
        return;
    }
    const int steps = shift_steps_.exchange(0);
    if (steps && !returning_) {
        start_shift_ = shift_;
        requested_shift_ = std::clamp(requested_shift_ + steps * kPressStep, -kShiftLimit, kShiftLimit);
        shift_elapsed_ = 0;
    }
    const double shift_duration = std::max(0.4, 1.875 * std::abs(requested_shift_ - start_shift_) / kShiftSpeed);
    shift_elapsed_ = std::min(shift_duration, shift_elapsed_ + dt);
    const double next_shift = start_shift_ + blend(shift_elapsed_ / shift_duration) * (requested_shift_ - start_shift_);
    elapsed_ += dt;
    const double progress = blend(elapsed_ / kMoveSeconds);
    double next_lift = lift_;
    if (stage_ == Stage::Lift) next_lift = start_lift_ + progress * (kLift - start_lift_);
    if (stage_ == Stage::Lower) next_lift = (1.0 - progress) * start_lift_;

    Vec12 candidate;
    bool solved = true;
    if (stage_ == Stage::Restore) {
        candidate = start_command_ + progress * (stand_ - start_command_);
    } else {
        Vec34 feet = nominal_;
        if (stage_ == Stage::Align) feet = start_feet_ + progress * (nominal_ - start_feet_);
        feet.row(0).array() += next_shift;
        for (const int leg : kPairs[pair_]) feet(2, leg) += next_lift;
        solved = solve(body_to_heading_.transpose() * feet, candidate);
    }
    if (!solved || !commandSafe(candidate, dt)) {
        // Keep the last coherent target. A rejected nudge never updates the stored foot reference.
        startStage(Stage::Fault);
        returning_ = false;
        RCLCPP_ERROR(ctrl_interfaces_.node->get_logger(),
            "[SUSPENDED_STANCE] target failed IK, limit or rate check; holding last command. Press 2 to return.");
        capture(time);
        return;
    }
    command_ = candidate;
    lift_ = next_lift;
    shift_ = next_shift;
    for (int j = 0; j < 12; ++j) {
        ctrl_interfaces_.joint_position_command_interface_[j].get().set_value(command_(j));
        ctrl_interfaces_.joint_velocity_command_interface_[j].get().set_value(0.0);
        ctrl_interfaces_.joint_torque_command_interface_[j].get().set_value(0.0);
    }
    switch (stage_) {
        case Stage::Align:
            if (elapsed_ >= kMoveSeconds) {
                aligned_ = true;
                startStage(Stage::Lift);
            }
            break;
        case Stage::Lift:
            if (elapsed_ >= kMoveSeconds) startStage(Stage::Hold);
            break;
        case Stage::Hold:
            if (pair_ != requested_pair_) startStage(Stage::Lower);
            break;
        case Stage::Lower:
            if (elapsed_ < kMoveSeconds) break;
            if (returning_) {
                if (shift_elapsed_ >= shift_duration) startStage(Stage::Restore);
            } else if (measuredPairDown()) {
                pair_ = requested_pair_;
                startStage(Stage::Lift);
            }
            break;
        case Stage::Restore:
            if (elapsed_ >= kMoveSeconds) startStage(Stage::Done);
            break;
        default:
            break;
    }
    capture(time);
}

void StateSuspendedStance::capture(const rclcpp::Time& time) {
    if (!snapshot_requested_.load()) return;
    std::unique_lock<std::mutex> lock(snapshot_mutex_, std::try_to_lock);
    if (!lock || pending_snapshot_) return;
    snapshot_requested_.store(false);
    auto& s = pending_snapshot_.emplace();
    s.ros_ns = time.nanoseconds();
    s.stage = stage_; s.pair = pair_; s.shift = shift_; s.lift = lift_; s.height = height_; s.yaw = yaw_;
    s.command = command_; s.fixed_stand = stand_; s.kp = kp_; s.kd = kd_;
    for (int j = 0; j < 12; ++j) {
        s.q(j) = ctrl_interfaces_.joint_position_state_interface_[j].get().get_value();
        s.dq(j) = ctrl_interfaces_.joint_velocity_state_interface_[j].get().get_value();
        s.effort(j) = ctrl_interfaces_.joint_effort_state_interface_[j].get().get_value();
    }
    for (int i = 0; i < 10; ++i) s.imu(i) = ctrl_interfaces_.imu_state_interface_[i].get().get_value();
    s.nominal_foot_heading = nominal_;
    s.nominal_foot_heading.row(0).array() += shift_;
    s.target_foot_body = feetInBody(s.command);
    s.measured_foot_body = s.q.allFinite() ? feetInBody(s.q) :
        Vec34::Constant(std::numeric_limits<double>::quiet_NaN()).eval();
}

void StateSuspendedStance::saveSnapshot() {
    std::optional<Snapshot> sample;
    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        sample.swap(pending_snapshot_);
    }
    if (!sample) return;
    const auto& s = *sample;
    try {
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        const auto path = snapshotDirectory() / ("pose_" + std::to_string(ns) + ".json");
        std::ofstream out(path);
        out.exceptions(std::ios::failbit | std::ios::badbit);
        out.imbue(std::locale::classic());
        out << std::setprecision(12);
        constexpr const char* stages[] = {"align", "lift", "hold", "lower", "restore", "done", "fault"};
        out << "{\n  \"schema\":1,\n  \"ros_stamp_ns\":" << s.ros_ns
            << ",\n  \"stage\":" << std::quoted(stages[static_cast<int>(s.stage)])
            << ",\n  \"selected_pair\":" << std::quoted(s.pair == 0 ? "FR+RL" : "FL+RR")
            << ",\n  \"pitch_target_nose_up_deg\":" << kPitchDeg
            << ",\n  \"roll_target_deg\":0"
            << ",\n  \"entry_heading_rad\":" << s.yaw
            << ",\n  \"base_height_reference_m\":" << s.height
            << ",\n  \"shared_foot_x_shift_m\":" << s.shift
            << ",\n  \"diagonal_lift_m\":" << s.lift
            << ",\n  \"foot_order\":[\"FR\",\"FL\",\"RR\",\"RL\"],\n  \"joint_names\":[";
        for (int j = 0; j < 12; ++j) {
            if (j) out << ',';
            out << std::quoted(joint_names_[j]);
        }
        out << "],\n  \"measured_joint_position_rad\":"; writeVector(out, s.q);
        out << ",\n  \"measured_joint_velocity_rad_s\":"; writeVector(out, s.dq);
        out << ",\n  \"joint_effort_feedback_nm\":"; writeVector(out, s.effort);
        out << ",\n  \"command_joint_position_rad\":"; writeVector(out, s.command);
        out << ",\n  \"fixedstand_joint_reference_rad\":"; writeVector(out, s.fixed_stand);
        out << ",\n  \"joint_kp\":"; writeVector(out, s.kp);
        out << ",\n  \"joint_kd\":"; writeVector(out, s.kd);
        out << ",\n  \"imu_quaternion_wxyz\":"; writeVector(out, s.imu.head<4>());
        out << ",\n  \"imu_gyro_xyz_rad_s\":"; writeVector(out, s.imu.segment<3>(4));
        out << ",\n  \"imu_accel_xyz_m_s2\":"; writeVector(out, s.imu.tail<3>());
        out << ",\n  \"nominal_foot_xyz_in_base_heading_m\":"; writeFeet(out, s.nominal_foot_heading);
        out << ",\n  \"command_foot_xyz_in_base_m\":"; writeFeet(out, s.target_foot_body);
        out << ",\n  \"measured_foot_xyz_in_base_m\":"; writeFeet(out, s.measured_foot_body);
        out << "\n}\n";
        out.close();
        RCLCPP_INFO(ctrl_interfaces_.node->get_logger(), "[SUSPENDED_STANCE] wrote %s", path.c_str());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(ctrl_interfaces_.node->get_logger(), "[SUSPENDED_STANCE] snapshot failed: %s", e.what());
    }
}
