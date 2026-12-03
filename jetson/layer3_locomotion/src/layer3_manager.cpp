#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <string>
#include <vector>

#include "layer3_locomotion/layer3_manager.hpp"

namespace quadruped::locomotion {


void Layer3Node::loadFloats(GaitParams& params) {
    params.period = static_cast<float>(declare_parameter<double>("period", params.period));
    params.dutyFactor = static_cast<float>(declare_parameter<double>("duty_factor", params.dutyFactor));
    params.stepHeight = static_cast<float>(declare_parameter<double>("step_height", params.stepHeight));
    params.maxVx = static_cast<float>(declare_parameter<double>("max_vx", params.maxVx));
    params.maxVy = static_cast<float>(declare_parameter<double>("max_vy", params.maxVy));
    params.maxOmegaZ = static_cast<float>(declare_parameter<double>("max_omega_z", params.maxOmegaZ));
    params.maxLinearAccel = static_cast<float>(declare_parameter<double>("max_linear_accel", params.maxLinearAccel));
    params.maxAngularAccel = static_cast<float>(declare_parameter<double>("max_angular_accel", params.maxAngularAccel));

}


std::array<float, NUM_LEGS> Layer3Node::loadLegValues(const std::string& name, const std::array<float, NUM_LEGS>& defaults) {
    // 1. Struct default → ROS list type
    const std::vector<double> defaultList(defaults.begin(), defaults.end());

    // 2. Declare (returns the YAML list if set, otherwise the default)
    const auto values = declare_parameter<std::vector<double>>(name, defaultList);

    // 3. Check what came back
    if (values.size() != NUM_LEGS) {
        throw std::invalid_argument(name + " must have 4 values (FL, FR, RL, RR), got " +
                                    std::to_string(values.size()));
    }

    // 4. Convert back into the struct type
    std::array<float, NUM_LEGS> result{};
    for (size_t i = 0; i < NUM_LEGS; ++i) {
        result[i] = static_cast<float>(values[i]);
    }
    return result;
}


std::array<Vector3f, NUM_LEGS> Layer3Node::loadLegPositions(const std::string& name, const std::array<Vector3f, NUM_LEGS>& defaults) {
    // 1. Flatten the struct default into 12 numbers
    std::vector<double> defaultList;
    for (const Vector3f& position : defaults) {
        defaultList.push_back(position.x);
        defaultList.push_back(position.y);
        defaultList.push_back(position.z);
    }

    // 2. Declare (returns the YAML list if set, otherwise the default)
    const auto values = declare_parameter<std::vector<double>>(name, defaultList);

    // 3. Check what came back
    if (values.size() != NUM_LEGS * 3) {
        throw std::invalid_argument(name + " must have 12 values (x, y, z for FL, FR, RL, RR), got " +
                                    std::to_string(values.size()));
    }

    // 4. Rebuild one Vector3f per leg from the returned values
    std::array<Vector3f, NUM_LEGS> result{};
    for (size_t i = 0; i < NUM_LEGS; ++i) {
        result[i] = Vector3f{static_cast<float>(values[3 * i]),
                             static_cast<float>(values[3 * i + 1]),
                             static_cast<float>(values[3 * i + 2])};
    }
    return result;
}


void Layer3Node::loadList(GaitParams& params) {
    params.offsets = loadLegValues("offsets", params.offsets);
    params.neutralPositions = loadLegPositions("neutral_positions", params.neutralPositions);
    params.hipPositions = loadLegPositions("hip_positions", params.hipPositions);
}


GaitParams Layer3Node::loadParams() {
    GaitParams params;

    loadFloats(params);
    loadList(params);
    validateGaitParams(params);

    return params;
}


Layer3Node::Layer3Node(const rclcpp::NodeOptions& options) : Node("layer3", options), gait_generator_{loadParams()} {

    const double control_rate_hz = declare_parameter<double>("control_rate_hz", 50.0);
    if (control_rate_hz  <= 0) {
        throw std::invalid_argument("Control Rate must be greater than 0.");
    }

    pub_foot_targets_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/foot_targets", 10);

    sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel",
        10,
        [this](const geometry_msgs::msg::Twist& command)->void{ cmd_vel_callback(command); }
    );

    sub_locomotion_mode_ = this->create_subscription<std_msgs::msg::UInt8>(
        "/locomotion_mode",
        10,
        [this](const std_msgs::msg::UInt8& locomotion_mode)->void{ locomotion_mode_callback(locomotion_mode); }
    );

    control_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / control_rate_hz),
        [this]()->void{ timer_callback(); }
    );
}


geometry_msgs::msg::PoseArray Layer3Node::convert(const FootTargetsArray& targets) const {
    /* PoseArray doesn't support sending velocity
     * pose i = foot i relative to hip i; order FL, FR, RL, RR;
     * meters; REP-103 axes (x forward, y left, z up); orientation unused; velocity and is_stance not sent
     */
    geometry_msgs::msg::PoseArray pose_array;

    pose_array.header.stamp = this->now();
    pose_array.header.frame_id = "hip";

    for (size_t i = 0; i < NUM_LEGS; ++i) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = targets.feet[i].position.x;
        pose.position.y = targets.feet[i].position.y;
        pose.position.z = targets.feet[i].position.z;
        pose_array.poses.push_back(pose);
    }

    return pose_array;
}


void Layer3Node::cmd_vel_callback(const geometry_msgs::msg::Twist& command) {
    current_cmd_vel_ = {static_cast<float>(command.linear.x), static_cast<float>(command.linear.y), static_cast<float>(command.angular.z)};
}


void Layer3Node::locomotion_mode_callback(const std_msgs::msg::UInt8& locomotion_mode) {

    if (locomotion_mode.data > 1) {
        RCLCPP_WARN(this->get_logger(), "Invalid locomotion mode: %d", locomotion_mode.data);
        return;
    }

    if (static_cast<LocomotionMode>(locomotion_mode.data) != active_mode_) {
        gait_generator_.reset();
        active_mode_ = static_cast<LocomotionMode>(locomotion_mode.data);
    }
}


void Layer3Node::timer_callback() {

    float deltaT;
    rclcpp::Time now = this->now();

    if (!last_tick_.has_value()) { deltaT = 0.0f; }
    else { deltaT = static_cast<float>((now - last_tick_.value()).seconds()); }

    deltaT = std::clamp(deltaT, 0.0f, 0.1f);
    last_tick_ = now;

    if (active_mode_ != LocomotionMode::ALGORITHMIC) { return; }

    FootTargetsArray targets = gait_generator_.update(deltaT, current_cmd_vel_);
    pub_foot_targets_->publish(convert(targets));
}


} // namespace quadruped::locomotion
