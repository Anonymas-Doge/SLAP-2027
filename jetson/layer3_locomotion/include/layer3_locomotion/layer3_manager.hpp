#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include <optional>

#include "layer3_locomotion/gait/gait_generator.hpp"
#include "layer3_locomotion/gait/gait_params.hpp"
#include "layer3_locomotion/quadruped_types.hpp"

namespace quadruped::locomotion {


class Layer3Node : public rclcpp::Node {

public:
    explicit Layer3Node(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:

    // ROS 2 Subscriptions
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_locomotion_mode_;

    // ROS 2 Publishers
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_foot_targets_;

    // Main Control Loop Timer (Set by control parameter)
    rclcpp::TimerBase::SharedPtr control_timer_;

    // Subscriber Callback
    void cmd_vel_callback(const geometry_msgs::msg::Twist& command);
    void locomotion_mode_callback(const std_msgs::msg::UInt8& locomotion_mode);

    // Control Loop Callback
    void timer_callback();

    // FootTargetsArray to PoseArray Conversion
    geometry_msgs::msg::PoseArray convert(const FootTargetsArray& targets)const ;

    // Load Params
    GaitParams loadParams();
    void loadFloats(GaitParams& params);
    void loadList(GaitParams& params);
    std::array<float, NUM_LEGS> loadLegValues(const std::string& name, const std::array<float, NUM_LEGS>& defaults);
    std::array<Vector3f, NUM_LEGS> loadLegPositions(const std::string& name, const std::array<Vector3f, NUM_LEGS>& defaults);

    // Inputs
    Twist2D current_cmd_vel_;
    LocomotionMode active_mode_{LocomotionMode::ALGORITHMIC};

    // Time
    std::optional<rclcpp::Time> last_tick_;

    // Gait Generator
    GaitGenerator gait_generator_;



    /***** Next Quarter Layer 3B Neural Gait *****/

    // rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joint_targets_;
    // rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    // rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_states_;
    // ImuData latest_imu_;
    // JointState latest_joint_state_;
    // std::array<float, NUM_JOINTS> previous_actions_{0.0f};

    // #include <sensor_msgs/msg/imu.hpp>
    // #include <sensor_msgs/msg/joint_state.hpp>
};


} // namespace quadruped::locomotion