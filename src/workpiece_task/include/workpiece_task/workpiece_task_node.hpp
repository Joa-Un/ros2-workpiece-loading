#ifndef WORKPIECE_TASK__WORKPIECE_TASK_NODE_HPP_
#define WORKPIECE_TASK__WORKPIECE_TASK_NODE_HPP_

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <custom_msgs/msg/obstacle_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class WorkpieceTaskNode : public rclcpp::Node
{
public:
  WorkpieceTaskNode();

private:
  enum class State
  {
    INITIALIZING_GRIPPER,
    START_APPROACH,
    SEND_PRE_PICK,
    WAIT_PRE_PICK,
    SWITCH_TO_ADMITTANCE_FOR_PICK,
    START_PICK,
    PICK,
    CLOSING_GRIPPER,
    SWITCH_TO_POTENTIAL_FIELD_AFTER_PICK,
    SEND_PICK_RETREAT,
    WAIT_PICK_RETREAT,
    SEND_PRE_PLACE,
    WAIT_PRE_PLACE,
    WAIT_PRE_INSERT,
    SWITCH_TO_ADMITTANCE,
    START_PLACE,
    PLACE,
    OPENING_GRIPPER,
    SWITCH_TO_POTENTIAL_FIELD_FOR_NEXT_PICK,
    SEND_NEXT_PRE_PICK,
    DONE,
    ERROR
  };

  std::string frame_id_;
  std::string tip_link_;
  std::string goal_topic_;
  std::string goal_reached_topic_;
  std::string obstacles_topic_;
  std::string gripper_topic_;
  std::string wrench_topic_;
  std::string switch_service_;
  std::string approach_controller_;
  std::string admittance_controller_;
  std::string finger_joint_1_;
  std::string finger_joint_2_;

  double tray_x_{0.45};
  double tray_y_{-0.18};
  double tray_z_{0.90};
  double workpiece_x_{0.68};
  double workpiece_y_{0.18};
  double workpiece_z_{0.90};
  double pick_height_{1.00};
  double pre_pick_height_{1.15};
  double pre_place_height_{1.18};
  double pre_insert_height_{0.985};
  double insert_height_{0.90};
  double gripper_settle_time_{0.8};
  double insertion_speed_{0.0025};
  double gripper_position_tolerance_{0.002};
  double gripper_closed_threshold_{0.020};
  double gripper_confirmation_timeout_{8.0};
  double gripper_command_repeat_interval_{0.5};
  double insertion_timeout_{45.0};
  double insertion_position_tolerance_{0.005};
  double max_insertion_force_{20.0};
  int slot_index_{0};
  std::vector<double> pick_quaternion_;
  std::vector<double> place_quaternion_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_publisher_;
  rclcpp::Publisher<custom_msgs::msg::ObstacleArray>::SharedPtr obstacle_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gripper_publisher_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr goal_reached_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_subscriber_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscriber_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  using SwitchController = controller_manager_msgs::srv::SwitchController;
  rclcpp::Client<SwitchController>::SharedPtr switch_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  State state_{State::INITIALIZING_GRIPPER};
  bool switch_pending_{false};
  bool goal_armed_{false};
  bool goal_reached_{false};
  bool tcp_pose_received_{false};
  bool wrench_received_{false};
  bool finger_state_received_{false};
  bool gripper_target_confirmed_{false};
  bool commanded_gripper_closed_{false};
  bool gripper_command_sent_{false};
  double finger_position_1_{0.0};
  double finger_position_2_{0.0};
  double current_tcp_z_{0.0};
  double measured_force_norm_{0.0};
  double insertion_target_z_{0.0};

  geometry_msgs::msg::PoseStamped current_goal_;
  rclcpp::Time last_goal_publish_{0, 0, RCL_ROS_TIME};
  rclcpp::Time state_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_gripper_command_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_insertion_publish_{0, 0, RCL_ROS_TIME};

  static std::array<double, 2> slot_offset(int index);
  geometry_msgs::msg::PoseStamped make_pose(
    double x, double y, double z, const std::vector<double> & quaternion) const;
  void send_goal(const geometry_msgs::msg::PoseStamped & goal, State wait_state);
  void publish_current_goal();
  bool is_waiting_for_goal() const;
  bool gripper_at_target(bool close) const;
  void goal_reached_callback(const std_msgs::msg::Bool::SharedPtr msg);
  void update_tcp_pose();
  void wrench_callback(const geometry_msgs::msg::WrenchStamped::SharedPtr msg);
  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void switch_controllers(
    const std::vector<std::string> & start,
    const std::vector<std::string> & stop,
    State next_state);
  void command_gripper(bool close);
  void step();
  void add_box(
    custom_msgs::msg::ObstacleArray & array, const std::string & name,
    double x, double y, double z, double sx, double sy, double sz);
  void publish_obstacle_map();
};

#endif  // WORKPIECE_TASK__WORKPIECE_TASK_NODE_HPP_
