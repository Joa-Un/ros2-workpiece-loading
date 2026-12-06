
    
  
#ifndef WORKPIECE_CONTROL_POTENTIAL_FIELD_CONTROLLER_HPP_
#define WORKPIECE_CONTROL_POTENTIAL_FIELD_CONTROLLER_HPP_

#include "franka_kdl/robot_constants.hpp"
#include "franka_kdl/solver.hpp"

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/bool.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <urdf/model.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <custom_msgs/msg/obstacle_array.hpp>

#include <kdl/chain.hpp>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/jntspaceinertiamatrix.hpp>
#include <kdl/tree.hpp>

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace workpiece_control {

class PotentialFieldController : public controller_interface::ControllerInterface {
 public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

 private:
  struct JointLimit { double lower{0.0}; double upper{0.0}; };

  std::string robot_description_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> command_interface_types_;
  std::vector<std::string> state_interface_types_;
  std::vector<double> p_gains_;
  std::vector<double> d_gains_;
  std::string root_link_{"base"};
  std::string tip_link_{"fr3_link8"};

  KDL::Tree tree_;
  KDL::Chain chain_;
  std::unique_ptr<Solver> solver_;
  std::array<JointLimit, NUM_JOINTS> joint_limits_{};

  Vector7d position_interface_vals_{Vector7d::Zero()};
  Vector7d velocity_interface_vals_{Vector7d::Zero()};
  Vector7d tau_{Vector7d::Zero()};
  Vector7d tau_att_{Vector7d::Zero()};
  Vector7d tau_rep_{Vector7d::Zero()};
  Vector7d tau_rep_limits_{Vector7d::Zero()};
  Vector7d tau_rep_obstacles_{Vector7d::Zero()};
  Vector7d q_{Vector7d::Zero()};
  Vector7d q_dot_{Vector7d::Zero()};
  Vector7d q_dot_cmd_{Vector7d::Zero()};
  Vector7d e_dot_{Vector7d::Zero()};
  Vector7d u_{Vector7d::Zero()};
  Vector7d G_{Vector7d::Zero()};
  Vector7d C_{Vector7d::Zero()};
  Eigen::Matrix<double, NUM_JOINTS, NUM_JOINTS> M_{Eigen::Matrix<double, NUM_JOINTS, NUM_JOINTS>::Zero()};
  Eigen::Matrix<double, NUM_TASK, NUM_JOINTS> J_{Eigen::Matrix<double, NUM_TASK, NUM_JOINTS>::Zero()};
  Eigen::Matrix<double, NUM_JOINTS, NUM_TASK> J_pinv_{Eigen::Matrix<double, NUM_JOINTS, NUM_TASK>::Zero()};
  Vector6d xd_dot_{Vector6d::Zero()};
  Vector6d xe_{Vector6d::Zero()};
  Vector6d Kp_{Vector6d::Ones()};
  Vector7d Kd_{Vector7d::Ones()};
  Eigen::Matrix<double, NUM_JOINTS, NUM_JOINTS> B_{Eigen::Matrix<double, NUM_JOINTS, NUM_JOINTS>::Identity()};

  KDL::JntArray q_kdl_;
  KDL::JntArray q_dot_kdl_;
  KDL::JntSpaceInertiaMatrix M_kdl_ = KDL::JntSpaceInertiaMatrix(NUM_JOINTS);
  KDL::JntArray G_kdl_ = KDL::JntArray(NUM_JOINTS);
  KDL::JntArray C_kdl_ = KDL::JntArray(NUM_JOINTS);
  KDL::Jacobian J_kdl_ = KDL::Jacobian(NUM_JOINTS);
  KDL::Frame x_kdl_;
  KDL::Frame xd_kdl_;
  KDL::Twist xe_kdl_;

  double k_rep_{0.001};
  double Q_star_joints_{0.04};
  double Q_star_spheres_{0.02};
  double Q_star_box_{0.02}; 
  double elapsed_time_{0.0};
  double max_linear_speed_{0.10};
  double max_angular_speed_{0.40};
  double max_joint_velocity_{0.35};
  double max_joint_acceleration_{0.5};

  Vector7d q_dot_cmd_prev_{Vector7d::Zero()};
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_subscriber_;
  rclcpp::Subscription<custom_msgs::msg::ObstacleArray>::SharedPtr init_obstacle_subscriber_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr sub_obj_pose_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>> goal_reached_publisher_;
  std::atomic<bool> goal_active_{false};
  realtime_tools::RealtimeBuffer<std::shared_ptr<KDL::Frame>> rt_goal_pose_buffer_;
  realtime_tools::RealtimeBuffer<std::vector<custom_msgs::msg::Obstacle>> rt_obstacles_;
  std::unordered_map<std::string, custom_msgs::msg::Obstacle> obstacle_map_;

  void updateJointStates();
  void updateKDLJointStates();
  void resetForces();
  void calculateAttractiveTorque(double dt);
  void calculateJointLimitRepulsion();
  std::vector<KDL::Vector> getCollisionPoints();
  void calculateObstacleRepulsion(const std::vector<KDL::Vector>& collision_points);
  void goal_pose_callback(const std::shared_ptr<geometry_msgs::msg::PoseStamped> msg);
  void init_obstacle_callback(const custom_msgs::msg::ObstacleArray msg);
  void object_pose_callback(const tf2_msgs::msg::TFMessage& msg);
  void publish_markers();
  void kdl_chain_error_print();
  void kdl_chain_success_print();
};

}  // namespace workpiece_control
#endif

