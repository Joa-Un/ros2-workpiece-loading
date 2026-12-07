#include "workpiece_task/workpiece_task_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <custom_msgs/msg/obstacle.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/time.h>
#include <tf2/exceptions.h>

using namespace std::chrono_literals;

WorkpieceTaskNode::WorkpieceTaskNode()
  : Node("workpiece_task")
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "base");
    tip_link_ = declare_parameter<std::string>("tip_link", "fr3_hand_tcp");
    goal_topic_ = declare_parameter<std::string>("goal_topic", "/goal_pose");
    goal_reached_topic_ = declare_parameter<std::string>("goal_reached_topic", "/goal_reached");
    obstacles_topic_ = declare_parameter<std::string>("obstacles_topic", "/obstacles");
    gripper_topic_ = declare_parameter<std::string>(
      "gripper_topic", "/gripper_controller/commands");
    wrench_topic_ = declare_parameter<std::string>(
      "wrench_topic", "/sensor_joint/force_torque/fake");
    switch_service_ = declare_parameter<std::string>(
      "switch_service", "/controller_manager/switch_controller");

    approach_controller_ = declare_parameter<std::string>(
      "approach_controller", "potential_field_controller");
    admittance_controller_ = declare_parameter<std::string>(
      "admittance_controller", "admittance_controller");

    tray_x_ = declare_parameter<double>("tray_x", 0.45);
    tray_y_ = declare_parameter<double>("tray_y", -0.18);
    tray_z_ = declare_parameter<double>("tray_z", 0.90);
    workpiece_x_ = declare_parameter<double>("workpiece_x", 0.68);
    workpiece_y_ = declare_parameter<double>("workpiece_y", 0.18);
    workpiece_z_ = declare_parameter<double>("workpiece_z", 0.90);

    slot_index_ = declare_parameter<int>("rod_slot_index", 0);
    pick_height_ = declare_parameter<double>("pick_height", 1.00);
    pre_pick_height_ = declare_parameter<double>("pre_pick_height", 1.15);
    pre_place_height_ = declare_parameter<double>("pre_place_height", 1.18);
    pre_insert_height_ = declare_parameter<double>("pre_insert_height", 0.985);
    insert_height_ = declare_parameter<double>("insert_height", 0.90);

    gripper_settle_time_ = declare_parameter<double>("gripper_settle_time", 0.8);
    insertion_speed_ = declare_parameter<double>("insertion_speed", 0.0025);
    insertion_timeout_ = declare_parameter<double>("insertion_timeout", 45.0);
    insertion_position_tolerance_ = declare_parameter<double>(
      "insertion_position_tolerance", 0.005);
    max_insertion_force_ = declare_parameter<double>("max_insertion_force", 20.0);

    finger_joint_1_ = declare_parameter<std::string>(
      "finger_joint_1", "fr3_finger_joint1");
    finger_joint_2_ = declare_parameter<std::string>(
      "finger_joint_2", "fr3_finger_joint2");
    gripper_position_tolerance_ = declare_parameter<double>(
      "gripper_position_tolerance", 0.002);
    gripper_closed_threshold_ = declare_parameter<double>(
      "gripper_closed_threshold", 0.020);
    gripper_confirmation_timeout_ = declare_parameter<double>(
      "gripper_confirmation_timeout", 8.0);
    gripper_command_repeat_interval_ = declare_parameter<double>(
      "gripper_command_repeat_interval", 0.5);

    pick_quaternion_ = declare_parameter<std::vector<double>>(
      "pick_quaternion", std::vector<double>{1.0, 0.0, 0.0, 0.0});
    place_quaternion_ = declare_parameter<std::vector<double>>(
      "place_quaternion", std::vector<double>{1.0, 0.0, 0.0, 0.0});

    if (slot_index_ < 0 || slot_index_ > 7) {
      RCLCPP_WARN(get_logger(), "rod_slot_index must be 0..7; using slot 0");
      slot_index_ = 0;
    }
    if (pick_quaternion_.size() != 4 || place_quaternion_.size() != 4) {
      throw std::runtime_error("pick_quaternion and place_quaternion must be [x,y,z,w]");
    }
    if (insertion_speed_ <= 0.0 || insertion_timeout_ <= 0.0 ||
      insertion_position_tolerance_ <= 0.0 || max_insertion_force_ <= 0.0)
    {
      throw std::runtime_error("Timeout, position tolerance and force limit must be positive");
    }

    goal_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      goal_topic_, rclcpp::QoS(10).reliable());
    tcp_position_publisher_ = create_publisher<geometry_msgs::msg::PointStamped>(
      "/tcp_position", rclcpp::QoS(10).reliable());
    obstacle_publisher_ = create_publisher<custom_msgs::msg::ObstacleArray>(
      obstacles_topic_, rclcpp::QoS(1).reliable().transient_local());
    gripper_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      gripper_topic_, rclcpp::QoS(10).reliable());

    goal_reached_subscriber_ = create_subscription<std_msgs::msg::Bool>(
      goal_reached_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&WorkpieceTaskNode::goal_reached_callback, this, std::placeholders::_1));

    wrench_subscriber_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
      wrench_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&WorkpieceTaskNode::wrench_callback, this, std::placeholders::_1));

    joint_state_subscriber_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      std::bind(&WorkpieceTaskNode::joint_state_callback, this, std::placeholders::_1));

    switch_client_ = create_client<controller_manager_msgs::srv::SwitchController>(
      switch_service_);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    publish_obstacle_map();

    state_ = State::INIT;
    timer_ = create_wall_timer(100ms, std::bind(&WorkpieceTaskNode::step, this));

    const auto slot = slot_offset(slot_index_);
    RCLCPP_INFO(
      get_logger(),
      "Workpiece task started at slot %d of 8; approach controller '%s', insertion controller '%s'",
      slot_index_ + 1, approach_controller_.c_str(), admittance_controller_.c_str());
    RCLCPP_INFO(
      get_logger(), "Pick target: (%.3f, %.3f, %.3f)",
      tray_x_ + slot[0], tray_y_ + slot[1], pick_height_);
  }

std::array<double, 2> WorkpieceTaskNode::slot_offset(int index)
  {
    static constexpr std::array<double, 4> x_offsets{
      -0.105, -0.035, 0.035, 0.105};
    const int row = index / 4;
    const int column = index % 4;
    return {x_offsets[static_cast<std::size_t>(column)], row == 0 ? -0.040 : 0.040};
  }

geometry_msgs::msg::PoseStamped WorkpieceTaskNode::make_pose(
    double x, double y, double z, const std::vector<double> & quaternion) const
  {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id = frame_id_;
    msg.pose.position.x = x;
    msg.pose.position.y = y;
    msg.pose.position.z = z;
    msg.pose.orientation.x = quaternion[0];
    msg.pose.orientation.y = quaternion[1];
    msg.pose.orientation.z = quaternion[2];
    msg.pose.orientation.w = quaternion[3];
    return msg;
  }

void WorkpieceTaskNode::send_goal(const geometry_msgs::msg::PoseStamped & goal, State wait_state)
  {
    current_goal_ = goal;
    current_goal_.header.stamp = now();
    state_ = wait_state;
    goal_armed_ = false;
    goal_reached_ = false;
    publish_current_goal();
  }

void WorkpieceTaskNode::publish_current_goal()
  {
    current_goal_.header.stamp = now();
    goal_publisher_->publish(current_goal_);
    last_goal_publish_ = now();
  }

bool WorkpieceTaskNode::is_waiting_for_goal() const
{
    return state_ == State::MOVE_TO_PICK ||
           state_ == State::MOVE_TO_PLACE;
}

void WorkpieceTaskNode::goal_reached_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    // The potential-field controller publishes false when it accepts a target,
    // then true when the TCP reaches that target.
    if (!msg->data) {
      goal_armed_ = true;
      goal_reached_ = false;
    } else if (goal_armed_) {
      goal_reached_ = true;
    }
  }

void WorkpieceTaskNode::update_tcp_pose()
{
  try {
    // Get the TCP transform relative to the robot base.
    const auto transform = tf_buffer_->lookupTransform(
      frame_id_, tip_link_, tf2::TimePointZero);

    current_tcp_x_ = transform.transform.translation.x;
    current_tcp_y_ = transform.transform.translation.y;
    current_tcp_z_ = transform.transform.translation.z;
    tcp_pose_received_ = true;

    // Publish the actual TCP position for PlotJuggler.
    geometry_msgs::msg::PointStamped tcp_position;
    tcp_position.header = transform.header;
    tcp_position.point.x = transform.transform.translation.x;
    tcp_position.point.y = transform.transform.translation.y;
    tcp_position.point.z = transform.transform.translation.z;

    tcp_position_publisher_->publish(tcp_position);
  } catch (const tf2::TransformException & ex) {
    tcp_pose_received_ = false;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Could not get TCP transform: %s", ex.what());
  }
}

void WorkpieceTaskNode::wrench_callback(const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
  {
    const auto & force = msg->wrench.force;
    measured_force_norm_ = std::sqrt(
      force.x * force.x + force.y * force.y + force.z * force.z);
    wrench_received_ = true;
  }

void WorkpieceTaskNode::joint_state_callback(
    const sensor_msgs::msg::JointState::SharedPtr msg)
{
    bool found_first = false;
    bool found_second = false;

    for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      if (msg->name[i] == finger_joint_1_) {
        finger_position_1_ = msg->position[i];
        found_first = true;
      } else if (msg->name[i] == finger_joint_2_) {
        finger_position_2_ = msg->position[i];
        found_second = true;
      }
    }

    finger_state_received_ = found_first && found_second;
}

bool WorkpieceTaskNode::gripper_at_target(bool close) const
{
    if (!finger_state_received_) {
      return false;
    }

    if (close) {
      // A rod can physically prevent the fingers from reaching exactly zero.
      // Treat both fingers entering the configured near-closed range as a
      // confirmed grasp instead of requiring an empty-gripper endpoint.
      return finger_position_1_ <= gripper_closed_threshold_ &&
             finger_position_2_ <= gripper_closed_threshold_;
    }

    const double open_target = 0.04;
    return std::abs(finger_position_1_ - open_target) <= gripper_position_tolerance_ &&
           std::abs(finger_position_2_ - open_target) <= gripper_position_tolerance_;
}

void WorkpieceTaskNode::switch_controllers(
    const std::vector<std::string> & start,
    const std::vector<std::string> & stop,
    State next_state)
  {
    if (switch_pending_) {
      return;
    }
    if (!switch_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Waiting for controller-manager switch service '%s'", switch_service_.c_str());
      return;
    }

    auto request = std::make_shared<SwitchController::Request>();
    request->start_controllers = start;
    request->stop_controllers = stop;
    request->strictness = SwitchController::Request::STRICT;
    request->start_asap = false;
    request->timeout.sec = 2;
    request->timeout.nanosec = 0;

    switch_pending_ = true;
    RCLCPP_INFO(get_logger(), "Requesting controller switch (start: %zu, stop: %zu)",
      start.size(), stop.size());

    switch_client_->async_send_request(
      request,
      [this, next_state](rclcpp::Client<SwitchController>::SharedFuture future) {
        switch_pending_ = false;
        try {
          const auto response = future.get();
          if (!response->ok) {
            RCLCPP_ERROR(get_logger(), "Controller switch request failed");
            state_ = State::ERROR;
            return;
          }
          state_ = next_state;
          RCLCPP_INFO(get_logger(), "Controller switch completed");
        } catch (const std::exception & e) {
          RCLCPP_ERROR(get_logger(), "Controller switch service exception: %s", e.what());
          state_ = State::ERROR;
        }
      });
  }

void WorkpieceTaskNode::command_gripper(bool close)
  {
    std_msgs::msg::Float64MultiArray command;
    const double finger_position = close ? 0.0 : 0.04;
    command.data = {finger_position, finger_position};
    gripper_publisher_->publish(command);
    commanded_gripper_closed_ = close;
    gripper_command_sent_ = true;
    gripper_target_confirmed_ = false;
    last_gripper_command_ = now();
    RCLCPP_INFO(
      get_logger(), "Gripper command: %s (target %.3f, %.3f)",
      close ? "CLOSE" : "OPEN", finger_position, finger_position);
  }

void WorkpieceTaskNode::step()
{
    update_tcp_pose();

    const auto slot = slot_offset(slot_index_);
    const double pick_x = tray_x_ + slot[0];
    const double pick_y = tray_y_ + slot[1];

    // Keep retrying a target until the potential-field controller acknowledges it.
    if (is_waiting_for_goal() && !goal_armed_ &&
        (now() - last_goal_publish_).seconds() > 0.5)
    {
        publish_current_goal();
    }

    // Shared gradual vertical movement logic for pickup and insertion.
    auto lower_towards = [this](double target_height, const char * label) -> bool {
        if ((now() - state_start_).seconds() > insertion_timeout_) {
            RCLCPP_ERROR(get_logger(), "%s movement timed out", label);
            state_ = State::ERROR;
            return false;
        }

        if (wrench_received_ && measured_force_norm_ > max_insertion_force_) {
            RCLCPP_ERROR(
                get_logger(), "%s aborted: measured force %.2f N exceeds limit %.2f N",
                label, measured_force_norm_, max_insertion_force_);
            state_ = State::ERROR;
            return false;
        }

        const double dt = (now() - last_insertion_publish_).seconds();
        if (dt >= 0.1 && insertion_target_z_ > target_height) {
            insertion_target_z_ = std::max(
                target_height, insertion_target_z_ - insertion_speed_ * dt);
            current_goal_.pose.position.z = insertion_target_z_;
            publish_current_goal();
            last_insertion_publish_ = now();
        }

        return insertion_target_z_ <= target_height + 1e-6 &&
               tcp_pose_received_ &&
               current_tcp_z_ <= target_height + insertion_position_tolerance_;
    };

    // Gradually raise the TCP while the admittance controller remains active.
    auto raise_towards = [this](double target_height, const char * label) -> bool {
        if ((now() - state_start_).seconds() > insertion_timeout_) {
            RCLCPP_ERROR(get_logger(), "%s movement timed out", label);
            state_ = State::ERROR;
            return false;
        }

        const double dt = (now() - last_insertion_publish_).seconds();
        if (dt >= 0.1 && insertion_target_z_ < target_height) {
            insertion_target_z_ = std::min(
                target_height, insertion_target_z_ + insertion_speed_ * dt);
            current_goal_.pose.position.z = insertion_target_z_;
            publish_current_goal();
            last_insertion_publish_ = now();
        }

        return insertion_target_z_ >= target_height - 1e-6 &&
               tcp_pose_received_ &&
               current_tcp_z_ >= target_height - insertion_position_tolerance_;
    };

    switch (state_) {
      case State::INIT:
        if (!gripper_command_sent_) {
            command_gripper(false);
            state_start_ = now();
            RCLCPP_INFO(get_logger(), "Opening gripper before starting task");
        } else if (!gripper_target_confirmed_ && gripper_at_target(false)) {
            gripper_target_confirmed_ = true;
            state_start_ = now();
            RCLCPP_INFO(get_logger(), "Initial gripper opening confirmed; waiting to settle");
        } else if (gripper_target_confirmed_ &&
                   (now() - state_start_).seconds() >= gripper_settle_time_) {
            state_ = State::MOVE_TO_PICK;
        } else if (!gripper_target_confirmed_ &&
                   (now() - state_start_).seconds() > gripper_confirmation_timeout_) {
            RCLCPP_ERROR(get_logger(), "Timed out waiting for initial gripper opening");
            state_ = State::ERROR;
        } else if (!gripper_target_confirmed_ &&
                   (now() - last_gripper_command_).seconds() >= gripper_command_repeat_interval_) {
            command_gripper(false);
        }
        break;

      case State::MOVE_TO_PICK:
        // First move above the rod. After reaching it, switch to admittance.
        if (!goal_sent_) {
            send_goal(
                make_pose(pick_x, pick_y, pre_pick_height_, pick_quaternion_),
                State::MOVE_TO_PICK);
            goal_sent_ = true;
        } else if (goal_armed_ && goal_reached_) {
            // The robot has reached pre-pick. Switch to admittance before opening.
            gripper_command_sent_ = false;
            gripper_target_confirmed_ = false;
            switch_controllers(
                {admittance_controller_}, {approach_controller_}, State::OPEN_BEFORE_PICK);
        }
        break;

      case State::OPEN_BEFORE_PICK:
        if (!gripper_command_sent_) {
            command_gripper(false);
            state_start_ = now();
        } else if (!gripper_target_confirmed_ && gripper_at_target(false)) {
            gripper_target_confirmed_ = true;
            state_start_ = now();
            RCLCPP_INFO(get_logger(), "Gripper open at pre-pick; waiting to settle");
        } else if (!gripper_target_confirmed_ &&
                   (now() - state_start_).seconds() > gripper_confirmation_timeout_) {
            RCLCPP_ERROR(get_logger(), "Timed out waiting for gripper to open at pre-pick");
            state_ = State::ERROR;
        } else if (!gripper_target_confirmed_ &&
                   (now() - last_gripper_command_).seconds() >= gripper_command_repeat_interval_) {
            command_gripper(false);
        }

        if (gripper_target_confirmed_ &&
            (now() - state_start_).seconds() >= gripper_settle_time_) {
            vertical_motion_started_ = false;
            state_ = State::PICK;
            RCLCPP_INFO(get_logger(), "Gripper opening complete; starting pickup lowering");
        }
        break;

      case State::PICK:
        if (!vertical_motion_started_) {
            insertion_target_z_ = pre_pick_height_;
            current_goal_ = make_pose(
                pick_x, pick_y, insertion_target_z_, pick_quaternion_);
            publish_current_goal();
            state_start_ = now();
            last_insertion_publish_ = now();
            wrench_received_ = false;
            tcp_pose_received_ = false;
            vertical_motion_started_ = true;
            RCLCPP_INFO(get_logger(), "Lowering towards rod at z=%.3f", pick_height_);
        }

        if (lower_towards(pick_height_, "Pickup")) {
            vertical_motion_started_ = false;
            command_gripper(true);
            state_start_ = now();
            state_ = State::CLOSE_GRIPPER;
            RCLCPP_INFO(get_logger(), "Pickup height reached; closing gripper");
        }
        break;

      case State::CLOSE_GRIPPER:
        if (!gripper_target_confirmed_ && gripper_at_target(true)) {
            gripper_target_confirmed_ = true;
            state_start_ = now();
            RCLCPP_INFO(get_logger(), "Gripper closed; waiting before moving");
        } else if (!gripper_target_confirmed_ &&
                   (now() - state_start_).seconds() > gripper_confirmation_timeout_) {
            RCLCPP_ERROR(get_logger(), "Timed out waiting for gripper to close");
            state_ = State::ERROR;
            break;
        }

        if (gripper_target_confirmed_ &&
            (now() - state_start_).seconds() >= gripper_settle_time_) {
            // Keep admittance active while rising vertically back to pre-pick.
            vertical_motion_started_ = false;
            state_ = State::RETRACT;
        } else if (!gripper_target_confirmed_ &&
                   (now() - last_gripper_command_).seconds() >= gripper_command_repeat_interval_) {
            command_gripper(true);
        }
        break;

      case State::RETRACT:
        if (!vertical_motion_started_) {
            insertion_target_z_ = pick_height_;
            current_goal_ = make_pose(
                pick_x, pick_y, insertion_target_z_, pick_quaternion_);
            publish_current_goal();
            state_start_ = now();
            last_insertion_publish_ = now();
            vertical_motion_started_ = true;
            RCLCPP_INFO(get_logger(), "Raising rod back to pre-pick height");
        }

        if (raise_towards(pre_pick_height_, "Pickup retraction")) {
            vertical_motion_started_ = false;
            goal_sent_ = false;
            switch_controllers(
                {approach_controller_}, {admittance_controller_}, State::MOVE_TO_PLACE);
        }
        break;

      case State::MOVE_TO_PLACE:
        // Potential-field motion ends at the pre-place height.
        if (!goal_sent_) {
            send_goal(
                make_pose(workpiece_x_, workpiece_y_, pre_place_height_, place_quaternion_),
                State::MOVE_TO_PLACE);
            goal_sent_ = true;
        } else if (goal_armed_ && goal_reached_) {
            vertical_motion_started_ = false;
            switch_controllers(
                {admittance_controller_}, {approach_controller_}, State::PLACE);
        }
        break;

      case State::PLACE:
        if (!vertical_motion_started_) {
            insertion_target_z_ = pre_place_height_;
            current_goal_ = make_pose(
                workpiece_x_, workpiece_y_, insertion_target_z_, place_quaternion_);
            publish_current_goal();
            state_start_ = now();
            last_insertion_publish_ = now();
            wrench_received_ = false;
            tcp_pose_received_ = false;
            vertical_motion_started_ = true;
            RCLCPP_INFO(get_logger(), "Lowering rod into workpiece at z=%.3f", insert_height_);
        }

        if (lower_towards(insert_height_, "Placement")) {
            vertical_motion_started_ = false;
            command_gripper(false);
            state_start_ = now();
            state_ = State::OPEN_GRIPPER;
            RCLCPP_INFO(get_logger(), "Insertion height reached; opening gripper");
        }
        break;

      case State::OPEN_GRIPPER:
        if (!gripper_target_confirmed_ && gripper_at_target(false)) {
            gripper_target_confirmed_ = true;
            state_start_ = now();
            RCLCPP_INFO(get_logger(), "Gripper open; waiting before moving");
        } else if (!gripper_target_confirmed_ &&
                   (now() - state_start_).seconds() > gripper_confirmation_timeout_) {
            RCLCPP_ERROR(get_logger(), "Timed out waiting for gripper to open");
            state_ = State::ERROR;
            break;
        }

        if (gripper_target_confirmed_ &&
            (now() - state_start_).seconds() >= gripper_settle_time_) {
            // Keep admittance active while lifting away from the workpiece.
            vertical_motion_started_ = false;
            state_ = State::PLACE_RETRACT;
        } else if (!gripper_target_confirmed_ &&
                   (now() - last_gripper_command_).seconds() >= gripper_command_repeat_interval_) {
            command_gripper(false);
        }
        break;

      case State::PLACE_RETRACT:
        if (!vertical_motion_started_) {
            insertion_target_z_ = insert_height_;
            current_goal_ = make_pose(
                workpiece_x_, workpiece_y_, insertion_target_z_, place_quaternion_);
            publish_current_goal();
            state_start_ = now();
            last_insertion_publish_ = now();
            vertical_motion_started_ = true;
            RCLCPP_INFO(get_logger(), "Raising TCP back to pre-place height");
        }

        if (raise_towards(pre_place_height_, "Placement retraction")) {
            vertical_motion_started_ = false;
            goal_sent_ = false;
            switch_controllers(
                {approach_controller_}, {admittance_controller_}, State::NEXT_ROD);
        }
        break;

      case State::NEXT_ROD:
        if (slot_index_ >= 7) {
            state_ = State::DONE;
            RCLCPP_INFO(get_logger(), "All 8 rods have been placed");
            break;
        }
        ++slot_index_;
        goal_sent_ = false;
        pre_insert_sent_ = false;
        vertical_motion_started_ = false;
        gripper_command_sent_ = false;
        gripper_target_confirmed_ = false;
        state_ = State::MOVE_TO_PICK;
        RCLCPP_INFO(get_logger(), "Starting pickup of rod %d of 8", slot_index_ + 1);
        break;

      case State::DONE:
        break;

      case State::ERROR:
        // Keep the active controller available for inspection.
        break;
    }
}

void WorkpieceTaskNode::add_box(
    custom_msgs::msg::ObstacleArray & array, const std::string & name,
    double x, double y, double z, double sx, double sy, double sz)
  {
    custom_msgs::msg::Obstacle obstacle;
    obstacle.name = name;
    obstacle.shape_type = custom_msgs::msg::Obstacle::BOX;
    obstacle.position.x = x;
    obstacle.position.y = y;
    obstacle.position.z = z;
    obstacle.orientation.x = 0.0;
    obstacle.orientation.y = 0.0;
    obstacle.orientation.z = 0.0;
    obstacle.orientation.w = 1.0;
    obstacle.box_size = {sx, sy, sz};
    array.obstacles.push_back(obstacle);
  }

void WorkpieceTaskNode::publish_obstacle_map()
  {
    custom_msgs::msg::ObstacleArray array;
    array.header.frame_id = frame_id_;
    array.header.stamp = now();

    // Workbench tabletop: SDF pose (0.95, 0, 0), local top centre z=0.86.
    add_box(array, "workbench_top", 0.95, 0.0, 0.86, 1.35, 1.15, 0.08);

    // Tray floor and three outer walls.
    add_box(array, "tray_floor", tray_x_, tray_y_, tray_z_ + 0.005, 0.30, 0.18, 0.01);
    add_box(array, "tray_left_wall", tray_x_, tray_y_ - 0.085, tray_z_ + 0.0275,
      0.30, 0.01, 0.045);
    add_box(array, "tray_right_wall", tray_x_, tray_y_ + 0.085, tray_z_ + 0.0275,
      0.30, 0.01, 0.045);
    add_box(array, "tray_back_wall", tray_x_ + 0.145, tray_y_, tray_z_ + 0.0275,
      0.01, 0.18, 0.045);

    // Four guide walls around each of the eight rod slots.
    static constexpr std::array<double, 4> x_offsets{
      -0.105, -0.035, 0.035, 0.105};
    for (int row = 0; row < 2; ++row) {
      const double y_offset = row == 0 ? -0.040 : 0.040;
      for (int column = 0; column < 4; ++column) {
        const double x = tray_x_ + x_offsets[static_cast<std::size_t>(column)];
        const double y = tray_y_ + y_offset;
        const double z = tray_z_ + 0.0225;
        const std::string prefix = "slot_" + std::to_string(row * 4 + column + 1);
        add_box(array, prefix + "_y_neg", x, y - 0.0095, z, 0.024, 0.005, 0.025);
        add_box(array, prefix + "_y_pos", x, y + 0.0095, z, 0.024, 0.005, 0.025);
        add_box(array, prefix + "_x_neg", x - 0.0095, y, z, 0.005, 0.014, 0.025);
        add_box(array, prefix + "_x_pos", x + 0.0095, y, z, 0.005, 0.014, 0.025);
      }
    }

    // Four bars around the central vertical hole, leaving the hole itself free.
    const double workpiece_top_centre = workpiece_z_ + 0.030;
    add_box(array, "workpiece_north", workpiece_x_, workpiece_y_ + 0.034,
      workpiece_top_centre, 0.14, 0.052, 0.060);
    add_box(array, "workpiece_south", workpiece_x_, workpiece_y_ - 0.034,
      workpiece_top_centre, 0.14, 0.052, 0.060);
    add_box(array, "workpiece_east", workpiece_x_ + 0.039, workpiece_y_,
      workpiece_top_centre, 0.062, 0.016, 0.060);
    add_box(array, "workpiece_west", workpiece_x_ - 0.039, workpiece_y_,
      workpiece_top_centre, 0.062, 0.016, 0.060);

    obstacle_publisher_->publish(array);
    RCLCPP_INFO(get_logger(), "Published %zu static APF obstacles", array.obstacles.size());
  }

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<WorkpieceTaskNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("workpiece_task"), "Fatal error: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
