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
    gripper_topic_ = declare_parameter<std::string>("gripper_topic", "/gripper_controller/commands");
    wrench_topic_ = declare_parameter<std::string>("wrench_topic", "/sensor_joint/force_torque/fake");
    switch_service_ = declare_parameter<std::string>("switch_service", "/controller_manager/switch_controller");

    approach_controller_ = declare_parameter<std::string>("approach_controller", "potential_field_controller");
    admittance_controller_ = declare_parameter<std::string>("admittance_controller", "admittance_controller");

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
    insertion_position_tolerance_ = declare_parameter<double>("insertion_position_tolerance", 0.005);
    max_insertion_force_ = declare_parameter<double>("max_insertion_force", 20.0);

    finger_joint_1_ = declare_parameter<std::string>("finger_joint_1", "fr3_finger_joint1");
    finger_joint_2_ = declare_parameter<std::string>("finger_joint_2", "fr3_finger_joint2");
    gripper_position_tolerance_ = declare_parameter<double>("gripper_position_tolerance", 0.002);
    gripper_closed_threshold_ = declare_parameter<double>("gripper_closed_threshold", 0.020);
    gripper_confirmation_timeout_ = declare_parameter<double>("gripper_confirmation_timeout", 8.0);
    gripper_command_repeat_interval_ = declare_parameter<double>("gripper_command_repeat_interval", 0.5);

    pick_quaternion_ = declare_parameter<std::vector<double>>("pick_quaternion", std::vector<double>{1.0, 0.0, 0.0, 0.0});
    place_quaternion_ = declare_parameter<std::vector<double>>("place_quaternion", std::vector<double>{1.0, 0.0, 0.0, 0.0});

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

    state_ = State::INITIALIZING_GRIPPER;
    timer_ = create_wall_timer(100ms, std::bind(&WorkpieceTaskNode::step, this));

    const auto slot = slot_offset(slot_index_);
    RCLCPP_INFO(get_logger(),"Workpiece task started at slot %d of 8; approach controller '%s', insertion controller '%s'",
      slot_index_ + 1, approach_controller_.c_str(), admittance_controller_.c_str());
    RCLCPP_INFO(get_logger(), "Pick target: (%.3f, %.3f, %.3f)", tray_x_ + slot[0], tray_y_ + slot[1], pick_height_);
  }
/**
 * Calculates the offset of each rod in the tray
 */
std::array<double, 2> WorkpieceTaskNode::slot_offset(int index)
  {
    static constexpr std::array<double, 4> x_offsets{
      -0.105, -0.035, 0.035, 0.105};
    const int row = index / 4;
    const int column = index % 4;
    return {x_offsets[static_cast<std::size_t>(column)], row == 0 ? -0.040 : 0.040};
  }


/**
 * creates the target pose for the robot's TCP
 */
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

/**
 * sends the target pose,
 * also waits for conformation that the robot has reached the previous goal
 */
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

/**
 * Checks whether the task node is currently waiting for the robot
 * to reach its active target pose.
 * Returns true if waiting, otherwise false.
 */
bool WorkpieceTaskNode::is_waiting_for_goal() const
  {
    return state_ == State::WAIT_PRE_PICK ||
           state_ == State::WAIT_PICK_RETREAT ||
           state_ == State::WAIT_PRE_PLACE ||
           state_ == State::WAIT_PRE_INSERT;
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

/**
 * Updates the current TCP pose by looking up the transform between
 * the robot's base frame and TCP frame.
 * Stores the TCP's Z position and sets a flag indicating whether
 * the transform was successfully received.
 */
void WorkpieceTaskNode::update_tcp_pose()
  {
    try {
      const auto transform = tf_buffer_->lookupTransform(
        frame_id_, tip_link_, tf2::TimePointZero);
      current_tcp_z_ = transform.transform.translation.z;
      tcp_pose_received_ = true;
    } catch (const tf2::TransformException &) {
      tcp_pose_received_ = false;
    }
  }

void WorkpieceTaskNode::wrench_callback(const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
  {
    const auto & force = msg->wrench.force;
    measured_force_norm_ = std::sqrt(
      force.x * force.x + force.y * force.y + force.z * force.z);
    wrench_received_ = true;
  }

/**
 * Processes incoming joint state messages to find and store the positions
 * of both gripper finger joints.
 * Sets a flag indicating whether both finger positions have been received.
 */
void WorkpieceTaskNode::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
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

/**
 * Checks whether the gripper has reached the requested open or closed position.
 * When closing, checks whether both fingers are within the near-closed threshold
 * to confirm a grasp. When opening, checks whether both fingers are within
 * the configured tolerance of the open target position.
 * Returns false if finger joint state information has not been received.
 */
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

/**
 * Requests a switch between the potential field and admittance controllers.
 * Sends the controller switch request asynchronously and handles the response
 * to determine whether the switch was successful.
 */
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

    double finger_position;
    if (close) {
        finger_position = 0.0;
    } else {
        finger_position = 0.04;
    }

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

  /**
   * controls the state machine
   * is called every 100ms
   */
void WorkpieceTaskNode::step()
  {
    update_tcp_pose();
    const auto slot = slot_offset(slot_index_);
    const double pick_x = tray_x_ + slot[0];
    const double pick_y = tray_y_ + slot[1];

    // Re-send a target until the APF controller acknowledges it. This handles
    // the task node starting before the controller has subscribed/activated.
    if (is_waiting_for_goal() && !goal_armed_ &&
      (now() - last_goal_publish_).seconds() > 0.5)
    {
      publish_current_goal();
    }

    switch (state_) {
      case State::INITIALIZING_GRIPPER:
        if (!gripper_command_sent_) {
          command_gripper(false);
          state_start_ = now();
          RCLCPP_INFO(get_logger(), "Waiting for initial gripper-open confirmation");
        } else if (gripper_at_target(false)) {
          RCLCPP_INFO(get_logger(), "Initial gripper-open position confirmed");
          state_ = State::START_APPROACH;
        } else if ((now() - state_start_).seconds() > gripper_confirmation_timeout_) {
          RCLCPP_ERROR(
            get_logger(),
            "Timed out waiting for initial gripper open. Check /joint_states and finger joint names.");
          state_ = State::ERROR;
        } else if ((now() - last_gripper_command_).seconds() >=
          gripper_command_repeat_interval_)
        {
          command_gripper(false);
        }
        break;

      case State::START_APPROACH:
        // The bringup launch is expected to start the potential-field controller.
        // Do not try to activate it again if it is already active.
        state_ = State::SEND_PRE_PICK;
        break;

      case State::SEND_PRE_PICK:
        send_goal(make_pose(pick_x, pick_y, pre_pick_height_, pick_quaternion_), State::WAIT_PRE_PICK);
        break;

      case State::WAIT_PRE_PICK:
        if (goal_armed_ && goal_reached_) {
          state_ = State::SWITCH_TO_ADMITTANCE_FOR_PICK;
        }
        break;

      case State::SWITCH_TO_ADMITTANCE_FOR_PICK:
        switch_controllers(
          {admittance_controller_}, {approach_controller_}, State::START_PICK);
        break;

      case State::START_PICK:
        // Gradually lower the admittance reference from pre-pick to pick height.
        insertion_target_z_ = pre_pick_height_;
        current_goal_ = make_pose(
          pick_x, pick_y, insertion_target_z_, pick_quaternion_);
        publish_current_goal();
        state_start_ = now();
        last_insertion_publish_ = now();
        wrench_received_ = false;
        tcp_pose_received_ = false;
        state_ = State::PICK;
        RCLCPP_INFO(get_logger(), "Gradually lowering pickup target to z=%.3f", pick_height_);
        break;

      case State::PICK:
        if ((now() - state_start_).seconds() > insertion_timeout_) {
          RCLCPP_ERROR(get_logger(), "Pickup movement timed out");
          state_ = State::ERROR;
          break;
        }

        if (wrench_received_ && measured_force_norm_ > max_insertion_force_) {
          RCLCPP_ERROR(
            get_logger(), "Pickup aborted: measured force %.2f N exceeds limit %.2f N",
            measured_force_norm_, max_insertion_force_);
          state_ = State::ERROR;
          break;
        }

        {
          const double dt = (now() - last_insertion_publish_).seconds();
          if (dt >= 0.1 && insertion_target_z_ > pick_height_) {
            insertion_target_z_ = std::max(pick_height_, insertion_target_z_ - insertion_speed_ * dt);
            current_goal_.pose.position.z = insertion_target_z_;
            publish_current_goal();
            last_insertion_publish_ = now();
          }
        }

        if (insertion_target_z_ <= pick_height_ + 1e-6 && tcp_pose_received_ &&
          current_tcp_z_ <= pick_height_ + insertion_position_tolerance_)
        {
          command_gripper(true);
          state_start_ = now();
          state_ = State::CLOSING_GRIPPER;
          RCLCPP_INFO(get_logger(), "Pickup target reached; closing gripper");
        }
        break;

      case State::CLOSING_GRIPPER:
        if (!gripper_target_confirmed_ && gripper_at_target(true)) {
          gripper_target_confirmed_ = true;
          state_start_ = now();
          RCLCPP_INFO(get_logger(), "Gripper CLOSED position confirmed");
        } else if (!gripper_target_confirmed_ &&
          (now() - state_start_).seconds() > gripper_confirmation_timeout_)
        {
          RCLCPP_ERROR(
            get_logger(),
            "Timed out waiting for gripper to close. Check finger joint feedback.");
          state_ = State::ERROR;
          break;
        }

        if (gripper_target_confirmed_ &&
          (now() - state_start_).seconds() >= gripper_settle_time_)
        {
          state_ = State::SWITCH_TO_POTENTIAL_FIELD_AFTER_PICK;
        } else if (!gripper_target_confirmed_ &&
          (now() - last_gripper_command_).seconds() >= gripper_command_repeat_interval_)
        {
          command_gripper(true);
        }
        break;

      case State::SWITCH_TO_POTENTIAL_FIELD_AFTER_PICK:
        // Retract to the same pre-pick waypoint before travelling to the workpiece.
        switch_controllers(
          {approach_controller_}, {admittance_controller_}, State::SEND_PICK_RETREAT);
        break;

      case State::SEND_PICK_RETREAT:
        send_goal(
          make_pose(pick_x, pick_y, pre_pick_height_, pick_quaternion_),
          State::WAIT_PICK_RETREAT);
        RCLCPP_INFO(get_logger(), "Retracting to pre-pick pose before moving to workpiece");
        break;

      case State::WAIT_PICK_RETREAT:
        if (goal_armed_ && goal_reached_) {
          state_ = State::SEND_PRE_PLACE;
        }
        break;

      case State::SEND_PRE_PLACE:
        send_goal(
          make_pose(workpiece_x_, workpiece_y_, pre_place_height_, place_quaternion_),
          State::WAIT_PRE_PLACE);
        break;

      case State::WAIT_PRE_PLACE:
        if (goal_armed_ && goal_reached_) {
          send_goal(
            make_pose(workpiece_x_, workpiece_y_, pre_insert_height_, place_quaternion_),
            State::WAIT_PRE_INSERT);
        }
        break;

      case State::WAIT_PRE_INSERT:
        if (goal_armed_ && goal_reached_) {
          state_ = State::SWITCH_TO_ADMITTANCE;
        }
        break;

      case State::SWITCH_TO_ADMITTANCE:
        switch_controllers(
          {admittance_controller_},
          {approach_controller_},
          State::START_PLACE);
        break;

      case State::START_PLACE:
        // Gradually lower the admittance reference from pre-insert to insert height.
        insertion_target_z_ = pre_insert_height_;
        current_goal_ = make_pose(
          workpiece_x_, workpiece_y_, insertion_target_z_, place_quaternion_);
        publish_current_goal();
        state_start_ = now();
        last_insertion_publish_ = now();
        wrench_received_ = false;
        tcp_pose_received_ = false;
        state_ = State::PLACE;
        RCLCPP_INFO(get_logger(), "Gradually lowering insertion target to z=%.3f", insert_height_);
        break;

      case State::PLACE:
        if ((now() - state_start_).seconds() > insertion_timeout_) {
          RCLCPP_ERROR(get_logger(), "Placement movement timed out");
          state_ = State::ERROR;
          break;
        }

        if (wrench_received_ && measured_force_norm_ > max_insertion_force_) {
          RCLCPP_ERROR(
            get_logger(), "Placement aborted: measured force %.2f N exceeds limit %.2f N",
            measured_force_norm_, max_insertion_force_);
          state_ = State::ERROR;
          break;
        }

        {
          const double dt = (now() - last_insertion_publish_).seconds();
          if (dt >= 0.1 && insertion_target_z_ > insert_height_) {
            insertion_target_z_ = std::max(
              insert_height_, insertion_target_z_ - insertion_speed_ * dt);
            current_goal_.pose.position.z = insertion_target_z_;
            publish_current_goal();
            last_insertion_publish_ = now();
          }
        }

        if (insertion_target_z_ <= insert_height_ + 1e-6 && tcp_pose_received_ &&
          current_tcp_z_ <= insert_height_ + insertion_position_tolerance_)
        {
          command_gripper(false);
          state_start_ = now();
          state_ = State::OPENING_GRIPPER;
          RCLCPP_INFO(get_logger(), "Place target reached; opening gripper");
        }
        break;

      case State::OPENING_GRIPPER:
        if (!gripper_target_confirmed_ && gripper_at_target(false)) {
          gripper_target_confirmed_ = true;
          state_start_ = now();
          RCLCPP_INFO(get_logger(), "Gripper OPEN position confirmed");
        } else if (!gripper_target_confirmed_ &&
          (now() - state_start_).seconds() > gripper_confirmation_timeout_)
        {
          RCLCPP_ERROR(
            get_logger(),
            "Timed out waiting for gripper to open. Check finger joint feedback.");
          state_ = State::ERROR;
          break;
        }

        if (gripper_target_confirmed_ &&
          (now() - state_start_).seconds() >= gripper_settle_time_)
        {
          if (slot_index_ < 7) {
            state_ = State::SWITCH_TO_POTENTIAL_FIELD_FOR_NEXT_PICK;
          } else {
            state_ = State::DONE;
            RCLCPP_INFO(get_logger(), "All 8 workpiece slots completed");
          }
        } else if (!gripper_target_confirmed_ &&
          (now() - last_gripper_command_).seconds() >= gripper_command_repeat_interval_)
        {
          command_gripper(false);
        }
        break;

      case State::SWITCH_TO_POTENTIAL_FIELD_FOR_NEXT_PICK:
        switch_controllers(
          {approach_controller_}, {admittance_controller_}, State::SEND_NEXT_PRE_PICK);
        break;

      case State::SEND_NEXT_PRE_PICK:
        ++slot_index_;
        {
          const auto next_slot = slot_offset(slot_index_);
          const double next_pick_x = tray_x_ + next_slot[0];
          const double next_pick_y = tray_y_ + next_slot[1];

          RCLCPP_INFO(
            get_logger(), "Slot completed. Moving to slot %d of 8", slot_index_ + 1);
          RCLCPP_INFO(
            get_logger(), "Next pre-pick target: (%.3f, %.3f, %.3f)",
            next_pick_x, next_pick_y, pre_pick_height_);

          send_goal(
            make_pose(
              next_pick_x, next_pick_y, pre_pick_height_, pick_quaternion_),
            State::WAIT_PRE_PICK);
        }
        break;

      case State::DONE:
        break;

      case State::ERROR:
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
