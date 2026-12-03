#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <custom_msgs/msg/obstacle.hpp>
#include <custom_msgs/msg/obstacle_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2/time.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace std::chrono_literals;

class WorkpieceTaskNode : public rclcpp::Node
{
public:
  WorkpieceTaskNode()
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
    velocity_controller_ = declare_parameter<std::string>(
      "velocity_controller", "joint_velocity_controller");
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

    pick_quaternion_ = declare_parameter<std::vector<double>>(
      "pick_quaternion", std::vector<double>{0.0, 0.0, 0.0, 1.0});
    place_quaternion_ = declare_parameter<std::vector<double>>(
      "place_quaternion", std::vector<double>{0.0, 0.0, 0.0, 1.0});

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
      throw std::runtime_error("Insertion speed, timeout, tolerance and force limit must be positive");
    }
    if (pre_insert_height_ <= insert_height_) {
      throw std::runtime_error("pre_insert_height must be greater than insert_height for downward Z insertion");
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

    switch_client_ = create_client<controller_manager_msgs::srv::SwitchController>(
      switch_service_);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    publish_obstacle_map();

    state_ = State::START_APPROACH;
    timer_ = create_wall_timer(100ms, std::bind(&WorkpieceTaskNode::step, this));

    const auto slot = slot_offset(slot_index_);
    RCLCPP_INFO(
      get_logger(),
      "Workpiece task started. Rod slot %d; approach controller '%s', insertion controller '%s'",
      slot_index_ + 1, approach_controller_.c_str(), admittance_controller_.c_str());
    RCLCPP_INFO(
      get_logger(), "Pick target: (%.3f, %.3f, %.3f)",
      tray_x_ + slot[0], tray_y_ + slot[1], pick_height_);
  }

private:
  enum class State
  {
    START_APPROACH,
    SEND_PRE_PICK,
    WAIT_PRE_PICK,
    WAIT_PICK,
    CLOSING_GRIPPER,
    WAIT_PICK_RETREAT,
    WAIT_PRE_PLACE,
    WAIT_PRE_INSERT,
    SWITCH_TO_ADMITTANCE,
    START_INSERT,
    INSERT,
    OPENING_GRIPPER,
    SWITCH_TO_VELOCITY,
    SWITCH_TO_POTENTIAL_FIELD,
    SEND_RETREAT,
    RETREAT_AFTER_INSERT,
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
  std::string velocity_controller_;
  std::string admittance_controller_;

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
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  using SwitchController = controller_manager_msgs::srv::SwitchController;
  rclcpp::Client<SwitchController>::SharedPtr switch_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  State state_{State::START_APPROACH};
  bool switch_pending_{false};
  bool goal_armed_{false};
  bool goal_reached_{false};
  bool tcp_pose_received_{false};
  bool wrench_received_{false};
  double current_tcp_z_{0.0};
  double measured_force_norm_{0.0};
  double insertion_target_z_{0.0};

  geometry_msgs::msg::PoseStamped current_goal_;
  rclcpp::Time last_goal_publish_{0, 0, RCL_ROS_TIME};
  rclcpp::Time state_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_insertion_publish_{0, 0, RCL_ROS_TIME};

  static std::array<double, 2> slot_offset(int index)
  {
    static constexpr std::array<double, 4> x_offsets{
      -0.105, -0.035, 0.035, 0.105};
    const int row = index / 4;
    const int column = index % 4;
    return {x_offsets[static_cast<std::size_t>(column)], row == 0 ? -0.040 : 0.040};
  }

  geometry_msgs::msg::PoseStamped make_pose(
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

  void send_goal(const geometry_msgs::msg::PoseStamped & goal, State wait_state)
  {
    current_goal_ = goal;
    current_goal_.header.stamp = now();
    state_ = wait_state;
    goal_armed_ = false;
    goal_reached_ = false;
    publish_current_goal();
  }

  void publish_current_goal()
  {
    current_goal_.header.stamp = now();
    goal_publisher_->publish(current_goal_);
    last_goal_publish_ = now();
  }

  bool is_waiting_for_goal() const
  {
    return state_ == State::WAIT_PRE_PICK || state_ == State::WAIT_PICK ||
           state_ == State::WAIT_PICK_RETREAT || state_ == State::WAIT_PRE_PLACE ||
           state_ == State::WAIT_PRE_INSERT || state_ == State::RETREAT_AFTER_INSERT;
  }

  void goal_reached_callback(const std_msgs::msg::Bool::SharedPtr msg)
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

  void update_tcp_pose()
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

  void wrench_callback(const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
  {
    const auto & force = msg->wrench.force;
    measured_force_norm_ = std::sqrt(
      force.x * force.x + force.y * force.y + force.z * force.z);
    wrench_received_ = true;
  }

  void switch_controllers(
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

  void command_gripper(bool close)
  {
    std_msgs::msg::Float64MultiArray command;
    const double finger_position = close ? 0.0 : 0.04;
    command.data = {finger_position, finger_position};
    gripper_publisher_->publish(command);
    RCLCPP_INFO(get_logger(), "Gripper command: %s", close ? "CLOSE" : "OPEN");
  }

  void step()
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
      case State::START_APPROACH:
        // joint_velocity_controller is already active from the bringup launch.
        switch_controllers({approach_controller_}, {}, State::SEND_PRE_PICK);
        break;

      case State::SEND_PRE_PICK:
        send_goal(
          make_pose(pick_x, pick_y, pre_pick_height_, pick_quaternion_), State::WAIT_PRE_PICK);
        break;

      case State::WAIT_PRE_PICK:
        if (goal_armed_ && goal_reached_) {
          send_goal(
            make_pose(pick_x, pick_y, pick_height_, pick_quaternion_), State::WAIT_PICK);
        }
        break;

      case State::WAIT_PICK:
        if (goal_armed_ && goal_reached_) {
          command_gripper(true);
          state_start_ = now();
          state_ = State::CLOSING_GRIPPER;
        }
        break;

      case State::CLOSING_GRIPPER:
        if ((now() - state_start_).seconds() >= gripper_settle_time_) {
          send_goal(
            make_pose(pick_x, pick_y, pre_pick_height_, pick_quaternion_),
            State::WAIT_PICK_RETREAT);
        }
        break;

      case State::WAIT_PICK_RETREAT:
        if (goal_armed_ && goal_reached_) {
          send_goal(
            make_pose(workpiece_x_, workpiece_y_, pre_place_height_, place_quaternion_),
            State::WAIT_PRE_PLACE);
        }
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
        // Both the APF and its low-level effort controller must be stopped
        // before admittance can claim the arm's effort command interfaces.
        switch_controllers(
          {admittance_controller_},
          {approach_controller_, velocity_controller_},
          State::START_INSERT);
        break;

      case State::START_INSERT:
        // The admittance controller has just become active. Its initial target
        // should be initialized from the current FK pose; then give it this pose.
        insertion_target_z_ = pre_insert_height_;
        current_goal_ = make_pose(
          workpiece_x_, workpiece_y_, insertion_target_z_, place_quaternion_);
        publish_current_goal();
        state_start_ = now();
        last_insertion_publish_ = now();
        wrench_received_ = false;
        tcp_pose_received_ = false;
        state_ = State::INSERT;
        RCLCPP_INFO(
          get_logger(), "Starting downward admittance insertion from z=%.3f to z=%.3f",
          pre_insert_height_, insert_height_);
        break;

      case State::INSERT:
        if ((now() - state_start_).seconds() > insertion_timeout_) {
          RCLCPP_ERROR(get_logger(), "Insertion timed out before reaching the target depth");
          state_ = State::ERROR;
          break;
        }

        if (wrench_received_ && measured_force_norm_ > max_insertion_force_) {
          RCLCPP_ERROR(
            get_logger(), "Insertion aborted: measured force %.2f N exceeds limit %.2f N",
            measured_force_norm_, max_insertion_force_);
          state_ = State::ERROR;
          break;
        }

        // Move the admittance reference down gradually along base-frame -Z.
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
          RCLCPP_INFO(get_logger(), "Insertion depth reached; opening gripper");
        }
        break;

      case State::OPENING_GRIPPER:
        if ((now() - state_start_).seconds() >= gripper_settle_time_) {
          state_ = State::SWITCH_TO_VELOCITY;
        }
        break;

      case State::SWITCH_TO_VELOCITY:
        // Restore the low-level chainable controller first. Activate APF in the
        // following state so it can claim the exported velocity references.
        switch_controllers(
          {velocity_controller_}, {admittance_controller_}, State::SWITCH_TO_POTENTIAL_FIELD);
        break;

      case State::SWITCH_TO_POTENTIAL_FIELD:
        switch_controllers({approach_controller_}, {}, State::SEND_RETREAT);
        break;

      case State::SEND_RETREAT:
        send_goal(
          make_pose(workpiece_x_, workpiece_y_, pre_place_height_, place_quaternion_),
          State::RETREAT_AFTER_INSERT);
        break;

      case State::RETREAT_AFTER_INSERT:
        if (goal_armed_ && goal_reached_) {
          state_ = State::DONE;
          RCLCPP_INFO(get_logger(), "Workpiece insertion task completed");
        }
        break;

      case State::DONE:
        break;

      case State::ERROR:
        // Leave the currently active controller in place for inspection.
        break;
    }
  }

  void add_box(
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

  void publish_obstacle_map()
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
};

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
