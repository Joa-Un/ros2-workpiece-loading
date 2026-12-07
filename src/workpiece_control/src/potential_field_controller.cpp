#include "workpiece_control/potential_field_controller.hpp"

#include "franka_kdl/robot_constants.hpp"
#include "franka_kdl/solver.hpp"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <functional>
#include <memory>
#include <limits>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <controller_interface/controller_interface.hpp>
#include <urdf/model.h>
#include <custom_msgs/msg/obstacle_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <kdl/frames.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>


namespace workpiece_control {


controller_interface::return_type PotentialFieldController::update(
  const rclcpp::Time& /*time*/,
  const rclcpp::Duration& period) {
    // Update joint states from hardware state interface
    updateJointStates();

    resetForces();

    elapsed_time_ += period.seconds();

    updateKDLJointStates();
    calculateAttractiveTorque(std::max(period.seconds(), 1e-6));
    calculateJointLimitRepulsion();
    const auto collision_points = getCollisionPoints();
    calculateObstacleRepulsion(collision_points);

    tau_rep_ = tau_rep_limits_ + tau_rep_obstacles_;

    // Bound the combined repulsive torque. The potential-field gradient can
    // become very large close to an obstacle or joint limit.
    const double repulsive_torque_limit = 3.0;  // Nm, vector norm
    const double repulsive_norm = tau_rep_.norm();
    if (repulsive_norm > repulsive_torque_limit) {
        tau_rep_ *= repulsive_torque_limit / repulsive_norm;
    }

    // Dampen motion while repulsion is active to avoid abrupt escape motion.
    if (tau_rep_.squaredNorm() > 1e-10) {
        tau_rep_ -= B_ * q_dot_;
    }

    tau_ = tau_att_ + tau_rep_;

    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        command_interfaces_[i].set_value(tau_(i));
    }
    // Acknowledge a goal only after the TCP is at the target and the robot
    // has settled. Position-only completion allowed the task node to start
    // horizontal travel while the arm was still moving vertically.
    constexpr double position_tolerance = 0.01;       // m
    constexpr double orientation_tolerance = 0.05;     // rad
    constexpr double joint_velocity_tolerance = 0.03;  // rad/s
    constexpr double required_settle_time = 0.30;      // s

    const bool pose_reached =
        xe_.head<3>().norm() < position_tolerance &&
        xe_.tail<3>().norm() < orientation_tolerance;
    const bool robot_stopped =
        q_dot_.cwiseAbs().maxCoeff() < joint_velocity_tolerance;

    if (goal_active_.load(std::memory_order_relaxed)) {
        if (pose_reached && robot_stopped) {
            goal_stable_time_.store(
                goal_stable_time_.load(std::memory_order_relaxed) +
                std::max(period.seconds(), 0.0), std::memory_order_relaxed);
        } else {
            goal_stable_time_.store(0.0, std::memory_order_relaxed);
        }

        if (goal_stable_time_.load(std::memory_order_relaxed) >= required_settle_time) {
            if (goal_reached_publisher_ && goal_reached_publisher_->trylock()) {
                goal_reached_publisher_->msg_.data = true;
                goal_reached_publisher_->unlockAndPublish();
                goal_active_.store(false, std::memory_order_relaxed);
                goal_stable_time_.store(0.0, std::memory_order_relaxed);
            }
        }
    }

    publish_markers();

    return controller_interface::return_type::OK;
}

void PotentialFieldController::resetForces() {
    // reset the forces
    tau_att_.setZero();
    tau_rep_.setZero();
    tau_rep_limits_.setZero();
    tau_rep_obstacles_.setZero();

}
void PotentialFieldController::updateKDLJointStates() {
    // Save current state to KDL variables for solvers
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        q_kdl_(i) = position_interface_vals_(i);
        q_dot_kdl_(i) = velocity_interface_vals_(i);
    }

}
void PotentialFieldController::calculateAttractiveTorque(double dt) {
    // Read the desired pose in task space.
    xd_kdl_ = *rt_goal_pose_buffer_.readFromRT()->get();

    // Calculate current pose and task-space error.
    solver_->computeFK(q_kdl_, x_kdl_);
    xe_kdl_ = KDL::diff(x_kdl_, xd_kdl_);

    // Get robot dynamics and Jacobian.
    solver_->compute_dyn_params(q_kdl_, q_dot_kdl_, M_kdl_, G_kdl_, C_kdl_);
    solver_->compute_jac(q_kdl_, J_kdl_);

    // Copy KDL data to Eigen variables.
    M_ = M_kdl_.data;
    G_ = G_kdl_.data;
    C_ = C_kdl_.data;
    J_ = J_kdl_.data;
    q_ = q_kdl_.data;
    q_dot_ = q_dot_kdl_.data;

    xe_(0) = xe_kdl_.vel.x();
    xe_(1) = xe_kdl_.vel.y();
    xe_(2) = xe_kdl_.vel.z();
    xe_(3) = xe_kdl_.rot.x();
    xe_(4) = xe_kdl_.rot.y();
    xe_(5) = xe_kdl_.rot.z();

    // Proportional Cartesian velocity command.
    xd_dot_ = Kp_.cwiseProduct(xe_);

    // Limit translational speed.
    const double linear_speed = xd_dot_.head<3>().norm();
    if (linear_speed > max_linear_speed_ && linear_speed > 1e-9) {
        xd_dot_.head<3>() *= max_linear_speed_ / linear_speed;
    }

    // Limit rotational speed.
    const double angular_speed = xd_dot_.tail<3>().norm();
    if (angular_speed > max_angular_speed_ && angular_speed > 1e-9) {
        xd_dot_.tail<3>() *= max_angular_speed_ / angular_speed;
    }

    // Convert Cartesian velocity to joint velocity.
    solver_->get_damped_pseudo_inverse(J_, J_pinv_);
    q_dot_cmd_ = J_pinv_ * xd_dot_;

    // Apply joint velocity and acceleration limits.
    const double max_velocity_change = max_joint_acceleration_ * dt;
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        const double velocity_limited = std::clamp(
            q_dot_cmd_[i], -max_joint_velocity_, max_joint_velocity_);

        q_dot_cmd_[i] = std::clamp(
            velocity_limited,
            q_dot_cmd_prev_[i] - max_velocity_change,
            q_dot_cmd_prev_[i] + max_velocity_change);
    }
    q_dot_cmd_prev_ = q_dot_cmd_;

    // Joint-space velocity feedback and computed torque.
    e_dot_ = q_dot_cmd_ - q_dot_;
    u_ = Kd_.cwiseProduct(e_dot_);
    tau_att_ = M_ * u_ + G_ + C_;
}

void PotentialFieldController::calculateJointLimitRepulsion() {
    /**
     * DONE: implement joint limits as APF
     */
    for (std::size_t i = 0; i < NUM_JOINTS; i++) {
        double lower_diff = q_[i] - joint_limits_[i].lower;
        double upper_diff = q_[i] - joint_limits_[i].upper;

        // distance to the limits
        double Dm = lower_diff * lower_diff;
        double DM = upper_diff * upper_diff;

        // derivative of the distance
        double dDm = 2 * (q_[i] - joint_limits_[i].lower);
        double dDM = 2 * (q_[i] - joint_limits_[i].upper);

        // minimum joint limit
        if (Dm <= Q_star_joints_) {
            double D = std::max(Dm, 0.00001); // avoid division by zero
            tau_rep_limits_[i] += ((k_rep_ * ((1.0 / D) - (1.0 / Q_star_joints_)) 
            * (1.0 / (D * D)) * dDm));
        }
        
        // maximum joint limit
        if (DM <= Q_star_joints_) {
            double D = std::max(DM, 0.00001); // avoid division by zero
            tau_rep_limits_[i] += ((k_rep_ * ((1.0 / D) - (1.0 / Q_star_joints_))
            * (1.0 / (D * D)) * dDM));
        }
        tau_rep_[i] += tau_rep_limits_[i];
    }   
    
}

std::vector<KDL::Vector> PotentialFieldController::getCollisionPoints() {
    /**
     * DONE: implement obstacle avoidance with APF
     * BONUS task: Whole robot body obstacle avoidance
     */
    std::vector<KDL::Vector> collision_points;

    // get the frame of each joint using FK
    for (unsigned int i = 0; i < chain_.getNrOfSegments(); i++) {
        KDL::Frame joint_frame;
        solver_->computeFK(q_kdl_, joint_frame, i + 1);
        collision_points.push_back(joint_frame.p);
    }

    return collision_points;
}

void PotentialFieldController::calculateObstacleRepulsion(
    const std::vector<KDL::Vector>& collision_points) {
    // Read the obstacle info
    const auto& obstacles = *rt_obstacles_.readFromRT();
    for (const auto& obs : obstacles) {
        Eigen::Vector3d p_obs(obs.position.x, obs.position.y, obs.position.z);

        // Spherical obstacle
        if (obs.shape_type == custom_msgs::msg::Obstacle::SPHERE) {
            // Sphere radius
            double obs_r = obs.radius;

            /**
             * DONE: spherical object avoidance
             */
            // calculate distance from ee to obstacle surface
            std::vector<Eigen::Vector3d> collision_distances;

            for (size_t i = 0; i < collision_points.size(); i++) {

                // Convert KDL::Vector to Eigen::Vector3d
                Eigen::Vector3d p_collision(
                    collision_points[i].x(),
                    collision_points[i].y(),
                    collision_points[i].z()
                );

                // Calculate distance vector
                Eigen::Vector3d dist = p_collision - p_obs;

                collision_distances.push_back(dist);
            }

            // Go through the distances to find the shortest one
            Eigen::Vector3d shortest_dist = collision_distances[0];
            int closest_index = 0;

            for (size_t i = 1; i < collision_distances.size(); i++) {
                if (collision_distances[i].norm() < shortest_dist.norm()) {
                    shortest_dist = collision_distances[i];
                    closest_index = i;
                }
            }

            // Calculate the Jacobian for the closest
            KDL::Jacobian J_collision(NUM_JOINTS);
            solver_->compute_jac(
                q_kdl_,
                J_collision,
                closest_index + 1
            );

            double center_dist = shortest_dist.norm();
            double surface_dist = std::max(center_dist - obs_r, 1e-4);
            double D = surface_dist * surface_dist;

            Eigen::Matrix<double, 1, 7> dD = 2.0 * (surface_dist / std::max(center_dist, 1e-6))
                * shortest_dist.transpose() * J_collision.data.topRows(3);

            if (D <= Q_star_spheres_) {
            D = std::max(D, 0.00001); // prevents division by zero

            tau_rep_obstacles_ += ((k_rep_ * ((1.0 / D) - (1.0 / Q_star_spheres_))
             * (1.0 / (D * D)) * dD.transpose()));
            }
        
        }

        // Box avoidance
        else if (obs.shape_type == custom_msgs::msg::Obstacle::BOX) {
            Eigen::Vector3d box_size(obs.box_size.at(0), obs.box_size.at(1), obs.box_size.at(2));
            Eigen::Vector3d half_size = box_size / 2.0;

            // Box pose in robot base coordinates
            KDL::Vector box_position(obs.position.x, obs.position.y, obs.position.z);

            KDL::Rotation box_rotation = KDL::Rotation::Quaternion(
                obs.orientation.x, obs.orientation.y, obs.orientation.z, obs.orientation.w);

            KDL::Frame T_robot_box(box_rotation, box_position);
            KDL::Frame T_box_robot = T_robot_box.Inverse();

            double min_dist_squared = std::numeric_limits<double>::max();
            int closest_index = -1;
            Eigen::Vector3d shortest_dist = Eigen::Vector3d::Zero();

            // Find robot collision point closest to box
            for (size_t i = 0; i < collision_points.size(); i++) {

                // Robot collision point in box coordinates
                KDL::Vector p_box = T_box_robot * collision_points[i];

                // Closest point on or inside the box
                KDL::Vector p_box_closest;

                // Closest point finding from the example library
                for (int j =0; j < 3; ++j) {
                    p_box_closest(j) = p_box(j);
                    if (p_box(j) < -half_size(j)) {
                        p_box_closest(j) = -half_size(j);
                    }
                    if (p_box(j) > half_size(j)) {
                        p_box_closest(j) = half_size(j);
                    }
                }

                // Closest box point in robot base coordinates
                KDL::Vector p_robot_closest = T_robot_box * p_box_closest;

                // Distance vector
                KDL::Vector dist_kdl = collision_points[i] - p_robot_closest;

                Eigen::Vector3d dist(dist_kdl.x(), dist_kdl.y(), dist_kdl.z());

                double dist_squared = dist.squaredNorm();

                if (dist_squared < min_dist_squared) {
                    min_dist_squared = dist_squared;
                    shortest_dist = dist;
                    closest_index = i;
                }
            }

            // Calculate repulsive torque only when close enough
            if (min_dist_squared <= Q_star_box_) {

                KDL::Jacobian J_collision(NUM_JOINTS);

                solver_->compute_jac(q_kdl_, J_collision, closest_index + 1);

                double D = std::max(min_dist_squared, 0.00001); // avoid division by zero

                // Equation (8)
                Eigen::Matrix<double, 1, 7> dD = 2.0 * shortest_dist.transpose()* J_collision.data.topRows(3);

                // Repulsive joint torques
                tau_rep_obstacles_ += k_rep_ * (1.0 / D - 1.0 / Q_star_box_) / (D * D) 
                * dD.transpose();
            }
        }
    }
}

CallbackReturn PotentialFieldController::on_init() {
    // Get parameters from franka_controllers.yaml
    try {
        joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
        command_interface_types_ = auto_declare<std::vector<std::string>>(
            "command_interfaces", command_interface_types_);
        state_interface_types_ = auto_declare<std::vector<std::string>>(
            "state_interfaces", state_interface_types_);

        root_link_ = auto_declare<std::string>("root_link", root_link_);
        tip_link_ = auto_declare<std::string>("tip_link", tip_link_);

        p_gains_ = auto_declare<std::vector<double>>("p_gains", p_gains_);
        d_gains_ = auto_declare<std::vector<double>>("d_gains", d_gains_);

        max_linear_speed_ = auto_declare<double>("max_linear_speed", 0.10);
        max_angular_speed_ = auto_declare<double>("max_angular_speed", 0.40);
        max_joint_velocity_ = auto_declare<double>("max_joint_velocity", 0.35);
        max_joint_acceleration_ = auto_declare<double>("max_joint_acceleration", 0.5);

        if (p_gains_.size() != NUM_TASK || d_gains_.size() != NUM_JOINTS ||
            max_linear_speed_ <= 0.0 || max_angular_speed_ <= 0.0 ||
            max_joint_velocity_ <= 0.0 || max_joint_acceleration_ <= 0.0) {
            RCLCPP_ERROR(get_node()->get_logger(), "Invalid potential-field controller parameters.");
            return CallbackReturn::ERROR;
        }

        for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
            Kd_(i) = d_gains_.at(i);
        }
        for (std::size_t i = 0; i < NUM_TASK; ++i) {
            Kp_(i) = p_gains_.at(i);
        }
    } 
    catch (const std::exception& e) {
        fprintf(stderr, "Exception thrown during init stage (on_init) with message: %s \n", e.what());
        return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(get_node()->get_logger(), "Robot initialization done.");
    return CallbackReturn::SUCCESS;
}

CallbackReturn PotentialFieldController::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
    RCLCPP_INFO(get_node()->get_logger(), "Robot configuration started");

    // Get the robot description parameter (effort_fr3_arm.urdf.xacro parsed into one URDF as a string)
    // Due to AsyncParametersClient, this has to be in on_configure() method.
    auto parameters_client =
        std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "/robot_state_publisher");
    parameters_client->wait_for_service();
    auto future = parameters_client->get_parameters({"robot_description"});
    auto result = future.get();

    // Check if robot description was retrieved succesfully
    if (!result.empty()) {
        robot_description_ = result[0].value_to_string();
    }
    else {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
        return CallbackReturn::ERROR;
    }

    // Parse URDF string into URDF object
    urdf::Model urdf;
    if (!urdf.initString(robot_description_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse urdf file");
        return CallbackReturn::ERROR;
    }
    else {
        RCLCPP_INFO(get_node()->get_logger(), "Found robot_description");
    }

    // Get the joint angle limits from the URDF
    for (std::size_t i = 0; i < NUM_JOINTS; i++) {
        urdf::JointConstSharedPtr joint_urdf = urdf.getJoint(joint_names_[i]);
        if (!joint_urdf) {
            RCLCPP_ERROR(get_node()->get_logger(), "Could not find joint '%s' in urdf", joint_names_[i].c_str());
            return CallbackReturn::ERROR;
        }

        /**
         * DONE: Read the joint limits to some data structure
         */
        joint_limits_[i].lower = joint_urdf->limits->lower;
        joint_limits_[i].upper = joint_urdf->limits->upper;
    }
    RCLCPP_INFO(get_node()->get_logger(), "Joint limits stored");
    // Construct a KDL tree object from the URDF
    if (!kdl_parser::treeFromUrdfModel(urdf, tree_)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to construct a KDL tree.");
        return CallbackReturn::ERROR;
    }
    else {
        RCLCPP_INFO(get_node()->get_logger(), "Constructed a KDL tree.");
    }

    // Get the KDL chain from KDL tree (for KDL Solver objects)
    if (!tree_.getChain(root_link_, tip_link_, chain_)) {
        kdl_chain_error_print();

        return CallbackReturn::ERROR;
    }
    else {
        kdl_chain_success_print();
    }

    // Create a Solver instance
    solver_.reset(new Solver(chain_));

    // Create a subscription for the joint command
    goal_pose_subscriber_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", rclcpp::SystemDefaultsQoS(), std::bind(&PotentialFieldController::goal_pose_callback,
        this, std::placeholders::_1));

    init_obstacle_subscriber_ = get_node()->create_subscription<custom_msgs::msg::ObstacleArray>(
        "obstacles", rclcpp::QoS(1).transient_local(), std::bind(&PotentialFieldController::init_obstacle_callback,
        this, std::placeholders::_1));

    sub_obj_pose_ = get_node()->create_subscription<tf2_msgs::msg::TFMessage>(
        "world/obstacle_world/pose/info", rclcpp::SystemDefaultsQoS(),
        std::bind(&PotentialFieldController::object_pose_callback, this, std::placeholders::_1));

    // Publishers
    pub_markers_ = get_node()->create_publisher<visualization_msgs::msg::MarkerArray>("markers", 1000);
    goal_reached_publisher_ =
        std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>>(
            get_node()->create_publisher<std_msgs::msg::Bool>("/goal_reached", 10));

    RCLCPP_INFO(get_node()->get_logger(), "Robot configuration done.");
    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
PotentialFieldController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (const auto & joint : joint_names_) {
    for (const auto & interface_type : command_interface_types_) {
        config.names.push_back(joint + "/" + interface_type);
    }
  }
  return config;
}
controller_interface::InterfaceConfiguration
PotentialFieldController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto & jname : joint_names_) {
        for (const auto & interface_type : state_interface_types_) {
            config.names.push_back(jname + "/" + interface_type);
        }
    }
    return config;
}

CallbackReturn PotentialFieldController::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/)
{
    updateJointStates();
    elapsed_time_ = 0.0;
    q_dot_cmd_.setZero();
    q_dot_cmd_prev_.setZero();

    q_kdl_.resize(NUM_JOINTS);
    q_dot_kdl_.resize(NUM_JOINTS);
    M_kdl_.resize(NUM_JOINTS);
    G_kdl_.resize(NUM_JOINTS);
    C_kdl_.resize(NUM_JOINTS);
    J_kdl_.resize(NUM_JOINTS);

    // Initialise the target to the actual current TCP pose.
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        q_kdl_(i) = position_interface_vals_(i);
    }

    KDL::Frame current_pose;
    solver_->computeFK(q_kdl_, current_pose);

    rt_goal_pose_buffer_.writeFromNonRT(
        std::make_shared<KDL::Frame>(current_pose));

    return CallbackReturn::SUCCESS;
}

void PotentialFieldController::updateJointStates() {
    // Pre-check array size to avoid bounds checking in loop
    if (state_interfaces_.size() != state_interface_types_.size() * NUM_JOINTS) {
        RCLCPP_ERROR(get_node()->get_logger(), "Invalid number of state interfaces");
        return;
    }

    // Get the current joint positions
    auto* interfaces = state_interfaces_.data();
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        // Access interfaces directly with pointer arithmetic
        const auto& position_interface = interfaces[2*i];
        const auto& velocity_interface = interfaces[2*i + 1];

        // Interface name comparison
        const auto& pos_name = position_interface.get_interface_name();
        if (pos_name != "position") {
            RCLCPP_ERROR(get_node()->get_logger(), "Expected position interface, but got %s",
                         pos_name.c_str());
            return;
        }
        const auto& vel_name = velocity_interface.get_interface_name();
        if (vel_name != "velocity") {
            RCLCPP_ERROR(get_node()->get_logger(), "Expected velocity interface, but got %s",
                         vel_name.c_str());
            return;
        }
        
        // Direct value assignment
        position_interface_vals_(i) = position_interface.get_value();
        velocity_interface_vals_(i) = velocity_interface.get_value();
    }
}

// Joint command subscriber callback
void PotentialFieldController::goal_pose_callback(const std::shared_ptr<geometry_msgs::msg::PoseStamped> msg) {
    auto xd = std::make_shared<KDL::Frame>();

    xd->p = KDL::Vector(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    xd->M = KDL::Rotation::Quaternion(
        msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z, msg->pose.orientation.w);

    rt_goal_pose_buffer_.writeFromNonRT(xd);

    goal_stable_time_.store(0.0, std::memory_order_relaxed);
    goal_active_.store(true, std::memory_order_relaxed);
    if (goal_reached_publisher_ && goal_reached_publisher_->trylock()) {
        goal_reached_publisher_->msg_.data = false;
        goal_reached_publisher_->unlockAndPublish();
    }
}

void PotentialFieldController::init_obstacle_callback(const custom_msgs::msg::ObstacleArray msg) {
    obstacle_map_.clear(); // In case a new scene was loaded, otherwise no new messages will be published
    std::vector<custom_msgs::msg::Obstacle> obs_vec;
    for (auto obs : msg.obstacles) {
        obstacle_map_.emplace(obs.name, obs);
        obs_vec.push_back(obs);
    }

    rt_obstacles_.writeFromNonRT(obs_vec);
}

void PotentialFieldController::object_pose_callback(const tf2_msgs::msg::TFMessage& msg) {
    for (geometry_msgs::msg::TransformStamped t : msg.transforms) {
        auto it = obstacle_map_.find(t.child_frame_id);
        if (it != obstacle_map_.end()) {
            it->second.position.x = t.transform.translation.x;
            it->second.position.y = t.transform.translation.y;
            it->second.position.z = t.transform.translation.z;
            it->second.orientation = t.transform.rotation;
        }
    }

    // Build a fresh snapshot vector to write to rt buffer
    std::vector<custom_msgs::msg::Obstacle> snapshot;
    snapshot.reserve(obstacle_map_.size());
    for (const auto& [name, obs] : obstacle_map_) {
        snapshot.push_back(obs);
    }

    rt_obstacles_.writeFromNonRT(snapshot);
}

void PotentialFieldController::publish_markers() {
    visualization_msgs::msg::MarkerArray msg;

    const auto& obstacles = *rt_obstacles_.readFromRT();
    int i = 0;
    for (const auto& obs : obstacles){
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "base";
        marker.header.stamp = get_node()->get_clock()->now();
        marker.ns = "";
        marker.id = i++;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position = obs.position;
        marker.pose.orientation = obs.orientation;
        marker.color.r = 1.0f;
        marker.color.g = 0.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0;
        marker.lifetime = rclcpp::Duration::from_nanoseconds(0);

        if (obs.shape_type == custom_msgs::msg::Obstacle::SPHERE) {
            marker.type = visualization_msgs::msg::Marker::SPHERE;
            marker.scale.x = 2 * obs.radius;
            marker.scale.y = 2 * obs.radius;
            marker.scale.z = 2 * obs.radius;
        }

        else if (obs.shape_type == custom_msgs::msg::Obstacle::BOX) {
            marker.type = visualization_msgs::msg::Marker::CUBE;
            marker.scale.x = obs.box_size.at(0);
            marker.scale.y = obs.box_size.at(1);
            marker.scale.z = obs.box_size.at(2);
        }

        // Push back to marker array
        msg.markers.push_back(marker);
    }

    pub_markers_->publish(msg);
}

// Debug print functions to reduce clutter in controller code
void PotentialFieldController::kdl_chain_error_print() {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Failed to get KDL chain from tree: ");
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  " << root_link_ << " --> " << tip_link_);
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  Tree has " << tree_.getNrOfJoints() << " joints");
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  Tree has " << tree_.getNrOfSegments() << " segments");
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "  The segments are:");

    KDL::SegmentMap segment_map = tree_.getSegments();
    KDL::SegmentMap::iterator it;

    for (it = segment_map.begin(); it != segment_map.end(); it++) {
        RCLCPP_ERROR(get_node()->get_logger(), "    %s", std::string((*it).first).c_str());
    }
}

void PotentialFieldController::kdl_chain_success_print() {
    RCLCPP_INFO(get_node()->get_logger(), "Got kdl chain");

    // debug: print kdl tree and kdl chain
    RCLCPP_INFO(get_node()->get_logger(), "  %s --> %s", root_link_.c_str(), tip_link_.c_str());
    RCLCPP_INFO(get_node()->get_logger(), "  Tree has %d joints", tree_.getNrOfJoints());
    RCLCPP_INFO(get_node()->get_logger(), "  Tree has %d segments", tree_.getNrOfSegments());
    RCLCPP_INFO(get_node()->get_logger(), "  The kdl_tree_ segments are:");

    // Print the segments of the KDL tree
    KDL::SegmentMap segment_map = tree_.getSegments();
    KDL::SegmentMap::iterator it;
    for (it = segment_map.begin(); it != segment_map.end(); it++)
    {
    RCLCPP_INFO(get_node()->get_logger(), "    %s", std::string((*it).first).c_str());
    }
    RCLCPP_INFO(get_node()->get_logger(), "  Chain has %d joints", chain_.getNrOfJoints());
    RCLCPP_INFO(get_node()->get_logger(), "  Chain has %d segments", chain_.getNrOfSegments());
    RCLCPP_INFO(get_node()->get_logger(), "  The kdl_chain_ segments are:");
    for (unsigned int i = 0; i < chain_.getNrOfSegments(); i++) {
        const KDL::Segment& segment = chain_.getSegment(i);
        RCLCPP_INFO(get_node()->get_logger(), "    %s", segment.getName().c_str());
    }
}

}  // namespace workpiece_control
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(workpiece_control::PotentialFieldController,
                       controller_interface::ControllerInterface)