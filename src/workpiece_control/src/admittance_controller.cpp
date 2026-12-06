#include "workpiece_control/admittance_controller.hpp"
#include "franka_kdl/robot_constants.hpp"
#include "franka_kdl/solver.hpp"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <controller_interface/controller_interface.hpp>
#include <urdf/model.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <kdl/frames.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>


namespace workpiece_control {


controller_interface::return_type AdmittanceController::update(
  const rclcpp::Time& /*time*/,
  const rclcpp::Duration& period) {
    // Update joint states from hardware state interface
    updateJointStates();

    const double dt = period.seconds();
    elapsed_time_ = elapsed_time_ + dt;

    // Save current state to KDL variables for solvers
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        q_kdl_(i) = position_interface_vals_(i);
        q_dot_kdl_(i) = velocity_interface_vals_(i);
    }

    // Current EE pose
    solver_->computeFK(q_kdl_, x_kdl_);

    // Read the goal pose and convert it into KDL Frame
    xd_kdl_ = *rt_goal_pose_buffer_.readFromRT()->get();

    // Read the force measurement
    if (use_fake_wrench_.load()) {
        h_e_ = *rt_fake_wrench_.readFromRT()->get();
    }
    else {
        h_e_ = *rt_force_torque_.readFromRT()->get();
    }

    // Low-pass filter force measurement in sensor frame
    h_e_ = h_e_old_ + 0.8 * (h_e_ - h_e_old_);
    h_e_old_ = h_e_;

    /**
     * DONE: Rotate from sensor frame to desired pose frame.
     * hint: we can do two separate rotations, like when chaining transforms
     */
    KDL::Rotation R_base_sensor = x_kdl_.M;

    KDL::Rotation R_desired_base = xd_kdl_.M.Inverse();

    KDL::Rotation R_desired_sensor = R_desired_base * R_base_sensor;

    KDL::Vector f = R_desired_sensor * KDL::Vector(h_e_(0), h_e_(1), h_e_(2));

    KDL::Vector t = R_desired_sensor * KDL::Vector(h_e_(3), h_e_(4), h_e_(5));

    Vector6d h_desired;
    h_desired << f.x(), f.y(), f.z(), t.x(), t.y(), t.z();

    /**
     * DONE: Compute the compliant frame.
     * hint: use equations 11-13 from the assignment to get z_tilde and integrate
     * to get compliant frame with code snippets shown in assignment.
     * You can also use ODE solver to get z_tilde.
     */
    // z2_dot
    Vector6d z_tilde_ddot = Mt_.inverse() * (h_desired - Kd_ * z_tilde_dot_ - Kp_ * z_tilde_);

    z_tilde_dot_ += z_tilde_ddot * dt;

    z_tilde_ += z_tilde_dot_ * dt;

    // Calculate compliant frame
    KDL::Twist delta(KDL::Vector(z_tilde_(0), z_tilde_(1), z_tilde_(2)), KDL::Vector(z_tilde_(3), z_tilde_(4), z_tilde_(5)));

    Tt_ = xd_kdl_ * KDL::addDelta(KDL::Frame::Identity(), -delta, 1.0);

    /**
     * DONE: Compute error in task space.
     */
    KDL::Twist error = KDL::diff(x_kdl_, Tt_);
    x_error_ << error.vel.x(), error.vel.y(), error.vel.z(), error.rot.x(), error.rot.y(), error.rot.z();

    // Get dynamics parameters and Jacobian
    solver_->compute_dyn_params(q_kdl_, q_dot_kdl_, M_kdl_, G_kdl_, C_kdl_);
    solver_->compute_jac(q_kdl_, J_kdl_);
    solver_->compute_jac_dot(q_kdl_, q_dot_kdl_, J_dot_kdl_);

    // Copy data to Eigen variables for matrix computations
    M_ = M_kdl_.data;
    G_ = G_kdl_.data;
    C_ = C_kdl_.data;
    J_ = J_kdl_.data;
    J_dot_ = J_dot_kdl_.data;
    q_ = q_kdl_.data;
    q_dot_ = q_dot_kdl_.data;

    // Jacobian pseudo-inverse
    solver_->get_damped_pseudo_inverse(J_, J_pinv_);

    // Null space stabilizing torque
    // 7DOF manipulator is redundant so some of the joints might move even
    // when the end effector is in the goal pose. tau_null prohibits this
    // without affecting the pose tracking
    Eigen::MatrixXd M_inv = M_.inverse();
    Eigen::MatrixXd Lambda_inv = J_ * M_inv * J_.transpose();
    Eigen::MatrixXd J_bar = M_inv * J_.transpose() * Lambda_inv.inverse();
    Eigen::MatrixXd N = Eigen::MatrixXd::Identity(NUM_JOINTS, NUM_JOINTS) - J_.transpose() * J_bar.transpose();
    tau_null_ = N.transpose() * (-0.75 * q_dot_);

    // Compute torque command
    /**
     * DONE: compute tau_pos_ with inverse dynamics controller
     */
    // Current Cartesian velocity
    x_dot_ = J_ * q_dot_;

    // Cartesian acceleration command
    Vector6d x_ddot_cmd = Kp_track_ * x_error_ - Kd_track_ * x_dot_;

    // Joint acceleration command
    Vector7d u = J_pinv_ * (x_ddot_cmd - J_dot_ * q_dot_);

    // Inverse dynamics
    tau_pos_ = M_ * u + C_ + G_;
    tau_ = tau_pos_ + tau_null_;
    // Send torque commands to the hardware command interface
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        command_interfaces_[i].set_value(tau_(i));
    }

    return controller_interface::return_type::OK;
}

CallbackReturn AdmittanceController::on_init() {
    // Get parameters from franka_controllers.yaml
    try {
        joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
        command_interface_types_ = auto_declare<std::vector<std::string>>(
            "command_interfaces", command_interface_types_);
        state_interface_types_ = auto_declare<std::vector<std::string>>(
            "state_interfaces", state_interface_types_);

        root_link_ = auto_declare<std::string>("root_link", root_link_);
        tip_link_ = auto_declare<std::string>("tip_link", tip_link_);
        
        auto_declare<std::vector<double>>(
            "virtual_mass", {2.0, 2.0, 2.0, 0.1, 0.1, 0.1});

        auto_declare<std::vector<double>>(
            "stiffness", {20.0, 20.0, 20.0, 5.0, 5.0, 5.0});

        auto_declare<double>("damping_ratio", 1.0);
        auto_declare<bool>("use_fake_wrench", true);
    } 
    catch (const std::exception& e) {
        fprintf(stderr, "Exception thrown during init stage (on_init) with message: %s \n", e.what());
        return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(get_node()->get_logger(), "Robot initialization done.");
    return CallbackReturn::SUCCESS;
}

CallbackReturn AdmittanceController::on_configure(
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
        "/goal_pose", rclcpp::SystemDefaultsQoS(), std::bind(&AdmittanceController::goal_pose_callback,
        this, std::placeholders::_1));

    force_torque_subscriber_ = get_node()->create_subscription<geometry_msgs::msg::WrenchStamped>(
        "/sensor_joint/force_torque", rclcpp::SystemDefaultsQoS(),
        std::bind(&AdmittanceController::force_torque_callback, this, std::placeholders::_1));
    fake_wrench_subscriber_ = get_node()->create_subscription<geometry_msgs::msg::WrenchStamped>(
        "/sensor_joint/force_torque/fake", rclcpp::SystemDefaultsQoS(),
        std::bind(&AdmittanceController::fake_wrench_callback, this, std::placeholders::_1));

    // Parameter callback for using force measurement
    parameter_callback_handle_ = get_node()->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        for (const auto& param : parameters) {
            if (param.get_name() == "use_fake_wrench") {
                use_fake_wrench_.store(param.as_bool());
                RCLCPP_INFO(get_node()->get_logger(), "use_fake_wrench set to %s",
                            param.as_bool() ? "true" : "false");
            }
        }
        return result;
    });

    RCLCPP_INFO(get_node()->get_logger(), "Robot configuration done.");
    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
AdmittanceController::command_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto & jname : joint_names_) {
        for (const auto & interface_type : command_interface_types_) {
            config.names.push_back(jname + "/" + interface_type);
        }
    }
    return config;
}

controller_interface::InterfaceConfiguration
AdmittanceController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto & jname : joint_names_) {
        for (const auto & interface_type : state_interface_types_) {
            config.names.push_back(jname + "/" + interface_type);
        }
    }
    return config;
}

CallbackReturn AdmittanceController::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
    updateJointStates();
    elapsed_time_ = 0.0;

    // Read parameters from YAML
    const auto virtual_mass =
        get_node()->get_parameter("virtual_mass").as_double_array();

    const auto stiffness =
        get_node()->get_parameter("stiffness").as_double_array();

    const double zeta =
        get_node()->get_parameter("damping_ratio").as_double();

    // Validate parameters
    if (virtual_mass.size() != NUM_TASK ||
        stiffness.size() != NUM_TASK ||
        zeta <= 0.0) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Invalid admittance parameters: expected 6 mass and stiffness values and positive damping ratio.");
        return CallbackReturn::ERROR;
    }

    // Initialize admittance matrices
    Mt_.setZero();
    Kp_.setZero();
    Kd_.setZero();

    for (int i = 0; i < NUM_TASK; ++i) {
        if (virtual_mass[i] <= 0.0 || stiffness[i] <= 0.0) {
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Virtual mass and stiffness values must be positive.");
            return CallbackReturn::ERROR;
        }

        Mt_(i, i) = virtual_mass[i];
        Kp_(i, i) = stiffness[i];

        // Critical damping ratio
        Kd_(i, i) = 2.0 * zeta *
                    std::sqrt(stiffness[i] * virtual_mass[i]);
    }

    // Cartesian tracking gains
    Kp_track_.setZero();
    Kp_track_.diagonal() << 25.0, 25.0, 25.0,
                            16.0, 16.0, 16.0;

    Kd_track_.setZero();
    Kd_track_.diagonal() << 10.0, 10.0, 10.0,
                            8.0, 8.0, 8.0;

    z_tilde_ = Vector6d::Zero();
    z_tilde_dot_ = Vector6d::Zero();

    M_kdl_.resize(NUM_JOINTS);
    G_kdl_.resize(NUM_JOINTS);
    C_kdl_.resize(NUM_JOINTS);
    J_kdl_.resize(NUM_JOINTS);
    J_dot_kdl_.resize(NUM_JOINTS);
    q_kdl_.resize(NUM_JOINTS);
    q_dot_kdl_.resize(NUM_JOINTS);

    // Initialize realtime buffer
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        q_kdl_(i) = position_interface_vals_(i);
    }

    KDL::Frame current_pose;
    solver_->computeFK(q_kdl_, current_pose);

    rt_goal_pose_buffer_.writeFromNonRT(
        std::make_shared<KDL::Frame>(current_pose));

    Vector6d h_e = Vector6d::Zero();
    auto h_e_ptr = std::make_shared<Vector6d>(h_e);
    rt_force_torque_.writeFromNonRT(h_e_ptr);
    rt_fake_wrench_.writeFromNonRT(h_e_ptr);
    h_e_old_ = Vector6d::Zero();

    RCLCPP_INFO(
        get_node()->get_logger(),
        "Admittance activated. Mass: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]",
        virtual_mass[0], virtual_mass[1], virtual_mass[2],
        virtual_mass[3], virtual_mass[4], virtual_mass[5]);

    return CallbackReturn::SUCCESS;
}

void AdmittanceController::updateJointStates() {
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

// Goal pose subscriber callback
void AdmittanceController::goal_pose_callback(const std::shared_ptr<geometry_msgs::msg::PoseStamped> msg) {
    auto xd = std::make_shared<KDL::Frame>();

    xd->p = KDL::Vector(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    xd->M = KDL::Rotation::Quaternion(
        msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z, msg->pose.orientation.w);

    rt_goal_pose_buffer_.writeFromNonRT(xd);
}

// Force torque subscriber callback
void AdmittanceController::force_torque_callback(const std::shared_ptr<geometry_msgs::msg::WrenchStamped> msg) {
    Vector6d h_e(msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
                 msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z);
    auto h_e_ptr = std::make_shared<Vector6d>(h_e);
    rt_force_torque_.writeFromNonRT(h_e_ptr);
}

void AdmittanceController::fake_wrench_callback(const std::shared_ptr<geometry_msgs::msg::WrenchStamped> msg) {
    Vector6d h_e(msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
                 msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z);
    auto h_e_ptr = std::make_shared<Vector6d>(h_e);
    rt_fake_wrench_.writeFromNonRT(h_e_ptr);
}

// Debug print functions to reduce clutter in controller code
void AdmittanceController::kdl_chain_error_print() {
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

void AdmittanceController::kdl_chain_success_print() {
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
PLUGINLIB_EXPORT_CLASS(
    workpiece_control::AdmittanceController,
    controller_interface::ControllerInterface
)