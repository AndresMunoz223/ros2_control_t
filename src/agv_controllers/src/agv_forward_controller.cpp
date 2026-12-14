#include "agv_controllers/agv_foward_controller.hpp" 

namespace agv_forward_controller{

AgvForwardController::AgvForwardController() : controller_interface::ControllerInterface(){

    //! The chassis parameters are only known after on_init() has read them, so
    //! the kinematic maps are built in on_configure() and not here.
    world_vel_to_wheel_vel_map.setZero();
    wheel_vel_to_world_vel_map.setZero();
    world_vel_vector.setZero();
    wheel_vel_vector.setZero();
    wheel_vel_measured.setZero();
    wheel_vel_filtered.setZero();
    wheel_vel_measured_prev.setZero();
    dead_time_elapsed_.fill(0.);

}

void AgvForwardController::build_kinematic_maps(){

    const double lxy = chassis_lx_ + chassis_ly_;


    world_vel_to_wheel_vel_map << 1., -1., -lxy,
                                  1.,  1.,  lxy,
                                  1.,  1., -lxy,
                                  1., -1.,  lxy;

    world_vel_to_wheel_vel_map /= wheel_radius_;

    wheel_vel_to_world_vel_map << 1.,          1.,         1.,          1.,
                                 -1.,          1.,         1.,         -1.,
                                 -1. / lxy,    1. / lxy,  -1. / lxy,    1. / lxy;

    wheel_vel_to_world_vel_map *= wheel_radius_ / 4.;

}

controller_interface::CallbackReturn
AgvForwardController::on_init(){

    joint_names_ = auto_declare<std::vector<std::string>>("joints", {});
    interface_name_ = auto_declare<std::string>("interface_name", "velocity");

    //! Chassis geometry, so the vehicle can be re-measured without a rebuild
    chassis_lx_ = auto_declare<double>("chassis_lx", chassis_lx_);
    chassis_ly_ = auto_declare<double>("chassis_ly", chassis_ly_);
    wheel_radius_ = auto_declare<double>("wheel_radius", wheel_radius_);

    //! Odometry
    odom_frame_id_ = auto_declare<std::string>("odom_frame_id", odom_frame_id_);
    base_frame_id_ = auto_declare<std::string>("base_frame_id", base_frame_id_);
    publish_odom_ = auto_declare<bool>("publish_odom", publish_odom_);
    publish_odom_tf_ = auto_declare<bool>("publish_odom_tf", publish_odom_tf_);
    open_loop_ = auto_declare<bool>("open_loop", open_loop_);
    cmd_timeout_ms_ = auto_declare<double>("cmd_timeout_ms", cmd_timeout_ms_);
    motor_tau_accel_ = auto_declare<double>("motor_tau_accel", motor_tau_accel_);
    motor_tau_decel_ = auto_declare<double>("motor_tau_decel", motor_tau_decel_);
    motor_dead_time_ = auto_declare<double>("motor_dead_time", motor_dead_time_);
    wheel_at_rest_tol_ = auto_declare<double>("wheel_at_rest_tolerance", wheel_at_rest_tol_);

    return controller_interface::CallbackReturn::SUCCESS;

}


controller_interface::CallbackReturn
AgvForwardController::on_configure(const rclcpp_lifecycle::State & previous_state){

        (void)previous_state;

        if (joint_names_.size() != 4){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "This controller drives a 4 wheel mecanum chassis, but %zu joints were given.",
                joint_names_.size());
            return controller_interface::CallbackReturn::ERROR;
        }

        if (wheel_radius_ <= 0. || (chassis_lx_ + chassis_ly_) <= 0.){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Invalid chassis geometry: wheel_radius=%f, chassis_lx=%f, chassis_ly=%f.",
                wheel_radius_, chassis_lx_, chassis_ly_);
            return controller_interface::CallbackReturn::ERROR;
        }

        if (motor_tau_accel_ < 0. || motor_tau_decel_ < 0. || motor_dead_time_ < 0. ||
            wheel_at_rest_tol_ < 0.){
            RCLCPP_ERROR(
                get_node()->get_logger(),
                "Motor lag parameters must be >= 0, got accel=%f s, decel=%f s, "
                "dead band=%f s, rest tolerance=%f rad/s.",
                motor_tau_accel_, motor_tau_decel_, motor_dead_time_, wheel_at_rest_tol_);
            return controller_interface::CallbackReturn::ERROR;
        }

        build_kinematic_maps();

        auto callback = [this](const Twist::SharedPtr msg) -> void
        {
            TwistCommand cmd;
            cmd.u = msg->linear.x;
            cmd.v = msg->linear.y;
            cmd.yaw = msg->angular.z;
            cmd.stamp_ms = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()).count());

            cmd_buffer_.writeFromNonRT(cmd);
        };

        //! subscribers, publishers and tf's

        twist_subs_ = get_node()->create_subscription<Twist>("/agv/cmd_vel", 10, callback);

        if (publish_odom_){
            odom_pub_ = get_node()->create_publisher<Odometry>("/odom", rclcpp::SystemDefaultsQoS());
            rt_odom_pub_ = std::make_unique<realtime_tools::RealtimePublisher<Odometry>>(odom_pub_);

            auto & odom_msg = rt_odom_pub_->msg_;
            odom_msg.header.frame_id = odom_frame_id_;
            odom_msg.child_frame_id = base_frame_id_;

            //! Dead reckoning off wheel velocities only: the pose covariance
            //! grows without bound, so advertise it as loose from the start and
            //! let AMCL correct it.
            odom_msg.pose.covariance[0] = 0.05;    // x
            odom_msg.pose.covariance[7] = 0.05;    // y
            odom_msg.pose.covariance[35] = 0.1;    // yaw
            odom_msg.twist.covariance[0] = 0.01;   // vx
            odom_msg.twist.covariance[7] = 0.01;   // vy
            odom_msg.twist.covariance[35] = 0.05;  // wz
        }

        if (publish_odom_tf_){
            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(get_node());
        }

        //! Controller state for logging (see publish_state). Names and size are
        //! set once here so the realtime loop only overwrites numbers.
        state_pub_ = get_node()->create_publisher<ControllerState>(
            "~/controller_state", rclcpp::SystemDefaultsQoS());
        rt_state_pub_ = std::make_unique<realtime_tools::RealtimePublisher<ControllerState>>(state_pub_);
        {
            auto & state_msg = rt_state_pub_->msg_;
            state_msg.header.frame_id = base_frame_id_;
            state_msg.dof_states.resize(joint_names_.size() + 3);
            for (size_t ii = 0; ii < joint_names_.size(); ii++){
                state_msg.dof_states[ii].name = joint_names_[ii];
            }
            state_msg.dof_states[joint_names_.size() + 0].name = "body_vx";
            state_msg.dof_states[joint_names_.size() + 1].name = "body_vy";
            state_msg.dof_states[joint_names_.size() + 2].name = "body_wz";
        }

        RCLCPP_INFO(
            get_node()->get_logger(),
            "Configured mecanum chassis: lx=%.3f m, ly=%.3f m, wheel radius=%.3f m. "
            "Odometry %s, odom->%s tf %s, motor breakaway dead band=%.3f s then "
            "tau=%.3f s up / %.3f s down.",
            chassis_lx_, chassis_ly_, wheel_radius_,
            publish_odom_ ? "on /odom" : "disabled",
            base_frame_id_.c_str(),
            publish_odom_tf_ ? "enabled" : "disabled",
            motor_dead_time_, motor_tau_accel_, motor_tau_decel_);

        return controller_interface::CallbackReturn::SUCCESS;

}

controller_interface::InterfaceConfiguration
AgvForwardController::command_interface_configuration() const
{

    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    
    config.names.reserve(joint_names_.size());
    for (auto joint_name : joint_names_){
        config.names.push_back(joint_name + "/" + interface_name_);
    }


    return config;
}

controller_interface::InterfaceConfiguration
AgvForwardController::state_interface_configuration() const
{

    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    config.names.reserve(joint_names_.size());
    for (auto joint_name : joint_names_){
        config.names.push_back(joint_name + "/" + "velocity");
    }

    return config;
}


controller_interface::CallbackReturn
AgvForwardController::on_activate(const rclcpp_lifecycle::State & previous_state){

    (void)previous_state;

    cmd_buffer_.writeFromNonRT(TwistCommand{});

    world_vel_vector.setZero();
    wheel_vel_vector.setZero();
    wheel_vel_measured.setZero();
    wheel_vel_filtered.setZero();
    wheel_vel_measured_prev.setZero();
    have_prev_measurement_ = false;

    //! Every wheel starts at rest, so every dead band starts armed
    dead_time_elapsed_.fill(0.);

    odom_x_ = 0.;
    odom_y_ = 0.;
    odom_yaw_ = 0.;

    return CallbackReturn::SUCCESS;

}

controller_interface::return_type
AgvForwardController::update(const rclcpp::Time & time, const rclcpp::Duration & period){

    now = std::chrono::steady_clock::now();
    now_ms = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count());

    const TwistCommand cmd = *(cmd_buffer_.readFromRT());

    //! Watchdog: an old or missing command stops the vehicle
    const bool cmd_is_fresh =
        cmd.stamp_ms != 0 &&
        static_cast<double>(now_ms - cmd.stamp_ms) < cmd_timeout_ms_;

    if (cmd_is_fresh){
        world_vel_vector << cmd.u, cmd.v, cmd.yaw;
        wheel_vel_vector = world_vel_to_wheel_vel_map * world_vel_vector;
    }else{
        world_vel_vector.setZero();
        wheel_vel_vector.setZero();
    }

    for (int ii = 0; ii < static_cast<int>(joint_names_.size()); ii++){
        (void)command_interfaces_[ii].set_value(wheel_vel_vector(ii));
    }

    //! Measured wheel speeds, read once per cycle for the odometry and the state message
    for (int ii = 0; ii < static_cast<int>(joint_names_.size()); ii++){
        const auto value = state_interfaces_[ii].get_optional();
        wheel_vel_measured(ii) = value.has_value() ? value.value() : 0.;
    }

    update_odometry(time, period);

    publish_state(time, period);

    return controller_interface::return_type::OK;
}

void AgvForwardController::publish_state(
    const rclcpp::Time & time, const rclcpp::Duration & period){

    const double dt = period.seconds();

    //! Acceleration by finite difference, updated every cycle even when the
    //! publisher is busy so the next sample still differences one period
    Eigen::Matrix<double, 4, 1> wheel_acc_measured = Eigen::Matrix<double, 4, 1>::Zero();
    if (have_prev_measurement_ && dt > 0.){
        wheel_acc_measured = (wheel_vel_measured - wheel_vel_measured_prev) / dt;
    }
    wheel_vel_measured_prev = wheel_vel_measured;
    have_prev_measurement_ = true;

    if (!rt_state_pub_ || !rt_state_pub_->trylock()){
        return;
    }

    const Eigen::Matrix<double, 3, 1> body_measured = wheel_vel_to_world_vel_map * wheel_vel_measured;
    const Eigen::Matrix<double, 3, 1> body_filtered = wheel_vel_to_world_vel_map * wheel_vel_filtered;

    auto & msg = rt_state_pub_->msg_;
    msg.header.stamp = time;

    for (int ii = 0; ii < 4; ii++){
        auto & s = msg.dof_states[ii];
        s.reference = wheel_vel_vector(ii);
        s.feedback = wheel_vel_measured(ii);
        s.feedback_dot = wheel_acc_measured(ii);
        s.error = s.reference - s.feedback;
        s.error_dot = 0.;
        s.output = wheel_vel_filtered(ii);
        s.time_step = dt;
    }

    for (int jj = 0; jj < 3; jj++){
        auto & s = msg.dof_states[4 + jj];
        s.reference = world_vel_vector(jj);
        s.feedback = body_measured(jj);
        s.feedback_dot = 0.;
        s.error = s.reference - s.feedback;
        s.error_dot = 0.;
        s.output = body_filtered(jj);
        s.time_step = dt;
    }

    rt_state_pub_->unlockAndPublish();
}

const Eigen::Matrix<double, 4, 1> &
AgvForwardController::filter_wheel_velocities(
    const Eigen::Matrix<double, 4, 1> & wheel_vel_in, double dt){

    //! Each motor is modelled as a breakaway dead band followed by a first order
    //! lag, w_f' = (w_in - w_f) / tau, discretised with the backward Euler form
    //! alpha = dt / (tau + dt). Backward Euler keeps the filter stable for any
    //! dt, unlike the forward Euler version which rings once dt approaches tau.
    //!
    //! The dead band is stiction, not a transport delay: a wheel that is already
    //! turning follows a new command immediately, while a wheel standing still
    //! has to be asked for theta seconds before it breaks away and starts to
    //! ramp. It re-arms only once that wheel's command drops back to zero, so a
    //! command that merely changes while the wheel rolls is never held back.
    //!
    //! The time constant is then chosen per wheel out of the two parameters: the
    //! input moving away from zero is the motor speeding up, towards zero is it
    //! stopping, and the brake is quicker than the spool up. A sign flip counts
    //! as whichever side the magnitude lands on, so passing through zero on the
    //! way to the other direction decelerates first and then accelerates.
    for (int ii = 0; ii < 4; ii++){
        const double w_in = wheel_vel_in(ii);
        const double w_f = wheel_vel_filtered(ii);

        const bool commanded = std::fabs(w_in) > wheel_at_rest_tol_;
        const bool standing_still = std::fabs(w_f) <= wheel_at_rest_tol_;

        if (!commanded){
            //! Asked to stop: arm the dead band for the next start from rest
            dead_time_elapsed_[ii] = 0.;
        }else if (standing_still && dead_time_elapsed_[ii] < motor_dead_time_){
            //! Still inside the dead band, so the wheel has not moved yet
            dead_time_elapsed_[ii] += dt;
            continue;
        }else{
            //! Broken away. Hold the timer there so a command change mid-roll
            //! does not pay the dead band again.
            dead_time_elapsed_[ii] = motor_dead_time_;
        }

        const bool speeding_up = std::fabs(w_in) >= std::fabs(w_f);
        const double tau = speeding_up ? motor_tau_accel_ : motor_tau_decel_;

        if (tau <= 0.){
            wheel_vel_filtered(ii) = w_in;
            continue;
        }

        const double alpha = dt / (tau + dt);

        wheel_vel_filtered(ii) += alpha * (w_in - w_f);
    }

    return wheel_vel_filtered;
}

void AgvForwardController::update_odometry(
    const rclcpp::Time & time, const rclcpp::Duration & period){

    if (!publish_odom_ && !publish_odom_tf_){
        return;
    }

    const double dt = period.seconds();
    if (dt <= 0.){
        return;
    }

    Eigen::Matrix<double, 3, 1> body_vel;

    //! The motor model always runs on the command. In open loop it stands in
    //! for the missing feedback; in closed loop it is only a prediction,
    //! published in ~/controller_state to compare against the measurement.
    //! The measured speeds already carry the real motor dynamics, so passing
    //! them through the model again would add its lag twice and its breakaway
    //! dead band would hide any wheel movement shorter than motor_dead_time.
    const Eigen::Matrix<double, 4, 1> & predicted = filter_wheel_velocities(wheel_vel_vector, dt);

    if (open_loop_){
        body_vel = wheel_vel_to_world_vel_map * predicted;
    }else{
        //! wheel_vel_measured was read from the state interfaces in update()
        body_vel = wheel_vel_to_world_vel_map * wheel_vel_measured;
    }

    const double u = body_vel(0);
    const double v = body_vel(1);
    const double wz = body_vel(2);

    //! Integrate the body velocity into the odom frame. Second order midpoint
    //! on the heading, which matters as soon as the vehicle turns and strafes
    //! at the same time.
    const double yaw_mid = odom_yaw_ + 0.5 * wz * dt;

    odom_x_ += (std::cos(yaw_mid) * u - std::sin(yaw_mid) * v) * dt;
    odom_y_ += (std::sin(yaw_mid) * u + std::cos(yaw_mid) * v) * dt;
    odom_yaw_ += wz * dt;

    //! Keep the heading in (-pi, pi]
    odom_yaw_ = std::atan2(std::sin(odom_yaw_), std::cos(odom_yaw_));

    const double qz = std::sin(odom_yaw_ * 0.5);
    const double qw = std::cos(odom_yaw_ * 0.5);

    if (publish_odom_ && rt_odom_pub_ && rt_odom_pub_->trylock()){
        auto & odom_msg = rt_odom_pub_->msg_;

        odom_msg.header.stamp = time;
        odom_msg.pose.pose.position.x = odom_x_;
        odom_msg.pose.pose.position.y = odom_y_;
        odom_msg.pose.pose.position.z = 0.;
        odom_msg.pose.pose.orientation.x = 0.;
        odom_msg.pose.pose.orientation.y = 0.;
        odom_msg.pose.pose.orientation.z = qz;
        odom_msg.pose.pose.orientation.w = qw;

        //! Twist is expressed in the child frame, so body velocities go in raw
        odom_msg.twist.twist.linear.x = u;
        odom_msg.twist.twist.linear.y = v;
        odom_msg.twist.twist.angular.z = wz;

        rt_odom_pub_->unlockAndPublish();
    }

    if (publish_odom_tf_ && tf_broadcaster_){
        geometry_msgs::msg::TransformStamped t;

        t.header.stamp = time;
        t.header.frame_id = odom_frame_id_;
        t.child_frame_id = base_frame_id_;

        t.transform.translation.x = odom_x_;
        t.transform.translation.y = odom_y_;
        t.transform.translation.z = 0.;
        t.transform.rotation.x = 0.;
        t.transform.rotation.y = 0.;
        t.transform.rotation.z = qz;
        t.transform.rotation.w = qw;

        tf_broadcaster_->sendTransform(t);
    }

}
}

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(agv_forward_controller::AgvForwardController, controller_interface::ControllerInterface)
