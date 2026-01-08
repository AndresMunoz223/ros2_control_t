#include "agv_controllers/agv_foward_controller.hpp" 

namespace agv_forward_controller{

AgvForwardController::AgvForwardController() : controller_interface::ControllerInterface(){


    //! Setting up the relationships beforehand
    world_vel_to_wheel_vel_map  << 1, -1, -(chassis_tw + chassis_wb),
                                   1,  1,  chassis_tw + chassis_wb,
                                   1, -1, chassis_tw + chassis_wb,
                                   1,  1, -(chassis_tw + chassis_wb);
    
    //! Using wheel radius
    world_vel_to_wheel_vel_map << world_vel_to_wheel_vel_map*(1/(this->wheel_radius));   
    RCLCPP_INFO(rclcpp::get_logger("Rov_hardware_abstraction"), "I INITIALIZED");                            

}

controller_interface::CallbackReturn
AgvForwardController::on_init(){

    joint_names_ = auto_declare<std::vector<std::string>>("joints", {});
    interface_name_ = auto_declare<std::string>("interface_name", "velocity");

    RCLCPP_INFO(rclcpp::get_logger("Rov_hardware_abstraction"), "I INIT");
    return controller_interface::CallbackReturn::SUCCESS;

}


controller_interface::CallbackReturn
AgvForwardController::on_configure(const rclcpp_lifecycle::State & previous_state){

 
        (void)previous_state;

        auto callback = [this](const Twist::SharedPtr msg) -> void
        {
            u_cmd_ = msg->linear.x;
            v_cmd_ = msg->linear.y;
            yaw_cmd_ = msg->angular.z;

            world_vel_vector << u_cmd_, v_cmd_, yaw_cmd_;
            wheel_vel_vector << world_vel_to_wheel_vel_map*world_vel_vector;
            RCLCPP_INFO(rclcpp::get_logger("Rov_hardware_abstraction"), "UPDATED");
            RCLCPP_INFO(
                rclcpp::get_logger("Rov_hardware_abstraction"),
                "Wheel velocity[0]: %f",
                wheel_vel_vector(0)
            );
            
        };

        //! publishers and tf's

        twist_subs_ = this->get_node()->create_subscription<Twist>("/agv/cmd_vel", 10, callback);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(get_node());
        
        RCLCPP_INFO(rclcpp::get_logger("Rov_hardware_abstraction"), "I CONFIG");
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
        config.names.push_back(joint_name + "/" + "position"); //! harcoded position for simplicity
    }

    return config;
}


controller_interface::CallbackReturn
AgvForwardController::on_activate(const rclcpp_lifecycle::State & previous_state){

    (void)previous_state;

    u_cmd_ = 0.;
    v_cmd_ = 0.;
    yaw_cmd_ = 0.;

    wheel_vel_vector << 0., 0., 0., 0.;

    RCLCPP_INFO(rclcpp::get_logger("Rov_hardware_abstraction"), "I ACTIVATE");
    return CallbackReturn::SUCCESS;

}

controller_interface::return_type
AgvForwardController::update(const rclcpp::Time & time, const rclcpp::Duration & period){

    (void)time;
    (void)period;

    for (int ii = 0; ii < (int)joint_names_.size(); ii++){
        (void)command_interfaces_[ii].set_value(wheel_vel_vector(ii));
    }

    return controller_interface::return_type::OK;
}
}

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(agv_forward_controller::AgvForwardController, controller_interface::ControllerInterface)