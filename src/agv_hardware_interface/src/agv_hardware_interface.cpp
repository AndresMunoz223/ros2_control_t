#include "agv_hardware_interface/agv_hardware_interface.hpp"

namespace agv_hardware_layer {

hardware_interface::CallbackReturn AgvHardwareInterface::on_init(const hardware_interface::HardwareComponentInterfaceParams & params){
    
    if(hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS){
        return hardware_interface::CallbackReturn::ERROR;
    }

    info_ = params.hardware_info;

    RCLCPP_INFO(rclcpp::get_logger("AGV_hardware_abstraction"), "I STARTED");
    
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AgvHardwareInterface::on_configure
(const rclcpp_lifecycle::State & previus_state){

    (void)previus_state;
    try {

    motor_vel_targets_[0] = 0.;
    motor_vel_targets_[1] = 0.;
    motor_vel_targets_[2] = 0.;
    motor_vel_targets_[3] = 0.;
    motor_pos_[0] = 0.;
    motor_pos_[1] = 0.;
    motor_pos_[2] = 0.;
    motor_pos_[3] = 0.;

    
    serial_port_ = SerialPort("/dev/ttyACM0", BaudRate::B_115200, NumDataBits::EIGHT, Parity::NONE, NumStopBits::ONE);
	serial_port_.SetTimeout(100); // Block for up to 100ms to receive data
	serial_port_.Open();
    }catch(Exception& e){
        RCLCPP_INFO(rclcpp::get_logger("agv_HWI"), "Failed to config the serial port");
        return hardware_interface::CallbackReturn::FAILURE;
    }

    RCLCPP_INFO(rclcpp::get_logger("agv_HWI"), "I CONFIG");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AgvHardwareInterface::on_activate
(const rclcpp_lifecycle::State & previous_state){
    (void)previous_state;
    RCLCPP_INFO(rclcpp::get_logger("agv_hardware_abstraction"), "I'M ACTIVATING'");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AgvHardwareInterface::on_deactivate
(const rclcpp_lifecycle::State & previous_state){
    
    try{
    serial_port_.Close();
    }catch(Exception& e){
    RCLCPP_INFO(rclcpp::get_logger("agv_hardware_abstraction"), "Failed to config the serial port");   
    }
    
    (void)previous_state;
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type AgvHardwareInterface::read
(const rclcpp::Time & time, const rclcpp::Duration & period){
    
    (void)time;
    (void)period;

    motor_vel_[0] = motor_vel_targets_[0];
    motor_vel_[1] = motor_vel_targets_[1];
    motor_vel_[2] = motor_vel_targets_[2];
    motor_vel_[3] = motor_vel_targets_[3];

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type AgvHardwareInterface::write
(const rclcpp::Time & time, const rclcpp::Duration & period){
    
    (void)time;
    (void)period;

    std::string writeData = 
    std::to_string(motor_vel_targets_[0]) + "|" +
    std::to_string(motor_vel_targets_[1]) + "|" + 
    std::to_string(motor_vel_targets_[2]) + "|" +
    std::to_string(motor_vel_targets_[3]) + "\n";


    //! mock displacement
    for (int i = 0; i < 4; ++i) {
        const double dt = period.seconds();
        motor_pos_[i] += motor_vel_[i] * dt;
        // RCLCPP_INFO(rclcpp::get_logger("agv_HWI"),"%f %d:", motor_pos_[i], i);
    }

    try{
        serial_port_.Write(writeData);
    }catch(Exception& e){
         RCLCPP_INFO(rclcpp::get_logger("agv_hardware_abstraction"), "Failed to write to serial port");   
    }

    return hardware_interface::return_type::OK;

}

std::vector<hardware_interface::StateInterface>
AgvHardwareInterface::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;

        state_interfaces.emplace_back("front_left_wheel_joint", "velocity", &motor_vel_[0]);
        state_interfaces.emplace_back("front_right_wheel_joint", "velocity", &motor_vel_[1]);
        state_interfaces.emplace_back("rear_right_wheel_joint", "velocity", &motor_vel_[2]);
        state_interfaces.emplace_back("rear_left_wheel_joint", "velocity", &motor_vel_[3]);

        state_interfaces.emplace_back("front_left_wheel_joint", "position", &motor_pos_[0]);
        state_interfaces.emplace_back("front_right_wheel_joint", "position", &motor_pos_[1]);
        state_interfaces.emplace_back("rear_right_wheel_joint", "position", &motor_pos_[2]);
        state_interfaces.emplace_back("rear_left_wheel_joint", "position", &motor_pos_[3]);
        
    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
AgvHardwareInterface::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;

        command_interfaces.emplace_back("front_left_wheel_joint", "velocity", &motor_vel_targets_[0]);
        command_interfaces.emplace_back("front_right_wheel_joint", "velocity", &motor_vel_targets_[1]);
        command_interfaces.emplace_back("rear_right_wheel_joint", "velocity", &motor_vel_targets_[2]);
        command_interfaces.emplace_back("rear_left_wheel_joint", "velocity", &motor_vel_targets_[3]);
        
    return command_interfaces;
}

AgvHardwareInterface::~AgvHardwareInterface(){
    this->cleanup();
}

void AgvHardwareInterface::cleanup(){
    serial_port_.Close();
}
}

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(agv_hardware_layer::AgvHardwareInterface, hardware_interface::SystemInterface)
