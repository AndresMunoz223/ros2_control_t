#pragma once
#include "vector"
#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include <stdbool.h> 
#include <math.h>
#include <thread>
#include <cstdio>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <iostream>
#include <atomic>
#include <array>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "eigen3/Eigen/Dense"
#include "std_msgs/msg/float32_multi_array.hpp"

#include <CppLinuxSerial/SerialPort.hpp>

//! Ros2 control stuff....
#include "hardware_interface/system_interface.hpp" //! -> system for simplicity.

using namespace mn::CppLinuxSerial;

using FloatArray32 = std_msgs::msg::Float32MultiArray;

namespace agv_hardware_layer {

class AgvHardwareInterface : public hardware_interface::SystemInterface
{
   
    public:

    ~AgvHardwareInterface();

    hardware_interface::CallbackReturn
        on_configure(const rclcpp_lifecycle::State & previus_state) override;
    hardware_interface::CallbackReturn
        on_activate(const rclcpp_lifecycle::State & previus_state) override;
    hardware_interface::CallbackReturn
        on_deactivate(const rclcpp_lifecycle::State & previus_state) override;

    hardware_interface::CallbackReturn
        on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
    hardware_interface::return_type
        read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    hardware_interface::return_type
        write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    std::vector<hardware_interface::StateInterface>
        export_state_interfaces() override;
    
    std::vector<hardware_interface::CommandInterface>
        export_command_interfaces() override;
    void    
        cleanup();

    private:
        std::array<double, 4> motor_vel_;
        std::array<double, 4> motor_pos_;
        std::array<double, 4> motor_vel_targets_;
        SerialPort serial_port_;
        std::string delimiter = "|";

        //! STM32 odometry stream: "#v1,v2,v3,v4%\r\n", vX = wheel RPM x10 @ 30 Hz
        std::string rx_buffer_;
        rclcpp::Time last_frame_time_{0, 0, RCL_ROS_TIME};
        bool have_frame_ = false;

        //! Last decoded encoder speeds [rad/s], signed, from the latest frame
        std::array<double, 4> raw_vel_{};

        //! Diagnostics, exported as extra read-only state interfaces so that
        //! joint_state_broadcaster carries them on /dynamic_joint_states,
        //! where agv_logging records them. Counters are doubles because every
        //! ros2_control interface is.
        //!   <joint>/velocity_cmd_sent  setpoint written to the MCU after rounding to integer RPM [rad/s]
        //!   mcu/feedback_ok            1 while encoder frames arrive within kFeedbackTimeoutS, else 0
        //!   mcu/feedback_age           time since the last valid frame [s], NaN before the first
        //!   mcu/frames_rx              valid odometry frames received
        //!   mcu/frames_rejected        "ERR" replies, the MCU rejected a setpoint frame
        //!   mcu/unparsed_lines         non-empty lines that were neither a frame nor ERR
        //!   mcu/serial_errors          serial read/write exceptions
        std::array<double, 4> motor_vel_sent_{};
        double feedback_ok_ = 0.;
        double feedback_age_ = std::numeric_limits<double>::quiet_NaN();
        double frames_rx_ = 0.;
        double frames_rejected_ = 0.;
        double unparsed_lines_ = 0.;
        double serial_errors_ = 0.;

        bool parseOdomFrame(const std::string & line, std::array<double, 4> & vel_rad_s) const;
        void pollSerial(const rclcpp::Time & time);

    //! --------------------------------------------

};

}