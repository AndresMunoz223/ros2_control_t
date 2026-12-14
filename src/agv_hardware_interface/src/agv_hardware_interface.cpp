#include "agv_hardware_interface/agv_hardware_interface.hpp"

namespace agv_hardware_layer {

namespace {
// deci-RPM (RPM x10) -> rad/s : (v / 10) * 2*pi / 60
constexpr double kDeciRpmToRadS = M_PI / 300.0;
// rad/s -> RPM
constexpr double kRadSToRpm = 60.0 / (2.0 * M_PI);
// Firmware reports at 30 Hz; treat feedback as lost after this long without a frame
constexpr double kFeedbackTimeoutS = 0.25;
constexpr size_t kMaxRxBuffer = 1024;
rclcpp::Clock::SharedPtr throttle_clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
}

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
    motor_vel_.fill(0.);
    raw_vel_.fill(0.);
    rx_buffer_.clear();
    have_frame_ = false;

    motor_vel_sent_.fill(0.);
    feedback_ok_ = 0.;
    feedback_age_ = std::numeric_limits<double>::quiet_NaN();
    frames_rx_ = 0.;
    frames_rejected_ = 0.;
    unparsed_lines_ = 0.;
    serial_errors_ = 0.;

    serial_port_ = SerialPort("/dev/ttyMCU", BaudRate::B_115200, NumDataBits::EIGHT, Parity::NONE, NumStopBits::ONE);
    // Non-blocking reads: read() runs inside the control loop and must not stall it.
    serial_port_.SetTimeout(0);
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
    
    pollSerial(time);

    const bool feedback_ok = have_frame_ && (time - last_frame_time_).seconds() <= kFeedbackTimeoutS;

    feedback_ok_ = feedback_ok ? 1. : 0.;
    feedback_age_ = have_frame_ ? (time - last_frame_time_).seconds()
                                : std::numeric_limits<double>::quiet_NaN();

    //! Feedback watchdog: no frame recently -> report zero speed (position is held)
    if (!feedback_ok) {
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("agv_HWI"), *throttle_clock, 2000,
            "No odometry frame from STM32 in the last %.0f ms", kFeedbackTimeoutS * 1000.0);
    }

    //! STM32 reports signed wheel speed in the setpoint convention (M2/M4
    //! mirroring compensated in firmware), so it is used as-is.
    if (feedback_ok) {
        motor_vel_ = raw_vel_;
    } else {
        motor_vel_.fill(0.);
    }

    //! 1 Hz debug print of the latest encoder frame (throttled, does not touch the RX path)
    if (have_frame_) {
        RCLCPP_INFO_THROTTLE(rclcpp::get_logger("agv_HWI"), *throttle_clock, 1000,
            "Encoder odom [RPM] FL=%.1f FR=%.1f RR=%.1f RL=%.1f | pos [rad] %.2f %.2f %.2f %.2f | age %.0f ms",
            motor_vel_[0] * kRadSToRpm, motor_vel_[1] * kRadSToRpm,
            motor_vel_[2] * kRadSToRpm, motor_vel_[3] * kRadSToRpm,
            motor_pos_[0], motor_pos_[1], motor_pos_[2], motor_pos_[3],
            (time - last_frame_time_).seconds() * 1000.0);
    }

    //! Integrate measured wheel speed into position
    const double dt = period.seconds();
    for (size_t i = 0; i < 4; ++i) {
        motor_pos_[i] += motor_vel_[i] * dt;
    }

    return hardware_interface::return_type::OK;
}

void AgvHardwareInterface::pollSerial(const rclcpp::Time & time){
    std::string chunk;
    try{
        serial_port_.Read(chunk);
    }catch(Exception& e){
        serial_errors_ += 1.;
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("agv_HWI"), *throttle_clock, 2000,
            "Failed to read from serial port: %s", e.what());
        return;
    }
    if (chunk.empty()) return;

    rx_buffer_ += chunk;

    //! Consume every complete line, keep only the newest valid frame
    size_t nl;
    while ((nl = rx_buffer_.find('\n')) != std::string::npos) {
        const std::string line = rx_buffer_.substr(0, nl);
        rx_buffer_.erase(0, nl + 1);

        std::array<double, 4> vel;
        if (parseOdomFrame(line, vel)) {
            raw_vel_ = vel;
            last_frame_time_ = time;
            have_frame_ = true;
            frames_rx_ += 1.;
        } else if (line.find("ERR") != std::string::npos) {
            frames_rejected_ += 1.;
            RCLCPP_WARN(rclcpp::get_logger("agv_HWI"), "STM32 rejected a setpoint frame (ERR)");
        } else if (line.find_first_not_of(" \t\r") != std::string::npos) {
            unparsed_lines_ += 1.;
        }
    }

    //! Guard against garbage without newlines
    if (rx_buffer_.size() > kMaxRxBuffer) rx_buffer_.clear();
}

bool AgvHardwareInterface::parseOdomFrame(const std::string & line, std::array<double, 4> & vel_rad_s) const{
    const auto a = line.find('#');
    if (a == std::string::npos) return false;
    const auto b = line.find('%', a);
    if (b == std::string::npos) return false;

    const std::string payload = line.substr(a + 1, b - a - 1);
    long v[4];
    char extra;
    if (std::sscanf(payload.c_str(), "%ld,%ld,%ld,%ld%c", &v[0], &v[1], &v[2], &v[3], &extra) != 4) {
        return false;
    }
    //! Frame order M1..M4 == FL, FR, RR, RL (same order as the setpoints we send).
    //! M2/M4 mirroring is already compensated in firmware.
    for (size_t i = 0; i < 4; ++i) {
        vel_rad_s[i] = static_cast<double>(v[i]) * kDeciRpmToRadS;
    }
    return true;
}

hardware_interface::return_type AgvHardwareInterface::write
(const rclcpp::Time & time, const rclcpp::Duration & period){
    
    (void)time;
    (void)period;

    //! Setpoints: integer wheel RPM, rounded (firmware clamps to +-81 RPM).
    //! The rounded value is kept, back in rad/s, as the velocity_cmd_sent state
    //! so the logs show the quantisation the motors actually see.
    std::array<long, 4> rpm;
    for (size_t i = 0; i < 4; ++i) {
        rpm[i] = std::lround(motor_vel_targets_[i] * kRadSToRpm);
        motor_vel_sent_[i] = static_cast<double>(rpm[i]) / kRadSToRpm;
    }
    const std::string writeData = "#" + std::to_string(rpm[0]) + "," + std::to_string(rpm[1]) + "," +
                                  std::to_string(rpm[2]) + "," + std::to_string(rpm[3]) + "%";

    try{
        serial_port_.Write(writeData);
    }catch(Exception& e){
         serial_errors_ += 1.;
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

        //! Diagnostics for logging, not used by any controller (see the header)
        state_interfaces.emplace_back("front_left_wheel_joint", "velocity_cmd_sent", &motor_vel_sent_[0]);
        state_interfaces.emplace_back("front_right_wheel_joint", "velocity_cmd_sent", &motor_vel_sent_[1]);
        state_interfaces.emplace_back("rear_right_wheel_joint", "velocity_cmd_sent", &motor_vel_sent_[2]);
        state_interfaces.emplace_back("rear_left_wheel_joint", "velocity_cmd_sent", &motor_vel_sent_[3]);

        state_interfaces.emplace_back("mcu", "feedback_ok", &feedback_ok_);
        state_interfaces.emplace_back("mcu", "feedback_age", &feedback_age_);
        state_interfaces.emplace_back("mcu", "frames_rx", &frames_rx_);
        state_interfaces.emplace_back("mcu", "frames_rejected", &frames_rejected_);
        state_interfaces.emplace_back("mcu", "unparsed_lines", &unparsed_lines_);
        state_interfaces.emplace_back("mcu", "serial_errors", &serial_errors_);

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
