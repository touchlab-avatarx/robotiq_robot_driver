// Copyright (c) 2025 Touchlab Limited. All Rights Reserved
// Unauthorized copying or modifications of this file, via any medium is strictly prohibited.

#pragma once

#include <memory>
#include <string>
#include <vector>
#include <limits>
#include <thread>
#include <mutex>

#include "hardware_interface/visibility_control.h"
#include "modbus.h"  // NOLINT

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "realtime_tools/realtime_publisher.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/int32.hpp"


using GripStatusPublisher = realtime_tools::RealtimePublisher<std_msgs::msg::Int32>;
using Time = std::chrono::time_point<std::chrono::system_clock>;

namespace robotiq_robot_driver
{

struct RobotiqStateRaw
{
    u_int8_t gACT;
    u_int8_t gGTO;
    u_int8_t gSTA;
    u_int8_t gOBJ;
    u_int8_t gFLT;
    u_int8_t gPR;
    u_int8_t gPO;
    u_int8_t gCU;
    Time last_update;

    void update_from_message(const std::vector<u_int16_t>& data)
    {
        gACT = ((data[0]& 0xFF00) >> 8) & 0x1;
        gGTO = (((data[0]& 0xFF00) >> 8) >> 0x3) & 0x1;
        gSTA = (((data[0]& 0xFF00) >> 8) >> 0x4) & 0x3;
        gOBJ = (((data[0]& 0xFF00) >> 8) >> 0x6) & 0x3;

        gFLT = ((data[1]& 0xFF00) >> 8) & 0xF;
        gPR = (data[1] & 0x00FF);
        gPO = (data[2]& 0xFF00) >> 8;
        gCU = data[2] & 0x00FF;
    }
};

struct RobotiqCommandRaw
{
    u_int8_t rACT;
    u_int8_t rGTO;
    u_int8_t rATR;
    u_int8_t rPR;
    u_int8_t rSP;
    u_int8_t rFR;

    void update_message(std::vector<u_int16_t>& data) const
    {
        data.resize(3);
        data[0] = (static_cast<u_int16_t>(rACT & 0x1) | ((rGTO << 0x3) & 0x8) |
            ((rATR << 0x4) & 0x10)) << 8;
        data[1] = rPR;
        data[2] = (static_cast<u_int16_t>(rSP) << 8) + (rFR);
    }
};

class RobotiqPositionHardwareInterface : public hardware_interface::SystemInterface
{
public:
    RCLCPP_SHARED_PTR_DEFINITIONS(RobotiqPositionHardwareInterface)

    virtual ~RobotiqPositionHardwareInterface();

    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareInfo& system_info) final;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() final;

    std::vector<hardware_interface::CommandInterface> export_command_interfaces() final;

    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State& previous_state) final;
    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State& previous_state) final;

    hardware_interface::return_type read(const rclcpp::Time& time,
        const rclcpp::Duration& period) final;
    hardware_interface::return_type write(const rclcpp::Time& time,
        const rclcpp::Duration& period) final;

    hardware_interface::return_type prepare_command_mode_switch(
        const std::vector<std::string>& start_interfaces,
        const std::vector<std::string>& stop_interfaces) final;

    hardware_interface::return_type perform_command_mode_switch(
        const std::vector<std::string>& start_interfaces,
        const std::vector<std::string>& stop_interfaces) final;

    static constexpr double NO_NEW_CMD_ = std::numeric_limits<double>::quiet_NaN();

protected:
    void send_command(const std::vector<uint16_t>& data);
    bool read_state(std::vector<uint16_t>& data);

    void run();

    std::shared_ptr<modbus_t> modbus_;

    std::vector<double> hw_commands_positions_;
    std::vector<double> hw_commands_velocities_;
    std::vector<double> hw_commands_effort_;
    std::vector<double> hw_states_positions_;
    std::vector<double> hw_states_velocities_;
    std::vector<double> hw_states_effort_;
    std::vector<double> hw_states_command_;

    int command_interface_id_;

    RobotiqCommandRaw command_;
    RobotiqStateRaw state_;
    std::vector<u_int16_t> command_data_;
    std::vector<u_int16_t> state_data_;
    double width_;

    std::unique_ptr<std::thread> main_thread_;
    bool keep_running_;
    std::mutex data_mutex_;

    std::shared_ptr<rclcpp::Clock> clock_;

    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr grip_publisher_;
    std::shared_ptr<GripStatusPublisher> grip_realtime_publisher_;
    std::string prefix_;
    std::shared_ptr<rclcpp::Node> node_;
};

}  // namespace robotiq_robot_driver
