// Copyright (c) 2025 Touchlab Limited. All Rights Reserved
// Unauthorized copying or modifications of this file, via any medium is strictly prohibited.

#include <algorithm>
#include <chrono>
#include <thread>

#include <robotiq_robot_driver/hardware_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

using namespace std::chrono_literals;

namespace robotiq_robot_driver
{

auto logger = rclcpp::get_logger("RobotiqPositionHardwareInterface");

double clip(double value, double l, double u)
{
    return value < l ? l : (value > u ? u : value);
}

hardware_interface::CallbackReturn
RobotiqPositionHardwareInterface::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params)
{
    if (hardware_interface::SystemInterface::on_init(params) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    clock_ = std::shared_ptr<rclcpp::Clock>(new rclcpp::Clock(RCL_STEADY_TIME));

    bool found_controlled_joint = false;
    int id = 0;
    for (const hardware_interface::ComponentInfo & joint : info_.joints)
    {
        if (joint.command_interfaces.size() != 0 && found_controlled_joint)
        {
            RCLCPP_FATAL(logger,
                "Joint '%s' has %zu command interfaces. 0 expected.", joint.name.c_str(),
                joint.command_interfaces.size());
            return hardware_interface::CallbackReturn::ERROR;
        }

        bool is_controlled_joint = joint.command_interfaces.size() != 0;

        if (joint.state_interfaces.size() != (is_controlled_joint ? 4 : 3))
        {
            RCLCPP_FATAL(logger,
                "Joint '%s' has %zu state interfaces. 3 expected.", joint.name.c_str(),
                joint.state_interfaces.size());
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (!(joint.state_interfaces[0].name == hardware_interface::HW_IF_POSITION ||
          joint.state_interfaces[0].name == hardware_interface::HW_IF_VELOCITY ||
          joint.state_interfaces[0].name == hardware_interface::HW_IF_EFFORT ||
          joint.state_interfaces[0].name == "command"))
        {
            RCLCPP_FATAL(logger,
                "Joint '%s' has %s state interface. Expected %s, %s, or %s.", joint.name.c_str(),
                joint.state_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION,
                hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT);
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (!found_controlled_joint && joint.command_interfaces.size() == 3)
        {
            if (joint.command_interfaces[0].name == hardware_interface::HW_IF_POSITION ||
                joint.state_interfaces[0].name == hardware_interface::HW_IF_VELOCITY ||
                joint.state_interfaces[0].name == hardware_interface::HW_IF_EFFORT)
            {
                command_interface_id_ = id;
            } else {
                RCLCPP_FATAL(
                    logger, "Joint '%s' has %s command interface. Expected %s.", joint.name.c_str(),
                    joint.command_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
        ++id;
    }

    const std::string& cmd_joint = info_.joints[command_interface_id_].name;
    position_state_name_ = cmd_joint + "/" + hardware_interface::HW_IF_POSITION;
    velocity_state_name_ = cmd_joint + "/" + hardware_interface::HW_IF_VELOCITY;
    effort_state_name_ = cmd_joint + "/" + hardware_interface::HW_IF_EFFORT;
    command_state_name_ = cmd_joint + "/command";
    position_command_name_ = cmd_joint + "/" + hardware_interface::HW_IF_POSITION;
    velocity_command_name_ = cmd_joint + "/" + hardware_interface::HW_IF_VELOCITY;
    effort_command_name_ = cmd_joint + "/" + hardware_interface::HW_IF_EFFORT;

    command_data_.resize(3);
    state_data_.resize(3);

    if (info_.hardware_parameters.find("prefix") == info_.hardware_parameters.end())
    {
        prefix_ = "gripper_hardware";
    } else {
        prefix_ = info_.hardware_parameters["prefix"] + "gripper_hardware";
    }

    rclcpp::NodeOptions node_options;
    node_options.allow_undeclared_parameters(true);
    node_options.automatically_declare_parameters_from_overrides(true);
    node_ = rclcpp::Node::make_shared(prefix_, node_options);

    std::thread ros_thread([this]() -> void {
        rclcpp::spin(node_);
        rclcpp::shutdown();
    });
    ros_thread.detach();

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
RobotiqPositionHardwareInterface::on_activate(const rclcpp_lifecycle::State& previous_state)
{
    if (info_.hardware_parameters.find("width") == info_.hardware_parameters.end())
    {
        width_ = 0.14;
    } else {
        width_ = std::stod(info_.hardware_parameters["width"]);
    }
    std::string port = info_.hardware_parameters["robot_port"];
    RCLCPP_INFO(logger, "Connecting robotiq on port '%s'", port.c_str());
    modbus_ = std::shared_ptr<modbus_t>(modbus_new_rtu(port.c_str(), 115200, 'N', 8, 1),
        modbus_free);
    modbus_set_slave(modbus_.get(), 0x0009);
    modbus_rtu_set_serial_mode(modbus_.get(), MODBUS_RTU_RS485);
    modbus_rtu_set_rts(modbus_.get(), MODBUS_RTU_RTS_NONE);

    if (modbus_connect(modbus_.get()) == -1)
    {
        RCLCPP_FATAL(logger, "Can't connect to port '%s'", port.c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }

    grip_realtime_publisher_ = std::make_shared<GripStatusPublisher>(node_, "~/grip",
        rclcpp::SystemDefaultsQoS());

    for (const hardware_interface::ComponentInfo & joint : info_.joints)
    {
        for (const char* interface : {hardware_interface::HW_IF_POSITION,
            hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT})
        {
            const std::string name = joint.name + "/" + interface;
            if (std::isnan(get_state(name)))
            {
                set_state(name, 0.0);
            }
        }
    }
    if (std::isnan(get_command(position_command_name_)))
    {
        set_command(position_command_name_, width_);
    }
    if (std::isnan(get_command(velocity_command_name_)))
    {
        set_command(velocity_command_name_, 0.1);
    }
    if (std::isnan(get_command(effort_command_name_)))
    {
        set_command(effort_command_name_, 100.0);
    }

    RCLCPP_INFO_STREAM(logger, "Activating gripper ...");

    // Reset
    command_.rACT = 0;
    command_.rGTO = 0;
    command_.rATR = 0;
    command_.rPR = 0;
    command_.rSP = 0;
    command_.rFR = 0;
    command_.update_message(command_data_);
    send_command(command_data_);

    // Activate
    command_.rACT = 1;
    command_.rGTO = 1;
    command_.rATR = 0;
    command_.rPR = 0;
    command_.rSP = 255;
    command_.rFR = 150;
    command_.update_message(command_data_);
    send_command(command_data_);

    auto activate_time = std::chrono::system_clock::now();
    bool activated = false;
    while (std::chrono::duration<double>(std::chrono::system_clock::now() - activate_time).count()
        < 5.0)
    {
        send_command(command_data_);
        std::this_thread::sleep_for(100ms);
        read_state(state_data_);
        state_.update_from_message(state_data_);
        if ((state_.gFLT & 0x0F) != 5)
        {
            activated = true;
            break;
        }
    }
    if (activated)
    {
        keep_running_ = true;
        main_thread_.reset(new std::thread([&]() {run();}));
        std::this_thread::sleep_for(2s);
        return hardware_interface::CallbackReturn::SUCCESS;
    } else {
        RCLCPP_FATAL(logger, "Failed to activate gripper within 5s.");
        return hardware_interface::CallbackReturn::ERROR;
    }
}

void RobotiqPositionHardwareInterface::send_command(const std::vector<uint16_t>& data)
{
    modbus_write_registers(modbus_.get(), 1000, data.size(), data.data());
}

bool RobotiqPositionHardwareInterface::read_state(std::vector<uint16_t>& data)
{
    return modbus_read_registers(modbus_.get(), 2000, data.size(), data.data()) > 0;
}

hardware_interface::CallbackReturn
RobotiqPositionHardwareInterface::on_deactivate(const rclcpp_lifecycle::State& previous_state)
{
    keep_running_ = false;
    if (main_thread_ && main_thread_->joinable())
        main_thread_->join();
    if (modbus_)
        modbus_close(modbus_.get());
    modbus_.reset();
    grip_realtime_publisher_.reset();
    return hardware_interface::CallbackReturn::SUCCESS;
}

RobotiqPositionHardwareInterface::~RobotiqPositionHardwareInterface()
{
    keep_running_ = false;
    if (main_thread_ && main_thread_->joinable())
        main_thread_->join();
    if (modbus_)
        modbus_close(modbus_.get());
    modbus_.reset();
    grip_realtime_publisher_.reset();
    if (node_)
    {
        rclcpp::shutdown();
        node_.reset();
    }
}

hardware_interface::return_type RobotiqPositionHardwareInterface::read(const rclcpp::Time& time,
                                                                  const rclcpp::Duration& period)
{
    bool is_recent;
    std::unique_lock<std::mutex> guard(data_mutex_);
    state_.update_from_message(state_data_);
    is_recent = std::chrono::system_clock::now() < state_.last_update + 1s;
    guard.unlock();

    const double last_position = get_state(position_state_name_);
    // Measured position (m)
    const double position = static_cast<double>(255 - state_.gPO) / 255.0 * width_;
    set_state(position_state_name_, position);
    // Num. diff. velocity (m/s)
    set_state(velocity_state_name_, (position - last_position) / period.seconds());
    // Current (A)
    set_state(effort_state_name_, static_cast<double>(state_.gCU) / 255.0 * 1e-2);
    // Last commanded position (m)
    set_state(command_state_name_, static_cast<double>(state_.gPR) / 255.0 * 1e-2);

    if (grip_realtime_publisher_)
    {
        std_msgs::msg::Int32 grip_msg;
        grip_msg.data = state_.gOBJ;
        grip_realtime_publisher_->try_publish(grip_msg);
    }

    switch (state_.gFLT & 0x0F)
    {
        case 5:
            RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000,
                "Action delayed, the activation (re-activation) must be completed prior to "
                "performing the action.");
            break;
        case 6:
            RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000, "The activation bit must be set "
                "prior to performing the action.");
            break;
        case 8:
            RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000, "Maximum operating temperature "
                "exceeded (≥ 85 °C internally), let cool down (below 80 °C).");
            break;
        case 9:
            RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000, "No communication during at "
                "least 1 second.");
            break;
        case 10:
            RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000, "Under minimum operating voltage.");
            break;
        case 11:
            RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000, "Automatic release in progress.");
            break;
        case 12:
            RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000, "Internal fault; contact "
                "support@robotiq.com.");
            break;
        case 13:
            RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000, "Activation fault, verify that "
                "no interference or other error occurred.");
            break;
        case 14:
            RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000, "Overcurrent triggered.");
            break;
        case 15:
            RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000, "Automatic release completed.");
            break;
    }

    if (!is_recent)
    {
        RCLCPP_ERROR_STREAM_THROTTLE(logger, *clock_, 1000, "No communication during at least "
            "1 second.");
        return hardware_interface::return_type::ERROR;
    }


    return hardware_interface::return_type::OK;
}

hardware_interface::return_type RobotiqPositionHardwareInterface::write(const rclcpp::Time& time,
                                                                   const rclcpp::Duration& period)
{
    const double position_cmd = get_command(position_command_name_);
    const double velocity_cmd = get_command(velocity_command_name_);
    const double effort_cmd = get_command(effort_command_name_);

    if(velocity_cmd < 0.0)
    {
        command_.rGTO = 0;
    } else {
        command_.rGTO = 1;
    }
    // Gripper width [0, 0.14] (m)
    command_.rPR =
        255 - static_cast<u_int8_t>(clip(position_cmd / width_, 0.0, 1.0) * 255);
    // Gripper speed [0.013, 0.1] (m/s)
    command_.rSP = static_cast<u_int8_t>(
        std::min(std::max((velocity_cmd - 0.013) / 0.087 * 255.0, 0.0), 255.0));
    // Gripper force [30, 100] (N)
    command_.rFR = static_cast<u_int8_t>(
        std::min(std::max((effort_cmd - 30.0) / 70.0 * 255.0, 0.0), 255.0));
    std::unique_lock<std::mutex> guard(data_mutex_);
    command_.update_message(command_data_);
    guard.unlock();
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type RobotiqPositionHardwareInterface::prepare_command_mode_switch(
    const std::vector<std::string>& start_interfaces,
    const std::vector<std::string>& stop_interfaces)
{
    hardware_interface::return_type ret_val = hardware_interface::return_type::OK;
    return ret_val;
}

hardware_interface::return_type RobotiqPositionHardwareInterface::perform_command_mode_switch(
    const std::vector<std::string>& start_interfaces,
    const std::vector<std::string>& stop_interfaces)
{
    hardware_interface::return_type ret_val = hardware_interface::return_type::OK;
    return ret_val;
}

void RobotiqPositionHardwareInterface::run()
{
    std::vector<u_int16_t> command_data;
    std::vector<u_int16_t> state_data;
    command_data.resize(3);
    state_data.resize(3);

    while (keep_running_)
    {
        if (read_state(state_data))
        {
            std::unique_lock<std::mutex> guard(data_mutex_);
            command_data = command_data_;
            state_data_ = state_data;
            state_.last_update = std::chrono::system_clock::now();
            guard.unlock();

            send_command(command_data);
            std::this_thread::yield();
        } else {
            std::this_thread::sleep_for(100ms);
        }
    }
}

}  // namespace robotiq_robot_driver

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(robotiq_robot_driver::RobotiqPositionHardwareInterface,
    hardware_interface::SystemInterface)

