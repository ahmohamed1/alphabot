
#ifndef ALPHABOT_FIRMWARE__ALPHABOT_INTERFACE_HPP_
#define ALPHABOT_FIRMWARE__ALPHABOT_INTERFACE_HPP_

#include <string>
#include <chrono>
#include <thread>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <libserial/SerialPort.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <std_msgs/msg/float32.hpp>

namespace alphabot_firmware
{

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class AlphabotInterface : public hardware_interface::SystemInterface
{
public:

    AlphabotInterface() = default;

    ~AlphabotInterface() override;


    // ============================================================
    // ROS 2 HARDWARE INTERFACE
    // ============================================================

    CallbackReturn on_init(
        const hardware_interface::HardwareInfo &hardware_info) override;

    CallbackReturn on_activate(
        const rclcpp_lifecycle::State &) override;

    CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State &) override;

    CallbackReturn on_error(
        const rclcpp_lifecycle::State &) override;


    // ============================================================
    // INTERFACES
    // ============================================================

    std::vector<hardware_interface::StateInterface>
    export_state_interfaces() override;

    std::vector<hardware_interface::CommandInterface>
    export_command_interfaces() override;


    // ============================================================
    // READ / WRITE
    // ============================================================

    hardware_interface::return_type read(
        const rclcpp::Time &,
        const rclcpp::Duration &period) override;

    hardware_interface::return_type write(
        const rclcpp::Time &,
        const rclcpp::Duration &) override;


private:

    // ============================================================
    // INTERNAL FUNCTIONS
    // ============================================================

    // Caller holds serialMutex.
    bool closeConnection();

    void clearWheelState();


    // ============================================================
    // SERIAL COMMUNICATION
    // ============================================================

    LibSerial::SerialPort arduino_;

    std::string port_;

    std::string receive_buffer_;

    // Time of the last valid STATE telemetry message.
    std::chrono::steady_clock::time_point last_link_reply_;


    // ============================================================
    // ROS 2
    // ============================================================

    rclcpp::Node::SharedPtr node_;

    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr battery_pub_;

    std::thread spinner_thread_;


    // ============================================================
    // WHEEL DATA
    // ============================================================

    std::vector<double> velocity_commands_;

    std::vector<double> position_states_;

    std::vector<double> velocity_states_;

};

}  // namespace alphabot_firmware

#endif  // ALPHABOT_FIRMWARE__ALPHABOT_INTERFACE_HPP_
