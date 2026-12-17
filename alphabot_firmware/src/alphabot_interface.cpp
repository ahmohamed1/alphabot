
#include "alphabot_firmware/alphabot_interface.hpp"

#include <cmath>
#include <algorithm>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <stdexcept>
#include <vector>
#include <chrono>
#include <cstdint>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <std_msgs/msg/u_int8.hpp>

namespace
{
std::mutex serialMutex;

rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imuPublisher;
rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr magneticFieldPublisher;
rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr bumperPublisher;

rclcpp::Subscription<std_msgs::msg::String>::SharedPtr ledCommandSubscription;

// TEMPORARY(pid-debug): firmware PID rows for the motion recorder.
// data = [pico_ms, target_l, target_r, actual_l, actual_r, ff_l, ff_r,
//         pid_l, pid_r, pwm_l, pwm_r, battery_v, skipped]
rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pidDebugPublisher;
rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr pidDebugPeriodSubscription;
constexpr size_t PID_DEBUG_FIELDS = 14;

// TEMPORARY(pid-debug): live PID/feedforward tuning passthrough to the Pico.
rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tuningCommandSubscription;

bool isAllowedTuningCommand(const std::string &command)
{
    static const char *const prefixes[] = {
        "KP1=", "KI1=", "KD1=", "KP2=", "KI2=", "KD2=", "FF,", "RESET"};

    if (command.find('\n') != std::string::npos ||
        command.find('\r') != std::string::npos) {
        return false;
    }

    for (const char *prefix : prefixes) {
        if (command.rfind(prefix, 0) == 0) {
            return true;
        }
    }

    return false;
}

constexpr auto STATE_TIMEOUT = std::chrono::milliseconds(1000);

std::vector<std::string> split(const std::string &line)
{
    std::vector<std::string> fields;
    std::stringstream stream(line);
    std::string field;

    while (std::getline(stream, field, ',')) {
        fields.push_back(field);
    }

    return fields;
}

bool readDouble(const std::string &text, double &value)
{
    try {
        size_t parsed = 0;

        value = std::stod(text, &parsed);

        return parsed == text.size() && std::isfinite(value);
    }
    catch (...) {
        return false;
    }
}

}  // namespace


namespace alphabot_firmware
{

AlphabotInterface::~AlphabotInterface()
{
    {
        std::lock_guard<std::mutex> lock(serialMutex);
        closeConnection();
    }

    if (node_) {
        rclcpp::shutdown();
    }

    if (spinner_thread_.joinable()) {
        spinner_thread_.join();
    }
}


void AlphabotInterface::clearWheelState()
{
    std::fill(
        velocity_commands_.begin(),
        velocity_commands_.end(),
        0.0);

    std::fill(
        position_states_.begin(),
        position_states_.end(),
        0.0);

    std::fill(
        velocity_states_.begin(),
        velocity_states_.end(),
        0.0);
}


bool AlphabotInterface::closeConnection()
{
    bool success = true;

    if (arduino_.IsOpen()) {

        try {
            // TEMPORARY(pid-debug): stop the diagnostic stream with the link.
            arduino_.Write("PID_DEBUG,0\n");
            // Send zero wheel targets before closing UART.
            arduino_.Write("S,0.000,0.000\n");
            arduino_.DrainWriteBuffer();
        }
        catch (const std::exception &error) {
            RCLCPP_ERROR_STREAM(
                rclcpp::get_logger("AlphabotInterface"),
                "Could not send stop command: " << error.what());

            success = false;
        }

        try {
            arduino_.Close();
        }
        catch (const std::exception &error) {
            RCLCPP_ERROR_STREAM(
                rclcpp::get_logger("AlphabotInterface"),
                "Could not close " << port_ << ": " << error.what());

            success = false;
        }
    }

    receive_buffer_.clear();

    clearWheelState();

    return success;
}


CallbackReturn AlphabotInterface::on_init(
    const hardware_interface::HardwareInfo &hardwareInfo)
{
    const CallbackReturn result =
        hardware_interface::SystemInterface::on_init(hardwareInfo);

    if (result != CallbackReturn::SUCCESS) {
        return result;
    }

    if (info_.joints.size() != 2) {
        RCLCPP_ERROR(
            rclcpp::get_logger("AlphabotInterface"),
            "Exactly two wheel joints are required.");

        return CallbackReturn::FAILURE;
    }

    try {
        port_ = info_.hardware_parameters.at("port");
    }
    catch (const std::out_of_range &) {
        RCLCPP_ERROR(
            rclcpp::get_logger("AlphabotInterface"),
            "Missing required hardware parameter: port");

        return CallbackReturn::FAILURE;
    }

    velocity_commands_.assign(2, 0.0);
    position_states_.assign(2, 0.0);
    velocity_states_.assign(2, 0.0);

    node_ = rclcpp::Node::make_shared("alphabot_hw_node");

    battery_pub_ =
        node_->create_publisher<std_msgs::msg::Float32>(
            "battery_voltage", 10);

    bumperPublisher =
        node_->create_publisher<std_msgs::msg::UInt8>(
            "bumper_state", 10);

    imuPublisher =
        node_->create_publisher<sensor_msgs::msg::Imu>(
            "imu/data_raw", 10);

    magneticFieldPublisher =
        node_->create_publisher<sensor_msgs::msg::MagneticField>(
            "imu/mag", 10);


    // ============================================================
    // LED COMMAND SUBSCRIPTION
    // ============================================================

    ledCommandSubscription =
        node_->create_subscription<std_msgs::msg::String>(
            "led_command",
            10,

            [this](const std_msgs::msg::String::SharedPtr message) {

                if (message->data.rfind("LED,", 0) != 0) {
                    return;
                }

                try {
                    std::lock_guard<std::mutex> lock(serialMutex);

                    if (arduino_.IsOpen()) {
                        arduino_.Write(message->data + "\n");
                    }
                    else {
                        RCLCPP_WARN(
                            node_->get_logger(),
                            "Ignoring LED command: serial port is closed.");
                    }
                }
                catch (const std::exception &error) {
                    RCLCPP_ERROR_STREAM(
                        rclcpp::get_logger("AlphabotInterface"),
                        "Could not send LED command: " << error.what());
                }
            });


    // ============================================================
    // TEMPORARY(pid-debug): PID DIAGNOSTIC STREAM
    // ============================================================

    pidDebugPublisher =
        node_->create_publisher<std_msgs::msg::Float64MultiArray>(
            "pico/pid_debug", 50);

    // 0 disables the stream; otherwise the Pico row period in ms (20-1000).
    pidDebugPeriodSubscription =
        node_->create_subscription<std_msgs::msg::UInt16>(
            "pico/pid_debug_period_ms",
            10,

            [this](const std_msgs::msg::UInt16::SharedPtr message) {

                if (message->data != 0 &&
                    (message->data < 20 || message->data > 1000)) {
                    RCLCPP_WARN(
                        node_->get_logger(),
                        "Ignoring PID debug period %u ms (allowed 20-1000, 0 = off)",
                        message->data);
                    return;
                }

                const std::string command = message->data == 0
                    ? "PID_DEBUG,0\n"
                    : "PID_DEBUG,1," + std::to_string(message->data) + "\n";

                try {
                    std::lock_guard<std::mutex> lock(serialMutex);

                    if (arduino_.IsOpen()) {
                        arduino_.Write(command);
                    }
                    else {
                        RCLCPP_WARN(
                            node_->get_logger(),
                            "Ignoring PID debug command: serial port is closed.");
                    }
                }
                catch (const std::exception &error) {
                    RCLCPP_ERROR_STREAM(
                        rclcpp::get_logger("AlphabotInterface"),
                        "Could not send PID debug command: " << error.what());
                }
            });


    // TEMPORARY(pid-debug): forward whitelisted tuning commands
    // (KP1=/KI1=/KD1=/KP2=/KI2=/KD2=/FF,.../RESET) to the Pico.
    tuningCommandSubscription =
        node_->create_subscription<std_msgs::msg::String>(
            "pico/tuning_command",
            10,

            [this](const std_msgs::msg::String::SharedPtr message) {

                if (!isAllowedTuningCommand(message->data)) {
                    RCLCPP_WARN(
                        node_->get_logger(),
                        "Ignoring tuning command '%s': not in whitelist",
                        message->data.c_str());
                    return;
                }

                try {
                    std::lock_guard<std::mutex> lock(serialMutex);

                    if (arduino_.IsOpen()) {
                        arduino_.Write(message->data + "\n");
                        RCLCPP_INFO(
                            node_->get_logger(),
                            "Sent tuning command: %s",
                            message->data.c_str());
                    }
                    else {
                        RCLCPP_WARN(
                            node_->get_logger(),
                            "Ignoring tuning command: serial port is closed.");
                    }
                }
                catch (const std::exception &error) {
                    RCLCPP_ERROR_STREAM(
                        rclcpp::get_logger("AlphabotInterface"),
                        "Could not send tuning command: " << error.what());
                }
            });


    spinner_thread_ = std::thread(
        [this]() {
            rclcpp::spin(node_);
        });

    return CallbackReturn::SUCCESS;
}


std::vector<hardware_interface::StateInterface>
AlphabotInterface::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> interfaces;

    for (size_t index = 0; index < info_.joints.size(); ++index) {

        interfaces.emplace_back(
            info_.joints[index].name,
            hardware_interface::HW_IF_POSITION,
            &position_states_[index]);

        interfaces.emplace_back(
            info_.joints[index].name,
            hardware_interface::HW_IF_VELOCITY,
            &velocity_states_[index]);
    }

    return interfaces;
}


std::vector<hardware_interface::CommandInterface>
AlphabotInterface::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> interfaces;

    for (size_t index = 0; index < info_.joints.size(); ++index) {

        interfaces.emplace_back(
            info_.joints[index].name,
            hardware_interface::HW_IF_VELOCITY,
            &velocity_commands_[index]);
    }

    return interfaces;
}


// ================================================================
// ACTIVATE
// ================================================================

CallbackReturn AlphabotInterface::on_activate(
    const rclcpp_lifecycle::State &)
{
    std::lock_guard<std::mutex> lock(serialMutex);

    try {

        if (arduino_.IsOpen() && !closeConnection()) {
            return CallbackReturn::FAILURE;
        }

        clearWheelState();

        receive_buffer_.clear();

        arduino_.Open(port_);

        arduino_.SetBaudRate(
            LibSerial::BaudRate::BAUD_115200);

        arduino_.FlushIOBuffers();

        // Start telemetry timeout timer.
        last_link_reply_ = std::chrono::steady_clock::now();

        RCLCPP_INFO(
            rclcpp::get_logger("AlphabotInterface"),
            "Serial connection opened: %s",
            port_.c_str());

    }
    catch (const std::exception &error) {

        RCLCPP_ERROR_STREAM(
            rclcpp::get_logger("AlphabotInterface"),
            "Could not open " << port_ << ": " << error.what());

        closeConnection();

        return CallbackReturn::FAILURE;
    }

    return CallbackReturn::SUCCESS;
}


// ================================================================
// DEACTIVATE
// ================================================================

CallbackReturn AlphabotInterface::on_deactivate(
    const rclcpp_lifecycle::State &)
{
    std::lock_guard<std::mutex> lock(serialMutex);

    return closeConnection()
        ? CallbackReturn::SUCCESS
        : CallbackReturn::FAILURE;
}


CallbackReturn AlphabotInterface::on_error(
    const rclcpp_lifecycle::State &)
{
    std::lock_guard<std::mutex> lock(serialMutex);

    closeConnection();

    return CallbackReturn::SUCCESS;
}


// ================================================================
// READ
// ================================================================

hardware_interface::return_type AlphabotInterface::read(
    const rclcpp::Time &,
    const rclcpp::Duration &)
{
    const auto read_start = std::chrono::steady_clock::now();

    std::lock_guard<std::mutex> lock(serialMutex);

    const auto lock_acquired = std::chrono::steady_clock::now();

    const double mutex_wait_ms =
        std::chrono::duration<double, std::milli>(
            lock_acquired - read_start).count();

    try {

        if (!arduino_.IsOpen()) {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Cannot read: Pico serial port is closed.");

            return hardware_interface::return_type::ERROR;
        }


        // ========================================================
        // BULK SERIAL READ
        // ========================================================

        std::string incoming;

        const auto raw_read_start =
            std::chrono::steady_clock::now();

        const int available_bytes =
            arduino_.GetNumberOfBytesAvailable();

        if (available_bytes > 0) {

            // TEMPORARY(pid-debug): was 512; the PID stream needs more per 10 Hz cycle.
            const size_t bytes_to_read = std::min(
                static_cast<size_t>(available_bytes),
                static_cast<size_t>(4096));

            arduino_.Read(incoming, bytes_to_read, 5);
        }

        const auto raw_read_end =
            std::chrono::steady_clock::now();

        const double raw_read_ms =
            std::chrono::duration<double, std::milli>(
                raw_read_end - raw_read_start).count();


        // ========================================================
        // PROCESS RECEIVED BYTES
        // ========================================================

        const auto processing_start =
            std::chrono::steady_clock::now();

        for (const char byte : incoming) {

            if (byte == '\r') {
                continue;
            }

            if (byte != '\n') {

                if (receive_buffer_.size() >= 512) {
                    throw std::runtime_error(
                        "Pico serial line exceeds 512 bytes");
                }

                receive_buffer_ += byte;

                continue;
            }


            std::string line;

            line.swap(receive_buffer_);

            if (line.empty()) {
                continue;
            }


            // ====================================================
            // PARSE MESSAGE
            // ====================================================

            const std::vector<std::string> fields = split(line);

            if (fields.empty()) {
                continue;
            }


            // ====================================================
            // RESET STATE ACKNOWLEDGEMENT
            // ====================================================

            if (line == "RESET_STATE_OK") {

                RCLCPP_INFO(
                    node_->get_logger(),
                    "Pico state reset confirmed");

                continue;
            }


            // ====================================================
            // TEMPORARY(pid-debug): PID DIAGNOSTIC ROWS
            // ====================================================

            if (fields[0] == "PID") {

                if (fields.size() != PID_DEBUG_FIELDS) {
                    continue;
                }

                std_msgs::msg::Float64MultiArray pidRow;
                pidRow.data.resize(PID_DEBUG_FIELDS - 1);

                bool pidValid = true;

                for (size_t index = 1; index < PID_DEBUG_FIELDS; ++index) {
                    if (!readDouble(fields[index], pidRow.data[index - 1])) {
                        pidValid = false;
                        break;
                    }
                }

                if (pidValid) {
                    pidDebugPublisher->publish(pidRow);
                }

                continue;
            }


            // ====================================================
            // ONLY PROCESS STATE MESSAGES
            // ====================================================

            if (fields[0] != "STATE") {
                continue;
            }

            if (fields.size() != 18) {

                RCLCPP_WARN(
                    node_->get_logger(),
                    "Ignoring malformed Pico STATE message: expected 18 fields, received %zu",
                    fields.size());

                continue;
            }


            // ====================================================
            // CONVERT VALUES
            // ====================================================

            double values[17];

            bool valid = true;

            for (size_t index = 0; index < 17; ++index) {

                if (!readDouble(
                    fields[index + 1],
                    values[index])) {

                    valid = false;
                    break;
                }
            }

            if (!valid) {

                RCLCPP_WARN(
                    node_->get_logger(),
                    "Ignoring malformed Pico STATE message");

                continue;
            }


            // A valid STATE message confirms that telemetry is alive.
            last_link_reply_ = std::chrono::steady_clock::now();


            // ====================================================
            // WHEEL VELOCITY
            // ====================================================

            const double leftSpeed = values[0];
            const double rightSpeed = values[1];

            // ROS interface ordering:
            // index 0 = left
            // index 1 = right

            velocity_states_[0] = leftSpeed;
            velocity_states_[1] = rightSpeed;


            // ====================================================
            // ENCODER COUNTS
            // ====================================================

            const int32_t leftCount =
                static_cast<int32_t>(values[15]);

            const int32_t rightCount =
                static_cast<int32_t>(values[16]);


            // ====================================================
            // ENCODER TO JOINT POSITION
            // ====================================================

            // 990 encoder pulses x 4 quadrature counts
            // = 3960 counts per revolution.

            constexpr double ENCODER_COUNTS_PER_REV = 3960.0;

            constexpr double TWO_PI = 2.0 * M_PI;

            const double leftPosition =
                (static_cast<double>(leftCount) /
                 ENCODER_COUNTS_PER_REV) * TWO_PI;

            const double rightPosition =
                (static_cast<double>(rightCount) /
                 ENCODER_COUNTS_PER_REV) * TWO_PI;

            position_states_[0] = leftPosition;
            position_states_[1] = rightPosition;


            // ====================================================
            // BATTERY
            // ====================================================

            std_msgs::msg::Float32 battery;

            battery.data =
                static_cast<float>(values[2]);

            battery_pub_->publish(battery);


            // ====================================================
            // BUMPERS
            // ====================================================

            const bool leftPressed =
                values[3] != 0.0;

            const bool rightPressed =
                values[4] != 0.0;

            std_msgs::msg::UInt8 bumper;

            bumper.data = static_cast<uint8_t>(
                (leftPressed ? 0x01 : 0x00) |
                (rightPressed ? 0x02 : 0x00));

            bumperPublisher->publish(bumper);


            // ====================================================
            // IMU
            // ====================================================

            const rclcpp::Time stamp = node_->now();

            sensor_msgs::msg::Imu imu;

            imu.header.stamp = stamp;
            imu.header.frame_id = "imu_link";

            // Orientation is not calculated by the Pico.
            imu.orientation_covariance[0] = -1.0;

            imu.angular_velocity_covariance[0] = 0.01;
            imu.angular_velocity_covariance[4] = 0.01;
            imu.angular_velocity_covariance[8] = 0.01;

            imu.linear_acceleration_covariance[0] = 0.1;
            imu.linear_acceleration_covariance[4] = 0.1;
            imu.linear_acceleration_covariance[8] = 0.1;

            imu.linear_acceleration.x = values[5];
            imu.linear_acceleration.y = values[6];
            imu.linear_acceleration.z = values[7];

            imu.angular_velocity.x = values[8];
            imu.angular_velocity.y = values[9];
            imu.angular_velocity.z = values[10];

            imuPublisher->publish(imu);


            // ====================================================
            // MAGNETOMETER
            // ====================================================

            sensor_msgs::msg::MagneticField magneticField;

            magneticField.header.stamp = stamp;
            magneticField.header.frame_id = "imu_link";

            magneticField.magnetic_field.x = values[11];
            magneticField.magnetic_field.y = values[12];
            magneticField.magnetic_field.z = values[13];

            magneticFieldPublisher->publish(magneticField);
        }


        // ========================================================
        // TELEMETRY WATCHDOG
        // ========================================================

        const auto now = std::chrono::steady_clock::now();

        if (now - last_link_reply_ >= STATE_TIMEOUT) {

            throw std::runtime_error(
                "Pico STATE telemetry timeout: no valid STATE received for 1 second");
        }


        // ========================================================
        // TIMING DIAGNOSTICS
        // ========================================================

        const auto processing_end =
            std::chrono::steady_clock::now();

        const double processing_ms =
            std::chrono::duration<double, std::milli>(
                processing_end - processing_start).count();

        if (mutex_wait_ms > 5.0 ||
            raw_read_ms > 5.0 ||
            processing_ms > 5.0) {

            RCLCPP_WARN(
                node_->get_logger(),
                "READ TIMING: mutex=%.3f ms | UART read=%.3f ms | parsing/publishing=%.3f ms",
                mutex_wait_ms,
                raw_read_ms,
                processing_ms);
        }

    }
    catch (const std::exception &error) {

        RCLCPP_ERROR_STREAM(
            node_->get_logger(),
            "Pico serial read failed: " << error.what());

        closeConnection();

        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}


// ================================================================
// WRITE
// ================================================================

hardware_interface::return_type AlphabotInterface::write(
    const rclcpp::Time &,
    const rclcpp::Duration &)
{
    std::lock_guard<std::mutex> lock(serialMutex);

    if (!arduino_.IsOpen()) {

        RCLCPP_ERROR(
            node_->get_logger(),
            "Cannot write: Pico serial port is closed.");

        return hardware_interface::return_type::ERROR;
    }


    // ============================================================
    // GET WHEEL COMMANDS
    // ============================================================

    const double leftSpeed =
        std::isfinite(velocity_commands_[0])
            ? velocity_commands_[0] : 0.0;

    const double rightSpeed =
        std::isfinite(velocity_commands_[1])
            ? velocity_commands_[1] : 0.0;


    // ============================================================
    // BUILD MOTOR COMMAND
    // ============================================================

    std::ostringstream command;

    command << std::fixed
            << std::setprecision(3)
            << "S,"
            << leftSpeed
            << ","
            << rightSpeed
            << "\n";


    // ============================================================
    // SEND COMMAND
    // ============================================================

    try {

        arduino_.Write(command.str());
    }
    catch (const std::exception &error) {

        RCLCPP_ERROR_STREAM(
            node_->get_logger(),
            "Could not send motor command: " << error.what());

        closeConnection();

        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

}  // namespace alphabot_firmware


PLUGINLIB_EXPORT_CLASS(
    alphabot_firmware::AlphabotInterface,
    hardware_interface::SystemInterface)
