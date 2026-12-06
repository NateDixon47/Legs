#include "robstride_hardware/robstride_system.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

#include <memory>
#include <string>
#include <vector>
#include <cstdint>
#include <exception>
#include <cmath>
#include <limits>

#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robstride_hardware
{

hardware_interface::CallbackReturn
RobstrideSystem::on_init(const hardware_interface::HardwareInfo & info)
{
    // Initialize the base SystemInterface class
    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    for (const auto & joint : info_.joints) {
        if (joint.parameters.count("motor_id") == 0) {
            RCLCPP_ERROR(rclcpp::get_logger(info_.name),
                         "Joint '%s' is missing the 'motor_id' parameter.", joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        joint_names_.push_back(joint.name);
        motor_ids_.push_back(static_cast<uint8_t>(std::stoul(joint.parameters.at("motor_id"))));
    }

    // Initialize state and command vectors. These are sized once, here: the export methods
    // hand out raw pointers into them, so nothing may resize them after this point.
    position_.resize(info_.joints.size(), 0.0);
    velocity_.resize(info_.joints.size(), 0.0);
    effort_.resize(info_.joints.size(), 0.0);

    // NaN until on_configure() seeds it from the measured position. write() sends nothing
    // while any command is non-finite, so an unseeded command vector is a no-op rather than
    // a command to drive to zero radians.
    commands_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());

    // Create MotorInterface object
    motor_interface_ = std::make_unique<MotorInterface>("/dev/ttyUSB0", motor_ids_);

    return hardware_interface::CallbackReturn::SUCCESS;
}



hardware_interface::CallbackReturn RobstrideSystem::on_configure(const rclcpp_lifecycle::State &) {
    // Opens the port, starts the receive thread and sets the run mode. Leaves the motors
    // de-energized: enabling is on_activate's job.
    if (!motor_interface_->initialize()) {
        RCLCPP_ERROR(rclcpp::get_logger(info_.name), "Failed to initialize the motors.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    // Publish real angles while inactive. commands_ stays NaN until on_activate, so write()
    // sends nothing in the meantime.
    if (!motor_interface_->update_motor_state()) {
        RCLCPP_ERROR(rclcpp::get_logger(info_.name), "Failed to read the initial motor state.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    const auto & states = motor_interface_->get_motor_state();
    for (size_t i = 0; i < states.size(); i++) {
        position_[i] = states[i].position;
        velocity_[i] = states[i].velocity;
        effort_[i] = states[i].torque;
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}


// ============================================================
// ACTIVATE HARDWARE
// ============================================================

hardware_interface::CallbackReturn RobstrideSystem::on_activate(const rclcpp_lifecycle::State &) {
    // THIS ENERGIZES THE MOTORS. enable_motors() sets each LOC_REF to the measured angle
    // first, so enabling does not move the shaft.
    if (!motor_interface_->enable_motors()) {
        RCLCPP_ERROR(rclcpp::get_logger(info_.name), "Failed to enable the motors.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    // Seed the commands here rather than in on_configure, so they cannot go stale: the first
    // write() after this re-sends exactly where the shaft is right now.
    if (!motor_interface_->update_motor_state()) {
        RCLCPP_ERROR(rclcpp::get_logger(info_.name), "Failed to read the motor state on activation.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    const auto & states = motor_interface_->get_motor_state();
    for (size_t i = 0; i < states.size(); i++) {
        position_[i] = states[i].position;
        velocity_[i] = states[i].velocity;
        effort_[i] = states[i].torque;
        commands_[i] = states[i].position;
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}


// ============================================================
// DEACTIVATE HARDWARE
// ============================================================

hardware_interface::CallbackReturn RobstrideSystem::on_deactivate(const rclcpp_lifecycle::State &) {
    // Disable motors safely. The port and receive thread stay up, so on_activate can
    // re-energize without a full re-configure.
    if (!motor_interface_->shutdown()) {
        RCLCPP_ERROR(rclcpp::get_logger(info_.name), "Failed to disable one or more motors.");
        return hardware_interface::CallbackReturn::ERROR;
    }

    // Back to NaN: nothing may be sent again until on_activate re-seeds from measurement.
    commands_.assign(commands_.size(), std::numeric_limits<double>::quiet_NaN());

    return hardware_interface::CallbackReturn::SUCCESS;
}


hardware_interface::CallbackReturn RobstrideSystem::on_cleanup(const rclcpp_lifecycle::State &) {
    // Shutdown motor communication
    // Release hardware resources

    return hardware_interface::CallbackReturn::SUCCESS;
}



std::vector<hardware_interface::StateInterface>
RobstrideSystem::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> interfaces;
    for (size_t i = 0; i < info_.joints.size(); i++) {
        interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &position_[i]);
        interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_VELOCITY, &velocity_[i]);
        interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_EFFORT, &effort_[i]);
    }

    return interfaces;
}

std::vector<hardware_interface::CommandInterface>
RobstrideSystem::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> interfaces;

    // Position, not effort: write_commands() calls send_position_control(), so these values
    // leave as LOC_REF in radians. This becomes HW_IF_EFFORT once MotorInterface gets the
    // MIT torque path.
    for (size_t i = 0; i < info_.joints.size(); i++) {
        interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &commands_[i]);
    }

    return interfaces;
}

hardware_interface::return_type RobstrideSystem::read(const rclcpp::Time &,const rclcpp::Duration &) {
    // Call MotorInterface::get_motor_state()

    // Update position_, velocity_, and effort_
    // Convert motor-space measurements to joint-space values

    // update_motor_state() is the call that copies Motor::get_status() into the cached vector.
    // get_motor_state() on its own just hands back whatever was there last time.
    if (!motor_interface_->update_motor_state()) {
        // Reporting ERROR makes the resource manager drop this component's interfaces, so
        // say which call failed -- otherwise it only shows up as interfaces going
        // [unavailable] and a controller switch being rejected much later.
        RCLCPP_ERROR(rclcpp::get_logger(info_.name), "read(): update_motor_state() failed.");
        return hardware_interface::return_type::ERROR;
    }

    const auto & states = motor_interface_->get_motor_state();
    for (size_t i = 0; i < states.size(); i++) {
        position_[i] = states[i].position;
        velocity_[i] = states[i].velocity;
        effort_[i] = states[i].torque;
    }

    return hardware_interface::return_type::OK;
}



hardware_interface::return_type RobstrideSystem::write(const rclcpp::Time &, const rclcpp::Duration &) {
    // Humble calls write() in INACTIVE as well as ACTIVE, so this guard is what keeps commands
    // from going out before the controllers are actually running.
    if (get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        return hardware_interface::return_type::OK;
    }

    // Send nothing at all if any command is non-finite. A partial set would re-target some
    // joints and leave the rest on their previous target.
    for (size_t i = 0; i < commands_.size(); i++) {
        if (!std::isfinite(commands_[i])) {
            return hardware_interface::return_type::OK;
        }
    }

    if (!motor_interface_->write_commands(commands_)) {
        // Either the frame never went out, or ERR_OVERRUN - in which case the SDK has already
        // called stop() on that motor and it stays disabled until initialize() runs again.
        // Reporting ERROR makes the resource manager drop this component's interfaces, which
        // otherwise surfaces only as a rejected controller switch; see the SDK's own stderr
        // line just above this one for which motor and which failure.
        RCLCPP_ERROR(rclcpp::get_logger(info_.name),
                     "write(): write_commands() failed; this component is being torn down.");
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

} // namespace robstride_hardware


// Register the class as a ros2_control hardware plugin
PLUGINLIB_EXPORT_CLASS(
    robstride_hardware::RobstrideSystem,
    hardware_interface::SystemInterface
)
