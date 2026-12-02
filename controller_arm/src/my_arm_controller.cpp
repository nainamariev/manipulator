#include "controller_arm/my_arm_controller.hpp"
#include <pluginlib/class_list_macros.hpp>

namespace my_arm_controller
{
CallbackReturn MyArmController::on_init()
{
  auto_declare<std::vector<std::string>>("joints", {});
  return CallbackReturn::SUCCESS;
}
//basic func desc
controller_interface::InterfaceConfiguration MyArmController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  
  // manually list every control interface without requesting all together. like in the next line
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  for (const auto & j : joint_names_) cfg.names.push_back(j + "/position");
  return cfg;
}

//Because the subscriber callback and the controller's update() function run in different execution contexts.
//Imagine:
//- Subscriber callback: receives new joint positions whenever a message arrives.
//- update(): runs repeatedly at a fixed rate, for example, every 1 ms.
//If both access the same variable directly, they could try to read and modify it at the same time, causing a data race.
//The buffer safely transfers the data between them.

CallbackReturn MyArmController::on_configure(const rclcpp_lifecycle::State &)

{ 
//checks if the joint names are given and also subscribes to command topic and give the commands 
  joint_names_ = get_node()->get_parameter("joints").as_string_array();
  if (joint_names_.empty()) {
    RCLCPP_ERROR(get_node()->get_logger(), "'joints' parameter is empty");
    return CallbackReturn::ERROR;
  }
  sub_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
    "~/commands", rclcpp::SystemDefaultsQoS(),
    [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
    // target_buffer_ — a buffer that stores the latest command.
 	//writeFromNonRT() — writes data from a non-real-time thread into the buffer.
      if (msg->data.size() == joint_names_.size()) target_buffer_.writeFromNonRT(msg->data);
    });
  return CallbackReturn::SUCCESS;
}

CallbackReturn MyArmController::on_activate(const rclcpp_lifecycle::State &)
{
  // Initialise target to current position so the arm doesn't jump
  //takes feedback from stateinterface and sends it to buffer
  std::vector<double> current;
  for (auto & s : state_interfaces_) current.push_back(s.get_value());  // get_optional() on newer distros
  target_buffer_.writeFromNonRT(current);
  return CallbackReturn::SUCCESS;
}

CallbackReturn MyArmController::on_deactivate(const rclcpp_lifecycle::State &)
{
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type MyArmController::update(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const auto & target = *target_buffer_.readFromRT();
  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    // --- your control law goes here (PID, impedance, etc.) ---
     double current = state_interfaces_[i].get_value();

    double error = target[i] - current;

    double kp = 2.0;

    double output = kp * error;

    command_interfaces_[i].set_value(output);
//command_interfaces_[i].set_value(target[i]);
  }
  return controller_interface::return_type::OK;
}
}  
// namespace my_arm_controller

PLUGINLIB_EXPORT_CLASS(my_arm_controller::MyArmController, controller_interface::ControllerInterface)
