#include "sura_sensors/broadcasters/gps_broadcaster.hpp"

#include <memory>

#include <pluginlib/class_list_macros.hpp>

#include <cmath>
#include <vector>
#include <exception>

namespace sura_sensors
{

controller_interface::CallbackReturn GpsBroadcaster::on_init()
{
  try {
    auto_declare<std::string>("sensor_name", "gps_sensor");
    auto_declare<std::string>("frame_id", "gps_frame");
    auto_declare<std::string>("topic_name", "sensors/gps/fix");
    auto_declare<double>("position_covariance", 0.0);
    auto_declare<bool>("use_accuracy", false);
  } catch (const std::exception &) {
    return controller_interface::CallbackReturn::ERROR;
  } catch (...) {
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
GpsBroadcaster::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::NONE};
}

controller_interface::InterfaceConfiguration
GpsBroadcaster::state_interface_configuration() const
{
  const auto sensor_name = get_node()->get_parameter("sensor_name").as_string();
  const bool use_accuracy = get_node()->get_parameter("use_accuracy").as_bool();

  std::vector<std::string> names = {
    sensor_name + "/gps.latitude",
    sensor_name + "/gps.longitude",
    sensor_name + "/gps.altitude",
    sensor_name + "/gps.valid",
  };

  if (use_accuracy) {
    names.push_back(sensor_name + "/gps.h_acc");
    names.push_back(sensor_name + "/gps.v_acc");
    names.push_back(sensor_name + "/gps.carr_soln");
  }

  return {controller_interface::interface_configuration_type::INDIVIDUAL, names};
}

controller_interface::CallbackReturn GpsBroadcaster::on_configure(
  const rclcpp_lifecycle::State &)
{
  frame_id_ = get_node()->get_parameter("frame_id").as_string();
  topic_name_ = get_node()->get_parameter("topic_name").as_string();
  position_covariance_ = get_node()->get_parameter("position_covariance").as_double();
  use_accuracy_ = get_node()->get_parameter("use_accuracy").as_bool();

  if (!std::isfinite(position_covariance_) || position_covariance_ < 0.0) {
    position_covariance_ = 0.0;
  }

  publisher_ = std::make_shared<SensorPublisher<sensor_msgs::msg::NavSatFix>>(
    get_node(), topic_name_, rclcpp::SystemDefaultsQoS());

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn GpsBroadcaster::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (!publisher_) {
    return controller_interface::CallbackReturn::ERROR;
  }

  if (state_interfaces_.size() != expected_interfaces()) {
    return controller_interface::CallbackReturn::ERROR;
  }

  publisher_->on_activate();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn GpsBroadcaster::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  if (publisher_) {
    publisher_->on_deactivate();
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type GpsBroadcaster::update(
  const rclcpp::Time & time,
  const rclcpp::Duration &)
{
  if (!publisher_ || !publisher_->is_activated()) {
    return controller_interface::return_type::OK;
  }

  if (state_interfaces_.size() != expected_interfaces()) {
    return controller_interface::return_type::OK;
  }

  const double latitude = state_interfaces_[0].get_value();
  const double longitude = state_interfaces_[1].get_value();
  const double altitude = state_interfaces_[2].get_value();
  const double valid = state_interfaces_[3].get_value();

  // A sensor that is down has NaN in its states: do not publish it.
  if (!std::isfinite(latitude)) {
    return controller_interface::return_type::OK;
  }

  auto & msg = publisher_->message();
  msg.header.stamp = time;
  msg.header.frame_id = frame_id_;

  msg.latitude = latitude;
  msg.longitude = longitude;
  msg.altitude = altitude;

  const bool has_fix = valid > 0.5;

  msg.status.status =
    has_fix ?
    sensor_msgs::msg::NavSatStatus::STATUS_FIX :
    sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
  msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;

  msg.position_covariance.fill(0.0);

  double h_acc = 0.0;
  double v_acc = 0.0;

  if (use_accuracy_) {
    h_acc = state_interfaces_[4].get_value();
    v_acc = state_interfaces_[5].get_value();
    const double carr_soln = state_interfaces_[6].get_value();

    // carrSoln: 0 = sin RTK, 1 = float, 2 = fixed
    if (has_fix && carr_soln >= 0.5) {
      msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
    }
  }

  if (h_acc > 0.0 && v_acc > 0.0 && std::isfinite(h_acc) && std::isfinite(v_acc)) {
    msg.position_covariance[0] = h_acc * h_acc;
    msg.position_covariance[4] = h_acc * h_acc;
    msg.position_covariance[8] = v_acc * v_acc;
    msg.position_covariance_type =
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
  } else {
    msg.position_covariance[0] = position_covariance_;
    msg.position_covariance[4] = position_covariance_;
    msg.position_covariance[8] = position_covariance_;
    msg.position_covariance_type =
      position_covariance_ > 0.0 ?
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED :
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  }

  publisher_->publish();

  return controller_interface::return_type::OK;
}

}  // namespace sura_sensors

PLUGINLIB_EXPORT_CLASS(
  sura_sensors::GpsBroadcaster,
  controller_interface::ControllerInterface)
