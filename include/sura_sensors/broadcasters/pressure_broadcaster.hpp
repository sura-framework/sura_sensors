#ifndef SURA_SENSORS_BROADCASTERS_PRESSURE_BROADCASTER_HPP_
#define SURA_SENSORS_BROADCASTERS_PRESSURE_BROADCASTER_HPP_

#include <string>

#include <controller_interface/controller_interface.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>

#include "sura_sensors/broadcasters/sensor_publisher.hpp"

namespace sura_sensors
{

class PressureBroadcaster : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  std::string frame_id_;
  std::string topic_name_;

  double pressure_variance_{0.0};

  SensorPublisher<sensor_msgs::msg::FluidPressure>::SharedPtr publisher_;
};

}  // namespace sura_sensors

#endif  // SURA_SENSORS_BROADCASTERS_PRESSURE_BROADCASTER_HPP_