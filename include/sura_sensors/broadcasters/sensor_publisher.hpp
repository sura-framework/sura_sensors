#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <realtime_tools/realtime_publisher.hpp>

namespace sura_sensors
{

/// Publishes the messages of a broadcaster from its own thread.
///
/// Broadcasters are updated inside the control loop, which must not wait for the network. The
/// loop fills `message()` and calls `publish()`, which only copies the message.
template<typename MessageT>
class SensorPublisher
{
public:
  using SharedPtr = std::shared_ptr<SensorPublisher<MessageT>>;

  SensorPublisher(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & topic_name,
    const rclcpp::QoS & qos)
  : publisher_(node->create_publisher<MessageT>(topic_name, qos)),
    realtime_publisher_(publisher_)
  {
  }

  void on_activate() {publisher_->on_activate();}
  void on_deactivate() {publisher_->on_deactivate();}
  bool is_activated() const {return publisher_->is_activated();}

  /// Message to fill in. It is reused in every cycle, so that no memory is allocated.
  MessageT & message() {return message_;}

  /// Send `message()`. It returns false if the previous one has not been taken yet.
  bool publish()
  {
    if (!realtime_publisher_.trylock()) {
      return false;
    }

    realtime_publisher_.msg_ = message_;
    realtime_publisher_.unlockAndPublish();
    return true;
  }

private:
  MessageT message_;
  typename rclcpp_lifecycle::LifecyclePublisher<MessageT>::SharedPtr publisher_;
  realtime_tools::RealtimePublisher<MessageT> realtime_publisher_;
};

}  // namespace sura_sensors
