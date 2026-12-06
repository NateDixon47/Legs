// Bridge between the RobStride CH340 USB-CAN adapter and can_msgs/Frame topics.
//
// robstride_ros2_control's driver does not open a CAN device itself: it publishes raw
// frames on one topic and subscribes to replies on another, so that any transport can sit
// underneath. On a machine with a SocketCAN adapter that transport is ros2_socketcan. This
// adapter is a CH340 serial converter speaking RobStride's own 17-byte AT framing, which
// the kernel cannot present as a can0 interface, so this node is the transport instead.
//
//   /to_can_bus   (subscribed)  -> SerialTransport::transmit()  -> /dev/ttyUSB0
//   /from_can_bus (published)   <- SerialTransport::receive()   <- /dev/ttyUSB0
//
// The framing itself is NOT reimplemented here. SerialTransport in the RobStride SDK
// already does it in both directions and is the one part of that SDK that has been
// exercised against real motors, so this node is only a type conversion plus a receive
// loop. Replacing this node with ros2_socketcan later requires no change above it.
//
// Topic parameter names deliberately match the hardware component's own params, so the
// URDF and this node can be read side by side. They are named from the DRIVER's point of
// view: can_tx_topic is what the driver transmits on, which is this node's input.

#include <atomic>
#include <chrono>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include <linux/can.h>

#include <rclcpp/rclcpp.hpp>
#include <can_msgs/msg/frame.hpp>

#include <robstride/robstride_transport.h>

namespace robstride_can_bridge
{

// The SDK has no Result-to-string helper, and a bare integer in a log is useless when the
// bus misbehaves at 2am.
const char * result_name(robstride::Result r)
{
  switch (r) {
    case robstride::Result::SUCCESS:               return "SUCCESS";
    case robstride::Result::ERR_TIMEOUT:           return "ERR_TIMEOUT";
    case robstride::Result::ERR_TRANSPORT:         return "ERR_TRANSPORT";
    case robstride::Result::ERR_NOT_CONNECTED:     return "ERR_NOT_CONNECTED";
    case robstride::Result::ERR_PROTOCOL_MISMATCH: return "ERR_PROTOCOL_MISMATCH";
    case robstride::Result::ERR_INVALID_ARGUMENT:  return "ERR_INVALID_ARGUMENT";
    case robstride::Result::ERR_NACK:              return "ERR_NACK";
    case robstride::Result::ERR_DISCONNECTED:      return "ERR_DISCONNECTED";
    case robstride::Result::ERR_OVERRUN:           return "ERR_OVERRUN";
    case robstride::Result::ERR_WRITE_FAILED:      return "ERR_WRITE_FAILED";
    case robstride::Result::ERR_READ_FAILED:       return "ERR_READ_FAILED";
    case robstride::Result::ERR_MALFORMED_FRAME:   return "ERR_MALFORMED_FRAME";
  }
  return "UNKNOWN";
}

class CanBridge : public rclcpp::Node
{
public:
  CanBridge()
  : Node("robstride_can_bridge")
  {
    port_name_ = declare_parameter<std::string>("port", "/dev/ttyUSB0");

    // Absolute defaults on purpose. The driver creates its OWN un-namespaced node
    // (<component_name>_can_transport), so its relative "to_can_bus" resolves to
    // /to_can_bus no matter what namespace ros2_control_node runs in. Launching this
    // bridge inside /bench with relative names would put it on /bench/to_can_bus and
    // nothing would connect, with no error from either side.
    const std::string tx_topic = declare_parameter<std::string>("can_tx_topic", "/to_can_bus");
    const std::string rx_topic = declare_parameter<std::string>("can_rx_topic", "/from_can_bus");

    // The driver's own QoS is hardcoded KeepLast(max(32, motors*4)) on its publisher and
    // KeepLast(can_rx_qos_depth) on its subscriber, both RELIABLE and VOLATILE. These
    // must be compatible or DDS drops everything SILENTLY: a BEST_EFFORT publisher
    // against the driver's RELIABLE subscriber delivers nothing and reports nothing.
    const int qos_depth = declare_parameter<int>("qos_depth", 64);

    // receive() hardcodes poll(..., 0) and returns ERR_TIMEOUT when no complete 17-byte
    // frame is buffered, so an unpaced loop here would spin a core at 100%. Only the
    // empty case sleeps; see rx_loop().
    rx_poll_us_ = declare_parameter<int>("rx_poll_us", 200);

    // 0 disables the periodic counter log.
    const double stats_period_s = declare_parameter<double>("stats_period_s", 5.0);

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(qos_depth)))
      .reliable()
      .durability_volatile();

    pub_ = create_publisher<can_msgs::msg::Frame>(rx_topic, qos);
    sub_ = create_subscription<can_msgs::msg::Frame>(
      tx_topic, qos,
      [this](can_msgs::msg::Frame::ConstSharedPtr msg) {this->on_tx(msg);});

    if (stats_period_s > 0.0) {
      stats_timer_ = create_wall_timer(
        std::chrono::duration<double>(stats_period_s), [this]() {this->report();});
    }

    RCLCPP_INFO(get_logger(), "robstride_can_bridge on %s", port_name_.c_str());
    RCLCPP_INFO(get_logger(), "  subscribing  %s  (driver -> motors)", tx_topic.c_str());
    RCLCPP_INFO(get_logger(), "  publishing   %s  (motors -> driver)", rx_topic.c_str());
    RCLCPP_INFO(get_logger(), "  QoS reliable/volatile, depth %d; rx poll %d us",
      qos_depth, rx_poll_us_);
  }

  ~CanBridge() override
  {
    stop();
  }

  // Opens the port and starts the receive thread. Separate from the constructor so a dead
  // port is a clean exit with one error line, not a half-built node that spins forever
  // publishing nothing.
  //
  // Must succeed BEFORE the hardware component configures: the driver's
  // wait_for_endpoints() polls for a live peer on both topics and gives up after
  // startup_connection_timeout_ms (3000 by default). SerialTransport::connect() also
  // sends the adapter's AT+AT mode command and then sleeps 500 ms, so this call is not
  // instant.
  bool open()
  {
    port_ = std::make_shared<robstride::SerialTransport>(port_name_);

    const robstride::Result r = port_->connect();
    if (r != robstride::Result::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "could not open %s: %s", port_name_.c_str(), result_name(r));
      RCLCPP_ERROR(get_logger(), "  check the cable, that nothing else holds the port "
        "(the old robstride_hardware plugin would), and that brltty has not claimed the CH340");
      return false;
    }

    running_ = true;
    rx_thread_ = std::thread([this]() {this->rx_loop();});
    RCLCPP_INFO(get_logger(), "port open, receive thread running");
    return true;
  }

  void stop()
  {
    running_ = false;
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
    if (port_) {
      port_->disconnect();
    }
  }

private:
  // ------------------------------------------------------------------ transmit

  void on_tx(can_msgs::msg::Frame::ConstSharedPtr msg)
  {
    // The adapter carries extended data frames only. The driver only ever sends those, so
    // anything else is a bug upstream and is dropped rather than quietly mangled.
    if (!msg->is_extended || msg->is_rtr || msg->is_error) {
      ++tx_rejected_;
      return;
    }

    struct can_frame frame {};

    // CAN_EFF_FLAG is not optional: SerialTransport::transmit() returns
    // ERR_PROTOCOL_MISMATCH without it and sends nothing.
    //
    // CAN_EFF_MASK keeps all 29 bits. Masking this to 11 bits would still "work" in
    // position mode while silently zeroing every torque command, because the driver puts
    // the torque feed-forward in ID bits 23..8, not in the data bytes.
    frame.can_id = (msg->id & CAN_EFF_MASK) | CAN_EFF_FLAG;
    frame.can_dlc = msg->dlc > 8 ? 8 : msg->dlc;
    std::memcpy(frame.data, msg->data.data(), 8);

    const robstride::Result r = port_->transmit(frame);
    if (r == robstride::Result::SUCCESS) {
      ++tx_ok_;
      return;
    }

    // ERR_WRITE_FAILED here is a short write, which leaves the adapter mid-frame. It
    // resynchronises on the next 'A','T' pair, so the stream recovers on its own, but a
    // nonzero count means the serial link is saturated and is worth knowing about.
    ++tx_failed_;
    last_tx_error_ = r;
  }

  // ------------------------------------------------------------------- receive

  void rx_loop()
  {
    const auto idle = std::chrono::microseconds(rx_poll_us_);

    while (running_) {
      struct can_frame frame {};
      const robstride::Result r = port_->receive(frame);

      if (r == robstride::Result::SUCCESS) {
        publish(frame);
        // Deliberately no sleep: drain a burst back to back so a queued reply never waits
        // a poll interval. Only an empty buffer pauses.
        continue;
      }

      if (r == robstride::Result::ERR_TIMEOUT) {
        std::this_thread::sleep_for(idle);
        continue;
      }

      // A real fault. Counted and reported by the stats timer rather than logged from
      // this thread, so a storm cannot flood the log, and so this thread touches neither
      // the logger nor the node clock.
      ++rx_failed_;
      last_rx_error_ = r;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  void publish(const struct can_frame & frame)
  {
    can_msgs::msg::Frame msg;
    msg.header.stamp = now();
    msg.id = frame.can_id & CAN_EFF_MASK;
    msg.is_extended = true;   // SerialTransport::receive() only ever yields extended frames
    msg.is_rtr = false;
    msg.is_error = false;

    // Reported as received rather than forced to 8. The driver requires dlc == 8 for
    // feedback and drops anything else, so a wrong value must stay visible here instead
    // of being papered over at the one place it could still be caught.
    msg.dlc = frame.can_dlc > 8 ? 8 : frame.can_dlc;
    if (frame.can_dlc != 8) {
      ++rx_odd_dlc_;
    }
    std::memcpy(msg.data.data(), frame.data, 8);

    pub_->publish(msg);
    ++rx_ok_;
  }

  // --------------------------------------------------------------------- stats

  // Frame counters, logged periodically. The whole point of this rebuild is to stop
  // trusting a data path that was never instrumented, so the bridge says out loud whether
  // frames are actually moving in both directions.
  void report()
  {
    const uint64_t tx = tx_ok_.load();
    const uint64_t rx = rx_ok_.load();

    RCLCPP_INFO(get_logger(), "tx %lu (%lu failed, %lu rejected)   rx %lu (%lu failed)",
      tx, tx_failed_.load(), tx_rejected_.load(), rx, rx_failed_.load());

    if (tx_failed_.load() > last_reported_tx_failed_) {
      RCLCPP_WARN(get_logger(), "  transmit errors, last was %s", result_name(last_tx_error_));
      last_reported_tx_failed_ = tx_failed_.load();
    }
    if (rx_failed_.load() > last_reported_rx_failed_) {
      RCLCPP_WARN(get_logger(), "  receive errors, last was %s", result_name(last_rx_error_));
      last_reported_rx_failed_ = rx_failed_.load();
    }
    if (rx_odd_dlc_.load() > 0) {
      RCLCPP_WARN(get_logger(), "  %lu frames with dlc != 8; the driver discards those",
        rx_odd_dlc_.load());
    }
    if (tx > 0 && rx == 0) {
      RCLCPP_WARN(get_logger(), "  commands are going out but NOTHING is coming back: "
        "check power, bus wiring, termination and the motor id");
    }
  }

  std::string port_name_;
  int rx_poll_us_ = 200;

  std::shared_ptr<robstride::SerialTransport> port_;
  rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr sub_;
  rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  std::thread rx_thread_;
  std::atomic<bool> running_ {false};

  std::atomic<uint64_t> tx_ok_ {0};
  std::atomic<uint64_t> tx_failed_ {0};
  std::atomic<uint64_t> tx_rejected_ {0};
  std::atomic<uint64_t> rx_ok_ {0};
  std::atomic<uint64_t> rx_failed_ {0};
  std::atomic<uint64_t> rx_odd_dlc_ {0};

  std::atomic<robstride::Result> last_tx_error_ {robstride::Result::SUCCESS};
  std::atomic<robstride::Result> last_rx_error_ {robstride::Result::SUCCESS};
  uint64_t last_reported_tx_failed_ = 0;
  uint64_t last_reported_rx_failed_ = 0;
};

}  // namespace robstride_can_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<robstride_can_bridge::CanBridge>();
  if (!node->open()) {
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::spin(node);

  // Ctrl-C leaves the receive thread running until this returns, so stop it before the
  // publisher it uses is destroyed.
  node->stop();
  rclcpp::shutdown();
  return 0;
}
