// Bridge between the RobStride CH340 USB-CAN adapter and can_msgs/Frame topics.
//
//   /to_can_bus   (subscribed)  -> SerialTransport::transmit()  -> /dev/ttyUSB0
//   /from_can_bus (published)   <- SerialTransport::receive()   <- /dev/ttyUSB0
//
// The driver publishes raw frames rather than opening a CAN device, so any transport
// can sit underneath. This adapter's 17-byte AT framing cannot be presented as a can0
// interface, so this node stands in for ros2_socketcan. The framing itself is not
// reimplemented here -- SerialTransport in the RobStride SDK does it.
//
// TRANSMIT PACING: the adapter silently drops replies below a ~1.5 ms frame gap, so
// on_tx() only queues and tx_thread_ drains at min_tx_gap_us. Implied ceiling is
// 1/(N * 1.5 ms) -- 222 Hz for 3 motors, 56 Hz for 12. See docs/notes.md.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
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

    // Absolute on purpose: the driver creates its own un-namespaced node, so its relative
    // "to_can_bus" resolves to /to_can_bus whatever namespace this bridge runs in.
    const std::string tx_topic = declare_parameter<std::string>("can_tx_topic", "/to_can_bus");
    const std::string rx_topic = declare_parameter<std::string>("can_rx_topic", "/from_can_bus");

    // Must stay compatible with the driver's RELIABLE/VOLATILE endpoints -- a BEST_EFFORT
    // publisher against its RELIABLE subscriber delivers nothing and reports nothing.
    const int qos_depth = declare_parameter<int>("qos_depth", 64);

    // receive() hardcodes poll(..., 0) and returns ERR_TIMEOUT when no complete 17-byte
    // frame is buffered, so an unpaced loop here would spin a core at 100%. Only the
    // empty case sleeps; see rx_loop().
    rx_poll_us_ = declare_parameter<int>("rx_poll_us", 200);

    // 1500 us is the measured floor for 100% reply delivery; 1250 gave 97.7%, which is not
    // good enough when one dropped enable fails activation. 0 restores the old behaviour.
    min_tx_gap_us_ = declare_parameter<int>("min_tx_gap_us", 1500);

    // 64 frames is ~96 ms of backlog at the 1.5 ms gap: deep enough for the activation
    // burst, shallow enough to cap staleness. A nonzero tx_depth_peak in the stats line
    // means the commanded rate is too high for the adapter.
    tx_queue_max_ = static_cast<size_t>(declare_parameter<int>("tx_queue_max", 64));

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
    if (min_tx_gap_us_ > 0) {
      RCLCPP_INFO(get_logger(),
        "  transmit paced at >= %d us between frames (%.0f frames/s ceiling, "
        "%.0f Hz for 3 motors); queue %zu",
        min_tx_gap_us_, 1e6 / min_tx_gap_us_, 1e6 / (3.0 * min_tx_gap_us_), tx_queue_max_);
    } else {
      RCLCPP_WARN(get_logger(),
        "  transmit pacing DISABLED (min_tx_gap_us 0): the adapter will drop replies on "
        "any multi-frame burst and activation will fail at random");
    }
  }

  ~CanBridge() override
  {
    stop();
  }

  // Separate from the constructor so a dead port is a clean exit, not a half-built node.
  // Must succeed BEFORE the hardware component configures: the driver's
  // wait_for_endpoints() gives up after startup_connection_timeout_ms (3000 default), and
  // SerialTransport::connect() itself sleeps 500 ms after the AT+AT mode command.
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
    tx_thread_ = std::thread([this]() {this->tx_loop();});
    RCLCPP_INFO(get_logger(), "port open, receive and transmit threads running");
    return true;
  }

  void stop()
  {
    running_ = false;
    // The transmit thread blocks on the condition variable, so waking it is required or
    // the join below waits for its timeout.
    tx_cv_.notify_all();
    if (tx_thread_.joinable()) {
      tx_thread_.join();
    }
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

    // CAN_EFF_FLAG is not optional -- transmit() returns ERR_PROTOCOL_MISMATCH without it.
    // CAN_EFF_MASK keeps all 29 bits: masking to 11 would silently zero every torque
    // command, since the driver puts the torque feedforward in ID bits 23..8.
    frame.can_id = (msg->id & CAN_EFF_MASK) | CAN_EFF_FLAG;
    frame.can_dlc = msg->dlc > 8 ? 8 : msg->dlc;
    std::memcpy(frame.data, msg->data.data(), 8);

    // Queued, not transmitted: the adapter drops replies if frames follow each other
    // too closely, so tx_loop() is what paces them onto the wire. See docs/notes.md.
    {
      std::lock_guard<std::mutex> lock(tx_mutex_);

      // Drop the OLDEST: for a control stream the freshest command is the one worth
      // sending, and bounding the queue bounds staleness. Reported loudly, not quietly.
      if (tx_queue_.size() >= tx_queue_max_) {
        tx_queue_.pop_front();
        ++tx_dropped_;
      }
      tx_queue_.push_back(frame);
      if (tx_queue_.size() > tx_depth_peak_) {
        tx_depth_peak_ = tx_queue_.size();
      }
    }
    tx_cv_.notify_one();
  }

  // The slot is measured from when the previous transmit STARTED, so the gap is the
  // interval between frames entering the adapter. After an idle period the first frame
  // goes out with no added delay; only back-to-back frames are spaced.
  void tx_loop()
  {
    const auto gap = std::chrono::microseconds(min_tx_gap_us_);
    auto next_slot = std::chrono::steady_clock::now();

    while (running_) {
      struct can_frame frame {};
      {
        std::unique_lock<std::mutex> lock(tx_mutex_);
        // The timeout is what lets this thread notice running_ going false even if
        // notify_all() is missed; stop() notifies as well, so this is a backstop.
        tx_cv_.wait_for(
          lock, std::chrono::milliseconds(50),
          [this]() {return !tx_queue_.empty() || !running_;});
        if (!running_) {
          break;
        }
        if (tx_queue_.empty()) {
          continue;
        }
        frame = tx_queue_.front();
        tx_queue_.pop_front();
      }

      const auto before = std::chrono::steady_clock::now();
      if (before < next_slot) {
        std::this_thread::sleep_for(next_slot - before);
      }

      const auto sent_at = std::chrono::steady_clock::now();
      const robstride::Result r = port_->transmit(frame);
      next_slot = sent_at + gap;

      // Achieved spacing, not requested: sleep_for only guarantees a lower bound, and a
      // mean far above min_tx_gap_us means this thread is being starved.
      if (last_tx_at_.time_since_epoch().count() != 0) {
        const auto d = std::chrono::duration_cast<std::chrono::microseconds>(
          sent_at - last_tx_at_).count();
        if (d < 1000000) {           // ignore idle gaps; they are not pacing
          tx_gap_sum_us_ += static_cast<uint64_t>(d);
          ++tx_gap_n_;
          if (tx_gap_min_us_ == 0 || static_cast<uint64_t>(d) < tx_gap_min_us_) {
            tx_gap_min_us_ = static_cast<uint64_t>(d);
          }
        }
      }
      last_tx_at_ = sent_at;

      if (r == robstride::Result::SUCCESS) {
        ++tx_ok_;
        continue;
      }

      // ERR_WRITE_FAILED here is a short write, which leaves the adapter mid-frame. It
      // resynchronises on the next 'A','T' pair, so the stream recovers on its own, but a
      // nonzero count means the serial link is saturated and is worth knowing about.
      ++tx_failed_;
      last_tx_error_ = r;
    }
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
    // A rising tx_depth_peak, or any tx_dropped, means the commanded rate exceeds what the
    // adapter can carry -- lower controller_manager's update_rate, NOT min_tx_gap_us: the
    // gap is a property of the adapter and shortening it brings the reply loss back.
    if (tx_gap_n_ > 0) {
      RCLCPP_INFO(get_logger(),
        "  tx pacing: mean gap %.2f ms, min %.2f ms, queue peak %zu, dropped %lu",
        (static_cast<double>(tx_gap_sum_us_) / tx_gap_n_) / 1000.0,
        tx_gap_min_us_ / 1000.0, tx_depth_peak_, tx_dropped_.load());
    }
    if (tx_dropped_.load() > last_reported_tx_dropped_) {
      RCLCPP_WARN(get_logger(),
        "  transmit queue overflowed: %lu frames dropped. The driver is commanding faster "
        "than %.0f frames/s; reduce update_rate",
        tx_dropped_.load(), min_tx_gap_us_ > 0 ? 1e6 / min_tx_gap_us_ : 0.0);
      last_reported_tx_dropped_ = tx_dropped_.load();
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
  int min_tx_gap_us_ = 1500;
  size_t tx_queue_max_ = 64;

  std::shared_ptr<robstride::SerialTransport> port_;
  rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr sub_;
  rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  std::thread rx_thread_;
  std::thread tx_thread_;
  std::atomic<bool> running_ {false};

  // Guards tx_queue_ and tx_depth_peak_ only. Everything the transmit thread reports is
  // either atomic or touched solely by that thread.
  std::mutex tx_mutex_;
  std::condition_variable tx_cv_;
  std::deque<struct can_frame> tx_queue_;
  size_t tx_depth_peak_ = 0;

  // Transmit-thread-local pacing measurements; read by report() on the executor thread,
  // which is a benign race on counters that only ever grow.
  std::chrono::steady_clock::time_point last_tx_at_ {};
  uint64_t tx_gap_sum_us_ = 0;
  uint64_t tx_gap_n_ = 0;
  uint64_t tx_gap_min_us_ = 0;

  std::atomic<uint64_t> tx_ok_ {0};
  std::atomic<uint64_t> tx_failed_ {0};
  std::atomic<uint64_t> tx_rejected_ {0};
  std::atomic<uint64_t> tx_dropped_ {0};
  std::atomic<uint64_t> rx_ok_ {0};
  std::atomic<uint64_t> rx_failed_ {0};
  std::atomic<uint64_t> rx_odd_dlc_ {0};

  std::atomic<robstride::Result> last_tx_error_ {robstride::Result::SUCCESS};
  std::atomic<robstride::Result> last_rx_error_ {robstride::Result::SUCCESS};
  uint64_t last_reported_tx_failed_ = 0;
  uint64_t last_reported_tx_dropped_ = 0;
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
