#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <memory>
#include <stdexcept>
#include <string>

#include "external_sdk_bridge/bridge_core.hpp"
#include "playground_sdk_protocol.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace
{

uint64_t monotonic_now_ns() noexcept
{
  struct timespec ts{};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
         static_cast<uint64_t>(ts.tv_nsec);
}

sockaddr_in make_ipv4_addr(const std::string & ip, uint16_t port)
{
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (::inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
    throw std::runtime_error("Invalid IPv4 address: " + ip);
  }
  return addr;
}

}  // namespace

namespace external_sdk_bridge
{

/// Opt-in ROS 2 <-> UDP bridge exposing the simulated arm like an Ethernet vendor SDK.
class ExternalSdkBridgeNode : public rclcpp::Node
{
public:
  ExternalSdkBridgeNode()
  : Node("external_sdk_bridge")
  {
    const auto bind_ip = this->declare_parameter<std::string>("bind_ip", "127.0.0.1");
    const int cmd_port = this->declare_parameter<int>(
      "cmd_port", static_cast<int>(playground_sdk::kDefaultCommandPort));
    const auto state_dest_ip = this->declare_parameter<std::string>("state_dest_ip", "127.0.0.1");
    const int state_port = this->declare_parameter<int>(
      "state_port", static_cast<int>(playground_sdk::kDefaultStatePort));
    const double raw_rate_hz = this->declare_parameter<double>("state_rate_hz", 100.0);
    const double watchdog_ms = this->declare_parameter<double>("watchdog_timeout_ms", 500.0);
    const auto joint_states_topic = this->declare_parameter<std::string>(
      "joint_states_topic", "/joint_states");
    const auto command_topic = this->declare_parameter<std::string>(
      "command_topic", "/forward_position_controller/commands");

    rate_hz_ = std::clamp(raw_rate_hz, 10.0, 500.0);
    if (cmd_port < 1 || cmd_port > 65535 || state_port < 1 || state_port > 65535) {
      throw std::invalid_argument("UDP ports must be in range [1, 65535]");
    }
    tick_dt_sec_ = 1.0 / rate_hz_;
    const auto watchdog_ns = static_cast<uint64_t>(std::max(10.0, watchdog_ms) * 1000000.0);
    core_ = std::make_unique<BridgeCore>(watchdog_ns);

    setup_sockets(
      bind_ip, static_cast<uint16_t>(cmd_port),
      state_dest_ip, static_cast<uint16_t>(state_port));

    joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic, rclcpp::QoS(10),
      std::bind(&ExternalSdkBridgeNode::on_joint_state, this, std::placeholders::_1));

    contact_tau_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/ee_contact/tau", rclcpp::QoS(10),
      std::bind(&ExternalSdkBridgeNode::on_contact_tau, this, std::placeholders::_1));

    cmd_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      command_topic, rclcpp::QoS(10));

    mode_pub_ = this->create_publisher<std_msgs::msg::UInt8>(
      "/external_sdk/mode", rclcpp::QoS(1).transient_local());
    publish_mode(core_->robot_mode());

    const auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(tick_dt_sec_));
    timer_ = this->create_wall_timer(
      period_ns, std::bind(&ExternalSdkBridgeNode::on_timer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "External SDK bridge listening on %s:%d, streaming to %s:%d at %.1f Hz (watchdog=%.0f ms)",
      bind_ip.c_str(), cmd_port, state_dest_ip.c_str(), state_port, rate_hz_, watchdog_ms);
  }

  ~ExternalSdkBridgeNode() override
  {
    if (rx_sock_ >= 0) {
      ::close(rx_sock_);
    }
    if (tx_sock_ >= 0) {
      ::close(tx_sock_);
    }
  }

private:
  void setup_sockets(
    const std::string & bind_ip, uint16_t cmd_port,
    const std::string & state_dest_ip, uint16_t state_port)
  {
    rx_sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (rx_sock_ < 0) {
      throw std::runtime_error("Failed to create UDP RX socket");
    }

    int reuse = 1;
    ::setsockopt(rx_sock_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    const int flags = ::fcntl(rx_sock_, F_GETFL, 0);
    if (flags >= 0) {
      ::fcntl(rx_sock_, F_SETFL, flags | O_NONBLOCK);
    }

    const sockaddr_in bind_addr = make_ipv4_addr(bind_ip, cmd_port);
    if (::bind(rx_sock_, reinterpret_cast<const sockaddr *>(&bind_addr), sizeof(bind_addr)) < 0) {
      const int err = errno;
      ::close(rx_sock_);
      rx_sock_ = -1;
      throw std::runtime_error(
        "Failed to bind UDP RX socket to " + bind_ip + ":" + std::to_string(cmd_port) +
        ": " + std::strerror(err));
    }

    tx_sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (tx_sock_ < 0) {
      ::close(rx_sock_);
      rx_sock_ = -1;
      throw std::runtime_error("Failed to create UDP TX socket");
    }
    try {
      state_dest_addr_ = make_ipv4_addr(state_dest_ip, state_port);
    } catch (...) {
      ::close(tx_sock_);
      tx_sock_ = -1;
      ::close(rx_sock_);
      rx_sock_ = -1;
      throw;
    }
  }

  void on_contact_tau(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    if (msg->data.size() >= playground_sdk::kNumJoints) {
      for (std::size_t j = 0; j < playground_sdk::kNumJoints; ++j) {
        if (std::isfinite(msg->data[j])) {
          contact_tau_[j] = msg->data[j];
        }
      }
      has_contact_tau_ = true;
    }
  }

  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::array<double, playground_sdk::kNumJoints> q{};
    std::array<double, playground_sdk::kNumJoints> dq{};
    std::array<double, playground_sdk::kNumJoints> tau{};
    std::array<bool, playground_sdk::kNumJoints> seen{};
    bool has_effort = false;

    for (std::size_t i = 0; i < msg->name.size(); ++i) {
      for (std::size_t j = 0; j < playground_sdk::kNumJoints; ++j) {
        if (msg->name[i] == ("joint" + std::to_string(j + 1))) {
          if (i < msg->position.size() && std::isfinite(msg->position[i])) {
            q[j] = msg->position[i];
          }
          if (i < msg->velocity.size() && std::isfinite(msg->velocity[i])) {
            dq[j] = msg->velocity[i];
          }
          if (i < msg->effort.size() && std::isfinite(msg->effort[i])) {
            tau[j] = msg->effort[i];
            has_effort = true;
          }
          seen[j] = true;
          break;
        }
      }
    }

    if (!has_effort && has_contact_tau_) {
      tau = contact_tau_;
    }

    const bool all_seen = std::all_of(seen.begin(), seen.end(), [](bool v) { return v; });
    if (all_seen) {
      core_->update_joint_state(q, dq, tau);
    }
  }

  void on_timer()
  {
    const uint64_t now_ns = monotonic_now_ns();

    // Drain up to 64 queued packets and apply the latest valid command so high-rate
    // velocity packets do not double-integrate within a single bridge tick.
    playground_sdk::RobotCommandPacket latest_cmd{};
    bool has_latest_cmd = false;
    for (int i = 0; i < 64; ++i) {
      playground_sdk::RobotCommandPacket pkt{};
      const ssize_t n = ::recvfrom(rx_sock_, &pkt, sizeof(pkt), 0, nullptr, nullptr);
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          break;
        }
        break;
      }
      if (static_cast<std::size_t>(n) == sizeof(pkt) &&
        pkt.magic == playground_sdk::kProtocolMagic &&
        pkt.version == playground_sdk::kProtocolVersion)
      {
        if (!has_latest_cmd ||
          pkt.cmd_mode == static_cast<uint8_t>(playground_sdk::CommandMode::HOLD) ||
          static_cast<int32_t>(pkt.seq_num - latest_cmd.seq_num) > 0)
        {
          latest_cmd = pkt;
          has_latest_cmd = true;
        }
      }
    }

    const auto prev_mode = core_->robot_mode();
    bool accepted_cmd = false;
    if (has_latest_cmd) {
      accepted_cmd = core_->on_command(latest_cmd, now_ns, tick_dt_sec_);
    }

    const bool watchdog_expired = core_->check_watchdog(now_ns);
    if (watchdog_expired) {
      RCLCPP_WARN(
        this->get_logger(),
        "External command watchdog expired; holding last valid joint position (IDLE)");
    } else if (prev_mode != playground_sdk::RobotMode::LIMIT_VIOLATION &&
      core_->robot_mode() == playground_sdk::RobotMode::LIMIT_VIOLATION)
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "External command rejected: joint limit violation; holding last valid position");
    }

    const auto cur_mode = core_->robot_mode();
    if (cur_mode != last_published_mode_) {
      publish_mode(cur_mode);
    }

    // Only drive /forward_position_controller/commands while an external UDP session is
    // active (or once on transition to IDLE so the arm holds cleanly, then yield when IDLE).
    const bool transitioned_to_idle =
      (cur_mode == playground_sdk::RobotMode::IDLE) &&
      (watchdog_expired ||
       (accepted_cmd &&
        latest_cmd.cmd_mode == static_cast<uint8_t>(playground_sdk::CommandMode::HOLD)));
    const bool should_publish =
      (cur_mode != playground_sdk::RobotMode::IDLE) || transitioned_to_idle;

    if (should_publish && core_->has_joint_state()) {
      std_msgs::msg::Float64MultiArray cmd_msg;
      const auto & hold = core_->hold_q();
      cmd_msg.data.assign(hold.begin(), hold.end());
      cmd_pub_->publish(cmd_msg);
    }

    const auto state_pkt = core_->build_state_packet(now_ns, state_seq_++);
    const ssize_t sent = ::sendto(
      tx_sock_, &state_pkt, sizeof(state_pkt), 0,
      reinterpret_cast<const sockaddr *>(&state_dest_addr_), sizeof(state_dest_addr_));
    if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != ECONNREFUSED) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "UDP state send error: %s", std::strerror(errno));
    }
  }

  void publish_mode(playground_sdk::RobotMode mode)
  {
    std_msgs::msg::UInt8 msg;
    msg.data = static_cast<uint8_t>(mode);
    mode_pub_->publish(msg);
    last_published_mode_ = mode;
  }

  double rate_hz_{100.0};
  double tick_dt_sec_{0.01};
  int rx_sock_{-1};
  int tx_sock_{-1};
  sockaddr_in state_dest_addr_{};
  uint32_t state_seq_{0U};
  playground_sdk::RobotMode last_published_mode_{playground_sdk::RobotMode::IDLE};
  std::array<double, playground_sdk::kNumJoints> contact_tau_{};
  bool has_contact_tau_{false};

  std::unique_ptr<BridgeCore> core_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr contact_tau_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace external_sdk_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<external_sdk_bridge::ExternalSdkBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
