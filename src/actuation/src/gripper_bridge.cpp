// gripper_bridge — ROS 2 <-> USB serial bridge for the electromagnet end-effector
//
// Service:  /set_magnet          (custom_interfaces/srv/SetMagnet, strength_percent 0-100)
// Topic:    /gripper/state       (std_msgs/msg/Float32, strength % confirmed by the Arduino)
// Serial:   firmware/gripper_driver/gripper_driver.ino, 115200 baud, '\n' terminated
//           "M<0-100>" -> "OK M<n>",  "?" -> "STATE M<n>"
//
// Parameter port: a serial device (/dev/ttyACM0) or tcp://host:port. The TCP form is for
// Docker on macOS, which cannot pass USB into the container: run
// tools/gripper_usb_relay.py on the Mac and use port:=tcp://host.docker.internal:5555
//
// Parameter simulate:=true skips the serial port entirely and acknowledges every request,
// so the full stack can run with fake UR hardware and no Arduino plugged in.
//
// A heartbeat ("?") is sent every heartbeat_period_ms. It keeps the Arduino watchdog fed
// (magnet drops to 0% if this node dies) and detects a disconnected / reset Arduino.

#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <csignal>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "custom_interfaces/srv/set_magnet.hpp"

using namespace std::chrono_literals;
using SetMagnet = custom_interfaces::srv::SetMagnet;
using Clock = std::chrono::steady_clock;

class GripperBridge : public rclcpp::Node
{
public:
  GripperBridge() : Node("gripper_bridge")
  {
    port_ = declare_parameter<std::string>("port", "/dev/ttyACM0");
    baud_ = declare_parameter<int>("baud", 115200);
    reply_timeout_ms_ = declare_parameter<int>("reply_timeout_ms", 500);
    boot_wait_ms_ = declare_parameter<int>("boot_wait_ms", 3000);
    const auto service_name = declare_parameter<std::string>("service_name", "/set_magnet");
    const auto state_topic = declare_parameter<std::string>("state_topic", "/gripper/state");
    const auto heartbeat_ms = declare_parameter<int>("heartbeat_period_ms", 1000);
    simulate_ = declare_parameter<bool>("simulate", false);

    state_pub_ = create_publisher<std_msgs::msg::Float32>(state_topic, 10);

    service_ = create_service<SetMagnet>(
      service_name,
      [this](const std::shared_ptr<SetMagnet::Request> req,
             std::shared_ptr<SetMagnet::Response> res) { handle_set_magnet(req, res); });

    heartbeat_ = create_wall_timer(
      std::chrono::milliseconds(heartbeat_ms), [this]() { heartbeat(); });

    if (simulate_) {
      RCLCPP_WARN(get_logger(), "SIMULATION mode: no Arduino, all magnet requests acknowledged");
    } else {
      std::lock_guard<std::mutex> lock(mutex_);
      connect();
    }
    RCLCPP_INFO(get_logger(), "Gripper service ready at %s", service_name.c_str());
  }

  ~GripperBridge() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd_ >= 0) {
      write_line("M0");        // fail safe: magnet off when the bridge shuts down
      if (!is_socket_) { tcdrain(fd_); }
      close(fd_);
    }
  }

private:
  // ---------------------------------------------------------------- ROS callbacks
  void handle_set_magnet(const std::shared_ptr<SetMagnet::Request> req,
                         std::shared_ptr<SetMagnet::Response> res)
  {
    float requested = req->strength_percent;
    if (!std::isfinite(requested)) {
      res->success = false;
      res->message = "strength_percent is not a number";
      return;
    }
    const int pct = static_cast<int>(std::lround(std::clamp(requested, 0.0F, 100.0F)));

    if (simulate_) {
      sim_pct_ = pct;
      res->success = true;
      res->message = "[sim] Magnet set to " + std::to_string(pct) + "%";
      publish_state(pct);
      RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto reply = transact("M" + std::to_string(pct), "OK M" + std::to_string(pct));

    if (reply && *reply == "OK M" + std::to_string(pct)) {
      res->success = true;
      res->message = "Magnet set to " + std::to_string(pct) + "%";
      publish_state(pct);
      RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
    } else {
      res->success = false;
      res->message = reply ? "Unexpected reply from Arduino: '" + *reply + "'"
                           : "No reply from Arduino on " + port_;
      RCLCPP_ERROR(get_logger(), "set_magnet(%d%%) failed: %s", pct, res->message.c_str());
    }
  }

  void heartbeat()
  {
    if (simulate_) { publish_state(sim_pct_); return; }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto reply = transact("?", "STATE M");
    const std::string prefix = "STATE M";
    if (reply && reply->rfind(prefix, 0) == 0) {
      try {
        publish_state(std::stoi(reply->substr(prefix.size())));
      } catch (const std::exception &) {
        RCLCPP_WARN(get_logger(), "Bad heartbeat reply: '%s'", reply->c_str());
      }
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Gripper heartbeat failed (Arduino on %s not responding)", port_.c_str());
    }
  }

  void publish_state(int pct)
  {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(pct);
    state_pub_->publish(msg);
  }

  // ---------------------------------------------------------------- serial helpers
  // All helpers below must be called with mutex_ held.

  bool connect()
  {
    if (fd_ >= 0) { close(fd_); fd_ = -1; }
    rx_.clear();

    const std::string tcp_prefix = "tcp://";
    is_socket_ = port_.rfind(tcp_prefix, 0) == 0;
    if (is_socket_) {
      if (!connect_tcp(port_.substr(tcp_prefix.size()))) { return false; }
      return wait_for_banner();
    }

    fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Cannot open %s: %s", port_.c_str(), std::strerror(errno));
      return false;
    }

    termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcgetattr failed: %s", std::strerror(errno));
      close(fd_); fd_ = -1;
      return false;
    }
    cfmakeraw(&tty);
    const speed_t speed = baud_to_speed(baud_);
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    tcsetattr(fd_, TCSANOW, &tty);
    return wait_for_banner();
  }

  // Opening the port (or the relay opening it for us) resets the Uno; wait for READY.
  bool wait_for_banner()
  {
    const auto line = read_line(std::chrono::milliseconds(boot_wait_ms_));
    if (line && *line == "READY") {
      RCLCPP_INFO(get_logger(), "Connected to gripper Arduino on %s", port_.c_str());
    } else {
      RCLCPP_WARN(get_logger(),
        "Opened %s but no READY banner (got '%s'); continuing", port_.c_str(),
        line ? line->c_str() : "");
    }
    if (!is_socket_) { tcflush(fd_, TCIFLUSH); }
    rx_.clear();
    return fd_ >= 0;
  }

  bool connect_tcp(const std::string & hostport)
  {
    const auto colon = hostport.rfind(':');
    if (colon == std::string::npos) {
      RCLCPP_ERROR(get_logger(), "TCP port must be tcp://host:port, got '%s'", port_.c_str());
      return false;
    }
    const std::string host = hostport.substr(0, colon);
    const std::string service = hostport.substr(colon + 1);

    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo * res = nullptr;
    const int rc = getaddrinfo(host.c_str(), service.c_str(), &hints, &res);
    if (rc != 0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Cannot resolve %s: %s", host.c_str(), gai_strerror(rc));
      return false;
    }
    for (addrinfo * ai = res; ai; ai = ai->ai_next) {
      fd_ = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
      if (fd_ < 0) { continue; }
      if (::connect(fd_, ai->ai_addr, ai->ai_addrlen) == 0) { break; }
      close(fd_); fd_ = -1;
    }
    freeaddrinfo(res);
    if (fd_ < 0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Cannot connect to %s (is gripper_usb_relay.py running on the Mac?)", port_.c_str());
      return false;
    }
    int one = 1;
    setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    fcntl(fd_, F_SETFL, fcntl(fd_, F_GETFL) | O_NONBLOCK);
    RCLCPP_INFO(get_logger(), "Connected to USB relay at %s", port_.c_str());
    return true;
  }

  // Handle any lines already waiting (unsolicited TIMEOUT / READY, or late
  // replies to an earlier command that timed out) before a new command.
  void drain_pending()
  {
    while (const auto line = read_line(std::chrono::milliseconds(0))) {
      note_unsolicited(*line);
    }
  }

  void note_unsolicited(const std::string & line)
  {
    if (line == "TIMEOUT") {
      RCLCPP_WARN(get_logger(), "Arduino watchdog fired - magnet was switched off");
    } else if (line == "READY") {
      RCLCPP_WARN(get_logger(), "Arduino reset detected - magnet is off");
    } else if (!line.empty()) {
      RCLCPP_DEBUG(get_logger(), "Ignoring stale line from Arduino: '%s'", line.c_str());
    }
  }

  // Send a command and return its reply: the first line starting with
  // `expect` (exactly "OK M65" for "M65"; starting "STATE M" for "?") or an ERR line.
  // Stale replies to earlier commands are skipped, so a late answer is never
  // taken for this one. Reconnects once if the port is closed or the write fails.
  std::optional<std::string> transact(const std::string & cmd, const std::string & expect)
  {
    for (int attempt = 0; attempt < 2; ++attempt) {
      if (fd_ < 0 && !connect()) { return std::nullopt; }
      drain_pending();
      if (fd_ < 0) { continue; }
      if (!write_line(cmd)) { connect(); continue; }

      const auto deadline = Clock::now() + std::chrono::milliseconds(reply_timeout_ms_);
      while (Clock::now() < deadline) {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
          deadline - Clock::now());
        const auto line = read_line(remaining);
        if (!line) { break; }
        // "OK M65" must match exactly ("OK M6" is not it); "STATE M" is a prefix
        const bool match = expect.back() == 'M' ? line->rfind(expect, 0) == 0 : *line == expect;
        if (match || line->rfind("ERR", 0) == 0) {
          return line;
        }
        note_unsolicited(*line);
      }
      return std::nullopt;   // no reply in time
    }
    return std::nullopt;
  }

  bool write_line(const std::string & cmd)
  {
    const std::string out = cmd + "\n";
    size_t sent = 0;
    while (sent < out.size()) {
      const ssize_t n = ::write(fd_, out.data() + sent, out.size() - sent);
      if (n < 0) {
        if (errno == EAGAIN || errno == EINTR) { continue; }
        RCLCPP_ERROR(get_logger(), "Serial write failed: %s", std::strerror(errno));
        close(fd_); fd_ = -1;
        return false;
      }
      sent += static_cast<size_t>(n);
    }
    return true;
  }

  std::optional<std::string> read_line(std::chrono::milliseconds timeout)
  {
    const auto deadline = Clock::now() + timeout;
    while (true) {
      const auto nl = rx_.find('\n');
      if (nl != std::string::npos) {
        std::string line = rx_.substr(0, nl);
        rx_.erase(0, nl + 1);
        if (!line.empty() && line.back() == '\r') { line.pop_back(); }
        return line;
      }
      const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - Clock::now()).count();
      if (remaining <= 0 || fd_ < 0) { return std::nullopt; }

      pollfd pfd{fd_, POLLIN, 0};
      const int r = poll(&pfd, 1, static_cast<int>(remaining));
      if (r <= 0) { continue; }
      if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        RCLCPP_ERROR(get_logger(), "Serial port %s disconnected", port_.c_str());
        close(fd_); fd_ = -1;
        return std::nullopt;
      }
      char buf[64];
      const ssize_t n = ::read(fd_, buf, sizeof(buf));
      if (n > 0) {
        rx_.append(buf, static_cast<size_t>(n));
      } else if (n == 0 && is_socket_) {      // relay closed the connection
        RCLCPP_ERROR(get_logger(), "USB relay %s closed the connection", port_.c_str());
        close(fd_); fd_ = -1;
        return std::nullopt;
      }
    }
  }

  static speed_t baud_to_speed(int baud)
  {
    switch (baud) {
      case 9600: return B9600;
      case 19200: return B19200;
      case 38400: return B38400;
      case 57600: return B57600;
      default: return B115200;
    }
  }

  // ---------------------------------------------------------------- members
  std::string port_;
  int baud_;
  int reply_timeout_ms_;
  int boot_wait_ms_;
  int fd_{-1};
  bool simulate_{false};
  bool is_socket_{false};
  int sim_pct_{0};
  std::string rx_;
  std::mutex mutex_;

  rclcpp::Service<SetMagnet>::SharedPtr service_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr heartbeat_;
};

int main(int argc, char ** argv)
{
  std::signal(SIGPIPE, SIG_IGN);   // a closed TCP relay must not kill the node
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GripperBridge>());
  rclcpp::shutdown();
  return 0;
}
