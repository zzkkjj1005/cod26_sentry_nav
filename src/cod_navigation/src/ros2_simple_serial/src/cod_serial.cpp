#include "uart_transporter.hpp"
#include "uart_transporter.cpp"

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

class CmdVelSubscriber : public rclcpp::Node
{
public:
  CmdVelSubscriber()
  : Node("cmd_vel_subscriber")
  {
    port_ = this->declare_parameter<std::string>("port", "/dev/chassis");
    baudrate_ = this->declare_parameter<int>("baudrate", 115200);
    topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "aft_cmd_vel");
    protocol_ = this->declare_parameter<std::string>("protocol", "ascii");
    max_xy_mps_ = static_cast<float>(this->declare_parameter<double>("max_xy_mps", 0.35));
    max_wz_rad_s_ = static_cast<float>(this->declare_parameter<double>("max_wz_rad_s", 0.20));
    timeout_s_ = this->declare_parameter<double>("cmd_timeout_s", 0.40);
    yaw_offset_deg_ = this->declare_parameter<double>("lidar_yaw_offset_deg", 180.0);

    const double rad = yaw_offset_deg_ * M_PI / 180.0;
    cos_off_ = static_cast<float>(std::cos(rad));
    sin_off_ = static_cast<float>(std::sin(rad));

    uart_ = std::make_unique<UartTransporter>(port_, baudrate_);
    tryOpen();

    subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      topic_, 10,
      std::bind(&CmdVelSubscriber::topicCallback, this, std::placeholders::_1));

    watchdog_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&CmdVelSubscriber::watchdogCallback, this));

    RCLCPP_INFO(
      this->get_logger(),
      "cod_serial started: topic=%s port=%s protocol=%s max_xy=%.2f max_wz=%.2f timeout=%.2fs yaw_offset=%.1fdeg",
      topic_.c_str(), port_.c_str(), protocol_.c_str(), max_xy_mps_, max_wz_rad_s_, timeout_s_, yaw_offset_deg_);
  }

  ~CmdVelSubscriber() override
  {
    if (uart_ && uart_->isOpen()) {
      sendStop();
      uart_->close();
    }
  }

private:
  bool tryOpen()
  {
    if (uart_->isOpen()) {
      return true;
    }
    if (uart_->open()) {
      if (protocol_ != "binary") {
        uint8_t flush_ch = '#';
        uart_->writeBuffer(&flush_ch, 1);
      }
      RCLCPP_INFO(this->get_logger(), "Opened chassis UART %s", port_.c_str());
      return true;
    }
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Waiting for chassis UART %s: %s",
      port_.c_str(), uart_->errorMessage().c_str());
    return false;
  }

  void sendStop()
  {
    if (!tryOpen()) {
      return;
    }
    if (protocol_ == "binary") {
      sendVelocity(0.0f, 0.0f, 0.0f);
    } else {
      const char * cmd = "#vel=0,0,0##stop=1#";
      uart_->writeBuffer(
        reinterpret_cast<uint8_t *>(const_cast<char *>(cmd)),
        static_cast<int>(std::strlen(cmd)));
    }
    moving_ = false;
  }

  void sendVelocity(float vx, float vy, float wz)
  {
    if (!tryOpen()) {
      return;
    }

    vx = std::clamp(vx, -max_xy_mps_, max_xy_mps_);
    vy = std::clamp(vy, -max_xy_mps_, max_xy_mps_);
    wz = std::clamp(wz, -max_wz_rad_s_, max_wz_rad_s_);

    if (std::fabs(vx) < 0.015f) vx = 0.0f;
    if (std::fabs(vy) < 0.015f) vy = 0.0f;
    if (std::fabs(wz) < 0.015f) wz = 0.0f;

    int written = -1;
    if (protocol_ == "binary") {
      uint8_t packet[15];
      packet[0] = 0xA5;
      std::memcpy(&packet[1], &vx, sizeof(float));
      std::memcpy(&packet[5], &vy, sizeof(float));
      std::memcpy(&packet[9], &wz, sizeof(float));

      uint16_t checksum = packet[0];
      for (int i = 1; i < 13; ++i) {
        checksum = static_cast<uint16_t>(checksum + packet[i]);
      }
      std::memcpy(&packet[13], &checksum, sizeof(uint16_t));
      written = uart_->writeBuffer(packet, static_cast<int>(sizeof(packet)));
    } else {
      char buf[64];
      int len = std::snprintf(buf, sizeof(buf), "#vel=%.3f,%.3f,%.3f#", vx, vy, wz);
      if (len > 0 && len < static_cast<int>(sizeof(buf))) {
        written = uart_->writeBuffer(reinterpret_cast<uint8_t *>(buf), len);
      }
    }

    if (written <= 0) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "UART write failed on %s, will reconnect", port_.c_str());
      uart_->close();
      moving_ = false;
    } else {
      moving_ = (vx != 0.0f || vy != 0.0f || wz != 0.0f);
    }
  }

  void topicCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    float vx = static_cast<float>(msg->linear.x);
    float vy = static_cast<float>(msg->linear.y);
    float wz = static_cast<float>(msg->angular.z);
    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) {
      return;
    }
    // Rotate velocity from LiDAR frame to chassis frame (180 deg when cable port faces chassis front)
    float cx = cos_off_ * vx - sin_off_ * vy;
    float cy = sin_off_ * vx + cos_off_ * vy;

    last_cmd_time_ = this->now();
    has_cmd_ = true;
    sendVelocity(cx, cy, wz);
  }

  void watchdogCallback()
  {
    if (moving_ && has_cmd_) {
      double dt = (this->now() - last_cmd_time_).seconds();
      if (dt > timeout_s_) {
        RCLCPP_INFO(this->get_logger(), "cmd_vel timeout (%.2fs), stopping chassis", dt);
        sendStop();
      }
    }
  }

  std::string port_;
  int baudrate_{115200};
  std::string topic_;
  std::string protocol_;
  float max_xy_mps_{0.35f};
  float max_wz_rad_s_{0.20f};
  double timeout_s_{0.40};
  double yaw_offset_deg_{180.0};
  float cos_off_{-1.0f};
  float sin_off_{0.0f};
  bool moving_{false};
  bool has_cmd_{false};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  std::unique_ptr<UartTransporter> uart_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelSubscriber>());
  rclcpp::shutdown();
  return 0;
}
