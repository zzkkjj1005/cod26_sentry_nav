#include "uart_transporter.hpp"
#include "uart_transporter.cpp"

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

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

    uart_ = std::make_unique<UartTransporter>(port_, baudrate_);
    tryOpen();

    subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      topic_, 10,
      std::bind(&CmdVelSubscriber::topicCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "cod_serial started: topic=%s port=%s baud=%d protocol=%s",
      topic_.c_str(), port_.c_str(), baudrate_, protocol_.c_str());
  }

  ~CmdVelSubscriber() override
  {
    if (uart_ && uart_->isOpen()) {
      sendVelocity(0.0f, 0.0f, 0.0f);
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
      RCLCPP_INFO(this->get_logger(), "Opened chassis UART %s", port_.c_str());
      return true;
    }
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Waiting for chassis UART %s: %s",
      port_.c_str(), uart_->errorMessage().c_str());
    return false;
  }

  void sendVelocity(float vx, float vy, float wz)
  {
    if (!tryOpen()) {
      return;
    }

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
      // Matches chassis C-board mode 5 ASCII command: vel=vx,vy,wz#
      char buf[64];
      int len = std::snprintf(buf, sizeof(buf), "vel=%.3f,%.3f,%.3f#", vx, vy, wz);
      if (len > 0 && len < static_cast<int>(sizeof(buf))) {
        written = uart_->writeBuffer(reinterpret_cast<uint8_t *>(buf), len);
      }
    }

    if (written <= 0) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "UART write failed on %s, will reconnect", port_.c_str());
      uart_->close();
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
    sendVelocity(vx, vy, wz);
  }

  std::string port_;
  int baudrate_{115200};
  std::string topic_;
  std::string protocol_;
  std::unique_ptr<UartTransporter> uart_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelSubscriber>());
  rclcpp::shutdown();
  return 0;
}
