#include "uart_transporter.hpp"
#include "uart_transporter.cpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <cstring>

class CmdVelSubscriber : public rclcpp::Node
{
public:
  CmdVelSubscriber()
  : Node("cmd_vel_subscriber"),
    uart_("/dev/ttyACM0", 115200)
  {
    if (!uart_.open()) {
      RCLCPP_ERROR(
        get_logger(), "Failed to open UART: %s",
        uart_.errorMessage().c_str());
    } else {
      RCLCPP_INFO(get_logger(), "UART opened once: /dev/ttyACM0");
    }

    subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "aft_cmd_vel", 10,
      std::bind(
        &CmdVelSubscriber::topic_callback, this,
        std::placeholders::_1));
  }

  ~CmdVelSubscriber() override
  {
    uart_.close();
  }

private:
  void topic_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    uint8_t header = 0xA5;
    float vx = msg->linear.x;
    // ROS uses +y left; the chassis protocol uses +y right.
    float vy = -msg->linear.y;
    float vz = msg->linear.z;

    uint8_t packet[15] = {};
    packet[0] = header;
    std::memcpy(&packet[1], &vx, sizeof(float));
    std::memcpy(&packet[5], &vy, sizeof(float));
    std::memcpy(&packet[9], &vz, sizeof(float));

    uint16_t checksum = header;
    for (int i = 1; i < 13; ++i) {
      checksum += packet[i];
    }
    std::memcpy(&packet[13], &checksum, sizeof(uint16_t));

    // 正常情况下串口只打开一次；断线后下一次回调尝试重连。
    if (!uart_.isOpen() && !uart_.open()) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Failed to open UART: %s",
        uart_.errorMessage().c_str());
      return;
    }

    const int expected = static_cast<int>(sizeof(packet));
    const int written = uart_.writeBuffer(packet, expected);

    if (written != expected) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "UART write failed: wrote %d of %d bytes",
        written, expected);
      uart_.close();
    }
  }

  UartTransporter uart_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelSubscriber>());
  rclcpp::shutdown();
  return 0;
}