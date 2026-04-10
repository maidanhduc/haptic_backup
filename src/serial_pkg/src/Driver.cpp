/**
 * node for Driver bldc motor
 * task 1: read feedback from driver and publish to ...
 * task 2: process the commands from the algorithm file after after algorithm excution 
 */
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float32.hpp>
#include <msg_interfaces/msg/driver_msg.hpp>
#include <msg_interfaces/msg/loadcell_msg.hpp>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <string.h>
#include <sstream>
#include <vector>

class SerialDriverNode : public rclcpp::Node
{
public:
  SerialDriverNode() : Node("serial_driver_node")
  {  // Constructor
    // ===== Parameters =====
    this->declare_parameter<std::string>("port", "/dev/ttyUSB0");   // usb : esp32
    this->declare_parameter<int>("baudrate", 115200);
    this->declare_parameter<float>("auto_send_value", 0.0f);

    port_ = this->get_parameter("port").as_string();
    baudrate_ = this->get_parameter("baudrate").as_int();
    auto_send_value_ = this->get_parameter("auto_send_value").as_double();

    // ===== Open serial =====
    fd_ = open_serial(port_.c_str(), baudrate_);
    if (fd_ < 0) {
      RCLCPP_FATAL(this->get_logger(), "Cannot open serial port");
      rclcpp::shutdown();
      return;
    }

    // ===== QoS: sensor data =====
    rclcpp::QoS qos(10);  // Quality of Service
    qos.best_effort();  
    driver_pub_ = this->create_publisher<msg_interfaces::msg::DriverMsg>(
       "/serial/driver", qos);
    sub_ = this->create_subscription<msg_interfaces::msg::DriverMsg>(
                "/serial/driver",10,std::bind(&SerialDriverNode::process_command,this,std::placeholders::_1)
          );
    // ===== Timer =====
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&SerialDriverNode::read_serial, this));
    tx_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1),
        std::bind(&SerialDriverNode::auto_send, this));    
    RCLCPP_INFO(this->get_logger(), "Serial raw node started");

  }

  ~SerialDriverNode()  // destructor giai phong tai nguyen
  {
    if (fd_ > 0)
      close(fd_);
  }

private:
  int fd_;
  int baudrate_;
  std::string port_;
  std::string buffer_;
  float auto_send_value_;

  rclcpp::Subscription<msg_interfaces::msg::DriverMsg>::SharedPtr sub_;
  rclcpp::Publisher<msg_interfaces::msg::DriverMsg>::SharedPtr driver_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr tx_timer_;
    rclcpp::TimerBase::SharedPtr drive_timer_;
  // ===== Open serial port =====
  int open_serial(const char *device, int baud)
  {
    int fd = open(device, O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0) return -1;

    struct termios tty{};
    tcgetattr(fd, &tty);

    speed_t speed = B115200;
    if (baud == 9600) speed = B9600;

    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);

    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_iflag = 0;

    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 1;

    tcsetattr(fd, TCSANOW, &tty);
    return fd;
  }

  // ===== Read serial =====
void read_serial()
{
  char c;

  if (read(fd_, &c, 1) > 0) {

    if (c == '\r') return;

    if (c == '\n') {

      // ===== Debug raw =====
      //RCLCPP_INFO(this->get_logger(), "Raw: '%s'", buffer_.c_str());

      try {
        std::stringstream ss(buffer_);
        std::string item;
        std::vector<double> values;

        // ===== Tách dữ liệu =====
        while (std::getline(ss, item, ',')) {
          if (!item.empty()) {
            values.push_back(std::stod(item));
          }
        }

        msg_interfaces::msg::DriverMsg msg;

        // ===== Trường hợp 6 giá trị =====
        if (values.size() == 6) {

          msg.mr_angle_feedback   = static_cast<float>(values[0]);
          msg.mr_current_feedback = values[1];
          msg.mr_speed_feedback   = static_cast<float>(values[2]);

          msg.ml_angle_feedback   = static_cast<float>(values[3]);
          msg.ml_current_feedback = values[4];
          msg.ml_speed_feedback   = static_cast<float>(values[5]);

          driver_pub_->publish(msg);
        }

        // ===== Trường hợp 3 giá trị =====
        else if (values.size() == 3) {

          msg.mr_angle_feedback   = static_cast<float>(values[0]);
          msg.mr_current_feedback = values[1];
          msg.mr_speed_feedback   = static_cast<float>(values[2]);

          // Motor trái = 0
          msg.ml_angle_feedback   = 0.0f;
          msg.ml_current_feedback = 0.0;
          msg.ml_speed_feedback   = 0.0f;

          driver_pub_->publish(msg);
        }

        else {
          RCLCPP_WARN(this->get_logger(),
                      "Invalid number of values (%ld): '%s'",
                      values.size(), buffer_.c_str());
        }

      } catch (...) {
        RCLCPP_WARN(this->get_logger(),
                    "Parse error: '%s'", buffer_.c_str());
      }

      buffer_.clear();
    }
    else {
      buffer_ += c;

      // ===== chống buffer overflow =====
      if (buffer_.size() > 100) {
        RCLCPP_WARN(this->get_logger(), "Buffer overflow → clear");
        buffer_.clear();
      }
    }
  }
}
void auto_send()
{
  if (fd_ < 0) return;

  float value = this->get_parameter("auto_send_value").as_double();  // giá trị muốn gửi

  std::ostringstream oss;
  oss << "T" << std::fixed << std::setprecision(2) << value << "\n";
  std::string data = oss.str();
  write(fd_, data.c_str(), data.size());

  RCLCPP_INFO(this->get_logger(), "Auto sent: %s", data.c_str());
  RCLCPP_INFO(this->get_logger(), "auto_send_value = %.2f", auto_send_value_);
}
void process_command(const msg_interfaces::msg::DriverMsg::SharedPtr msg){
  if (fd_ < 0) return;

  float value = msg->mr_current;

  std::ostringstream oss;
  oss << "T" << std::fixed << std::setprecision(2) << value << "\n";
  std::string data = oss.str();
  write(fd_, data.c_str(), data.size());

}
};
int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SerialDriverNode>());
  rclcpp::shutdown();
  return 0;
}