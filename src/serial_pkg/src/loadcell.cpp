/**
* node used for read sensor loadcell data and public to topic serial/loadcell
*/
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float32.hpp>
#include <msg_interfaces/msg/loadcell_msg.hpp>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <string.h>
class SerialRlcNode : public rclcpp::Node
{
public:
  SerialRlcNode() : Node("serial_Rlc_node")
  {  // Constructor
    // ===== Parameters =====
    this->declare_parameter<std::string>("port", "/dev/ttyUSB0");   // ACM : arduino
    this->declare_parameter<int>("baudrate", 115200);

    port_ = this->get_parameter("port").as_string();
    baudrate_ = this->get_parameter("baudrate").as_int();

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
    loadcell_pub_ = this->create_publisher<msg_interfaces::msg::LoadcellMsg>(
       "/serial/loadcell", qos);
    // ===== Timer =====
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1),
        std::bind(&SerialRlcNode::read_serial, this));
    RCLCPP_INFO(this->get_logger(), "Serial raw node started");

  }

  ~SerialRlcNode()  // destructor giai phong tai nguyen
  {
    if (fd_ > 0)
      close(fd_);
  }

private:
  int fd_;
  int baudrate_;
  std::string port_;
  std::string buffer_;

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_;
  rclcpp::Publisher<msg_interfaces::msg::LoadcellMsg>::SharedPtr loadcell_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr tx_timer_;

  // ===== Open serial port =====
  #include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>

int open_serial(const char *device, int baud)
{
    int fd = open(device, O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0) {
        perror("open failed");
        return -1;
    }

    struct termios tty;
    if (tcgetattr(fd, &tty) != 0) {
        perror("tcgetattr failed");
        close(fd);
        return -1;
    }

    // Set raw mode (quan trọng)
    cfmakeraw(&tty);

    // Set baudrate
    speed_t speed;
    switch (baud) {
        case 9600:   speed = B9600; break;
        case 115200: speed = B115200; break;
        default:     speed = B115200;
    }

    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    // 8N1 config
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);

    // Read config
    tty.c_cc[VMIN]  = 1;  // Đợi ít nhất 1 byte
    tty.c_cc[VTIME] = 1;  // timeout 0.1s

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("tcsetattr failed");
        close(fd);
        return -1;
    }

    return fd;
}
  // ===== Read serial =====
  void read_serial()
{
  char c;

  if (read(fd_, &c, 1) > 0) {

    // Bỏ qua ký tự carriage return
    if (c == '\r') return;

    // Khi gặp newline → xử lý 1 frame dữ liệu
    if (c == '\n') {

      // Debug raw data (rất nên dùng)
      //RCLCPP_INFO(this->get_logger(), "Raw: '%s'", buffer_.c_str());

      try {
        size_t comma_pos = buffer_.find(',');

        // ===== Kiểm tra format hợp lệ =====
        if (comma_pos != std::string::npos &&
            comma_pos > 0 &&
            comma_pos < buffer_.size() - 1) {

          std::string left_str  = buffer_.substr(0, comma_pos);
          std::string right_str = buffer_.substr(comma_pos + 1);

          msg_interfaces::msg::LoadcellMsg msg;

          msg.value_l_lc = std::stof(left_str);
          msg.value_r_lc = std::stof(right_str);

          // ===== Publish =====
          loadcell_pub_->publish(msg);

        } else {
          // Bỏ qua dữ liệu rác
          RCLCPP_WARN(this->get_logger(),
                      "Skip invalid: '%s'", buffer_.c_str());
        }

      } catch (...) {
        // Lỗi convert float
        RCLCPP_WARN(this->get_logger(),
                    "Parse error: '%s'", buffer_.c_str());
      }

      // Clear buffer sau khi xử lý
      buffer_.clear();

    } else {
      // ===== Ghép dữ liệu =====
      buffer_ += c;

      // ===== Chống buffer overflow =====
      if (buffer_.size() > 100) {
        RCLCPP_WARN(this->get_logger(), "Buffer overflow, clearing...");
        buffer_.clear();
      }
    }
  }
}
};
int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SerialRlcNode>());
  rclcpp::shutdown();
  return 0;
}
