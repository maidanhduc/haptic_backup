#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <msg_interfaces/msg/custom_msg.hpp>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
// test node hehe
class SerialRawNode : public rclcpp::Node
{
public:
  SerialRawNode() : Node("serial_raw_node")
  {  // Constructor
    // ===== Parameters =====/
    this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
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

    pub_ = this->create_publisher<std_msgs::msg::Int32>(
        "/serial/raw", qos);
    custom_msg_pub_ = this->create_publisher<msg_interfaces::msg::CustomMsg>(
        "test_custom_msg",qos);
    
    sub_ = this->create_subscription<std_msgs::msg::Int32>(
      "/serial/tx",
      10,
      std::bind(&SerialRawNode::write_serial, this,std::placeholders::_1));
    // ===== Timer =====
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1),
        std::bind(&SerialRawNode::read_serial, this));
    tx_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(1000),  // mỗi 1 giây
    std::bind(&SerialRawNode::auto_send, this));
    pub_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(1000),
    std::bind(&SerialRawNode::testpub,this)
    );

    RCLCPP_INFO(this->get_logger(), "Serial raw node started");

  }

  ~SerialRawNode()  // destructor giai phong tai nguyen
  {
    if (fd_ > 0)
      close(fd_);
  }

private:
  int fd_;
  int baudrate_;
  std::string port_;
  std::string buffer_;

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_;
  rclcpp::Publisher<msg_interfaces::msg::CustomMsg>::SharedPtr custom_msg_pub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr tx_timer_;
  rclcpp::TimerBase::SharedPtr pub_timer_;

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
      try {
        std::stringstream ss(buffer_);
        std::string item;

        msg_interfaces::msg::CustomMsg msg;

        // temp
        std::getline(ss, item, ',');
        msg.temp = std::stof(item);

        // humid
        std::getline(ss, item, ',');
        msg.humid = std::stod(item);

        // ready
        std::getline(ss, item, ',');
        msg.ready = std::stoi(item);

        // debug_msg
        std::getline(ss, item, ',');
        msg.debug_msg = item;

        // publish
        custom_msg_pub_->publish(msg);

      } catch (...) {
        RCLCPP_WARN(this->get_logger(),
                    "Parse error: '%s'", buffer_.c_str());
      }

      buffer_.clear();
    } else {
      buffer_ += c;
    }
  }
}
void write_serial(const std_msgs::msg::Int32::SharedPtr msg)
{
  if (fd_ < 0) return;

  std::string data = std::to_string(msg->data) + "\n";

  int n = write(fd_, data.c_str(), data.size());

  if (n < 0) {
    RCLCPP_ERROR(this->get_logger(), "Write failed");
  }
}
void auto_send()
{
  if (fd_ < 0) return;

  float value = 0.2;  // giá trị muốn gửi
  std::ostringstream oss;
  oss << "T" << std::fixed << std::setprecision(2) << value << "\n";
  std::string data = oss.str();
  write(fd_, data.c_str(), data.size());

  RCLCPP_INFO(this->get_logger(), "Auto sent: %s", data.c_str());
}
void testpub(){
  // msg_interfaces::msg::CustomMsg msg;
  // msg.temp = 36.5;
  // msg.humid = 12.0;
  // msg.debug_msg = "test custom msg oke";
  // custom_msg_pub_->publish(msg);
}
};
int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SerialRawNode>());
  rclcpp::shutdown();
  return 0;
}
