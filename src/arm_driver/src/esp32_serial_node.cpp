#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <string>
#include <vector>

class ESP32SerialNode : public rclcpp::Node {
public:
  ESP32SerialNode() : Node("esp32_serial_node") {
    // Parameters
    this->declare_parameter<std::string>("port", "/dev/ttyACM1");
    this->declare_parameter<int>("baudrate", 115200);

    std::string port = this->get_parameter("port").as_string();

    // Open Serial Port
    serial_fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (serial_fd_ == -1) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", port.c_str());
      return;
    }

    fcntl(serial_fd_, F_SETFL, 0);

    // Configure serial terminal settings
    struct termios options;
    tcgetattr(serial_fd_, &options);
    cfsetispeed(&options, B115200);
    cfsetospeed(&options, B115200);

    options.c_cflag |= (CLOCAL | CREAD);
    options.c_cflag &= ~PARENB;   
    options.c_cflag &= ~CSTOPB;   
    options.c_cflag &= ~CSIZE;    
    options.c_cflag |= CS8;       

    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG); 
    options.c_oflag &= ~OPOST;                          
    options.c_iflag &= ~(IXON | IXOFF | IXANY);         

    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;

    tcsetattr(serial_fd_, TCSANOW, &options);

    RCLCPP_INFO(this->get_logger(), "ESP32 serial driver connected on %s @ 115200 baud", port.c_str());

    // Publishers
    joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    telemetry_pub_ = this->create_publisher<std_msgs::msg::String>("/esp32_telemetry", 10);

    // Subscriber
    cmd_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/esp32_cmd", 10, std::bind(&ESP32SerialNode::commandCallback, this, std::placeholders::_1));

    // Timer loop to read serial data at 50Hz
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(20), std::bind(&ESP32SerialNode::readSerialLoop, this));
  }

  ~ESP32SerialNode() {
    if (serial_fd_ != -1) {
      close(serial_fd_);
    }
  }

private:
  int serial_fd_ = -1;
  const double TICKS_PER_RAD = 4096.0 / (2.0 * M_PI);
  const std::array<int, 6> HOME_TICKS = {2050, 2083, 2049, 1982, 1992, 1901};
  const std::array<int, 6> JOINT_DIRECTIONS = {-1, 1, 1, 1, -1, -1};

  static constexpr int ROLL_JOINT_INDEX = 4;

  const std::vector<std::string> joint_names_ = {
    "turntableJoint", "lowerArmJoint", "upperArmJoint",
    "pitchJoint", "rollJoint", "gear1Joint"
  };

  std::array<double, 6> current_positions_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::array<bool, 6> has_reading_ = {false, false, false, false, false, false};
  std::array<int, 6> last_raw_ticks_ = {0, 0, 0, 0, 0, 0};
  std::array<int, 6> unwrap_turns_ = {0, 0, 0, 0, 0, 0};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr telemetry_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string rx_buffer_;

  // Read incoming telemetry from ESP32
  void readSerialLoop() {
    if (serial_fd_ == -1) return;

    char buf[256];
    int bytes_read = read(serial_fd_, buf, sizeof(buf) - 1);
    
    bool joints_updated = false;

    if (bytes_read > 0) {
      buf[bytes_read] = '\0';
      rx_buffer_ += buf;

      size_t pos = 0;
      while ((pos = rx_buffer_.find('\n')) != std::string::npos) {
        std::string line = rx_buffer_.substr(0, pos);
        rx_buffer_.erase(0, pos + 1);

        parseTelemetryLine(line, joints_updated);
      }

      if (rx_buffer_.size() > 4096) {
        rx_buffer_.clear();
      }
    }

    // Publish joint states once per timer tick if updated
    if (joints_updated) {
      auto msg = sensor_msgs::msg::JointState();
      msg.header.stamp = this->now();
      msg.name = joint_names_;
      msg.position = std::vector<double>(current_positions_.begin(), current_positions_.end());
      joint_pub_->publish(msg);
    }
  }

  void parseTelemetryLine(const std::string& line, bool& joints_updated) {
    if (line.rfind("TEL", 0) == 0) {
      // Forward telemetry string
      auto telem_msg = std_msgs::msg::String();
      telem_msg.data = line;
      telemetry_pub_->publish(telem_msg);

      // Parse motor positions
      int id = 0, ticks = 0;
      if (sscanf(line.c_str(), "TEL | ID:%d | Pos:%d", &id, &ticks) == 2) {
        if (id >= 1 && id <= 6) {
          int idx = id - 1;

          int effective_ticks = ticks;
          if (idx == ROLL_JOINT_INDEX) {
            effective_ticks = unwrapRollTicks(ticks);
          }

          // Convert encoder ticks to radians
          current_positions_[idx] = JOINT_DIRECTIONS[idx] * ((effective_ticks - HOME_TICKS[idx]) / TICKS_PER_RAD);
          
          joints_updated = true;
        }
      }
    }
  }

  int unwrapRollTicks(int raw_ticks) {
    if (!has_reading_[ROLL_JOINT_INDEX]) {
      has_reading_[ROLL_JOINT_INDEX] = true;
      last_raw_ticks_[ROLL_JOINT_INDEX] = raw_ticks;
      unwrap_turns_[ROLL_JOINT_INDEX] = 0;
      return raw_ticks;
    }

    int prev = last_raw_ticks_[ROLL_JOINT_INDEX];
    int delta = raw_ticks - prev;

    if (delta > 2048) {
      unwrap_turns_[ROLL_JOINT_INDEX] -= 1;
    } else if (delta < -2048) {
      unwrap_turns_[ROLL_JOINT_INDEX] += 1;
    }

    last_raw_ticks_[ROLL_JOINT_INDEX] = raw_ticks;
    return raw_ticks + unwrap_turns_[ROLL_JOINT_INDEX] * 4096;
  }

  // Send command string to ESP32 over serial
  void commandCallback(const std_msgs::msg::String::SharedPtr msg) {
    if (serial_fd_ == -1) return;

    std::string cmd = msg->data + "\n";
    write(serial_fd_, cmd.c_str(), cmd.length());
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ESP32SerialNode>());
  rclcpp::shutdown();
  return 0;
}