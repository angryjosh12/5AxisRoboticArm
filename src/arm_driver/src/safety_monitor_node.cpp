#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <array>
#include <string>

class SafetyMonitorNode : public rclcpp::Node {
public:
  SafetyMonitorNode() : Node("safety_monitor_node") {
    // Parameters
    this->declare_parameter<double>("temp_limit", 65.0);
    this->declare_parameter<double>("min_voltage", 10.5);
    this->declare_parameter<int>("consecutive_warnings", 5);

    temp_limit_ = this->get_parameter("temp_limit").as_double();
    min_voltage_ = this->get_parameter("min_voltage").as_double();
    max_warning_count_ = this->get_parameter("consecutive_warnings").as_int();

    temp_warning_counters_.fill(0);

    // Publisher & Subscriber
    safety_pub_ = this->create_publisher<std_msgs::msg::Bool>("/safety_override", 10);

    telem_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/esp32_telemetry", 10,
      std::bind(&SafetyMonitorNode::telemetryCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Safety monitor active | Temp Limit: %.1f°C | Min Volt: %.1fV | Debounce: %d samples", 
                temp_limit_, min_voltage_, max_warning_count_);
  }

private:
  double temp_limit_;
  double min_voltage_;
  int max_warning_count_;
  int volt_warning_counter_ = 0;
  std::array<int, 6> temp_warning_counters_;
  bool override_triggered_ = false;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr safety_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr telem_sub_;

  // Process incoming telemetry data
  void telemetryCallback(const std_msgs::msg::String::SharedPtr msg) {
    int id = 0, pos = 0, temp = 0;
    float volt = 0.0f;

    // Parse telemetry string format
    if (sscanf(msg->data.c_str(), "TEL | ID:%d | Pos:%d | Temp:%d C | Volt:%f V", 
               &id, &pos, &temp, &volt) >= 4) {
      if (id >= 1 && id <= 6) {
        int idx = id - 1;

        // Check temperature limit
        if (temp >= temp_limit_) {
          temp_warning_counters_[idx]++;

          if (temp_warning_counters_[idx] >= max_warning_count_ && !override_triggered_) {
            triggerEmergencyStop("High temperature detected on Servo ID " + std::to_string(id));
          }
        } else {
          temp_warning_counters_[idx] = 0;
        }

        // Check low voltage limit (only when reading a valid voltage)
        if (volt > 0.0f && volt < min_voltage_) {
          volt_warning_counter_++;

          if (volt_warning_counter_ >= max_warning_count_ && !override_triggered_) {
            triggerEmergencyStop("Low voltage detected: " + std::to_string(volt) + "V");
          }
        } else if (volt >= min_voltage_) {
          volt_warning_counter_ = 0;
        }
      }
    }
  }

  void triggerEmergencyStop(const std::string& reason) {
    override_triggered_ = true;
    RCLCPP_WARN(this->get_logger(), "Safety triggered: %s. Triggering stop.", reason.c_str());

    auto stop_msg = std_msgs::msg::Bool();
    stop_msg.data = true;
    safety_pub_->publish(stop_msg);
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyMonitorNode>());
  rclcpp::shutdown();
  return 0;
}