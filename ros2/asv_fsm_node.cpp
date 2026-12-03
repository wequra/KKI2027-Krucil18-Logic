#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_srvs/srv/trigger.hpp>

#ifdef HAVE_MAVROS_MSGS
#include <mavros_msgs/msg/override_rc_in.hpp>
#include <mavros_msgs/msg/state.hpp>
#endif

#include "asv_fsm/asv_fsm_coordinator.hpp"

using namespace std::chrono_literals;

namespace asv_fsm
{

/// ROS 2 Jazzy node wrapping AsvFsmCoordinator for ASV 2027 (Jetson Orin Nano + Pixhawk 6C).
class AsvFsmNode : public rclcpp::Node
{
public:
  AsvFsmNode()
  : rclcpp::Node("asv_fsm_node")
  {
    FsmConfig cfg;
    cfg.total_buoy_pairs = static_cast<uint32_t>(declare_parameter<int>("total_buoy_pairs", 10));
    cfg.max_run_seconds = declare_parameter<double>("max_run_seconds", 1200.0);
    cfg.min_battery_voltage_v = declare_parameter<double>("min_battery_voltage_v", 13.6);
    cfg.max_drybox_temp_c = declare_parameter<double>("max_drybox_temp_c", 65.0);
    cfg.pass_depth_threshold_m = declare_parameter<double>("pass_depth_threshold_m", 2.2);
    cfg.dock_contact_depth_m = declare_parameter<double>("dock_contact_depth_m", 0.85);
    cfg.pause_on_penalty_reset = declare_parameter<bool>("pause_on_penalty_reset", true);

    const std::string layout = declare_parameter<std::string>("course_layout", "A");
    cfg.course_layout = (layout == "B") ? CourseLayout::LAYOUT_B : CourseLayout::LAYOUT_A;

    coordinator_ = std::make_unique<AsvFsmCoordinator>(cfg);

    // Publishers
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/asv/cmd_vel", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("/asv/fsm_state", 10);
    gate_count_pub_ = create_publisher<std_msgs::msg::UInt8>("/asv/buoy_gate_count", 10);
    led_pub_ = create_publisher<std_msgs::msg::UInt8>("/asv/led_status", 10);
#ifdef HAVE_MAVROS_MSGS
    rc_override_pub_ = create_publisher<mavros_msgs::msg::OverrideRCIn>("/mavros/rc/override", 10);
    mavros_state_sub_ = create_subscription<mavros_msgs::msg::State>(
      "/mavros/state", 10,
      [this](const mavros_msgs::msg::State::SharedPtr msg) {
        hw_.fcu_connected = msg->connected;
        hw_.fcu_armed = msg->armed;
        // ArduPilot HOLD / E-stop mode check can also be mapped here.
      });
#endif

    // Sensor subscriptions (ASV 2027 wiring)
    heading_sub_ = create_subscription<std_msgs::msg::Float64>(
      "/mavros/global_position/compass_hdg", rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        const double t = now().seconds();
        hw_.compass_ok = std::isfinite(msg->data);
        coordinator_->onHeading(msg->data, t);
      });

    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      "/mavros/battery", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
        if (std::isfinite(msg->voltage) && msg->voltage > 0.0f) {
          hw_.battery_voltage_v = static_cast<double>(msg->voltage);
        }
      });

    drybox_temp_sub_ = create_subscription<std_msgs::msg::Float64>(
      "/asv/drybox_temp_c", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        if (std::isfinite(msg->data)) {
          hw_.drybox_temp_c = msg->data;
        }
      });

    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/asv/estop_active", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        hw_.estop_active = msg->data;
      });

    oakd_ok_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/asv/oakd_alive", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        hw_.oakd_camera_ok = msg->data;
      });

    // Operator Trigger Services
    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "/asv/start_mission",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        const auto r = coordinator_->startMission(now().seconds());
        res->success = r.success;
        res->message = r.message;
      });

    abort_srv_ = create_service<std_srvs::srv::Trigger>(
      "/asv/abort_mission",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        const auto r = coordinator_->abortMission();
        res->success = r.success;
        res->message = r.message;
      });

    pause_srv_ = create_service<std_srvs::srv::Trigger>(
      "/asv/pause_mission",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        const auto r = coordinator_->pauseMission();
        res->success = r.success;
        res->message = r.message;
      });

    resume_srv_ = create_service<std_srvs::srv::Trigger>(
      "/asv/resume_mission",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        const auto r = coordinator_->resumeMission();
        res->success = r.success;
        res->message = r.message;
      });

    penalty_srv_ = create_service<std_srvs::srv::Trigger>(
      "/asv/record_penalty",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        const auto r = coordinator_->recordPenalty(PenaltyReason::BUOY_TOUCH, now().seconds());
        res->success = r.success;
        res->message = r.message;
      });

    last_tick_sec_ = now().seconds();
    timer_ = create_wall_timer(50ms, [this]() { onTick(); });
    RCLCPP_INFO(get_logger(), "asv_fsm_node ready (ASV 2027 C++ FSM @ 20 Hz).");
  }

private:
  void onTick()
  {
    const double t = now().seconds();
    const double dt = t - last_tick_sec_;
    last_tick_sec_ = t;

    const CoordinatorOutput out = coordinator_->step(dt, t, hw_);

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = out.cmd_vel.linear_x;
    cmd.angular.z = out.cmd_vel.angular_z;
    cmd_vel_pub_->publish(cmd);

#ifdef HAVE_MAVROS_MSGS
    mavros_msgs::msg::OverrideRCIn rc;
    rc.channels.fill(mavros_msgs::msg::OverrideRCIn::CHAN_NOCHANGE);
    // Wiring ASV 2027: I/O PWM 1 -> ESC kiri (T200), I/O PWM 2 -> ESC kanan (T200)
    rc.channels[0] = out.thrust.left_pwm;
    rc.channels[1] = out.thrust.right_pwm;
    rc_override_pub_->publish(rc);
#endif

    std_msgs::msg::UInt8 gate_msg;
    gate_msg.data = static_cast<uint8_t>(out.gate_count);
    gate_count_pub_->publish(gate_msg);

    std_msgs::msg::UInt8 led_msg;
    led_msg.data = static_cast<uint8_t>(out.led_status);
    led_pub_->publish(led_msg);

    std_msgs::msg::String st;
    st.data = std::string("mission=") + toString(out.mission_state) +
      " buoy=" + toString(out.buoy_state) +
      " run_id=" + std::to_string(out.run_id) +
      " gates=" + std::to_string(out.gate_count) +
      " penalty=" + std::to_string(out.penalty_count) +
      " fault=" + toString(out.last_fault);
    state_pub_->publish(st);
  }

  std::unique_ptr<AsvFsmCoordinator> coordinator_;
  HardwareStatus hw_{};
  double last_tick_sec_{0.0};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr gate_count_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr led_pub_;
#ifdef HAVE_MAVROS_MSGS
  rclcpp::Publisher<mavros_msgs::msg::OverrideRCIn>::SharedPtr rc_override_pub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr mavros_state_sub_;
#endif
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr heading_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr drybox_temp_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr oakd_ok_sub_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr abort_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr penalty_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace asv_fsm

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<asv_fsm::AsvFsmNode>());
  rclcpp::shutdown();
  return 0;
}
