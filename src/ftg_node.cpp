// ftg_node.cpp — ROS2 node wrapping the Follow-the-Gap reactive planner
//
// Subscribed topics:
//   <topic_scan>   (sensor_msgs/LaserScan)                LiDAR scan from sim
//
// Published topics:
//   <topic_drive>  (ackermann_msgs/AckermannDriveStamped) drive command to sim
//
// All algorithm parameters are declared as ROS parameters and can be changed
// at runtime via `ros2 param set` or rqt_reconfigure (gui:=true in launch).

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

#include "FTG.hpp"

static constexpr double kDeg2Rad = M_PI / 180.0;

class FTGNode : public rclcpp::Node {
public:
    FTGNode() : Node("ftg_node") {
        declare_param("max_range",          10.0);
        declare_param("min_range",          0.05);
        declare_param("fov_front_deg",      150.0);
        declare_param("bubble_radius",      0.50);
        declare_param("gap_threshold",      10);
        declare_param("speed_max",          2.0);
        declare_param("speed_min",          0.5);
        declare_param("steering_slow_deg",  10.0);
        declare_param("steering_limit_deg", 25.0);
        declare_param("steering_gain",      0.9);
        declare_parameter<bool>("use_gap_center", true);
        declare_parameter("topic_scan",  std::string("ego_racecar/scan"));
        declare_parameter("topic_drive", std::string("ego_racecar/drive"));

        sync_ftg_params();

        const std::string topic_scan  = get_parameter("topic_scan").as_string();
        const std::string topic_drive = get_parameter("topic_drive").as_string();

        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            topic_scan, rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
                on_scan(msg);
            });

        drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            topic_drive, 10);

        param_cb_ = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter>& ps)
            -> rcl_interfaces::msg::SetParametersResult {
                for (const auto& p : ps) apply_param(p);
                ftg_.set_params(fp_);
                rcl_interfaces::msg::SetParametersResult res;
                res.successful = true;
                return res;
            });

        RCLCPP_INFO(get_logger(),
            "FTG node ready  scan='%s'  drive='%s'",
            topic_scan.c_str(), topic_drive.c_str());
    }

private:
    // ── Helpers ───────────────────────────────────────────────────────────────
    void declare_param(const std::string& name, double default_val) {
        declare_parameter<double>(name, default_val);
    }
    void declare_param(const std::string& name, int default_val) {
        declare_parameter<int>(name, default_val);
    }

    void sync_ftg_params() {
        fp_.max_range      = static_cast<float>(get_parameter("max_range").as_double());
        fp_.min_range      = static_cast<float>(get_parameter("min_range").as_double());
        fp_.fov_front_rad  = static_cast<float>(get_parameter("fov_front_deg").as_double() * kDeg2Rad);
        fp_.bubble_radius  = static_cast<float>(get_parameter("bubble_radius").as_double());
        fp_.gap_threshold  = static_cast<int>(get_parameter("gap_threshold").as_int());
        fp_.speed_max      = static_cast<float>(get_parameter("speed_max").as_double());
        fp_.speed_min      = static_cast<float>(get_parameter("speed_min").as_double());
        fp_.steering_slow  = static_cast<float>(get_parameter("steering_slow_deg").as_double() * kDeg2Rad);
        fp_.steering_limit = static_cast<float>(get_parameter("steering_limit_deg").as_double() * kDeg2Rad);
        fp_.steering_gain  = static_cast<float>(get_parameter("steering_gain").as_double());
        fp_.use_gap_center = get_parameter("use_gap_center").as_bool();
        ftg_.set_params(fp_);
    }

    void apply_param(const rclcpp::Parameter& p) {
        const auto& n = p.get_name();
        if      (n == "max_range")          fp_.max_range      = static_cast<float>(p.as_double());
        else if (n == "min_range")          fp_.min_range      = static_cast<float>(p.as_double());
        else if (n == "fov_front_deg")      fp_.fov_front_rad  = static_cast<float>(p.as_double() * kDeg2Rad);
        else if (n == "bubble_radius")      fp_.bubble_radius  = static_cast<float>(p.as_double());
        else if (n == "gap_threshold")      fp_.gap_threshold  = static_cast<int>(p.as_int());
        else if (n == "speed_max")          fp_.speed_max      = static_cast<float>(p.as_double());
        else if (n == "speed_min")          fp_.speed_min      = static_cast<float>(p.as_double());
        else if (n == "steering_slow_deg")  fp_.steering_slow  = static_cast<float>(p.as_double() * kDeg2Rad);
        else if (n == "steering_limit_deg") fp_.steering_limit = static_cast<float>(p.as_double() * kDeg2Rad);
        else if (n == "steering_gain")      fp_.steering_gain  = static_cast<float>(p.as_double());
        else if (n == "use_gap_center")     fp_.use_gap_center = p.as_bool();
    }

    // ── Scan callback ─────────────────────────────────────────────────────────
    void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        FollowTheGap::Result res;
        try {
            res = ftg_.compute(msg->ranges, msg->angle_min, msg->angle_increment);
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "FTG compute error: %s", e.what());
            return;
        }

        auto out = ackermann_msgs::msg::AckermannDriveStamped{};
        out.header.stamp    = msg->header.stamp;
        out.header.frame_id = "base_link";
        out.drive.steering_angle = res.steering_angle;
        out.drive.speed          = res.speed;
        drive_pub_->publish(out);
    }

    // ── State ─────────────────────────────────────────────────────────────────
    FollowTheGap         ftg_;
    FollowTheGap::Params fp_;

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr        scan_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr   param_cb_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FTGNode>());
    rclcpp::shutdown();
    return 0;
}
