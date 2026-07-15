/**
 * lidar_node.cpp  —  RPLiDAR A1
 *
 * 퍼블리시:  /scan  (sensor_msgs/LaserScan)
 *
 * 파라미터:
 *   port      string  /dev/ttyUSB0
 *   baudrate  int     115200
 *   frame_id  string  laser
 *
 * SDK: https://github.com/Slamtec/rplidar_sdk
 *   cmake .. -DRPLIDAR_SDK_PATH=~/rplidar_sdk
 */

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "rplidar.h"

using namespace rp::standalone::rplidar;

static constexpr int   NUM_BINS  = 360;
static constexpr float R_MIN     = 0.08f;
static constexpr float R_MAX     = 4.00f;

class LidarNode : public rclcpp::Node
{
public:
    LidarNode() : Node("lidar_node"), driver_(nullptr), connected_(false)
    {
        declare_parameter("port",     "/dev/ttyUSB0");
        declare_parameter("baudrate", 115200);
        declare_parameter("frame_id", "laser");

        const auto port     = get_parameter("port").as_string();
        const auto baudrate = static_cast<uint32_t>(get_parameter("baudrate").as_int());
        frame_id_           = get_parameter("frame_id").as_string();

        pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/scan", 10);

        connect(port, baudrate);

        timer_ = create_wall_timer(
            std::chrono::milliseconds(50),           // 20 Hz
            std::bind(&LidarNode::tick, this));
    }

    ~LidarNode()
    {
        if (driver_) {
            driver_->stop();
            driver_->stopMotor();
            RPlidarDriver::DisposeDriver(driver_);
        }
    }

private:
    void connect(const std::string & port, uint32_t baud)
    {
        driver_ = RPlidarDriver::CreateDriver(DRIVER_TYPE_SERIALPORT);
        if (!driver_) { RCLCPP_FATAL(get_logger(), "드라이버 생성 실패"); return; }

        if (IS_FAIL(driver_->connect(port.c_str(), baud))) {
            RCLCPP_ERROR(get_logger(), "RPLiDAR 연결 실패: %s", port.c_str());
            RPlidarDriver::DisposeDriver(driver_);
            driver_ = nullptr;
            return;
        }

        rplidar_response_device_health_t health{};
        if (IS_FAIL(driver_->getHealth(health)) ||
            health.status == RPLIDAR_STATUS_ERROR) {
            RCLCPP_ERROR(get_logger(), "RPLiDAR 상태 불량");
            return;
        }

        driver_->startMotor();
        driver_->startScan(false, true);
        connected_ = true;
        RCLCPP_INFO(get_logger(), "RPLiDAR 연결 완료: %s", port.c_str());
    }

    void tick()
    {
        if (!connected_ || !driver_) return;

        rplidar_response_measurement_node_hq_t nodes[8192];
        size_t count = sizeof(nodes) / sizeof(nodes[0]);
        if (IS_FAIL(driver_->grabScanDataHq(nodes, count))) return;
        driver_->ascendScanData(nodes, count);

        sensor_msgs::msg::LaserScan msg;
        msg.header.stamp    = now();
        msg.header.frame_id = frame_id_;
        msg.angle_min       = -M_PIf;
        msg.angle_max       =  M_PIf;
        msg.angle_increment = 2.0f * M_PIf / NUM_BINS;
        msg.time_increment  = 0.0f;
        msg.scan_time       = 0.1f;
        msg.range_min       = R_MIN;
        msg.range_max       = R_MAX;
        msg.ranges.assign(NUM_BINS, std::numeric_limits<float>::infinity());

        for (size_t i = 0; i < count; ++i) {
            float ang_deg = static_cast<float>(nodes[i].angle_z_q14) * 90.0f
                            / static_cast<float>(1 << 14);
            float dist_m  = static_cast<float>(nodes[i].dist_mm_q2) / 4000.0f;

            if (dist_m < R_MIN || dist_m > R_MAX) continue;

            float rad = ang_deg * M_PIf / 180.0f;
            while (rad >  M_PIf) rad -= 2.0f * M_PIf;
            while (rad < -M_PIf) rad += 2.0f * M_PIf;

            int idx = static_cast<int>((rad - msg.angle_min) / msg.angle_increment);
            idx = std::clamp(idx, 0, NUM_BINS - 1);

            if (dist_m < msg.ranges[idx]) msg.ranges[idx] = dist_m;
        }

        pub_->publish(msg);
    }

    RPlidarDriver *                                           driver_;
    bool                                                      connected_;
    std::string                                               frame_id_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr                              timer_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LidarNode>());
    rclcpp::shutdown();
    return 0;
}
