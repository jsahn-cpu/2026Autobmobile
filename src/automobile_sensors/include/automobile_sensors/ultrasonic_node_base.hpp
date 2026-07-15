#pragma once

#include <limits>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

/**
 * UltrasonicNodeBase
 *
 * arduino_bridge_node 가 퍼블리시하는 /arduino/us_raw (Float32MultiArray, 6개)를
 * 구독해 자신의 인덱스 값만 추출, sensor_msgs/Range 로 재발행.
 *
 *   index:  0=front_left  1=front_center  2=front_right
 *           3=rear_left   4=rear_center   5=rear_right
 *
 * 단위 변환: Arduino 송신(cm) → ROS2 Range(m)
 * 측정 실패(-1): range = +inf
 */
class UltrasonicNodeBase : public rclcpp::Node
{
public:
    UltrasonicNodeBase(
        const std::string & node_name,
        int                 sensor_index,
        const std::string & publish_topic,
        const std::string & frame_id)
    : Node(node_name),
      index_(sensor_index),
      frame_id_(frame_id)
    {
        pub_ = create_publisher<sensor_msgs::msg::Range>(publish_topic, 10);

        sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
            "/arduino/us_raw", 10,
            [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
                onRaw(msg);
            });

        RCLCPP_INFO(get_logger(),
            "초음파 노드 시작: index=%d topic=%s",
            index_, publish_topic.c_str());
    }

private:
    void onRaw(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        if (index_ >= static_cast<int>(msg->data.size())) return;

        const float dist_cm = msg->data[index_];

        sensor_msgs::msg::Range out;
        out.header.stamp    = now();
        out.header.frame_id = frame_id_;
        out.radiation_type  = sensor_msgs::msg::Range::ULTRASOUND;
        out.field_of_view   = 0.2618f;   // ≈15 deg
        out.min_range       = 0.02f;     // 2 cm
        out.max_range       = 4.00f;     // 400 cm
        out.range           = (dist_cm < 0.0f)
                              ? std::numeric_limits<float>::infinity()
                              : dist_cm / 100.0f;   // cm → m
        pub_->publish(out);
    }

    int         index_;
    std::string frame_id_;
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr           pub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_;
};
