#pragma once

#include <algorithm>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>

/**
 * MotorNodeBase
 *
 * 상위 제어기 → 모터 노드 → arduino_bridge_node
 *
 * 역할:
 *   1. /motor/<name>/target (Int32, PWM) 구독
 *   2. PWM 클램핑 [-255, 255] + 데드존 적용
 *   3. /motor/<name>/cmd (Int32) 퍼블리시 → bridge 가 구독
 *
 * 데드존: |pwm| < dead_zone 이면 0 출력
 */
class MotorNodeBase : public rclcpp::Node
{
public:
    MotorNodeBase(
        const std::string & node_name,
        const std::string & motor_name,
        int                 dead_zone = 15)
    : Node(node_name),
      dead_zone_(dead_zone)
    {
        const std::string sub_topic = "/motor/" + motor_name + "/target";
        const std::string pub_topic = "/motor/" + motor_name + "/cmd";

        pub_ = create_publisher<std_msgs::msg::Int32>(pub_topic, 10);

        sub_ = create_subscription<std_msgs::msg::Int32>(
            sub_topic, 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) {
                onTarget(msg);
            });

        RCLCPP_INFO(get_logger(),
            "모터 노드 시작: %s → %s (dead_zone=%d)",
            sub_topic.c_str(), pub_topic.c_str(), dead_zone_);
    }

private:
    void onTarget(const std_msgs::msg::Int32::SharedPtr msg)
    {
        int pwm = std::clamp(msg->data, -255, 255);
        if (std::abs(pwm) < dead_zone_) pwm = 0;

        std_msgs::msg::Int32 out;
        out.data = pwm;
        pub_->publish(out);
    }

    int dead_zone_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr    pub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_;
};
