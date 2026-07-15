/**
 * motor_steering_node.cpp  —  조향 모터 (서보/DC)
 *
 * 목표 조향각을 milliradian 단위로 제한해 Arduino 폐루프 제어기로 전달.
 *
 * 구독:  /motor/steer/target  (std_msgs/Int32, 목표각 milliradian)
 * 퍼블리시: /motor/steer/cmd  (std_msgs/Int32)
 *
 * 파라미터:
 *   max_angle_mrad int 목표 조향각 절댓값 상한, 기본값 450
 */

#include <algorithm>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>

class MotorSteeringNode : public rclcpp::Node
{
public:
    MotorSteeringNode() : Node("motor_steering_node")
    {
        declare_parameter("max_angle_mrad", 450);
        max_angle_mrad_ = static_cast<int>(get_parameter("max_angle_mrad").as_int());

        pub_ = create_publisher<std_msgs::msg::Int32>("/motor/steer/cmd", 10);

        sub_ = create_subscription<std_msgs::msg::Int32>(
            "/motor/steer/target", 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) { onTarget(msg); });

        RCLCPP_INFO(get_logger(),
            "조향 목표각 노드 시작 (limit=%d mrad)", max_angle_mrad_);
    }

private:
    void onTarget(const std_msgs::msg::Int32::SharedPtr msg)
    {
        std_msgs::msg::Int32 out;
        out.data = std::clamp(msg->data, -max_angle_mrad_, max_angle_mrad_);
        pub_->publish(out);
    }

    int max_angle_mrad_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr    pub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorSteeringNode>());
    rclcpp::shutdown();
    return 0;
}
