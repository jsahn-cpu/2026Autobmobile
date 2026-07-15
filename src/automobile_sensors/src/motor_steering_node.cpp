/**
 * motor_steering_node.cpp  —  조향 모터 (서보/DC)
 *
 * 구동모터(M 명령)와 달리 Arduino 에 "ST <pwm> <duration_ms>" 형식으로 전달.
 * 브릿지가 /motor/steer/cmd 를 받으면 100 ms 고정 duration 으로 전송.
 *
 * 구독:  /motor/steer/target  (std_msgs/Int32, PWM -255~255)
 * 퍼블리시: /motor/steer/cmd  (std_msgs/Int32)
 *
 * 파라미터:
 *   dead_zone   int   데드존 임계값,            기본값 10
 *   max_steer   int   조향 PWM 절댓값 상한,      기본값 180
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
        declare_parameter("dead_zone", 10);
        declare_parameter("max_steer", 180);

        dead_zone_ = static_cast<int>(get_parameter("dead_zone").as_int());
        max_steer_ = static_cast<int>(get_parameter("max_steer").as_int());

        pub_ = create_publisher<std_msgs::msg::Int32>("/motor/steer/cmd", 10);

        sub_ = create_subscription<std_msgs::msg::Int32>(
            "/motor/steer/target", 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) { onTarget(msg); });

        RCLCPP_INFO(get_logger(),
            "조향 모터 노드 시작 (dead_zone=%d, max=%d)", dead_zone_, max_steer_);
    }

private:
    void onTarget(const std_msgs::msg::Int32::SharedPtr msg)
    {
        int pwm = std::clamp(msg->data, -max_steer_, max_steer_);
        if (std::abs(pwm) < dead_zone_) pwm = 0;

        std_msgs::msg::Int32 out;
        out.data = pwm;
        pub_->publish(out);
    }

    int dead_zone_;
    int max_steer_;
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
