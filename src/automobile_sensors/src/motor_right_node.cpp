/**
 * motor_right_node.cpp  —  우측 구동 모터
 *
 * 구독:  /motor/right/target  (std_msgs/Int32, PWM -255~255)
 * 퍼블리시: /motor/right/cmd  (std_msgs/Int32)
 */
#include "automobile_sensors/motor_node_base.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorNodeBase>("motor_right_node", "right"));
    rclcpp::shutdown();
    return 0;
}
