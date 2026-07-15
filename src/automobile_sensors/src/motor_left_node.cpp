/**
 * motor_left_node.cpp  —  좌측 구동 모터
 *
 * 상위 제어기 → 이 노드 (클램핑·데드존) → arduino_bridge_node → Arduino
 *
 * 구독:  /motor/left/target  (std_msgs/Int32, PWM -255~255)
 * 퍼블리시: /motor/left/cmd  (std_msgs/Int32)
 *   → arduino_bridge_node 가 /motor/left/cmd 를 구독해 "M <left> <right>" 송신
 *
 * 파라미터:
 *   dead_zone  int  데드존 임계값, 기본값 15
 */
#include "automobile_sensors/motor_node_base.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorNodeBase>("motor_left_node", "left"));
    rclcpp::shutdown();
    return 0;
}
