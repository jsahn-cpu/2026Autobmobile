// 전방 중앙 초음파  index=1
// 구독: /arduino/us_raw   퍼블리시: /ultrasonic/front_center (Range)
#include "automobile_sensors/ultrasonic_node_base.hpp"
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UltrasonicNodeBase>(
        "ultrasonic_front_center", 1, "/ultrasonic/front_center", "ultrasonic_fc"));
    rclcpp::shutdown();
    return 0;
}
