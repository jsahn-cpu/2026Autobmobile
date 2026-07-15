// 전방 우측 초음파  index=2
// 구독: /arduino/us_raw   퍼블리시: /ultrasonic/front_right (Range)
#include "automobile_sensors/ultrasonic_node_base.hpp"
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UltrasonicNodeBase>(
        "ultrasonic_front_right", 2, "/ultrasonic/front_right", "ultrasonic_fr"));
    rclcpp::shutdown();
    return 0;
}
