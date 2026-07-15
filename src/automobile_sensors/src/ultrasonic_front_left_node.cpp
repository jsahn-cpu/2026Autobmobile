// 전방 좌측 초음파  index=0
// 구독: /arduino/us_raw   퍼블리시: /ultrasonic/front_left (Range)
#include "automobile_sensors/ultrasonic_node_base.hpp"
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UltrasonicNodeBase>(
        "ultrasonic_front_left", 0, "/ultrasonic/front_left", "ultrasonic_fl"));
    rclcpp::shutdown();
    return 0;
}
