// 후방 좌측 초음파  index=3
// 구독: /arduino/us_raw   퍼블리시: /ultrasonic/rear_left (Range)
#include "automobile_sensors/ultrasonic_node_base.hpp"
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UltrasonicNodeBase>(
        "ultrasonic_rear_left", 3, "/ultrasonic/rear_left", "ultrasonic_rl"));
    rclcpp::shutdown();
    return 0;
}
