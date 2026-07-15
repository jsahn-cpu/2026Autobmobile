// 후방 우측 초음파  index=5
// 구독: /arduino/us_raw   퍼블리시: /ultrasonic/rear_right (Range)
#include "automobile_sensors/ultrasonic_node_base.hpp"
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UltrasonicNodeBase>(
        "ultrasonic_rear_right", 5, "/ultrasonic/rear_right", "ultrasonic_rr"));
    rclcpp::shutdown();
    return 0;
}
