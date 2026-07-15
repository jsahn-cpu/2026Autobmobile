// 후방 중앙 초음파  index=4
// 구독: /arduino/us_raw   퍼블리시: /ultrasonic/rear_center (Range)
#include "automobile_sensors/ultrasonic_node_base.hpp"
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UltrasonicNodeBase>(
        "ultrasonic_rear_center", 4, "/ultrasonic/rear_center", "ultrasonic_rc"));
    rclcpp::shutdown();
    return 0;
}
