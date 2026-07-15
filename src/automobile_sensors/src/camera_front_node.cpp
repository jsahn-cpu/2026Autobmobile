/**
 * camera_front_node.cpp  —  전방 카메라
 *
 * 퍼블리시:  /camera/front/image_raw  (sensor_msgs/Image, BGR8)
 *
 * 파라미터:
 *   camera_index  int    OpenCV 인덱스, 기본값 0
 *   width         int    1280
 *   height        int    720
 *   fps           int    30
 */

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/videoio.hpp>

class CameraFrontNode : public rclcpp::Node
{
public:
    CameraFrontNode() : Node("camera_front_node")
    {
        declare_parameter("camera_index", 0);
        declare_parameter("width",        1280);
        declare_parameter("height",       720);
        declare_parameter("fps",          30);

        const int idx    = static_cast<int>(get_parameter("camera_index").as_int());
        const int width  = static_cast<int>(get_parameter("width").as_int());
        const int height = static_cast<int>(get_parameter("height").as_int());
        const int fps    = static_cast<int>(get_parameter("fps").as_int());

        pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/front/image_raw", 10);

        cap_.open(idx, cv::CAP_V4L2);
        cap_.set(cv::CAP_PROP_FRAME_WIDTH,  width);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height);
        cap_.set(cv::CAP_PROP_FPS,          fps);
        cap_.set(cv::CAP_PROP_BUFFERSIZE,   1);

        if (!cap_.isOpened())
            RCLCPP_ERROR(get_logger(), "전방 카메라 열기 실패 (index=%d)", idx);
        else
            RCLCPP_INFO(get_logger(), "전방 카메라 시작: index=%d %dx%d @%dfps",
                idx, width, height, fps);

        const auto period = std::chrono::duration<double>(1.0 / fps);
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            std::bind(&CameraFrontNode::tick, this));
    }

    ~CameraFrontNode() { if (cap_.isOpened()) cap_.release(); }

private:
    void tick()
    {
        if (!cap_.isOpened()) return;

        cv::Mat frame;
        if (!cap_.read(frame) || frame.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "전방 카메라 프레임 읽기 실패");
            return;
        }

        auto msg = cv_bridge::CvImage(
            std_msgs::msg::Header{}, "bgr8", frame).toImageMsg();
        msg->header.stamp    = now();
        msg->header.frame_id = "camera_front";
        pub_->publish(*msg);
    }

    cv::VideoCapture                                      cap_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr                          timer_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CameraFrontNode>());
    rclcpp::shutdown();
    return 0;
}
