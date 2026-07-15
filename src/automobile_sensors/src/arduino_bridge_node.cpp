/**
 * arduino_bridge_node.cpp  —  Arduino 시리얼 브릿지
 *
 * 시리얼 포트를 단독 소유하며 모터 명령 송신 + 초음파 수신을 처리.
 *
 * ── Arduino → ROS2 ──────────────────────────────────────────────
 *   Arduino 송신 포맷:
 *     "US d0 d1 d2 d3 d4 d5\n"  (단위: cm, 실패 시 -1)
 *      index: 0=FL 1=FC 2=FR 3=RL 4=RC 5=RR
 *
 *   퍼블리시:
 *     /arduino/us_raw  (std_msgs/Float32MultiArray, 6원소)
 *
 * ── ROS2 → Arduino ──────────────────────────────────────────────
 *   구독 (Int32):
 *     /motor/left/cmd   → left PWM  (-255~255)
 *     /motor/right/cmd  → right PWM (-255~255)
 *     /motor/steer/cmd  → target steering angle (milliradian)
 *     /motor/stop       → (Bool) true 시 STOP 전송
 *
 *   Arduino 수신 포맷 (autovehi 동일):
 *     "M <left> <right>\n"
 *     "STEER <target_mrad>\n"
 *     "STOP\n"
 *
 * 파라미터:
 *   port      string  /dev/ttyACM0
 *   baudrate  int     115200
 */

#include <array>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

static constexpr int NUM_US = 6;

class ArduinoBridgeNode : public rclcpp::Node
{
public:
    ArduinoBridgeNode() : Node("arduino_bridge_node"), fd_(-1), left_pwm_(0), right_pwm_(0)
    {
        declare_parameter("port",     "/dev/ttyACM0");
        declare_parameter("baudrate", 115200);

        const auto port     = get_parameter("port").as_string();
        const int  baudrate = static_cast<int>(get_parameter("baudrate").as_int());

        pub_us_ = create_publisher<std_msgs::msg::Float32MultiArray>(
            "/arduino/us_raw", 10);
        pub_steer_position_ = create_publisher<std_msgs::msg::Int32>(
            "/motor/steer/position_mrad", 10);
        pub_steer_adc_ = create_publisher<std_msgs::msg::Int32>(
            "/motor/steer/raw_adc", 10);
        pub_steer_fault_ = create_publisher<std_msgs::msg::Bool>(
            "/motor/steer/fault", 10);

        sub_left_ = create_subscription<std_msgs::msg::Int32>(
            "/motor/left/cmd", 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) {
                left_pwm_ = msg->data;
                sendLine("M " + std::to_string(left_pwm_) +
                         " " + std::to_string(right_pwm_));
            });

        sub_right_ = create_subscription<std_msgs::msg::Int32>(
            "/motor/right/cmd", 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) {
                right_pwm_ = msg->data;
                sendLine("M " + std::to_string(left_pwm_) +
                         " " + std::to_string(right_pwm_));
            });

        sub_steer_ = create_subscription<std_msgs::msg::Int32>(
            "/motor/steer/cmd", 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) {
                sendLine("STEER " + std::to_string(msg->data));
            });

        sub_stop_ = create_subscription<std_msgs::msg::Bool>(
            "/motor/stop", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                if (msg->data) sendLine("STOP");
            });

        openSerial(port, baudrate);

        timer_ = create_wall_timer(
            std::chrono::milliseconds(20),   // 50 Hz 폴링
            std::bind(&ArduinoBridgeNode::readTick, this));

        RCLCPP_INFO(get_logger(), "Arduino 브릿지 시작: %s", port.c_str());
    }

    ~ArduinoBridgeNode() { if (fd_ >= 0) close(fd_); }

private:
    /* ── 시리얼 열기 ─────────────────────────────────────────── */
    void openSerial(const std::string & port, int baudrate)
    {
        fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) {
            RCLCPP_ERROR(get_logger(), "포트 열기 실패: %s", port.c_str());
            return;
        }

        struct termios tty{};
        tcgetattr(fd_, &tty);
        cfmakeraw(&tty);
        tty.c_cc[VMIN]  = 0;
        tty.c_cc[VTIME] = 0;

        speed_t baud = B115200;
        if (baudrate ==  9600) baud = B9600;
        if (baudrate == 57600) baud = B57600;
        cfsetispeed(&tty, baud);
        cfsetospeed(&tty, baud);
        tcsetattr(fd_, TCSANOW, &tty);

        sleep(2);
        tcflush(fd_, TCIOFLUSH);
        RCLCPP_INFO(get_logger(), "Arduino 시리얼 연결 완료");
    }

    /* ── 라인 송신 ───────────────────────────────────────────── */
    void sendLine(const std::string & cmd)
    {
        if (fd_ < 0) return;
        const std::string line = cmd + "\n";
        if (write(fd_, line.c_str(), line.size()) < 0)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                "Arduino 전송 실패: %s", cmd.c_str());
    }

    /* ── 시리얼 수신 + 파싱 ──────────────────────────────────── */
    void readTick()
    {
        if (fd_ < 0) return;

        char buf[256];
        const ssize_t n = read(fd_, buf, sizeof(buf) - 1);
        if (n <= 0) return;

        buf[n] = '\0';
        recv_buf_ += std::string(buf, static_cast<size_t>(n));

        size_t pos;
        while ((pos = recv_buf_.find('\n')) != std::string::npos) {
            parseLine(recv_buf_.substr(0, pos));
            recv_buf_.erase(0, pos + 1);
        }
        if (recv_buf_.size() > 1024) recv_buf_.clear();
    }

    void parseLine(const std::string & line)
    {
        // "STEER_STATE <position_mrad> <raw_adc> <fault>"
        if (line.rfind("STEER_STATE ", 0) == 0) {
            std::istringstream ss(line.substr(12));
            int position_mrad = 0;
            int raw_adc = 0;
            int fault = 0;
            if (ss >> position_mrad >> raw_adc >> fault) {
                std_msgs::msg::Int32 position_msg;
                std_msgs::msg::Int32 adc_msg;
                std_msgs::msg::Bool fault_msg;
                position_msg.data = position_mrad;
                adc_msg.data = raw_adc;
                fault_msg.data = fault != 0;
                pub_steer_position_->publish(position_msg);
                pub_steer_adc_->publish(adc_msg);
                pub_steer_fault_->publish(fault_msg);
            }
            return;
        }

        // "US d0 d1 d2 d3 d4 d5"
        if (line.size() < 4 || line.substr(0, 3) != "US ") return;

        std::istringstream ss(line.substr(3));
        std::vector<float> vals;
        float v;
        while (ss >> v) vals.push_back(v);

        if (static_cast<int>(vals.size()) < NUM_US) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "초음파 데이터 부족: %zu/%d", vals.size(), NUM_US);
            return;
        }

        std_msgs::msg::Float32MultiArray msg;
        msg.data.assign(vals.begin(), vals.begin() + NUM_US);
        pub_us_->publish(msg);
    }

    /* ── 멤버 ────────────────────────────────────────────────── */
    int         fd_;
    std::string recv_buf_;
    int         left_pwm_;
    int         right_pwm_;

    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_us_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_steer_position_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_steer_adc_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_steer_fault_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr          sub_left_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr          sub_right_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr          sub_steer_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr           sub_stop_;
    rclcpp::TimerBase::SharedPtr                                   timer_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArduinoBridgeNode>());
    rclcpp::shutdown();
    return 0;
}
