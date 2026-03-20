#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>

class SerialBridgeNode : public rclcpp::Node
{
public:
    SerialBridgeNode() : Node("serial_bridge_node")
    {
        this->declare_parameter("port", "/dev/ttyUSB0");
        std::string port = this->get_parameter("port").as_string();

        fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_SYNC);

        if (fd_ < 0) {
            RCLCPP_FATAL(this->get_logger(), "Cannot open serial port");
            rclcpp::shutdown();
            return;
        }

        configure_serial();

        count_sub_ = create_subscription<std_msgs::msg::Int32>(
            "detect/count", 10,
            std::bind(&SerialBridgeNode::count_cb, this, std::placeholders::_1)
        );

        offset_sub_ = create_subscription<std_msgs::msg::Int32>(
            "detect/offset_px", 10,
            std::bind(&SerialBridgeNode::offset_cb, this, std::placeholders::_1)
        );

        timer_ = create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&SerialBridgeNode::read_serial, this)
        );

        RCLCPP_INFO(this->get_logger(), "Serial bridge node started");
    }

private:
    int fd_;
    std::string buffer_;
    rclcpp::TimerBase::SharedPtr timer_;

    int last_count_ = -999;
    int last_offset_ = 999;

    void configure_serial()
    {
        struct termios tty;
        memset(&tty, 0, sizeof tty);

        tcgetattr(fd_, &tty);

        cfsetospeed(&tty, B115200);
        cfsetispeed(&tty, B115200);

        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag |= CS8;
        tty.c_cflag &= ~PARENB;
        tty.c_cflag &= ~CSTOPB;

        tty.c_lflag = 0;
        tty.c_oflag = 0;
        tty.c_iflag = 0;

        tty.c_cc[VMIN]  = 0;
        tty.c_cc[VTIME] = 1;

        tcsetattr(fd_, TCSANOW, &tty);
    }

    void send(const std::string &msg)
    {
        write(fd_, msg.c_str(), msg.size());
        RCLCPP_INFO(this->get_logger(), "SEND → %s", msg.c_str());
    }

    void read_serial()
    {
        char c;
        int count = 0;

        while (count < 100 && read(fd_, &c, 1) > 0) {
            count++;

            if (c == '\n') {
                if (buffer_.rfind("ACK:", 0) == 0) {
                    RCLCPP_INFO(this->get_logger(), "VALID ← %s", buffer_.c_str());
                }
                buffer_.clear();
            } else {
                buffer_ += c;
            }
        }
    }

    void count_cb(const std_msgs::msg::Int32::SharedPtr msg)
    {
        if (msg->data == last_count_) return;
        last_count_ = msg->data;

        send("C:" + std::to_string(msg->data) + "\n");
    }

    void offset_cb(const std_msgs::msg::Int32::SharedPtr msg)
    {
        if (msg->data == last_offset_) return;
        last_offset_ = msg->data;

        send("O:" + std::to_string(msg->data) + "\n");
    }

    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr count_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr offset_sub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SerialBridgeNode>());
    rclcpp::shutdown();
    return 0;
}
