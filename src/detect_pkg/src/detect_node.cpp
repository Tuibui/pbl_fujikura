#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>

#include <opencv2/opencv.hpp>
#include <gst/gst.h>

#include <vector>
#include <cmath>

class DetectNode : public rclcpp::Node
{
public:
    DetectNode() : Node("detect_node")
    {
        gst_init(nullptr, nullptr);

        count_pub_  = create_publisher<std_msgs::msg::Int32>("detect/count", 10);
        offset_pub_ = create_publisher<std_msgs::msg::Int32>("detect/offset_px", 10);

        std::string pipeline =
            "v4l2src device=/dev/video2 ! "
            "image/jpeg,width=640,height=480,framerate=30/1 ! "
            "jpegdec ! videoconvert ! "
            "video/x-raw,format=BGR ! appsink drop=true";

        cap_.open(pipeline, cv::CAP_GSTREAMER);

        if (!cap_.isOpened()) {
            RCLCPP_FATAL(get_logger(), "Camera open failed");
            rclcpp::shutdown();
            return;
        }

        timer_ = create_wall_timer(
            std::chrono::milliseconds(30),
            std::bind(&DetectNode::process_frame, this)
        );

        RCLCPP_INFO(get_logger(), "Detect node started");
    }

private:
    void process_frame()
    {
        cv::Mat frame;
        if (!cap_.read(frame) || frame.empty())
            return;

        int h = frame.rows;
        int w = frame.cols;
        int cx = w / 2;

        const int COUNT_THRESHOLD = 20;
        const int IGNORE_BUFFER = 50;
        const int SCAN_HALF_WIDTH = 80;
        const int OFFSET_TOL = 2;

        cv::Mat hsv, mask;
        cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
        cv::inRange(hsv, cv::Scalar(5,32,135), cv::Scalar(35,255,255), mask);

        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE,
            cv::getStructuringElement(cv::MORPH_RECT, {3,9}));

        int roi_x = std::max(cx - SCAN_HALF_WIDTH, 0);
        int roi_w = std::min(SCAN_HALF_WIDTH * 2, w - roi_x);
        cv::Rect roi(roi_x, 0, roi_w, h);

        cv::Mat mask_roi = mask(roi);

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask_roi, contours,
            cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        bool found = false;
        cv::RotatedRect best_rect;
        double min_dist = 1e9;
        cv::Rect best_box;

        for (auto &cnt : contours) {
            double area = cv::contourArea(cnt);
            if (area < 200) continue;

            cv::Rect box = cv::boundingRect(cnt);
            float ratio = (float)box.height / box.width;

            if (ratio < 2.0) continue;

            box.x += roi_x;

            auto rect = cv::minAreaRect(cnt);
            rect.center.x += roi_x;

            double dist = std::abs(rect.center.x - cx);

            if (dist < min_dist &&
                rect.center.x >= (cx - COUNT_THRESHOLD - IGNORE_BUFFER)) {
                min_dist = dist;
                best_rect = rect;
                best_box = box;
                found = true;
            }
        }

        cv::Mat vis;
        cv::cvtColor(mask, vis, cv::COLOR_GRAY2BGR);

        cv::line(vis, {cx, 0}, {cx, h}, {255,255,0}, 2);
        cv::rectangle(vis, roi, {255,0,255}, 2);

        if (found) {
            cv::rectangle(vis, best_box, {0,255,0}, 2);

            int ix = (int)best_rect.center.x;
            int iy = (int)best_rect.center.y;

            cv::circle(vis, {ix, iy}, 5, {0,0,255}, -1);

            if (ix < cx)
                is_right_ = true;

            if (count_ < 4) {
                if (is_right_ && ix > (cx + COUNT_THRESHOLD)) {
                    count_++;
                    is_right_ = false;

                    std_msgs::msg::Int32 msg;
                    msg.data = count_;
                    count_pub_->publish(msg);

                    RCLCPP_INFO(get_logger(), "Count: %d", count_);
                }
            }
            else {
                if (is_right_) {
                    int offset = ix - cx;

                    if (!offset_sent_ && std::abs(offset) <= OFFSET_TOL) {
                        std_msgs::msg::Int32 msg;
                        msg.data = offset;
                        offset_pub_->publish(msg);

                        offset_sent_ = true;
                        is_right_ = false;

                        RCLCPP_INFO(get_logger(), "stop at center: %d", offset);
                    }
                }
            }
        }
        else {
            is_right_ = false;
            offset_sent_ = false;
        }

        cv::imshow("detect_node", vis);
        cv::waitKey(1);
    }

    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr count_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr offset_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    cv::VideoCapture cap_;

    int count_ = 0;
    bool is_right_ = false;
    bool offset_sent_ = false;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DetectNode>());
    rclcpp::shutdown();
    return 0;
}
