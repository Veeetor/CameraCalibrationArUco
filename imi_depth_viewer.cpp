#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"  // CHANGED: .h instead of .hpp
#include <opencv2/opencv.hpp>

class RGBDViewer : public rclcpp::Node
{
public:
    RGBDViewer() : Node("imi_rgbd_viewer")
    {
        // Subscribers para RGB e Depth
        rgb_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/color/image_raw", 10,
            std::bind(&RGBDViewer::rgb_callback, this, std::placeholders::_1));
            
        depth_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/depth/image_raw", 10,
            std::bind(&RGBDViewer::depth_callback, this, std::placeholders::_1));
        
        RCLCPP_INFO(this->get_logger(), "IMI RGB-D Viewer started");
        
        // Criar janelas
        cv::namedWindow("IMI RGB Camera", cv::WINDOW_NORMAL);
        cv::namedWindow("IMI Depth Camera", cv::WINDOW_NORMAL);
        cv::resizeWindow("IMI RGB Camera", 640, 480);
        cv::resizeWindow("IMI Depth Camera", 640, 480);
    }
    
    ~RGBDViewer()
    {
        cv::destroyAllWindows();
        RCLCPP_INFO(this->get_logger(), "IMI RGB-D Viewer shutdown");
    }

private:
    void rgb_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try {
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
            cv::imshow("IMI RGB Camera", cv_ptr->image);
            cv::waitKey(1);
        }
        catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "RGB cv_bridge exception: %s", e.what());
        }
    }
    
    void depth_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try {
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "16UC1");
            
            // Normalizar depth para visualização
            cv::Mat depth_normalized;
            cv::normalize(cv_ptr->image, depth_normalized, 0, 255, cv::NORM_MINMAX, CV_8UC1);
            cv::applyColorMap(depth_normalized, depth_normalized, cv::COLORMAP_JET);
            
            cv::imshow("IMI Depth Camera", depth_normalized);
            cv::waitKey(1);
        }
        catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Depth cv_bridge exception: %s", e.what());
        }
    }
    
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_subscription_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RGBDViewer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}