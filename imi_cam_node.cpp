#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <ImiCamera.h>
#include <ImiNect.h>

#include <memory>
#include <thread>
#include <atomic>
#include <cstring>

class ImiCameraNode : public rclcpp::Node
{
public:
    ImiCameraNode() : Node("imi_camera_node"), running_(true)
    {
        RCLCPP_INFO(this->get_logger(), "Starting IMI RGB Camera Node");

        // 🔥 Inicializa SDK (faltava)
        if (imiInitialize() != 0)
        {
            RCLCPP_ERROR(this->get_logger(), "imiInitialize failed");
            rclcpp::shutdown();
            return;
        }

        // Abrir câmera RGB
        if (imiCamOpen(&camera_device_) != 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open RGB camera");
            rclcpp::shutdown();
            return;
        }

        const ImiCameraFrameMode* mode = imiCamGetCurrentFrameMode(camera_device_);
        if (!mode)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to get frame mode");
            rclcpp::shutdown();
            return;
        }

        width_ = mode->resolutionX;
        height_ = mode->resolutionY;

        RCLCPP_INFO(this->get_logger(), "Resolution: %dx%d", width_, height_);

        if (imiCamStartStream(camera_device_, mode) != 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to start stream");
            rclcpp::shutdown();
            return;
        }

        image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("color/image_raw", 10);

        // 🔥 Thread contínua (SEM TIMER)
        capture_thread_ = std::thread(&ImiCameraNode::captureLoop, this);
    }

    ~ImiCameraNode()
    {
        running_ = false;

        if (capture_thread_.joinable())
            capture_thread_.join();

        if (camera_device_)
        {
            imiCamStopStream(camera_device_);
            imiCamClose(camera_device_);
        }

        imiDestroy();

        RCLCPP_INFO(this->get_logger(), "Camera stopped");
    }

private:
    void captureLoop()
    {
        while (rclcpp::ok() && running_)
        {
            publishFrame();

            // evita sobrecarga
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    void publishFrame()
    {
        ImiCameraFrame* frame = nullptr;

        int ret = imiCamReadNextFrame(camera_device_, &frame, 200);

        if (ret != 0 || !frame)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Failed to read frame");
            return;
        }

        auto msg = sensor_msgs::msg::Image();

        msg.header.stamp = this->now();
        msg.header.frame_id = "camera_color_optical_frame";
        msg.height = frame->height;
        msg.width = frame->width;
        msg.encoding = "rgb8";
        msg.is_bigendian = false;
        msg.step = frame->width * 3;

        msg.data.resize(frame->size);
        std::memcpy(msg.data.data(), frame->pData, frame->size);

        image_pub_->publish(msg);

        imiCamReleaseFrame(&frame);
    }

    ImiCameraHandle camera_device_ = nullptr;

    int width_ = 640;
    int height_ = 480;

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;

    std::thread capture_thread_;
    std::atomic<bool> running_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImiCameraNode>());
    rclcpp::shutdown();
    return 0;
}