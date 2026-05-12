#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"  // CHANGED: .h instead of .hpp
#include "opencv2/opencv.hpp"
#include "opencv2/highgui/highgui.hpp"

class ImageViewer : public rclcpp::Node
{
public:
    ImageViewer() : Node("imi_image_viewer")
    {
        // Criar subscription para o tópico da imagem
        subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/color/image_raw", 10,
            std::bind(&ImageViewer::image_callback, this, std::placeholders::_1));
        
        RCLCPP_INFO(this->get_logger(), "IMI Image Viewer started");
        RCLCPP_INFO(this->get_logger(), "Subscribed to: /color/image_raw");
        
        // Criar janela do OpenCV
        cv::namedWindow("IMI Camera - OpenCV", cv::WINDOW_NORMAL);                                                                                                                                                                                                                                              
        cv::resizeWindow("IMI Camera - OpenCV", 640, 480);
    }
    
    ~ImageViewer()
    {
        cv::destroyAllWindows();
        RCLCPP_INFO(this->get_logger(), "IMI Image Viewer shutdown");
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try {
            // Converter mensagem ROS para imagem OpenCV
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
            
            // Exibir imagem
            cv::imshow("IMI Camera - OpenCV", cv_ptr->image);                                                           

            // Aguardar 1ms para atualizar a janela
            int key = cv::waitKey(1);
            
            // Opção para sair com 'q' ou ESC
            if (key == 'q' || key == 27) {
                RCLCPP_INFO(this->get_logger(), "Shutting down by user request");
                rclcpp::shutdown();
            }
            
            // Log a cada 30 frames (~1 segundo)
            frame_count_++;
            if (frame_count_ % 30 == 0) {
                RCLCPP_INFO(this->get_logger(), "Displaying frame %d - Size: %dx%d", 
                           frame_count_, msg->width, msg->height);
            }
        }
        catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        }
        catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Exception: %s", e.what());
        }
    }
    
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
    int frame_count_ = 0;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ImageViewer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}