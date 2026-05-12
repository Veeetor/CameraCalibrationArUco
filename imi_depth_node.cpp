#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "ImiNect.h"

#include <memory>
#include <cstring>
#include <string>
#include <vector>
#include <algorithm>
#include <numeric>

class ImiDepthNode : public rclcpp::Node
{
public:
    ImiDepthNode() : Node("imi_depth_node")
    {
        RCLCPP_INFO(this->get_logger(), "Starting IMI Depth Node");

        // Parâmetros
        this->declare_parameter<std::string>("depth_device_uri", "");
        this->declare_parameter<int>("depth_device_index", 0);
        this->declare_parameter<double>("min_depth", 0.5);
        this->declare_parameter<double>("max_depth", 8.0);
        this->declare_parameter<bool>("publish_raw_depth", true);
        this->declare_parameter<bool>("publish_processed_depth", true);

        this->get_parameter("depth_device_uri", depth_device_uri_);
        this->get_parameter("depth_device_index", depth_device_index_);
        this->get_parameter("min_depth", min_depth_);
        this->get_parameter("max_depth", max_depth_);
        this->get_parameter("publish_raw_depth", publish_raw_depth_);
        this->get_parameter("publish_processed_depth", publish_processed_depth_);

        // Publishers
        depth_pub_ = this->create_publisher<sensor_msgs::msg::Image>("depth/image_raw", 10);
        depth_processed_pub_ = this->create_publisher<sensor_msgs::msg::Image>("depth/image_processed", 10);
        depth_matrix_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("depth/matrix", 10);
        depth_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("depth/camera_info", 10);

        if (!initialize_depth())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize depth camera");
            rclcpp::shutdown();
            return;
        }

        // Timer (~30 FPS)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(33),
            std::bind(&ImiDepthNode::publish_depth, this));
    }

    ~ImiDepthNode()
    {
        cleanup();
    }

private:
    bool initialize_depth()
    {
        if (imiInitialize() != 0)
        {
            RCLCPP_ERROR(this->get_logger(), "imiInitialize failed");
            return false;
        }

        uint32_t deviceCount = 0;

        if (imiGetDeviceList(&device_attr_, &deviceCount) != 0 || deviceCount == 0)
        {
            RCLCPP_ERROR(this->get_logger(), "No IMI device found");
            return false;
        }

        const char* uri;

        if (!depth_device_uri_.empty())
        {
            uri = depth_device_uri_.c_str();
        }
        else
        {
            if (depth_device_index_ >= (int)deviceCount)
                depth_device_index_ = 0;

            uri = device_attr_[depth_device_index_].uri;
        }

        if (imiOpenDevice(uri, &device_, 0) != 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open device");
            return false;
        }

        const ImiFrameMode* mode = imiGetCurrentFrameMode(device_, IMI_DEPTH_FRAME);
        if (!mode)
            return false;

        width_ = mode->resolutionX;
        height_ = mode->resolutionY;

        imiSetFrameMode(device_, IMI_DEPTH_FRAME, (ImiFrameMode*)mode);

        if (imiOpenStream(device_, IMI_DEPTH_FRAME, nullptr, nullptr, &stream_) != 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open depth stream");
            return false;
        }

        RCLCPP_INFO(this->get_logger(), "Depth initialized: %dx%d", width_, height_);
        RCLCPP_INFO(this->get_logger(), "Min depth: %.2f m, Max depth: %.2f m", min_depth_, max_depth_);

        return true;
    }

    void publish_depth()
    {
        ImiImageFrame* frame = nullptr;

        int ret = imiReadNextFrame(stream_, &frame, 200);

        if (ret != 0 || !frame)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Failed to read depth frame");
            return;
        }

        // Publicar imagem raw (16UC1)
        if (publish_raw_depth_)
        {
            auto msg = std::make_unique<sensor_msgs::msg::Image>();
            msg->header.stamp = this->now();
            msg->header.frame_id = "camera_depth_optical_frame";
            msg->height = frame->height;
            msg->width = frame->width;
            msg->encoding = "16UC1";
            msg->is_bigendian = false;
            msg->step = frame->width * 2;

            msg->data.resize(frame->size);
            std::memcpy(msg->data.data(), frame->pData, frame->size);

            depth_pub_->publish(std::move(msg));
        }

        // Processar matriz de profundidade
        processDepthMatrix(frame);

        // Publicar imagem processada (32FC1 em metros)
        if (publish_processed_depth_ && !depth_meters_.empty())
        {
            auto processed_msg = std::make_unique<sensor_msgs::msg::Image>();
            processed_msg->header.stamp = this->now();
            processed_msg->header.frame_id = "camera_depth_optical_frame";
            processed_msg->height = height_;
            processed_msg->width = width_;
            processed_msg->encoding = "32FC1";
            processed_msg->is_bigendian = false;
            processed_msg->step = width_ * sizeof(float);

            processed_msg->data.resize(depth_meters_.size() * sizeof(float));
            std::memcpy(processed_msg->data.data(), depth_meters_.data(), depth_meters_.size() * sizeof(float));

            depth_processed_pub_->publish(std::move(processed_msg));
        }

        imiReleaseFrame(&frame);
    }

    void processDepthMatrix(ImiImageFrame* frame)
    {
        if (!frame || frame->size == 0)
            return;

        // Converter de 16UC1 (milímetros) para float (metros)
        uint16_t* depth_raw = reinterpret_cast<uint16_t*>(frame->pData);
        int total_pixels = frame->width * frame->height;

        depth_meters_.resize(total_pixels);
        depth_matrix_.data.clear();
        depth_matrix_.data.reserve(total_pixels);

        float sum = 0.0f;
        int valid_count = 0;
        float min_val = 1000.0f;
        float max_val = 0.0f;

        for (int i = 0; i < total_pixels; i++)
        {
            float depth_m = depth_raw[i] / 1000.0f;  // Converter mm para metros
            
            // Filtrar valores inválidos (0 ou fora do range)
            if (depth_m > min_depth_ && depth_m < max_depth_)
            {
                depth_meters_[i] = depth_m;
                depth_matrix_.data.push_back(depth_m);
                
                sum += depth_m;
                valid_count++;
                min_val = std::min(min_val, depth_m);
                max_val = std::max(max_val, depth_m);
            }
            else
            {
                depth_meters_[i] = 0.0f;  // Valor inválido
                depth_matrix_.data.push_back(0.0f);
            }
        }

        // Calcular estatísticas
        float mean = (valid_count > 0) ? sum / valid_count : 0.0f;

        // Publicar matriz completa
        depth_matrix_.layout.dim.resize(2);
        depth_matrix_.layout.dim[0].label = "height";
        depth_matrix_.layout.dim[0].size = height_;
        depth_matrix_.layout.dim[0].stride = width_ * height_;
        depth_matrix_.layout.dim[1].label = "width";
        depth_matrix_.layout.dim[1].size = width_;
        depth_matrix_.layout.dim[1].stride = width_;
        depth_matrix_.layout.data_offset = 0;

        depth_matrix_pub_->publish(depth_matrix_);

        // Publicar informações da câmera (uma vez)
        static bool camera_info_published = false;
        if (!camera_info_published)
        {
            publishCameraInfo();
            camera_info_published = true;
        }

        // Log estatísticas a cada 100 frames
        static int frame_count = 0;
        if (++frame_count % 100 == 0 && valid_count > 0)
        {
            RCLCPP_INFO(this->get_logger(), 
                "Depth stats - Valid: %d/%d (%.1f%%), Min: %.2fm, Max: %.2fm, Mean: %.2fm",
                valid_count, total_pixels, (100.0f * valid_count / total_pixels),
                min_val, max_val, mean);
        }
    }

    void publishCameraInfo()
    {
        auto camera_info = std::make_unique<sensor_msgs::msg::CameraInfo>();
        
        camera_info->header.stamp = this->now();
        camera_info->header.frame_id = "camera_depth_optical_frame";
        camera_info->height = height_;
        camera_info->width = width_;
        
        // Parâmetros intrínsecos da câmera (ajustar conforme sua câmera)
        camera_info->k.fill(0.0);
        camera_info->k[0] = width_;     // fx
        camera_info->k[2] = width_ / 2;  // cx
        camera_info->k[4] = height_;    // fy
        camera_info->k[5] = height_ / 2; // cy
        camera_info->k[8] = 1.0;
        
        camera_info->p.fill(0.0);
        camera_info->p[0] = width_;
        camera_info->p[2] = width_ / 2;
        camera_info->p[5] = height_;
        camera_info->p[6] = height_ / 2;
        camera_info->p[10] = 1.0;
        
        // Distorção (assumindo zero para câmera de profundidade)
        camera_info->d.resize(5, 0.0);
        camera_info->distortion_model = "plumb_bob";
        
        // ROI (Região de interesse)
        camera_info->roi.x_offset = 0;
        camera_info->roi.y_offset = 0;
        camera_info->roi.height = 0;
        camera_info->roi.width = 0;
        camera_info->roi.do_rectify = false;
        
        depth_info_pub_->publish(std::move(camera_info));
        
        RCLCPP_INFO(this->get_logger(), "Camera info published for %dx%d", width_, height_);
    }

    // Método público para acessar a matriz de profundidade
    std::vector<float> getDepthMatrix()
    {
        return depth_meters_;
    }

    // Método para obter profundidade em uma região específica
    float getRegionDepth(int x_start, int x_end, int y_start, int y_end)
    {
        if (depth_meters_.empty())
            return 0.0f;
        
        std::vector<float> region_values;
        for (int y = y_start; y < y_end && y < height_; y++)
        {
            for (int x = x_start; x < x_end && x < width_; x++)
            {
                float val = depth_meters_[y * width_ + x];
                if (val > 0.0f)
                {
                    region_values.push_back(val);
                }
            }
        }
        
        if (region_values.empty())
            return 0.0f;
        
        std::sort(region_values.begin(), region_values.end());
        return region_values[region_values.size() / 2]; // Mediana
    }

    // Método para calcular distâncias nas regiões de interesse
    std::vector<float> getRegionDistances()
    {
        std::vector<float> distances(4, 0.0f); // front, center, left, right
        
        if (depth_meters_.empty())
            return distances;
        
        int center_x = width_ / 2;
        int center_y = height_ / 2;
        int region_w = width_ / 4;
        int region_h = height_ / 4;
        
        // Região central
        distances[1] = getRegionDepth(center_x - region_w/2, center_x + region_w/2,
                                      center_y - region_h/2, center_y + region_h/2);
        
        // Região frontal (centro expandido)
        distances[0] = getRegionDepth(center_x - region_w, center_x + region_w,
                                      center_y - region_h/2, center_y + region_h/2);
        
        // Região esquerda
        distances[2] = getRegionDepth(center_x - region_w*2, center_x - region_w,
                                      center_y - region_h/2, center_y + region_h/2);
        
        // Região direita
        distances[3] = getRegionDepth(center_x + region_w, center_x + region_w*2,
                                      center_y - region_h/2, center_y + region_h/2);
        
        return distances;
    }

    void cleanup()
    {
        if (stream_)
            imiCloseStream(stream_);

        if (device_)
            imiCloseDevice(device_);

        if (device_attr_)
            imiReleaseDeviceList(&device_attr_);

        imiDestroy();
    }

    // Handles
    ImiDeviceHandle device_ = nullptr;
    ImiStreamHandle stream_ = nullptr;
    ImiDeviceAttribute* device_attr_ = nullptr;

    // Params
    std::string depth_device_uri_;
    int depth_device_index_;
    double min_depth_;
    double max_depth_;
    bool publish_raw_depth_;
    bool publish_processed_depth_;

    int width_ = 640;
    int height_ = 480;

    // Data
    std::vector<float> depth_meters_;
    std_msgs::msg::Float32MultiArray depth_matrix_;

    // Publishers
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_processed_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr depth_matrix_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ImiDepthNode>();
    
    rclcpp::spin(node);
    
    rclcpp::shutdown();
    return 0;
}