#include <rclcpp/rclcpp.hpp>

#include "auto_aim_interfaces/msg/globalangle.hpp"
#include <geometry_msgs/msg/vector3_stamped.hpp>

#include <cmath>
#include <functional>
#include <memory>
#include <string>

using rclcpp::Node;

class imu_angle_bridge : public Node
{
    public:
    imu_angle_bridge() : Node("imu_angle_bridge")
    {
        input_topic_ = this->declare_parameter<std::string>(
            "input_topic", "/euler_angles_stamped");
        output_topic_ = this->declare_parameter<std::string>(
            "output_topic", "/gimbal/raw_angle");
        output_frame_id_ = this->declare_parameter<std::string>(
            "output_frame_id", "gimbal_feedback");

        // IMU 是绕前后轴滚 180° 反装的：x(前) 不变，y(左→右)、z(上→下) 都反了。
        // 因此 yaw 和 pitch 都要取反；roll 会偏 180°，本节点不输出 roll。
        // 若要换回正装，把这两个参数改成 +1.0 即可，不用改代码。
        yaw_sign_ = this->declare_parameter<double>("yaw_sign", -1.0);
        pitch_sign_ = this->declare_parameter<double>("pitch_sign", -1.0);

        publisher_ = this->create_publisher<auto_aim_interfaces::msg::Globalangle>(
            output_topic_, 10);
        subscription_ = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(
            input_topic_, 10,
            std::bind(&imu_angle_bridge::eulerCallback, this, std::placeholders::_1));

        RCLCPP_INFO(
            this->get_logger(), "imu_angle_bridge started: %s -> %s",
            input_topic_.c_str(), output_topic_.c_str());
    }

    private:
    std::string input_topic_;
    std::string output_topic_;
    std::string output_frame_id_;
    double yaw_sign_;
    double pitch_sign_;

    rclcpp::Publisher<auto_aim_interfaces::msg::Globalangle>::SharedPtr publisher_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr subscription_;

    void eulerCallback(const geometry_msgs::msg::Vector3Stamped::SharedPtr message)
    {
        // euler_angles: x=roll, y=pitch, z=yaw
        if (!std::isfinite(message->vector.y) || !std::isfinite(message->vector.z)) {
            return;
        }

        auto_aim_interfaces::msg::Globalangle output;
        // Preserve the MCU sample time carried by Vector3Stamped.
        output.header.stamp = message->header.stamp;
        output.header.frame_id = output_frame_id_;
        // 反装修正：yaw、pitch 取反，下游拿到的就是标准系的角度
        output.yaw = yaw_sign_ * message->vector.z;
        output.pitch = pitch_sign_ * message->vector.y;
        output.valid = true;
        publisher_->publish(output);
    }
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<imu_angle_bridge>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
