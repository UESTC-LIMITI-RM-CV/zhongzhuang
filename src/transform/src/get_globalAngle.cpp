#include <rclcpp/rclcpp.hpp>

#include "auto_aim_interfaces/msg/globalangle.hpp"
#include "interface/msg/gimbal_feedback.hpp"

#include <cmath>
#include <functional>
#include <memory>
#include <string>

using rclcpp::Node;

// 这个节点负责接收 ROS2 通信节点发布的云台反馈，用于后续 TF 变换和开火判断
// 1. 接收 /gimbal_feedback 九轴数据中的三轴角度
// 2. 检查数据是否有效
// 3. 更新时间戳和坐标系名称
// 4. 发布给后面的 publish_tf 节点

class global_angle_node : public Node
{
    public:
    global_angle_node() : Node("get_global_angle")
    {
        RCLCPP_INFO(this->get_logger(), "云台角度转发节点已经创建!!!");
        input_topic_ = this->declare_parameter<std::string>(
            "input_topic", "/gimbal_feedback");
        yaw_sign_ = this->declare_parameter<double>("yaw_sign", 1.0);
        pitch_sign_ = this->declare_parameter<double>("pitch_sign", -1.0);

        // 发布给 publish_tf 节点
        publisher_ = this->create_publisher<auto_aim_interfaces::msg::Globalangle>(
            "/gimbal/global_angle", 10);

        // ROS2 通信节点反馈的 x/y/z 按 roll/pitch/yaw 解释。
        subscription_ = this->create_subscription<interface::msg::GimbalFeedback>(
            input_topic_, 10,
            std::bind(&global_angle_node::deal, this, std::placeholders::_1));

        RCLCPP_INFO(
            this->get_logger(),
            "get_global_angle started: %s (x/y/z = roll/pitch/yaw) -> "
            "/gimbal/global_angle, yaw_sign=%.2f, pitch_sign=%.2f",
            input_topic_.c_str(), yaw_sign_, pitch_sign_);
    }

    private:
    std::string input_topic_;
    double yaw_sign_;
    double pitch_sign_;
    rclcpp::Publisher<auto_aim_interfaces::msg::Globalangle>::SharedPtr publisher_;
    rclcpp::Subscription<interface::msg::GimbalFeedback>::SharedPtr subscription_;

    void deal(const interface::msg::GimbalFeedback::SharedPtr msg)
    {
        // yaw 或 pitch 不是正常数字时也不能使用
        if (!std::isfinite(msg->y) || !std::isfinite(msg->z)) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "收到的云台角度不是正常数值，不发布");
            return;
        }

        auto message = auto_aim_interfaces::msg::Globalangle();

        // GimbalFeedback 没有 header，只能在收到时记录本机时间。
        message.header.stamp = this->now();
        message.header.frame_id = "gimbal_feedback";
        message.yaw = yaw_sign_ * msg->z;
        message.pitch = pitch_sign_ * msg->y;
        message.valid = true;

        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "发布云台角度: yaw = %.6f, pitch = %.6f",
            message.yaw, message.pitch);

        publisher_->publish(message);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<global_angle_node>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
