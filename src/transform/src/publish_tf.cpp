#include <rclcpp/rclcpp.hpp>

#include "auto_aim_interfaces/msg/globalangle.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

using rclcpp::Node;

// =============================================================================
// 云台 TF 发布节点
//
// 全工程统一的坐标约定：
//   车体系 / 云台系：x 向前、y 向左、z 向上（右手系）
//   Yaw：从 +z 俯视，左转为正
//   Elevation：抬头为正
//   相机光学系：x 右、y 下、z 前（ROS 标准，保持不变）
//
// 本节点发布哪条链由 dual_yaw_enabled 决定：
//   单 Yaw（默认；下位机目前只给得出「大 Yaw + 小 Yaw」的合成角）：
//     odom -> gimbal_yaw -> gimbal_pitch -> camera_optical_frame
//   双 Yaw（预埋；等小 Yaw 角度有数据源后再打开）：
//     odom -> gimbal_big_yaw -> gimbal_small_yaw -> gimbal_pitch -> camera_optical_frame
//
// 相对 2026-12-04 之前版本改了什么：
//   1) Pitch 语义显式化：msg.pitch 默认按「抬头为正的 elevation」解释，
//      TF 里写成 Ry(-elevation)（ROS RPY 的正 pitch 是低头，两者方向相反）；
//   2) 轴间平移可配：大 Yaw->小 Yaw、小 Yaw->pitch 两段平移不再默认 0；
//   3) 预埋双 Yaw 链，并可选订阅小 Yaw 角度话题；
//   4) 启动时一次性打印生效的坐标链接口、平移和符号，便于现场核对。
// =============================================================================

namespace
{
// ROS RPY（绕 x/y/z 固定轴，右手定则）转四元数
geometry_msgs::msg::Quaternion makeRotation(double roll, double pitch, double yaw)
{
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q.normalize();
    return tf2::toMsg(q);
}
}  // namespace

class publish_tf : public Node
{
    public:
    publish_tf() : Node("publish_tf")
    {
        RCLCPP_INFO(this->get_logger(), "云台 TF 发布节点已经创建!!!");

        input_topic_ = this->declare_parameter<std::string>(
            "input_topic", "/gimbal/global_angle");
        odom_frame_ = this->declare_parameter<std::string>(
            "odom_frame", "odom");
        yaw_frame_ = this->declare_parameter<std::string>(
            "yaw_frame", "gimbal_yaw");
        big_yaw_frame_ = this->declare_parameter<std::string>(
            "big_yaw_frame", "gimbal_big_yaw");
        small_yaw_frame_ = this->declare_parameter<std::string>(
            "small_yaw_frame", "gimbal_small_yaw");
        pitch_frame_ = this->declare_parameter<std::string>(
            "pitch_frame", "gimbal_pitch");
        camera_frame_ = this->declare_parameter<std::string>(
            "camera_frame", "camera_optical_frame");

        // 相机相对云台的安装位置，单位：米（相对 gimbal_pitch 轴心）
        camera_x_ = this->declare_parameter<double>("camera_x", 0.07123);
        camera_y_ = this->declare_parameter<double>("camera_y", 0.0);
        camera_z_ = this->declare_parameter<double>("camera_z", 0.18188);

        // 相机相对"理想安装"的姿态偏差，单位：弧度。
        // 理想安装 = 光轴平行云台 x 轴、无滚转，即本文件下面的轴系映射本身就够用；
        // 相机实际装歪了再在这里补，0 表示完全不偏。绕云台 x(前)/y(左)/z(上)。
        camera_roll_offset_ = this->declare_parameter<double>("camera_roll_offset", 0.0);
        camera_pitch_offset_ = this->declare_parameter<double>("camera_pitch_offset", 0.0);
        camera_yaw_offset_ = this->declare_parameter<double>("camera_yaw_offset", 0.0);

        // 如果实际电机方向与定义相反，把对应参数设为 -1.0。
        // 注意：符号只应该在全链的某一层修正一次，这里默认为 +1，
        // 不要在 get_globalAngle 已经取反的情况下再取反一次。
        yaw_sign_ = this->declare_parameter<double>("yaw_sign", 1.0);
        pitch_sign_ = this->declare_parameter<double>("pitch_sign", 1.0);

        // ---- msg.pitch 的角度语义（本次新增）----
        // true  = msg.pitch 是「抬头为正的 elevation」（推荐，与 aim_command/fire_control 一致）
        //         TF 里写成 Ry(-elevation)
        // false = msg.pitch 就是 ROS RPY 的 pitch（低头为正），即旧版本行为，TF 里写成 Ry(+pitch)
        // 现场测试 D（目标上移，云台应抬头）如果发现相机上下反了，把这里改成 false 或查上游符号。
        pitch_is_elevation_ = this->declare_parameter<bool>("pitch_is_elevation", true);

        // ---- 轴间平移（本次新增），单位：米，x 前 / y 左 / z 上 ----
        // odom -> 大 Yaw 轴心。odom 原点定义未约定，默认 0 表示两块重合，待量。
        odom_to_yaw_x_ = this->declare_parameter<double>("odom_to_yaw_x", 0.0);
        odom_to_yaw_y_ = this->declare_parameter<double>("odom_to_yaw_y", 0.0);
        odom_to_yaw_z_ = this->declare_parameter<double>("odom_to_yaw_z", 0.0);

        // 大 Yaw 轴心 -> 小 Yaw 轴心。默认取 calib.yaml 里记录的新车量测值。
        big_yaw_to_small_x_ = this->declare_parameter<double>("big_yaw_to_small_x", 0.1129);
        big_yaw_to_small_y_ = this->declare_parameter<double>("big_yaw_to_small_y", 0.00317);
        big_yaw_to_small_z_ = this->declare_parameter<double>("big_yaw_to_small_z", 0.0);

        // 小 Yaw 轴心 -> pitch 轴心。y 分量还没量，默认 0 表示未知；
        // z 是估算值 179 mm。
        small_yaw_to_pitch_x_ = this->declare_parameter<double>("small_yaw_to_pitch_x", 0.0);
        small_yaw_to_pitch_y_ = this->declare_parameter<double>("small_yaw_to_pitch_y", 0.0);
        small_yaw_to_pitch_z_ = this->declare_parameter<double>("small_yaw_to_pitch_z", 0.179);

        // ---- 双 Yaw 链（本次新增，默认关闭）----
        // 关闭时走单 Yaw 近似：两段轴间平移合并到 gimbal_yaw -> gimbal_pitch 上。
        // 打开后需要一条小 Yaw 角度话题（std_msgs/Float64，弧度，左转为正，
        // 与 msg.yaw 用同一个 yaw_sign；不要在这里再引入第二套符号）。
        dual_yaw_enabled_ = this->declare_parameter<bool>("dual_yaw_enabled", false);
        small_yaw_topic_ = this->declare_parameter<std::string>(
            "small_yaw_topic", "/gimbal/small_yaw");
        small_yaw_timeout_ = this->declare_parameter<double>("small_yaw_timeout", 0.5);

        if (dual_yaw_enabled_ && small_yaw_topic_.empty()) {
            RCLCPP_WARN(
                this->get_logger(),
                "dual_yaw_enabled=true 但 small_yaw_topic 为空，退回单 Yaw 链");
            dual_yaw_enabled_ = false;
        }

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        static_tf_broadcaster_ =
            std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

        publishStaticCameraTransform();

        subscription_ = this->create_subscription<auto_aim_interfaces::msg::Globalangle>(
            input_topic_, 10,
            std::bind(&publish_tf::deal, this, std::placeholders::_1));

        if (dual_yaw_enabled_) {
            small_yaw_subscription_ =
                this->create_subscription<std_msgs::msg::Float64>(
                    small_yaw_topic_, 10,
                    std::bind(&publish_tf::smallYawCallback, this, std::placeholders::_1));

            RCLCPP_INFO(
                this->get_logger(),
                "双 Yaw 链已启用: %s -> %s -> %s -> %s -> %s",
                odom_frame_.c_str(), big_yaw_frame_.c_str(),
                small_yaw_frame_.c_str(), pitch_frame_.c_str(),
                camera_frame_.c_str());
            RCLCPP_INFO(
                this->get_logger(),
                "等待小 Yaw 角度话题 %s（超时 %.2f s；超时后按 0 处理，"
                "大 Yaw 退化成合成角）",
                small_yaw_topic_.c_str(), small_yaw_timeout_);
        } else {
            RCLCPP_INFO(
                this->get_logger(),
                "单 Yaw 链: %s -> %s -> %s -> %s（轴间平移合并到 %s -> %s）",
                odom_frame_.c_str(), yaw_frame_.c_str(),
                pitch_frame_.c_str(), camera_frame_.c_str(),
                yaw_frame_.c_str(), pitch_frame_.c_str());
        }

        logStartupSummary();
    }

    private:
    // 坐标系名
    std::string input_topic_;
    std::string odom_frame_;
    std::string yaw_frame_;
    std::string big_yaw_frame_;
    std::string small_yaw_frame_;
    std::string pitch_frame_;
    std::string camera_frame_;

    // 相机外参
    double camera_x_;
    double camera_y_;
    double camera_z_;
    double camera_roll_offset_;
    double camera_pitch_offset_;
    double camera_yaw_offset_;

    // 角度符号与语义
    double yaw_sign_;
    double pitch_sign_;
    bool pitch_is_elevation_;

    // 轴间平移
    double odom_to_yaw_x_;
    double odom_to_yaw_y_;
    double odom_to_yaw_z_;
    double big_yaw_to_small_x_;
    double big_yaw_to_small_y_;
    double big_yaw_to_small_z_;
    double small_yaw_to_pitch_x_;
    double small_yaw_to_pitch_y_;
    double small_yaw_to_pitch_z_;

    // 双 Yaw 链
    bool dual_yaw_enabled_;
    std::string small_yaw_topic_;
    double small_yaw_timeout_;
    double small_yaw_{0.0};
    int64_t small_yaw_stamp_ns_{0};

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    rclcpp::Subscription<auto_aim_interfaces::msg::Globalangle>::SharedPtr subscription_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr small_yaw_subscription_;

    static geometry_msgs::msg::TransformStamped makeTransform(
        const builtin_interfaces::msg::Time & stamp,
        const std::string & parent_frame,
        const std::string & child_frame,
        double x, double y, double z,
        const geometry_msgs::msg::Quaternion & rotation)
    {
        geometry_msgs::msg::TransformStamped out;
        out.header.stamp = stamp;
        out.header.frame_id = parent_frame;
        out.child_frame_id = child_frame;
        out.transform.translation.x = x;
        out.transform.translation.y = y;
        out.transform.translation.z = z;
        out.transform.rotation = rotation;
        return out;
    }

    void logStartupSummary()
    {
        RCLCPP_INFO(this->get_logger(), "---------- publish_tf 坐标链 ----------");
        RCLCPP_INFO(
            this->get_logger(),
            "轴系: x 前 / y 左 / z 上; Yaw 左转为正; 相机 x 右 / y 下 / z 前");
        RCLCPP_INFO(
            this->get_logger(),
            "odom -> 大 Yaw 轴心: t = (%.5f, %.5f, %.5f) m",
            odom_to_yaw_x_, odom_to_yaw_y_, odom_to_yaw_z_);
        RCLCPP_INFO(
            this->get_logger(),
            "大 Yaw -> 小 Yaw: t = (%.5f, %.5f, %.5f) m",
            big_yaw_to_small_x_, big_yaw_to_small_y_, big_yaw_to_small_z_);
        RCLCPP_INFO(
            this->get_logger(),
            "小 Yaw -> pitch: t = (%.5f, %.5f, %.5f) m  [y 分量待量，0 = 未知]",
            small_yaw_to_pitch_x_, small_yaw_to_pitch_y_, small_yaw_to_pitch_z_);
        RCLCPP_INFO(
            this->get_logger(),
            "pitch -> camera: t = (%.5f, %.5f, %.5f) m, rpy_offset = (%.4f, %.4f, %.4f) rad",
            camera_x_, camera_y_, camera_z_,
            camera_roll_offset_, camera_pitch_offset_, camera_yaw_offset_);
        RCLCPP_INFO(
            this->get_logger(),
            "Pitch 语义: msg.pitch 按 %s 处理 => TF 里 pitch_rpy = %.0f * (pitch_sign * msg.pitch)",
            pitch_is_elevation_ ? "elevation(抬头为正)" : "rpy(低头为正)",
            pitch_is_elevation_ ? -1.0 : 1.0);

        if (yaw_sign_ != 1.0 || pitch_sign_ != 1.0) {
            RCLCPP_WARN(
                this->get_logger(),
                "publish_tf 的 yaw_sign=%.2f / pitch_sign=%.2f 不是 +1，"
                "注意和 imu_angle_bridge、get_globalAngle 的取反叠成多套符号；"
                "符号只应在唯一一层修正",
                yaw_sign_, pitch_sign_);
        }

        if (!dual_yaw_enabled_) {
            RCLCPP_WARN(
                this->get_logger(),
                "单 Yaw 近似：两段轴间平移合并后按「合成 Yaw」旋转，"
                "而真实的大 Yaw->小 Yaw 段是按「大 Yaw」旋转，"
                "误差约 |大Yaw->小Yaw| * 小Yaw角（小 Yaw ±20° 时约 4 cm）。"
                "要精确需要 dual_yaw_enabled 和一条小 Yaw 角度话题。");
        }
    }

    void publishStaticCameraTransform()
    {
        geometry_msgs::msg::TransformStamped camera_tf;

        camera_tf.header.stamp = this->now();
        camera_tf.header.frame_id = pitch_frame_;
        camera_tf.child_frame_id = camera_frame_;

        // 相机光心相对云台 pitch 轴的安装位置
        camera_tf.transform.translation.x = camera_x_;
        camera_tf.transform.translation.y = camera_y_;
        camera_tf.transform.translation.z = camera_z_;

        // 相机光学系(x右,y下,z前) -> 云台系(x前,y左,z上) 的轴系映射
        tf2::Quaternion axis_mapping;
        axis_mapping.setRPY(-M_PI_2, 0.0, -M_PI_2);

        // 叠加实际安装偏差：左乘 = 先把相机按偏差绕云台轴摆到真实姿态
        tf2::Quaternion mount_offset;
        mount_offset.setRPY(camera_roll_offset_, camera_pitch_offset_, camera_yaw_offset_);

        tf2::Quaternion camera_rotation = mount_offset * axis_mapping;
        camera_rotation.normalize();
        camera_tf.transform.rotation = tf2::toMsg(camera_rotation);

        static_tf_broadcaster_->sendTransform(camera_tf);

        RCLCPP_INFO(
            this->get_logger(),
            "发布静态 TF: %s -> %s, xyz=(%.5f, %.5f, %.5f), rpy_offset=(%.4f, %.4f, %.4f)",
            pitch_frame_.c_str(), camera_frame_.c_str(),
            camera_x_, camera_y_, camera_z_,
            camera_roll_offset_, camera_pitch_offset_, camera_yaw_offset_);
    }

    void smallYawCallback(const std_msgs::msg::Float64::SharedPtr msg)
    {
        if (!std::isfinite(msg->data)) {
            return;
        }
        small_yaw_ = msg->data;
        small_yaw_stamp_ns_ = this->now().nanoseconds();
    }

    bool smallYawFresh()
    {
        if (!dual_yaw_enabled_ || small_yaw_stamp_ns_ == 0) {
            return false;
        }
        const int64_t age_ns = this->now().nanoseconds() - small_yaw_stamp_ns_;
        const int64_t timeout_ns =
            static_cast<int64_t>(small_yaw_timeout_ * 1.0e9);
        return age_ns >= 0 && age_ns <= timeout_ns;
    }

    // 单 Yaw 近似链：odom -> gimbal_yaw -> gimbal_pitch
    void publishSingleYawChain(
        const builtin_interfaces::msg::Time & stamp, double yaw, double pitch_rpy)
    {
        auto yaw_tf = makeTransform(
            stamp, odom_frame_, yaw_frame_,
            odom_to_yaw_x_, odom_to_yaw_y_, odom_to_yaw_z_,
            makeRotation(0.0, 0.0, yaw));

        // 两根 Yaw 轴平行，所以把「大 Yaw -> 小 Yaw」和「小 Yaw -> pitch」
        // 两段平移合并到这一级。近似点：合并后的向量按合成 Yaw 旋转，
        // 真实的大 Yaw -> 小 Yaw 段是按大 Yaw 旋转，误差见启动日志的警告。
        auto pitch_tf = makeTransform(
            stamp, yaw_frame_, pitch_frame_,
            big_yaw_to_small_x_ + small_yaw_to_pitch_x_,
            big_yaw_to_small_y_ + small_yaw_to_pitch_y_,
            big_yaw_to_small_z_ + small_yaw_to_pitch_z_,
            makeRotation(0.0, pitch_rpy, 0.0));

        tf_broadcaster_->sendTransform(yaw_tf);
        tf_broadcaster_->sendTransform(pitch_tf);
    }

    // 双 Yaw 精确链：odom -> big_yaw -> small_yaw -> pitch
    void publishDualYawChain(
        const builtin_interfaces::msg::Time & stamp, double composite_yaw, double pitch_rpy)
    {
        double small_yaw = 0.0;
        if (smallYawFresh()) {
            small_yaw = yaw_sign_ * small_yaw_;
        } else {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "小 Yaw 角度不可用或已超时（%s），暂时按 0 处理",
                small_yaw_topic_.c_str());
        }

        // 合成角 = 大 Yaw + 小 Yaw，所以大 Yaw 用减法反推
        const double big_yaw = composite_yaw - small_yaw;

        auto big_yaw_tf = makeTransform(
            stamp, odom_frame_, big_yaw_frame_,
            odom_to_yaw_x_, odom_to_yaw_y_, odom_to_yaw_z_,
            makeRotation(0.0, 0.0, big_yaw));

        auto small_yaw_tf = makeTransform(
            stamp, big_yaw_frame_, small_yaw_frame_,
            big_yaw_to_small_x_, big_yaw_to_small_y_, big_yaw_to_small_z_,
            makeRotation(0.0, 0.0, small_yaw));

        auto pitch_tf = makeTransform(
            stamp, small_yaw_frame_, pitch_frame_,
            small_yaw_to_pitch_x_, small_yaw_to_pitch_y_, small_yaw_to_pitch_z_,
            makeRotation(0.0, pitch_rpy, 0.0));

        tf_broadcaster_->sendTransform(big_yaw_tf);
        tf_broadcaster_->sendTransform(small_yaw_tf);
        tf_broadcaster_->sendTransform(pitch_tf);
    }

    void deal(const auto_aim_interfaces::msg::Globalangle::SharedPtr msg)
    {
        if (!msg->valid) {
            return;
        }

        if (!std::isfinite(msg->yaw) || !std::isfinite(msg->pitch)) {
            return;
        }

        // 云台角 -> 标准约定：Yaw 左转为正、Elevation 抬头为正
        const double yaw = yaw_sign_ * msg->yaw;
        const double elevation = pitch_sign_ * msg->pitch;

        // ROS TF 里绕 +y 的正角度是"低头"，和 elevation 正好相反，所以默认取负
        const double pitch_rpy = pitch_is_elevation_ ? -elevation : elevation;

        // 上游应该给的是 IMU / 云台的采样时刻；万一上游没填时间戳（0），
        // 退回当前时间，避免 tf2 收到 0 时刻的变换后把整条链判为过期。
        builtin_interfaces::msg::Time stamp = msg->header.stamp;
        if (stamp.sec == 0 && stamp.nanosec == 0) {
            stamp = this->now();
        }

        if (dual_yaw_enabled_) {
            publishDualYawChain(stamp, yaw, pitch_rpy);
        } else {
            publishSingleYawChain(stamp, yaw, pitch_rpy);
        }

        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "发布动态 TF: yaw = %.6f rad, elevation = %.6f rad, pitch_rpy = %.6f rad",
            yaw, elevation, pitch_rpy);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<publish_tf>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
