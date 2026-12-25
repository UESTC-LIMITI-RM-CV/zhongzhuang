#include <rclcpp/rclcpp.hpp>

#include "auto_aim_interfaces/msg/aim_command.hpp"
#include "auto_aim_interfaces/msg/selected_armor.hpp"
#include "auto_aim_interfaces/msg/target.hpp"

#include "aim_solver/delay_compensation.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

using rclcpp::Node;

namespace aim_solver
{

class aim_command : public Node
{
    public:
    aim_command() : Node("aim_command")
    {
        selected_topic_ = this->declare_parameter<std::string>(
            "selected_topic", "/choose_Armor/selected_armor");
        target_topic_ = this->declare_parameter<std::string>(
            "target_topic", "/tracker/target");
        output_topic_ = this->declare_parameter<std::string>(
            "output_topic", "/aim_solver/aim_command");
        gimbal_pitch_frame_ = this->declare_parameter<std::string>(
            "gimbal_pitch_frame", "gimbal_pitch");

        // 枪口相对 gimbal_pitch：只有平移，方向与 gimbal_pitch 的 x 轴一致
        muzzle_x_ = this->declare_parameter<double>("muzzle_x", 0.2448);
        muzzle_y_ = this->declare_parameter<double>("muzzle_y", 0.0);
        muzzle_z_ = this->declare_parameter<double>("muzzle_z", 0.11635);

        bullet_speed_ = this->declare_parameter<double>("bullet_speed", 14.0);
        gravity_ = this->declare_parameter<double>("gravity", 9.81);
        max_iterations_ = this->declare_parameter<int>("max_iterations", 5);
        max_target_age_ = this->declare_parameter<double>("max_target_age", 0.12);
        publish_rate_hz_ = this->declare_parameter<double>("publish_rate_hz", 100.0);
        if (!std::isfinite(publish_rate_hz_) || publish_rate_hz_ <= 0.0) {
            publish_rate_hz_ = 100.0;
        }
        publish_rate_hz_ = std::clamp(publish_rate_hz_, 1.0, 1000.0);
        max_yaw_rate_ = this->declare_parameter<double>("max_yaw_rate", 12.0);
        max_pitch_rate_ = this->declare_parameter<double>("max_pitch_rate", 8.0);
        max_yaw_acceleration_ =
            this->declare_parameter<double>("max_yaw_acceleration", 80.0);
        max_pitch_acceleration_ =
            this->declare_parameter<double>("max_pitch_acceleration", 80.0);
        if (!std::isfinite(max_yaw_rate_) || max_yaw_rate_ <= 0.0) {
            max_yaw_rate_ = 12.0;
        }
        if (!std::isfinite(max_pitch_rate_) || max_pitch_rate_ <= 0.0) {
            max_pitch_rate_ = 8.0;
        }
        if (!std::isfinite(max_yaw_acceleration_) || max_yaw_acceleration_ <= 0.0) {
            max_yaw_acceleration_ = 80.0;
        }
        if (!std::isfinite(max_pitch_acceleration_) || max_pitch_acceleration_ <= 0.0) {
            max_pitch_acceleration_ = 80.0;
        }

        delay_.serial_delay = this->declare_parameter<double>("serial_delay", 0.0);
        delay_.gimbal_delay = this->declare_parameter<double>("gimbal_delay", 0.0);
        delay_.fire_delay = this->declare_parameter<double>("fire_delay", 0.0);
        external_delay_ = computeExternalDelay(delay_);

        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        publisher_ = this->create_publisher<auto_aim_interfaces::msg::AimCommand>(
            output_topic_, 10);
        selected_subscription_ =
            this->create_subscription<auto_aim_interfaces::msg::SelectedArmor>(
            selected_topic_, 10,
            std::bind(&aim_command::selectedCallback, this, std::placeholders::_1));
        target_subscription_ =
            this->create_subscription<auto_aim_interfaces::msg::Target>(
            target_topic_, rclcpp::SensorDataQoS(),
            std::bind(&aim_command::targetCallback, this, std::placeholders::_1));
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / publish_rate_hz_),
            std::bind(&aim_command::computeAndPublish, this));

        RCLCPP_INFO(
            this->get_logger(),
            "aim_command started: %s + %s -> %s, bullet speed %.2f m/s, %.1f Hz",
            selected_topic_.c_str(), target_topic_.c_str(), output_topic_.c_str(),
            bullet_speed_, publish_rate_hz_);
    }

    private:
    std::string selected_topic_;
    std::string target_topic_;
    std::string output_topic_;
    std::string gimbal_pitch_frame_;

    double muzzle_x_;
    double muzzle_y_;
    double muzzle_z_;
    double bullet_speed_;
    double gravity_;
    int max_iterations_;
    double max_target_age_;
    double publish_rate_hz_;
    double max_yaw_rate_;
    double max_pitch_rate_;
    double max_yaw_acceleration_;
    double max_pitch_acceleration_;
    double limited_yaw_{0.0};
    double limited_pitch_{0.0};
    double limited_yaw_rate_{0.0};
    double limited_pitch_rate_{0.0};
    rclcpp::Time last_limit_time_;
    bool has_limited_command_{false};

    ExternalDelay delay_;
    double external_delay_{0.0};

    auto_aim_interfaces::msg::SelectedArmor::SharedPtr selected_;
    auto_aim_interfaces::msg::Target::SharedPtr target_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<auto_aim_interfaces::msg::AimCommand>::SharedPtr publisher_;
    rclcpp::Subscription<auto_aim_interfaces::msg::SelectedArmor>::SharedPtr selected_subscription_;
    rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr target_subscription_;
    rclcpp::TimerBase::SharedPtr timer_;

    void selectedCallback(const auto_aim_interfaces::msg::SelectedArmor::SharedPtr message)
    {
        selected_ = message;
    }

    void targetCallback(const auto_aim_interfaces::msg::Target::SharedPtr message)
    {
        target_ = message;
    }

    static double wrapAngle(double angle)
    {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    static double limitRate(
        double error, double desired_rate, double previous_rate,
        double max_rate, double max_acceleration, double dt)
    {
        // 接近目标时按制动距离降低允许速度，避免速度/加速度限制自身造成过冲。
        const double braking_rate =
            std::sqrt(2.0 * max_acceleration * std::abs(error));
        const double allowed_rate = std::min(max_rate, braking_rate);
        desired_rate = std::clamp(desired_rate, -allowed_rate, allowed_rate);

        const double max_delta_rate = max_acceleration * dt;
        const double accelerated_rate = previous_rate + std::clamp(
            desired_rate - previous_rate, -max_delta_rate, max_delta_rate);
        return std::clamp(accelerated_rate, -allowed_rate, allowed_rate);
    }

    void applyControlLimiter(double & yaw, double & pitch)
    {
        const auto command_time = this->now();
        if (!has_limited_command_) {
            limited_yaw_ = yaw;
            limited_pitch_ = pitch;
            limited_yaw_rate_ = 0.0;
            limited_pitch_rate_ = 0.0;
            last_limit_time_ = command_time;
            has_limited_command_ = true;
            return;
        }

        const double dt = std::clamp(
            (command_time - last_limit_time_).seconds(), 0.001, 0.05);
        const double yaw_delta = wrapAngle(yaw - limited_yaw_);
        const double desired_yaw_rate = yaw_delta / dt;
        const double desired_pitch_rate = (pitch - limited_pitch_) / dt;

        limited_yaw_rate_ = limitRate(
            yaw_delta, desired_yaw_rate, limited_yaw_rate_,
            max_yaw_rate_, max_yaw_acceleration_, dt);
        limited_pitch_rate_ = limitRate(
            pitch - limited_pitch_, desired_pitch_rate, limited_pitch_rate_,
            max_pitch_rate_, max_pitch_acceleration_, dt);
        limited_yaw_ = wrapAngle(limited_yaw_ + limited_yaw_rate_ * dt);
        limited_pitch_ += limited_pitch_rate_ * dt;
        last_limit_time_ = command_time;

        yaw = limited_yaw_;
        pitch = limited_pitch_;
    }

    void publishInvalid(
        const std_msgs::msg::Header & source_header,
        const std::string & target_id,
        int armor_index)
    {
        auto_aim_interfaces::msg::AimCommand output;
        output.header = source_header;
        output.header.stamp = this->now();
        output.valid = false;
        output.target_id = target_id;
        output.armor_index = armor_index;
        output.bullet_speed = bullet_speed_;
        publisher_->publish(output);
    }

    bool getMuzzlePosition(
        const std::string & target_frame,
        geometry_msgs::msg::Point & muzzle_position)
    {
        try {
            const auto transform = tf_buffer_->lookupTransform(
                target_frame, gimbal_pitch_frame_, tf2::TimePointZero);

            tf2::Quaternion rotation;
            tf2::fromMsg(transform.transform.rotation, rotation);

            const tf2::Vector3 muzzle_offset(muzzle_x_, muzzle_y_, muzzle_z_);
            const tf2::Vector3 rotated_offset = tf2::quatRotate(rotation, muzzle_offset);

            muzzle_position.x =
                transform.transform.translation.x + rotated_offset.x();
            muzzle_position.y =
                transform.transform.translation.y + rotated_offset.y();
            muzzle_position.z =
                transform.transform.translation.z + rotated_offset.z();
            return true;
        } catch (const tf2::TransformException & ex) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "无法查询 %s -> %s: %s",
                target_frame.c_str(), gimbal_pitch_frame_.c_str(), ex.what());
            return false;
        }
    }

    void computeAndPublish()
    {
        if (!selected_ || !target_) {
            return;
        }

        // Both messages are produced from the same tracker frame.  Computing
        // with an old selected armor and a new target velocity creates a
        // one-frame jump in the turret command, so wait for the matching pair.
        if (selected_->header.stamp.sec != target_->header.stamp.sec ||
            selected_->header.stamp.nanosec != target_->header.stamp.nanosec)
        {
            return;
        }

        if (!selected_->valid || !target_->tracking ||
            selected_->target_id != target_->id)
        {
            publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
            return;
        }

        const std::string target_frame = selected_->header.frame_id.empty() ?
            target_->header.frame_id : selected_->header.frame_id;

        if (target_frame.empty()) {
            publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
            return;
        }

        if (!target_->header.stamp.sec && !target_->header.stamp.nanosec) {
            publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
            return;
        }
        const double target_age =
            (this->now() - rclcpp::Time(target_->header.stamp)).seconds();
        if (target_age < -0.05 || target_age > std::max(0.0, max_target_age_)) {
            publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
            return;
        }

        if (!std::isfinite(bullet_speed_) || bullet_speed_ <= 0.0 ||
            !std::isfinite(gravity_) || max_iterations_ <= 0 ||
            !std::isfinite(external_delay_))
        {
            publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
            return;
        }

        geometry_msgs::msg::Point muzzle;
        if (!getMuzzlePosition(target_frame, muzzle)) {
            publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
            return;
        }

        const auto & velocity = target_->velocity;
        const auto & selected_position = selected_->pose.position;

        if (!std::isfinite(velocity.x) || !std::isfinite(velocity.y) ||
            !std::isfinite(velocity.z) || !std::isfinite(selected_position.x) ||
            !std::isfinite(selected_position.y) || !std::isfinite(selected_position.z))
        {
            publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
            return;
        }

        double horizontal = std::hypot(
            selected_position.x - muzzle.x,
            selected_position.y - muzzle.y);
        if (horizontal < 1e-4) {
            publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
            return;
        }

        // choose_Armor 的消息只是选板结果；瞄准点要随控制周期持续重算。
        // target_ 的状态戳是图像到达时刻，必须显式补上观测年龄，否则检测耗时
        // 会原样变成云台延迟。
        //
        // 预测"这块装甲板从观测时刻到 T 秒后的位置"：
        //   中心按 velocity 平移；板绕中心按 v_yaw 旋转（切向运动）。
        //   其中 state_age 从观测时刻补到当前，T 再补到预计命中时刻。
        // 旧版只做了平移，高速旋转目标会系统性打偏。
        const double state_age = std::max(0.0, target_age);
        const int armor_num = (target_->armors_num > 0) ? target_->armors_num : 4;
        const int armor_idx = selected_->armor_index;
        const bool idx_valid = (armor_idx >= 0 && armor_idx < armor_num);
        const bool second_ring =
            idx_valid && (armor_num == 4) && (armor_idx == 1 || armor_idx == 3);

        const double plate_radius = second_ring ? target_->radius_2 : target_->radius_1;
        const double plate_dz = second_ring ? target_->dz : 0.0;
        const double plate_phase = idx_valid ? (armor_idx * 2.0 * M_PI / armor_num) : 0.0;

        auto predictArmor = [&](double T) {
            geometry_msgs::msg::Point p;
            if (armor_num == 1) {
                const double dt = state_age + T;
                p.x = target_->position.x + velocity.x * dt;
                p.y = target_->position.y + velocity.y * dt;
                p.z = target_->position.z + velocity.z * dt;
                return p;
            }
            if (!idx_valid || !std::isfinite(plate_radius) || plate_radius <= 0.0) {
                // 缺少几何信息时退回旧的线性外推
                p.x = selected_position.x + velocity.x * T;
                p.y = selected_position.y + velocity.y * T;
                p.z = selected_position.z + velocity.z * T;
                return p;
            }
            const double dt = state_age + T;
            const double theta = target_->yaw + plate_phase + target_->v_yaw * dt;
            p.x = target_->position.x + velocity.x * dt - plate_radius * std::cos(theta);
            p.y = target_->position.y + velocity.y * dt - plate_radius * std::sin(theta);
            p.z = target_->position.z + velocity.z * dt + plate_dz;
            return p;
        };

        double flight_time = horizontal / bullet_speed_;
        double total_lead_time = flight_time + external_delay_;
        geometry_msgs::msg::Point predicted;
        double yaw = 0.0;
        double pitch = 0.0;
        double dx = 0.0;
        double dy = 0.0;
        double dz = 0.0;
        double horizontal_distance = horizontal;

        for (int i = 0; i < max_iterations_; ++i) {
            predicted = predictArmor(total_lead_time);

            dx = predicted.x - muzzle.x;
            dy = predicted.y - muzzle.y;
            dz = predicted.z - muzzle.z;
            horizontal_distance = std::hypot(dx, dy);

            if (horizontal_distance < 1e-4) {
                publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
                return;
            }

            // 抛物线是否有解：顶点够不着就是真的打不到，直接判无效
            const double a_coef =
                gravity_ * horizontal_distance * horizontal_distance /
                (2.0 * bullet_speed_ * bullet_speed_);
            const double delta =
                horizontal_distance * horizontal_distance - 4.0 * a_coef * (a_coef + dz);
            if (delta < 0.0) {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), *this->get_clock(), 1000,
                    "aim_command: unsolvable trajectory, d=%.2f h=%.2f v=%.1f",
                    horizontal_distance, dz, bullet_speed_);
                publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
                return;
            }

            yaw = std::atan2(dy, dx);
            pitch = std::atan2(
                dz + 0.5 * gravity_ * flight_time * flight_time, horizontal_distance);

            const double cos_pitch = std::cos(pitch);
            if (std::abs(cos_pitch) < 1e-4) {
                publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
                return;
            }

            const double next_flight_time = horizontal_distance / (bullet_speed_ * cos_pitch);
            if (!std::isfinite(next_flight_time) || next_flight_time <= 0.0) {
                publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
                return;
            }

            if (std::abs(next_flight_time - flight_time) < 1e-5) {
                flight_time = next_flight_time;
                total_lead_time = flight_time + external_delay_;
                break;
            }
            flight_time = next_flight_time;
            total_lead_time = flight_time + external_delay_;
        }

        // 用收敛后的飞行时间再算一次，保证 predicted / yaw / pitch 三者一致
        predicted = predictArmor(total_lead_time);
        dx = predicted.x - muzzle.x;
        dy = predicted.y - muzzle.y;
        dz = predicted.z - muzzle.z;
        horizontal_distance = std::hypot(dx, dy);
        if (horizontal_distance < 1e-4) {
            publishInvalid(selected_->header, selected_->target_id, selected_->armor_index);
            return;
        }

        yaw = std::atan2(dy, dx);
        pitch = std::atan2(
            dz + 0.5 * gravity_ * flight_time * flight_time,
            horizontal_distance);

        auto_aim_interfaces::msg::AimCommand output;
        const double raw_yaw = yaw;
        const double raw_pitch = pitch;
        applyControlLimiter(yaw, pitch);

        output.header = selected_->header;
        output.header.stamp = this->now();
        output.valid = true;
        output.target_id = selected_->target_id;
        output.armor_index = selected_->armor_index;
        output.predicted_position = predicted;
        output.yaw = yaw;
        output.pitch = pitch;
        output.distance = std::sqrt(dx * dx + dy * dy + dz * dz);
        output.flight_time = flight_time;
        output.bullet_speed = bullet_speed_;
        publisher_->publish(output);

        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "aim_command: target=%s armor=%d yaw=%.4f->%.4f pitch=%.4f->%.4f "
            "t=%.3fs age=%.3fs",
            output.target_id.c_str(), output.armor_index,
            raw_yaw, output.yaw, raw_pitch, output.pitch,
            output.flight_time, state_age);
    }
};

}  // namespace aim_solver

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<aim_solver::aim_command>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
