#include <rclcpp/rclcpp.hpp>

#include "auto_aim_interfaces/msg/aim_command.hpp"
#include "auto_aim_interfaces/msg/fire_command.hpp"
#include "auto_aim_interfaces/msg/globalangle.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

using rclcpp::Node;

namespace aim_solver
{

class fire_control : public Node
{
    public:
    fire_control() : Node("fire_control")
    {
        yaw_tolerance_ = this->declare_parameter<double>("yaw_tolerance", 0.02);
        pitch_tolerance_ = this->declare_parameter<double>("pitch_tolerance", 0.02);

        // ---- sp_vision 风格的三条参数 ----
        // 距离超过 judge_distance 时用更宽的容差（远距离云台抖动更明显）
        judge_distance_ = this->declare_parameter<double>("judge_distance", 6.0);
        far_tolerance_ = this->declare_parameter<double>("far_tolerance", 0.05);
        auto_fire_ = this->declare_parameter<bool>("auto_fire", true);
        // 一次开火后至少间隔这么久才允许下一次（单位：秒）
        fire_cooldown_ = this->declare_parameter<double>("fire_cooldown", 0.10);

        stable_time_threshold_ = this->declare_parameter<double>("stable_time_threshold", 0.05);
        if (!std::isfinite(stable_time_threshold_) || stable_time_threshold_ < 0.0) {
            stable_time_threshold_ = 0.05;
        }
        aim_timeout_ = this->declare_parameter<double>("aim_timeout", 0.10);
        gimbal_timeout_ = this->declare_parameter<double>("gimbal_timeout", 0.10);
        gimbal_yaw_sign_ = this->declare_parameter<double>("gimbal_yaw_sign", 1.0);
        gimbal_pitch_sign_ = this->declare_parameter<double>("gimbal_pitch_sign", 1.0);

        publisher_ = this->create_publisher<auto_aim_interfaces::msg::FireCommand>(
            "/fire_control/fire_command", 10);
        aim_subscription_ = this->create_subscription<auto_aim_interfaces::msg::AimCommand>(
            "/aim_solver/aim_command", 10,
            std::bind(&fire_control::aimCallback, this, std::placeholders::_1));
        gimbal_subscription_ =
            this->create_subscription<auto_aim_interfaces::msg::Globalangle>(
            "/gimbal/global_angle", 10,
            std::bind(&fire_control::gimbalCallback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&fire_control::publishFireCommand, this));

        RCLCPP_INFO(
            this->get_logger(),
            "fire_control started: /aim_solver/aim_command + /gimbal/global_angle -> "
            "/fire_control/fire_command");
    }

    private:
    double yaw_tolerance_;
    double pitch_tolerance_;
    double judge_distance_;
    double far_tolerance_;
    bool auto_fire_;
    double fire_cooldown_;
    double stable_time_threshold_;
    double aim_timeout_;
    double gimbal_timeout_;
    double gimbal_yaw_sign_;
    double gimbal_pitch_sign_;

    auto_aim_interfaces::msg::AimCommand::SharedPtr aim_;
    auto_aim_interfaces::msg::Globalangle::SharedPtr gimbal_;

    bool has_aim_{false};
    bool has_gimbal_{false};
    rclcpp::Time last_aim_time_;
    rclcpp::Time last_gimbal_time_;

    bool aligned_{false};
    bool has_aligned_start_{false};
    bool fire_triggered_{false};
    rclcpp::Time aligned_start_time_;
    std::string selected_target_id_;
    int selected_armor_index_{-1};

    // sp_vision 判据用：上一帧的命令角
    bool has_last_command_{false};
    double last_command_yaw_{0.0};
    double last_command_pitch_{0.0};
    double last_trigger_time_{-1.0e9};

    rclcpp::Publisher<auto_aim_interfaces::msg::FireCommand>::SharedPtr publisher_;
    rclcpp::Subscription<auto_aim_interfaces::msg::AimCommand>::SharedPtr aim_subscription_;
    rclcpp::Subscription<auto_aim_interfaces::msg::Globalangle>::SharedPtr gimbal_subscription_;
    rclcpp::TimerBase::SharedPtr timer_;

    static double wrapAngle(double angle)
    {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    void aimCallback(const auto_aim_interfaces::msg::AimCommand::SharedPtr message)
    {
        aim_ = message;
        last_aim_time_ = this->now();
        has_aim_ = true;
    }

    void gimbalCallback(const auto_aim_interfaces::msg::Globalangle::SharedPtr message)
    {
        gimbal_ = message;
        last_gimbal_time_ = this->now();
        has_gimbal_ = true;
    }

    void resetAlignment()
    {
        aligned_ = false;
        has_aligned_start_ = false;
        fire_triggered_ = false;
        selected_target_id_.clear();
        selected_armor_index_ = -1;
        has_last_command_ = false;
    }

    void publishFireCommand()
    {
        auto_aim_interfaces::msg::FireCommand output;
        output.header.stamp = this->now();
        output.valid = false;

        if (!has_aim_ || !has_gimbal_ || !aim_ || !gimbal_) {
            publisher_->publish(output);
            return;
        }

        if (!aim_->header.frame_id.empty()) {
            output.header.frame_id = aim_->header.frame_id;
        }

        output.target_id = aim_->target_id;
        output.armor_index = aim_->armor_index;

        const double aim_age = (this->now() - last_aim_time_).seconds();
        const double gimbal_age = (this->now() - last_gimbal_time_).seconds();

        if (!aim_->valid || !gimbal_->valid ||
            !std::isfinite(aim_->yaw) || !std::isfinite(aim_->pitch) ||
            !std::isfinite(gimbal_->yaw) || !std::isfinite(gimbal_->pitch) ||
            aim_age > aim_timeout_ || gimbal_age > gimbal_timeout_)
        {
            resetAlignment();
            publisher_->publish(output);
            return;
        }

        output.valid = true;
        output.aim_command_age = aim_age;
        const double gimbal_yaw = gimbal_yaw_sign_ * gimbal_->yaw;
        const double gimbal_pitch = gimbal_pitch_sign_ * gimbal_->pitch;
        output.yaw_error = wrapAngle(aim_->yaw - gimbal_yaw);
        output.pitch_error = aim_->pitch - gimbal_pitch;

        if (aim_->target_id != selected_target_id_ ||
            aim_->armor_index != selected_armor_index_)
        {
            resetAlignment();
            selected_target_id_ = aim_->target_id;
            selected_armor_index_ = aim_->armor_index;
        }

        // ================= sp_vision 的三条判据 =================
        // ① 命令不能突变：目标跳变 / 跟踪抖动时不开火
        // ② 云台已经追上了"上一帧的命令"：说明云台跟得上、延迟可控
        // ③ 瞄准点有效（上面已经校验过 aim_->valid）
        const double tolerance =
            (aim_->distance > judge_distance_) ? far_tolerance_ : yaw_tolerance_;

        bool command_stable = true;
        bool gimbal_arrived = true;
        if (has_last_command_) {
            command_stable =
                std::abs(wrapAngle(aim_->yaw - last_command_yaw_)) < 2.0 * tolerance;
            gimbal_arrived =
                std::abs(wrapAngle(gimbal_yaw - last_command_yaw_)) < tolerance;
        }
        const bool pitch_ok = std::abs(output.pitch_error) <= pitch_tolerance_;

        const bool aligned_now =
            command_stable && gimbal_arrived && pitch_ok &&
            std::abs(output.yaw_error) <= tolerance;

        // 所有开火条件同时成立才开始累计稳定时间。
        if (aligned_now) {
            if (!aligned_) {
                aligned_ = true;
                aligned_start_time_ = this->now();
            }
            output.stable_time = (this->now() - aligned_start_time_).seconds();
        } else {
            aligned_ = false;
            output.stable_time = 0.0;
        }

        // 必须连续稳定达到阈值后才允许开火，避免单周期误差碰巧合格即触发。
        const bool stable_enough = output.stable_time >= stable_time_threshold_;
        output.fire_allowed = auto_fire_ && aligned_now && stable_enough;

        // 上升沿触发 + 冷却，供 sendmsg 当脉冲用
        const double now_s = this->now().seconds();
        if (output.fire_allowed && !fire_triggered_ &&
            (now_s - last_trigger_time_) >= fire_cooldown_)
        {
            output.fire_trigger = true;
            fire_triggered_ = true;
            last_trigger_time_ = now_s;
        }
        if (!output.fire_allowed) {
            fire_triggered_ = false;
        }

        // 记录本帧命令，作为下一帧的基准
        last_command_yaw_ = aim_->yaw;
        last_command_pitch_ = aim_->pitch;
        has_last_command_ = true;

        publisher_->publish(output);
    }
};

}  // namespace aim_solver

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<aim_solver::fire_control>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
