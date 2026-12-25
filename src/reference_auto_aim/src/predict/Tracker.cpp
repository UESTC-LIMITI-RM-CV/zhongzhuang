/**
 * @file Tracker.cpp
 * @brief 目标跟踪器实现 - 多模型自适应跟踪算法的具体实现
 * @author Cao Jingyan
 * @date 2025/11/21
 * 
 * 实现功能：
 * 1. 多滤波器初始化和参数设置
 * 2. 跟踪状态机逻辑
 * 3. 模型自适应切换策略
 * 4. 异常检测和恢复机制
 */

#include "Tracker.hpp"
#include <algorithm>

namespace predict 
{
    /**
     * @brief 构造函数 - 初始化跟踪器的所有组件
     * @param debug_ 调试模式标志
     * @param adjust_ 参数调整模式标志
     * @details 设置初始状态，初始化滤波器，配置参数调整界面（如果需要）
     */
    Tracker::Tracker()
    : last_tp(std::chrono::high_resolution_clock::now()),
      detecting_counter(0),
      temp_lost_counter(0),
      yaw_speed_diverge_counter(0),
      rotate_counter(0)
    {
        // 初始化目标状态
        target_init();

        // 初始化装甲板模型的卡尔曼滤波器组
        armor_state_kf_init();
        
        // 初始化整车模型的扩展卡尔曼滤波器
        whole_state_ekf_init();
    }

    void Tracker::set_debug(bool debug_)
    {
        debug = debug_;
    }

    void Tracker::set_adjust(bool adjust_, int tracker_index)
    {
        adjust = adjust_;

        if (adjust) {
            parameter_adjustor_init(tracker_index);
        }
    }

    void Tracker::set_force_both_model(bool force)
    {
        if (force_both_model && !force) {
            vehicle_center_fixed = false;
            target.vehicle_center_fixed = false;
            fixed_center_candidates.clear();
            fixed_vehicle_center.setZero();
        }
        force_both_model = force;
    }

    /**
     * @brief 重置目标跟踪 - 用新检测到的目标重新初始化跟踪器
     * @param measurement 新的观测值 [y, x, z, yaw]
     * @param tp 当前时间戳
     * @return 重置后的目标状态引用
     * @details 重置所有滤波器状态，进入检测阶段
     */
    const Target& Tracker::reset_target(const Eigen::Matrix<double, 4, 1> &measurement, TP &tp)
    {
        // 新目标状态对应当前观测时刻，避免把建轨前等待时间计入下一帧 dt。
        last_tp = tp;

        // 保存新的观测值
        target.tracked_measurement = measurement;

        // 重置所有滤波器到初始状态
        reset_whole_state_ekf();
        reset_yaw_kf();
        reset_armor_x_kf();
        reset_armor_y_kf();
        reset_armor_z_kf();

        // 进入检测阶段
        detecting_counter++;
        target.predictor_state = TrackingState::DETECTING;

        // 初始使用装甲板模型
        target.updating_model_type = UpdatingModelType::ARMOR_MODEL;
        pending_model_type = UpdatingModelType::ARMOR_MODEL;
        model_mode_hold_time = 0.0;
        pending_model_time = 0.0;

        rotate_counter = 0;
        temp_lost_counter = 0;
        confirmed_armor_id = 0;
        pending_armor_id = -1;
        pending_armor_id_count = 0;
        target.vehicle_model_trust = false;

        return target;
    }

    /**
     * @brief 获取当前目标状态
     * @return 目标状态结构体的常引用
     */
    const Target& Tracker::get_target()
    {
        return target;
    }

    double Tracker::predicted_measurement_phase(const TP &tp)
    {
        if (!target.tracked_state.allFinite())
            return std::numeric_limits<double>::quiet_NaN();

        const double elapsed = std::clamp(
            duration<double>(tp - last_tp).count(), 0.0, 0.2);
        return mathutils::limit_rad(
            target.tracked_state(6, 0) +
            target.tracked_state(7, 0) * elapsed +
            confirmed_armor_id * M_PI_2);
    }

    int Tracker::get_confirmed_armor_id() const
    {
        return confirmed_armor_id;
    }

    Eigen::Vector3d Tracker::predicted_armor_world_position(int id) const
    {
        const double phase =
            target.tracked_state(6, 0) + id * M_PI_2;
        return {
            target.tracked_state(2, 0) -
                fixed_armor_radius * std::sin(phase),
            target.tracked_state(0, 0) -
                fixed_armor_radius * std::cos(phase),
            target.tracked_state(4, 0)};
    }

    /**
     * @brief 执行目标跟踪更新 - 核心跟踪算法
     * @param measurement 当前观测值 [y, x, z, yaw]
     * @param secondary_measurement 当前备选观测值 [y, x, z, yaw]
     * @param same_id_armor_count 检测到的同ID装甲板数量
     * @param tp 当前时间戳
     * @param attitude_yaw 机器人当前姿态偏航角
     * @return 更新后的目标状态引用
     * @details 执行完整的跟踪流程：预测、更新、模型选择、异常检测
     */
    const Target& Tracker::track(const Eigen::Matrix<double, 4, 1> &measurement, const Eigen::Matrix<double, 4, 1> &secondary_measurement, const int same_id_armor_count,
                                    const int tag_id, const TP &tp, const double attitude_yaw,
                                    const bool edge_transition_hint)
    {
        // 注意：以下逻辑都是针对单个车辆的跟踪

        // 计算时间间隔
        dt = duration_cast<microseconds>(tp - last_tp).count() / 1e6;

        // 计算位置变化用于判断装甲板是否跳变
        Eigen::Matrix<double, 3, 1> measured_pw(target.tracked_measurement(1, 0), target.tracked_measurement(0, 0), target.tracked_measurement(2, 0));
        Eigen::Matrix<double, 3, 1> tracked_pw(measurement(1, 0), measurement(0, 0), measurement(2, 0));
        double min_position_diff = (measured_pw - tracked_pw).norm();
        
        // === 扩展卡尔曼滤波预测步骤 ===
        target.tracked_state = whole_state_ekf.predict();
        if (vehicle_center_fixed) {
            enforce_fixed_vehicle_center();
        }

        // 先用预测状态检查当前观测。合法换板需要连续确认；已经确认的
        // 装甲板如果相位突然偏离预测，则本帧不进入任何滤波器。
        int matched_armor_id = confirmed_armor_id;
        bool measurement_valid = same_id_armor_count > 0;
        if (measurement_valid) {
            measurement_valid = validate_armor_measurement(
                measurement, matched_armor_id,
                edge_transition_hint);
        }
        else {
            pending_armor_id = -1;
            pending_armor_id_count = 0;
        }
        if (measurement_valid) {
            target.tracked_measurement = measurement;
            target.tracked_measurement(3, 0) =
                mathutils::limit_rad(target.tracked_measurement(3, 0));
        }

        const int valid_measurement_count =
            measurement_valid ? same_id_armor_count : 0;
        const double predicted_yaw_rate = target.tracked_state(7, 0);

        // 前哨站使用专用状态约束
        if (tag_id == 8 && !vehicle_center_fixed) {
            if (abs(target.tracked_state(7, 0)) > outpost_fix_yaw_speed_threshold) {
                target.tracked_state(7, 0) = target.tracked_state(7, 0) > 0 ? outpost_yaw_speed : -outpost_yaw_speed;
            }

            target.tracked_state(8, 0) = outpost_r;
            target.tracked_state(9, 0) = 0.0;

            // 前哨站使用固定的过程噪声参数
            p_coord = 1e2;
            p_yaw = 1e1;
        }
        else {
            p_coord = 1e2;
            p_yaw = 4e2;
        }

        if (debug) {
            std::cout << "dt: " << dt << std::endl;
            std::cout << "[predict] predict" << std::endl;
        }

        // 更新跟踪器状态机
        update_tracker_state(
            same_id_armor_count,
            measurement_valid);

        // === 偏航角卡尔曼滤波更新 ===
        // 用于模型选择
        if (adjust) {
            update_parameter();
        }

        if (measurement_valid) {
            if (min_position_diff < same_position_threshold) {
                target.yaw_measurement << target.tracked_measurement(3, 0);
                target.yaw_state = yaw_kf.update(target.yaw_measurement); 
            }
            else {
                // A position jump usually means the tracked plate changed.
                // Do not reset yaw speed to zero; hold the current yaw
                // estimate so model selection is not forced down to
                // ARMOR_MODEL for a single board transition.

                if (debug)
                    std::cout << "[predict] armor jump: hold yaw kf velocity" << std::endl;
            }
        }

        // === 模型选择策略 ===
        tracker_model_select();

        // 第三策略下使用连续稳定观测锁定一次车心；锁定后只更新 yaw。
        if (force_both_model && measurement_valid &&
            target.predictor_state == TrackingState::TRACKING &&
            !vehicle_center_fixed) {
            try_lock_fixed_vehicle_center(target.tracked_measurement);
        }
        if (vehicle_center_fixed) {
            enforce_fixed_vehicle_center();
        }

        // target.updating_model_type = UpdatingModelType::ARMOR_MODEL;
        // target.updating_model_type = UpdatingModelType::VEHICLE_MODEL;
        
        // === 装甲板模型更新 (x, y, z坐标) ===
        // 使用白噪声运动模型
        if (measurement_valid) {
            if (target.updating_model_type != UpdatingModelType::VEHICLE_MODEL) {
                if (min_position_diff < same_position_threshold) {
                    target.armor_y_measurement << target.tracked_measurement(0, 0);
                    target.armor_y_state = armor_y_kf.update(target.armor_y_measurement); 

                    target.armor_x_measurement << target.tracked_measurement(1, 0);
                    target.armor_x_state = armor_x_kf.update(target.armor_x_measurement); 

                    target.armor_z_measurement << target.tracked_measurement(2, 0);
                    target.armor_z_state = armor_z_kf.update(target.armor_z_measurement); 

                    if (debug)
                        std::cout << "[predictor] kf update" << std::endl;
                }
                else {
                    // 位置跳变，重置装甲板模型滤波器
                    reset_armor_y_kf();
                    reset_armor_x_kf();
                    reset_armor_z_kf();

                    if (debug)
                        std::cout << "[predict] armor state kf reset" << std::endl;
                }
            }
            else {
                // 仅使用整车模型时，重置装甲板模型滤波器
                reset_armor_y_kf();
                reset_armor_x_kf();
                reset_armor_z_kf();

                if (debug)
                    std::cout << "[predict] vehicle model update only" << std::endl;
            }
        }
        else {
            if (debug)
                std::cout << "[predict] no same id armor" << std::endl;
        }

        // === 整车模型更新 ===
        if (measurement_valid) {
            if (target.updating_model_type != UpdatingModelType::ARMOR_MODEL) {
                if (valid_measurement_count == 1) {
                    target.tracked_state = whole_state_ekf.update(
                        target.tracked_measurement, matched_armor_id);
                }
                else if (valid_measurement_count == 2) {
                    target.tracked_state = whole_state_ekf.update(
                        target.tracked_measurement, matched_armor_id);
                }

                if (min_position_diff > same_position_threshold) {
                    // 装甲板跳变处理
                    // 切换装甲板计数器          
                    target.ab_counter = 1 - target.ab_counter;

                    if (rotate_counter < least_rotate_count) {
                        rotate_counter++;
                    }

                    if (rotate_counter < least_rotate_count) {
                        target.vehicle_model_trust = false;
                    }
                    else {
                        target.vehicle_model_trust = true;
                    }

                    if (debug)
                        std::cout << "[predict] armor jump" << std::endl;
                }


                if (debug)
                    std::cout << "[predict] ekf update" << std::endl;

                // 限制旋转半径在合理范围内
                radium_limit();

                // 正常旋转每帧不会让角速度瞬间改变 1.5 rad/s 以上。
                // 相位门控之外再限制单帧修正，避免协方差放大的情况下
                // 一次观测把 yaw_rate 带离连续轨迹。
                const double rate_update =
                    target.tracked_state(7, 0) - predicted_yaw_rate;
                if (std::abs(rate_update) >
                    max_yaw_rate_update_step) {
                    target.tracked_state(7, 0) =
                        predicted_yaw_rate +
                        std::copysign(
                            max_yaw_rate_update_step, rate_update);
                    whole_state_ekf.reset(target.tracked_state);
                    if (debug) {
                        std::cout
                            << "[predict] clamp yaw rate update: "
                            << rate_update << " -> "
                            << max_yaw_rate_update_step << std::endl;
                    }
                }

                // 应用输出阶段的前哨站参数
                if (tag_id == 0 && !vehicle_center_fixed) {
                    if (abs(target.tracked_state(7, 0)) > outpost_fix_yaw_speed_threshold) {
                        target.tracked_state(7, 0) = target.tracked_state(7, 0) > 0 ? outpost_yaw_speed : -outpost_yaw_speed;
                    }
                    target.tracked_state(8, 0) = outpost_r;
                    target.tracked_state(9, 0) = 0.0;
                }

            }
            else {
                // 仅使用装甲板模型时，重置整车模型
                reset_whole_state_ekf();

                if (debug)
                    std::cout << "[predict] armor model update only" << std::endl;
            }
        }
        else {
            if (debug)
                std::cout << "[predict] no same id armor" << std::endl;
        }

        // PnP 更新完成后再次投影到固定车心约束，确保车心、速度和固定几何
        // 参数不会被本帧观测或数值误差改回可变状态。
        if (vehicle_center_fixed) {
            enforce_fixed_vehicle_center();
        }

        // 更新时间戳
        last_tp = tp;

        return target;
    }

    Eigen::Vector3d Tracker::h_armor_xyz(const Eigen::VectorXd & x, int id)
    {
        auto angle = mathutils::limit_rad(x[6] + id * M_PI_2);
        auto use_l_h = id == 1 || id == 3;

        auto r = (use_l_h) ? x[8] + x[9] : x[8];
        auto armor_x = x[0] - r * std::cos(angle);
        auto armor_y = x[2] - r * std::sin(angle);
        auto armor_z = (use_l_h) ? x[4] + x[10] : x[4];

        return {armor_x, armor_y, armor_z};
    }

    std::vector<Eigen::Vector4d> Tracker::armor_xyza_list()
    {
        std::vector<Eigen::Vector4d> _armor_xyza_list;

        for (int i = 0; i < 4; i++) {
            auto angle = mathutils::limit_rad(target.tracked_state(6, 0) + i * M_PI_2);
            Eigen::Vector3d xyz = h_armor_xyz(target.tracked_state, i);
            _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
        }
        return _armor_xyza_list;
    }

    int Tracker::match_armor_id(const Eigen::Matrix<double, 4, 1> &measurement)
    {
        const Eigen::Matrix<double, 3, 1> measured_position(
            measurement(1, 0), measurement(0, 0),
            measurement(2, 0));
        constexpr double max_position_residual = 0.18;
        Eigen::Matrix<double, 4, 1> scores =
            Eigen::Matrix<double, 4, 1>::Constant(
                std::numeric_limits<double>::infinity());

        for (int id = 0; id < 4; ++id) {
            const double phase =
                target.tracked_state(6, 0) + id * M_PI_2;
            const Eigen::Matrix<double, 3, 1> predicted_position(
                target.tracked_state(2, 0) -
                    fixed_armor_radius * std::sin(phase),
                target.tracked_state(0, 0) -
                    fixed_armor_radius * std::cos(phase),
                target.tracked_state(4, 0));
            const double position_residual =
                (measured_position - predicted_position).norm();
            if (!std::isfinite(position_residual) ||
                position_residual > max_position_residual) {
                continue;
            }

            const double phase_residual =
                mathutils::limit_rad(
                    measurement(3, 0) - phase);
            // 位置是板号的主要依据。角度只作为同一位置附近的辅助项，
            // 防止镜像法向量翻转把板号推到对面装甲板。
            scores(id) =
                position_residual * position_residual +
                0.25 * std::pow(
                    fixed_armor_radius * phase_residual, 2.0);
        }

        int best_id = 0;
        double best_score =
            std::numeric_limits<double>::infinity();
        for (int id = 0; id < 4; ++id) {
            if (scores(id) < best_score) {
                best_score = scores(id);
                best_id = id;
            }
        }

        // 给已经确认的板号一个小幅优先权。真正的换板需要新板号
        // 连续出现，由 validate_armor_measurement() 最终确认。
        if (confirmed_armor_id >= 0 &&
            confirmed_armor_id < 4 &&
            std::isfinite(best_score) &&
            std::isfinite(scores(confirmed_armor_id)) &&
            scores(confirmed_armor_id) <=
                best_score * 1.15 + 0.0025) {
            return confirmed_armor_id;
        }
        if (!std::isfinite(best_score))
            return -1;
        return best_id;
    }

    bool Tracker::validate_armor_measurement(
        const Eigen::Matrix<double, 4, 1> &measurement,
        int &armor_id,
        const bool edge_transition_hint)
    {
        const int candidate_id = match_armor_id(measurement);
        if (candidate_id < 0 || candidate_id >= 4) {
            pending_armor_id = -1;
            pending_armor_id_count = 0;
            return false;
        }
        if (candidate_id != confirmed_armor_id) {
            if (pending_armor_id == candidate_id) {
                pending_armor_id_count++;
            }
            else {
                pending_armor_id = candidate_id;
                pending_armor_id_count = 1;
            }

            const int required_confirm_count =
                edge_transition_hint
                    ? edge_armor_switch_confirm_count
                    : armor_switch_confirm_count;
            if (pending_armor_id_count <
                required_confirm_count) {
                if (debug) {
                    std::cout
                        << "[predict] armor switch pending "
                        << confirmed_armor_id << " -> "
                        << candidate_id << " ("
                        << pending_armor_id_count << "/"
                        << required_confirm_count
                        << (edge_transition_hint ? ", edge" : "")
                        << ")" << std::endl;
                }
                return false;
            }
            confirmed_armor_id = candidate_id;
            pending_armor_id = -1;
            pending_armor_id_count = 0;
        }
        else {
            pending_armor_id = -1;
            pending_armor_id_count = 0;
        }

        const double predicted_phase =
            target.tracked_state(6, 0) +
            confirmed_armor_id * M_PI_2;
        const double phase_innovation = std::abs(
            mathutils::limit_rad(
                measurement(3, 0) - predicted_phase));
        armor_id = confirmed_armor_id;
        if (!std::isfinite(phase_innovation) ||
            phase_innovation > max_phase_innovation) {
            if (debug) {
                std::cout
                    << "[predict] reject PnP phase, innovation="
                    << phase_innovation << std::endl;
            }
            return false;
        }
        return true;
    }

    /**
     * @brief 获取当前跟踪状态
     * @return 跟踪器状态枚举值
     */
    TrackingState Tracker::get_tracker_state()
    {
        return target.predictor_state;
    }

    /**
     * @brief 初始化目标状态参数
     * @details 设置目标的初始状态和默认参数
     */
    void Tracker::target_init()
    {
        target.predictor_state = TrackingState::IDLE;
        target.updating_model_type = UpdatingModelType::ARMOR_MODEL;
        target.ab_counter = 0;
        target.vehicle_model_trust = false;
        target.vehicle_center_fixed = false;

        target.tracked_state.setZero();
        target.tracked_measurement.setZero();
        target.estimated_armor_m.setZero();

        target.yaw_state.setZero();
        target.yaw_measurement.setZero();
        target.armor_x_state.setZero();
        target.armor_x_measurement.setZero();
        target.armor_y_state.setZero();
        target.armor_y_measurement.setZero();
        target.armor_z_state.setZero();
        target.armor_z_measurement.setZero();

        target.another_r = fixed_armor_radius;
        target.dz = 0.0;

        target.tracked_armor = bbox_t{};
        target.tracked_armor.confidence = 0.0f;
        target.tracked_armor.color_id = 0;
        target.tracked_armor.tag_id = 0;
        target.tracked_armor.source = DetectionSource::NEURAL_NETWORK;
        for (auto &pt : target.tracked_armor.pts) {
            pt = cv::Point2f(0.0f, 0.0f);
        }
    }

    /**
     * @brief 初始化装甲板模型卡尔曼滤波器组
     * @details 设置四个独立的2D卡尔曼滤波器：偏航角、X坐标、Y坐标、Z坐标
     *          每个滤波器使用位置-速度模型，状态为 [位置, 速度]
     */
    void Tracker::armor_state_kf_init()
    {
        // === 偏航角卡尔曼滤波器初始化 ===
        auto yaw_update_A = [this](const Eigen::Matrix<double, 2, 1> & x) {
            Eigen::Matrix<double, 2, 2> A;

            A << 1,   dt,
                 0,   1;

            return A;
        };

        auto yaw_update_H = [this](const Eigen::Matrix<double, 1, 1> & z) {
            Eigen::Matrix<double, 1, 2> H;

            H << 1,
                 0;

            return H;
        };

        auto yaw_update_Q = [this](const Eigen::Matrix<double, 2, 1> & x) {
            Eigen::Matrix<double, 2, 2> Q;
            // 连续白噪声加速度模型的离散化过程噪声协方差
            Q << pow(dt, 4)/4*q_kf_yaw, pow(dt, 3)/2*q_kf_yaw,
                 pow(dt, 3)/2*q_kf_yaw, pow(dt, 2)*q_kf_yaw;
            return Q;
        };

        auto yaw_update_R = [this](const Eigen::Matrix<double, 1, 1> & z) {
            Eigen::Matrix<double, 1, 1> R;

            R << r_yaw;

            return R;
        };

        yaw_kf = filter_2d(yaw_update_A, yaw_update_H, yaw_update_Q, yaw_update_R, 
                           Eigen::Matrix<double, 2, 2>::Zero(), Eigen::Matrix<double, 2, 1>::Zero());

        // === Y坐标卡尔曼滤波器初始化 ===
        auto y_update_A = [this](const Eigen::Matrix<double, 2, 1> & x) {
            Eigen::Matrix<double, 2, 2> A;


            A << 1,   dt,
                 0,   1;

            return A;
        };

        auto y_update_H = [this](const Eigen::Matrix<double, 1, 1> & z) {
            Eigen::Matrix<double, 1, 2> H;

            H << 1,
                 0;

            return H;
        };

        auto y_update_Q = [this](const Eigen::Matrix<double, 2, 1> & x) {
            Eigen::Matrix<double, 2, 2> Q;
            Q << pow(dt, 4)/4*q_kf_y, pow(dt, 3)/2*q_kf_y,
                 pow(dt, 3)/2*q_kf_y, pow(dt, 2)*q_kf_y;
            return Q;
        };

        auto y_update_R = [this](const Eigen::Matrix<double, 1, 1> & z) {
            Eigen::Matrix<double, 1, 1> R;

            R << r_ycoord;

            return R;
        };

        armor_y_kf = filter_2d(y_update_A, y_update_H, y_update_Q, y_update_R, 
                               Eigen::Matrix<double, 2, 2>::Zero(), Eigen::Matrix<double, 2, 1>::Zero());

        // === X坐标卡尔曼滤波器初始化 ===
        auto x_update_A = [this](const Eigen::Matrix<double, 2, 1> & x) {
            Eigen::Matrix<double, 2, 2> A;
            A << 1,   dt,
                 0,   1;
            return A;
        };

        auto x_update_H = [this](const Eigen::Matrix<double, 1, 1> & z) {
            Eigen::Matrix<double, 1, 2> H;

            H << 1,
                 0;

            return H;
        };

        auto x_update_Q = [this](const Eigen::Matrix<double, 2, 1> & x) {
            Eigen::Matrix<double, 2, 2> Q;

            Q << pow(dt, 4)/4*q_kf_x, pow(dt, 3)/2*q_kf_x,
                 pow(dt, 3)/2*q_kf_x, pow(dt, 2)*q_kf_x;

            return Q;
        };

        auto x_update_R = [this](const Eigen::Matrix<double, 1, 1> & z) {
            Eigen::Matrix<double, 1, 1> R;
            R << r_xcoord;  // X坐标观测噪声方差
            return R;
        };

        armor_x_kf = filter_2d(x_update_A, x_update_H, x_update_Q, x_update_R, 
                               Eigen::Matrix<double, 2, 2>::Zero(), Eigen::Matrix<double, 2, 1>::Zero());

        // === Z坐标卡尔曼滤波器初始化 ===
        auto z_update_A = [this](const Eigen::Matrix<double, 2, 1> & x) {
            Eigen::Matrix<double, 2, 2> A;
            A << 1,   dt,
                 0,   1;
            return A;
        };

        auto z_update_H = [this](const Eigen::Matrix<double, 1, 1> & z) {
            Eigen::Matrix<double, 1, 2> H;
            H << 1, 0;
            return H;
        };

        auto z_update_Q = [this](const Eigen::Matrix<double, 2, 1> & x) {
            Eigen::Matrix<double, 2, 2> Q;
            Q << pow(dt, 4)/4*q_kf_z, pow(dt, 3)/2*q_kf_z,
                 pow(dt, 3)/2*q_kf_z, pow(dt, 2)*q_kf_z;
            return Q;
        };

        auto z_update_R = [this](const Eigen::Matrix<double, 1, 1> & z) {
            Eigen::Matrix<double, 1, 1> R;
            R << r_zcoord;  // Z坐标观测噪声方差
            return R;
        };

        armor_z_kf = filter_2d(z_update_A, z_update_H, z_update_Q, z_update_R, 
                               Eigen::Matrix<double, 2, 2>::Zero(), Eigen::Matrix<double, 2, 1>::Zero());
    }

    /**
     * @brief 初始化整车状态扩展卡尔曼滤波器
     * @details 设置9维状态向量的EKF：[y, vy, x, vx, z, vz, yaw, vyaw, r]
     *          观测向量为4维：[y, x, z, yaw] (装甲板位置和朝向)
     */
    void Tracker::whole_state_ekf_init()
    {
        // === 状态转移函数 ===
        // 状态: y, vy, x, vx, z, vz, yaw, vyaw, r, l, h
        // 观测: y, x, z, yaw
        auto f_ = [this](const Eigen::Matrix<double, 11, 1> & x) {
            Eigen::Matrix<double, 11, 1> x_pri = x;
            // 积分更新位置和角度
            x_pri(0, 0) += x(1, 0) * dt;  // y = y + vy * dt
            x_pri(2, 0) += x(3, 0) * dt;  // x = x + vx * dt
            x_pri(4, 0) += x(5, 0) * dt;  // z = z + vz * dt
            x_pri(6, 0) += x(7, 0) * dt;  // yaw = yaw + vyaw * dt
            x_pri(6, 0) = mathutils::limit_rad(x_pri(6, 0)); // 限制yaw在[-π, π]范围内

            return x_pri;
        };

        // === 状态转移雅可比矩阵 ===
        auto cal_F_ = [this](const Eigen::Matrix<double, 11, 1> & x) {
            Eigen::Matrix<double, 11, 11> F;
            F << 1,   dt, 0,   0,   0,   0,   0,   0,   0,  0,  0,
                 0,   1,   0,   0,   0,   0,   0,   0,   0, 0,  0,
                 0,   0,   1,   dt, 0,   0,   0,   0,   0,  0,  0,
                 0,   0,   0,   1,   0,   0,   0,   0,   0, 0,  0,
                 0,   0,   0,   0,   1,   dt, 0,   0,   0,  0,  0,
                 0,   0,   0,   0,   0,   1,   0,   0,   0, 0,  0,
                 0,   0,   0,   0,   0,   0,   1,   dt, 0,  0,  0,
                 0,   0,   0,   0,   0,   0,   0,   1,   0, 0,  0,
                 0,   0,   0,   0,   0,   0,   0,   0,   1, 0,  0,
                 0,   0,   0,   0,   0,   0,   0,   0,   0, 1,  0,
                 0,   0,   0,   0,   0,   0,   0,   0,   0, 0,  1;
            return F;
        };

        // === 观测函数 ===
        // 从车辆中心状态计算装甲板位置
        auto h_ = [](const Eigen::Matrix<double, 11, 1> & x, const int id) {
            Eigen::Matrix<double, 4, 1> z;

            auto angle = mathutils::limit_rad(x(6, 0) + id * M_PI_2);
            auto is_another_r = id == 1 || id == 3;
            auto r = is_another_r ? x(8, 0) + x(9, 0) : x(8, 0);

            z(0, 0) = x(0, 0) - r * cos(angle);  // ya = yc - r * cos(yaw)
            z(1, 0) = x(2, 0) - r * sin(angle);  // xa = xc - r * sin(yaw)
            z(2, 0) = is_another_r ? x(4, 0) + x(10, 0) : x(4, 0);  // za = zc
            z(3, 0) = angle;                            // yaw_a = yaw_c
            return z;
        };

        // === 观测雅可比矩阵 ===
        auto cal_H_ = [](const Eigen::Matrix<double, 11, 1> & x, const int id) {
            auto angle = mathutils::limit_rad(x(6, 0) + id * M_PI_2);

            auto is_another_r = id == 1 || id == 3;
            auto r = is_another_r ? x(8, 0) + x(9, 0) : x(8, 0);

            Eigen::Matrix<double, 4, 11> H;
            // r (8), radius difference (9) and height difference (10) are
            // fixed geometry. Keep their Jacobian columns zero so the Kalman
            // gain cannot correct them through state covariance.
            H << 1,   0,   0,   0,   0,   0,   r*sin(angle), 0,   0,  0,  0,
                 0,   0,   1,   0,   0,   0,   -r*cos(angle),0,   0,  0,  0,
                 0,   0,   0,   0,   1,   0,   0,                    0,   0,  0,  0,
                 0,   0,   0,   0,   0,   0,   1,                    0,   0,  0,  0;
            return H;
        };

        // === 过程噪声协方差矩阵 ===
        auto update_Q_ = [this](const Eigen::Matrix<double, 11, 1> & x) {
            Eigen::Matrix<double, 11, 11> Q;
            // 连续白噪声加速度模型
            double q_x_x = pow(dt, 4) / 4 * p_coord, q_x_vx = pow(dt, 3) / 2 * p_coord, q_vx_vx = pow(dt, 2) * p_coord;
            double q_y_y = pow(dt, 4) / 4 * p_yaw, q_y_vy = pow(dt, 3) / 2 * p_yaw, q_vy_vy = pow(dt, 2) * p_yaw;

            Q << q_x_x,  q_x_vx, 0,      0,      0,      0,      0,      0,      0, 0,  0,  
                 q_x_vx, q_vx_vx,0,      0,      0,      0,      0,      0,      0, 0,  0,  
                 0,      0,      q_x_x,  q_x_vx, 0,      0,      0,      0,      0, 0,  0,  
                 0,      0,      q_x_vx, q_vx_vx,0,      0,      0,      0,      0, 0,  0,  
                 0,      0,      0,      0,      q_x_x,  q_x_vx, 0,      0,      0, 0,  0,  
                 0,      0,      0,      0,      q_x_vx, q_vx_vx,0,      0,      0, 0,  0,  
                 0,      0,      0,      0,      0,      0,      q_y_y,  q_y_vy, 0, 0,  0,  
                 0,      0,      0,      0,      0,      0,      q_y_vy, q_vy_vy,0, 0,  0,  
                 0,      0,      0,      0,      0,      0,      0,      0,      0, 0,  0,
                 0,      0,      0,      0,      0,      0,      0,      0,      0, 0,  0,
                 0,      0,      0,      0,      0,      0,      0,      0,      0, 0,  0;
            return Q;
        };

        // === 观测噪声协方差矩阵 R 更新 (基于球坐标系 YPD + Yaw 物理模型) ===
        auto update_R_ = [this](const Eigen::Matrix<double, 4, 1> & measurement) {
            Eigen::Matrix<double, 4, 4> R = Eigen::Matrix<double, 4, 4>::Zero();

            // 1. 解析观测值 [y, x, z, yaw]
            double meas_y = measurement(0, 0);
            double meas_x = measurement(1, 0);
            double meas_z = measurement(2, 0);

            // 2. 计算距离信息
            // 平面距离 (用于构建旋转矩阵基向量)
            double dist_xy_sq = meas_y * meas_y + meas_x * meas_x;
            double dist_xy = std::sqrt(dist_xy_sq);
            
            // 三维欧氏距离 (用于计算由于角度抖动产生的弧长误差)
            double dist_3d = std::sqrt(dist_xy_sq + meas_z * meas_z);

            // 极近距离保护 (防止除零)
            if (dist_xy < 0.1) dist_xy = 0.1;
            if (dist_3d < 0.1) dist_3d = 0.1;

            // 3. 构建平面旋转基向量 (仅在XY平面旋转)
            // u_r: 径向单位向量 (指向目标)
            Eigen::Vector2d u_radial(meas_y / dist_xy, meas_x / dist_xy);
            // u_t: 切向单位向量 (垂直于指向，即图像水平方向)
            Eigen::Vector2d u_tangent(-meas_x / dist_xy, meas_y / dist_xy);

            // 4. === YPD 物理模型核心转换 ===
            
            // A. [Yaw/Azimuth] 方位角标准差 -> 水平切向空间标准差
            // 物理含义: 相机水平方向像素抖动导致的空间位置误差
            // 公式: Arc = r * theta
            double sigma_pos_tangent = dist_3d * std_dev_azi_angle; 

            // B. [Pitch] 俯仰角标准差 -> 垂直(Z轴)空间标准差
            // 物理含义: 相机垂直方向像素抖动导致的高度测量误差
            double sigma_pos_z = dist_3d * std_dev_ele_angle;

            // C. [Distance] 深度测量标准差 -> 径向空间标准差
            // 物理含义: 视觉算法估算深度的不确定性
            // 注意: 视觉深度的误差通常随距离增加 (线性或平方)，这里采用线性模型
            double sigma_pos_radial = dist_3d * std_dev_dist_coeff;

            // D. [Target Yaw] 目标偏航角标准差 (常数)
            double sigma_yaw = std_dev_tgt_yaw;

            // 5. 构建协方差矩阵
            // 使用基向量外积构建 XY 平面的各向异性噪声
            Eigen::Matrix2d R_pos_xy = 
                std::pow(sigma_pos_radial, 2) * (u_radial * u_radial.transpose()) +
                std::pow(sigma_pos_tangent, 2) * (u_tangent * u_tangent.transpose());

            // 填入 R 矩阵
            R.block<2, 2>(0, 0) = R_pos_xy;
            R(2, 2) = std::pow(sigma_pos_z, 2); // Z轴独立处理 (近似垂直切向)
            R(3, 3) = std::pow(sigma_yaw, 2);   // 目标Yaw独立

            return R;
        };

        // === 初始状态协方差和状态向量 ===
        Eigen::Matrix<double, 11, 11> P0;
        P0 = Eigen::Matrix<double, 11, 11>::Identity();

        Eigen::Matrix<double, 11, 1> X0;
        X0.setZero();
        X0(8, 0) = fixed_armor_radius;

        // === 状态加法函数 ===
        auto x_add_ = [](const Eigen::Matrix<double, 11, 1> & x1, const Eigen::Matrix<double, 11, 1> & x2) {
            Eigen::Matrix<double, 11, 1> res;
            res = x1 + x2;
            res(6, 0) = mathutils::limit_rad(res(6, 0));  // 归一化 Yaw 角到 [-PI, PI]
            return res;
        };

        // === 状态减法函数（关键：处理 Yaw 角周期性）===
        // 计算 delta = x1 - x2，特别处理 Yaw 角 (索引 6) 的周期性 [-PI, PI]
        // 这对 IESEKF 至关重要，防止在角度接近 PI/-PI 交界处反复震荡
        auto x_minus_ = [](const Eigen::Matrix<double, 11, 1> & x1, const Eigen::Matrix<double, 11, 1> & x2) {
            Eigen::Matrix<double, 11, 1> res = x1 - x2;
            
            // // 处理 Yaw 角 (索引 6) 的周期性归一化到 [-PI, PI]
            while(res(6, 0) > M_PI) res(6, 0) -= 2 * M_PI;
            while(res(6, 0) < -M_PI) res(6, 0) += 2 * M_PI;
            
            return res;
        };

        // === 初始化 IESEKF ===
        // 参数说明：
        // - f_, h_: 状态转移和观测函数
        // - cal_F_, cal_H_: 雅可比矩阵计算函数
        // - update_Q_, update_R_: 噪声协方差更新函数
        // - P0, X0: 初始协方差和状态
        // - x_add_, x_minus_: 流形运算函数
        // - 5: 最大迭代次数（建议 3-5 次）
        // - 1e-4: 收敛阈值（状态修正量范数）
        whole_state_ekf = IESEKF_Double_Armor<4, 11>(
            f_, h_, cal_F_, cal_H_, update_Q_, update_R_, 
            P0, X0, x_add_, x_minus_,
            5,      // max_iter: 最大迭代次数
            1e-4    // stop_threshold: 收敛阈值
        );
    }

    /**
     * @brief 初始化参数调整界面
     * @details 创建OpenCV滑动条窗口，用于实时调整滤波器参数
     */
    void Tracker::parameter_adjustor_init(int tracker_index)
    {
        noise_panel = debug_gui::make_panel("predictor noise " + std::to_string(tracker_index), {
            {"p_coord_mant", p_coord_mant, 99},
            {"p_coord_exp", p_coord_exp, 20},
            {"p_yaw_mant", p_yaw_mant, 99},
            {"p_yaw_exp", p_yaw_exp, 20},
            {"p_r_mant", p_r_mant, 99},
            {"p_r_exp", p_r_exp, 20},
            {"Azimuth_Deg_Int", azi_angle_deg_int, 50},
            {"Azimuth_Deg_Frac", azi_angle_deg_frac, 9},
            {"Pitch_Deg_Int", ele_angle_deg_int, 50},
            {"Pitch_Deg_Frac", ele_angle_deg_frac, 9},
            {"Distance_Coeff_%", dist_coeff_percent, 100},
            // 值以0.1度为单位；原默认200(20度)超过旧控件上限50。
            {"TargetYaw_Deg_Int", tgt_yaw_deg_int, 500},
            {"TargetYaw_Deg_Frac", tgt_yaw_deg_frac, 9}
        });
    }

    /**
     * @brief 更新滤波器参数
     * @details 从滑动条读取参数值并转换为实际的噪声协方差值
     */
    void Tracker::update_parameter()
    {
        const auto values = noise_panel->read();
        p_coord_mant = values[0]; p_coord_exp = values[1];
        p_yaw_mant = values[2]; p_yaw_exp = values[3];
        p_r_mant = values[4]; p_r_exp = values[5];
        azi_angle_deg_int = values[6]; azi_angle_deg_frac = values[7];
        ele_angle_deg_int = values[8]; ele_angle_deg_frac = values[9];
        dist_coeff_percent = values[10];
        tgt_yaw_deg_int = values[11]; tgt_yaw_deg_frac = values[12];
        // 更新观测噪声 (将物理单位转换为内部计算单位)
        // 角度: 度数 -> 弧度
        std_dev_azi_angle = (azi_angle_deg_int + azi_angle_deg_frac / 10.0) * 0.1 * (M_PI / 180.0);
        std_dev_ele_angle = (ele_angle_deg_int + ele_angle_deg_frac / 10.0) * 0.1 * (M_PI / 180.0);
        std_dev_tgt_yaw = (tgt_yaw_deg_int + tgt_yaw_deg_frac / 10.0) * 0.1 * (M_PI / 180.0);
        
        // 距离系数: 百分比 -> 小数
        std_dev_dist_coeff = dist_coeff_percent / 100.0;
        
        // 更新过程噪声
        p_yaw = sci_to_float(p_yaw_mant, p_yaw_exp - 10);
        p_coord = sci_to_float(p_coord_mant, p_coord_exp - 10);
        p_r = sci_to_float(p_r_mant, p_r_exp - 10);
        
        // 更新装甲板KF参数
        q_kf_yaw = sci_to_float(kf_yaw_mant, kf_yaw_exp - 10);
        q_kf_y = sci_to_float(kf_y_mant, kf_y_exp - 10);
        q_kf_x = sci_to_float(kf_x_mant, kf_x_exp - 10);
        q_kf_z = sci_to_float(kf_z_mant, kf_z_exp - 10);
    }

    /**
     * @brief 更新跟踪器状态机
     * @param same_id_armor_count 检测到的同ID装甲板数量
     * @details 管理IDLE、DETECTING、TRACKING、TEMP_LOST四个状态之间的转换
     */
    void Tracker::update_tracker_state(
        const double same_id_armor_count,
        const bool measurement_valid)
    {
        // 更新跟踪器状态
        if (target.predictor_state == TrackingState::DETECTING) {
            if (same_id_armor_count) {
                if (measurement_valid) {
                    detecting_counter++;
                    if (detecting_counter >
                        detecting_counter_threshold) {
                        detecting_counter = 0;
                        target.predictor_state =
                            TrackingState::TRACKING;
                    }
                }
                else {
                    detecting_counter = 0;
                }
            }
            else {
                // 检测失败，返回空闲状态
                detecting_counter = 0;
                target.predictor_state = TrackingState::IDLE;
            }
        }
        else if (target.predictor_state == TrackingState::TRACKING) {
            if (!same_id_armor_count) {
                // 跟踪丢失，进入暂时丢失状态
                temp_lost_counter = 1;
                target.predictor_state = TrackingState::TEMP_LOST;
                temp_lost_tp = std::chrono::high_resolution_clock::now();
            }
            else if (!measurement_valid) {
                // 仍检测到目标，但观测正在等待换板确认或被异常门控拒绝。
                // 短暂保留 TRACKING 并使用预测状态外推，直到连续无效帧
                // 达到阈值，避免每次正常换板都闪一次 TEMP_LOST。
                temp_lost_counter++;
                if (temp_lost_counter >=
                    tracking_invalid_enter_threshold) {
                    target.predictor_state =
                        TrackingState::TEMP_LOST;
                    temp_lost_tp =
                        std::chrono::high_resolution_clock::now();
                }
            }
            else {
                temp_lost_counter = 0;
            }
        }
        else if (target.predictor_state == TrackingState::TEMP_LOST) {
            if (!measurement_valid) {
                temp_lost_counter++;
                if (temp_lost_counter > temp_lost_counter_threshold) {
                    // 丢失时间过长，返回空闲状态
                    temp_lost_counter = 0;
                    target.predictor_state = TrackingState::IDLE;
                }
            }
            else {
                // 重新找到目标，回到跟踪状态
                temp_lost_counter = 0;
                target.predictor_state = TrackingState::TRACKING;
            }
        }
    }

    /**
     * @brief 跟踪模型选择策略
     * @details 根据目标旋转速度在装甲板模型、整车模型和混合模型之间自动切换
     *          装甲板模型在低旋转速度下效果好，
     *          整车模型在高旋转速度下效果好，但在低速度时可能发散
     *          （该模型的Q参数对仅平移运动不敏感）
     */
    void Tracker::tracker_model_select()
    {
        // Planner 使用 ARMOR_WITH_VEHICLE_MODEL 时强制混合更新，
        // 避免重新捕获后从 ARMOR_MODEL 重新爬升造成模式跳变。
        if (force_both_model) {
            target.updating_model_type = UpdatingModelType::BOTH;
            pending_model_type = UpdatingModelType::BOTH;
            model_mode_hold_time = 0.0;
            pending_model_time = 0.0;
            return;
        }

        const double yaw_speed = std::abs(target.yaw_state(1, 0));
        UpdatingModelType desired = target.updating_model_type;

        if (target.updating_model_type == UpdatingModelType::ARMOR_MODEL) {
            if (yaw_speed > armor_model_threshold) {
                desired = UpdatingModelType::BOTH;
            }
        }
        else if (target.updating_model_type == UpdatingModelType::BOTH) {
            if (yaw_speed > vehicle_model_threshold) {
                desired = UpdatingModelType::VEHICLE_MODEL;
            }
            else if (yaw_speed < armor_model_enter_threshold) {
                desired = UpdatingModelType::ARMOR_MODEL;
            }
        }
        else {
            if (yaw_speed < vehicle_model_exit_threshold) {
                desired = UpdatingModelType::BOTH;
            }
        }

        const double step_time = std::clamp(dt, 0.0, 0.2);
        model_mode_hold_time += step_time;

        if (desired == target.updating_model_type) {
            pending_model_type = target.updating_model_type;
            pending_model_time = 0.0;
            return;
        }

        if (desired != pending_model_type) {
            pending_model_type = desired;
            pending_model_time = 0.0;
        }
        pending_model_time += step_time;

        if (model_mode_hold_time >= model_mode_min_hold_time &&
            pending_model_time >= model_switch_confirm_time)
        {
            target.updating_model_type = desired;
            pending_model_type = desired;
            model_mode_hold_time = 0.0;
            pending_model_time = 0.0;
        }
    }

    /**
     * @brief 重置偏航角卡尔曼滤波器
     * @details 用当前观测值重新初始化偏航角滤波器状态
     */
    void Tracker::reset_yaw_kf()
    {
        target.yaw_measurement << target.tracked_measurement(3, 0);
        target.yaw_state(0, 0) = target.tracked_measurement(3, 0);
        yaw_kf.reset(target.yaw_state); 
    }

    /**
     * @brief 重置X坐标卡尔曼滤波器
     */
    void Tracker::reset_armor_x_kf()
    {
        target.armor_x_measurement << target.tracked_measurement(1, 0);
        target.armor_x_state << target.tracked_measurement(1, 0), 0;
        armor_x_kf.reset(target.armor_x_state); 
    }

    /**
     * @brief 重置Y坐标卡尔曼滤波器
     */
    void Tracker::reset_armor_y_kf()
    {
        target.armor_y_measurement << target.tracked_measurement(0, 0);
        target.armor_y_state << target.tracked_measurement(0, 0), 0;
        armor_y_kf.reset(target.armor_y_state); 
    }

    /**
     * @brief 重置Z坐标卡尔曼滤波器
     */
    void Tracker::reset_armor_z_kf()
    {
        target.armor_z_measurement << target.tracked_measurement(2, 0);
        target.armor_z_state << target.tracked_measurement(2, 0), 0;
        armor_z_kf.reset(target.armor_z_state); 
    }

    /**
     * @brief 重置整车状态扩展卡尔曼滤波器
     * @details 从当前观测值推断车辆中心位置并重新初始化EKF
     */
    void Tracker::reset_whole_state_ekf()
    {
        vehicle_center_fixed = false;
        target.vehicle_center_fixed = false;
        fixed_vehicle_center.setZero();
        fixed_center_candidates.clear();

        // 从装甲板位置和朝向推算车辆中心位置
        double yc = target.tracked_measurement(0, 0) + fixed_armor_radius * cos(target.tracked_measurement(3, 0));
        double xc = target.tracked_measurement(1, 0) + fixed_armor_radius * sin(target.tracked_measurement(3, 0));
        
        // 设置初始状态：[yc, 0, xc, 0, zc, 0, yaw, 0, 0.27, 0, 0]
        target.tracked_state << yc, 0, xc, 0, target.tracked_measurement(2, 0), 0, 
                                target.tracked_measurement(3, 0), 0, fixed_armor_radius, 0, 0;

        whole_state_ekf.reset(target.tracked_state);

        // 重置相关参数
        target.another_r = fixed_armor_radius;
        target.dz = 0;
        target.ab_counter = 0;
        yaw_speed_diverge_counter = 0;
        rotate_counter = 0;
        target.vehicle_model_trust = false;
    }

    bool Tracker::try_lock_fixed_vehicle_center(
        const Eigen::Matrix<double, 4, 1> &measurement)
    {
        const double phase = measurement(3, 0);
        const Eigen::Vector3d candidate(
            measurement(0, 0) + fixed_armor_radius * std::cos(phase),
            measurement(1, 0) + fixed_armor_radius * std::sin(phase),
            measurement(2, 0));

        fixed_center_candidates.push_back(candidate);
        if (fixed_center_candidates.size() >
            fixed_center_lock_sample_count) {
            fixed_center_candidates.erase(
                fixed_center_candidates.begin());
        }
        if (fixed_center_candidates.size() <
            fixed_center_lock_sample_count) {
            return false;
        }

        Eigen::Vector3d median;
        for (int axis = 0; axis < 3; ++axis) {
            std::vector<double> values;
            values.reserve(fixed_center_candidates.size());
            for (const auto &sample : fixed_center_candidates) {
                values.push_back(sample(axis));
            }
            std::sort(values.begin(), values.end());
            median(axis) = values[values.size() / 2];
        }

        double max_residual = 0.0;
        for (const auto &sample : fixed_center_candidates) {
            max_residual =
                std::max(max_residual, (sample - median).norm());
        }
        if (max_residual > fixed_center_lock_max_residual) {
            return false;
        }

        fixed_vehicle_center = median;
        vehicle_center_fixed = true;
        target.vehicle_center_fixed = true;
        fixed_center_candidates.clear();
        return true;
    }

    void Tracker::enforce_fixed_vehicle_center()
    {
        if (!vehicle_center_fixed) {
            return;
        }

        target.tracked_state(0, 0) = fixed_vehicle_center(0);
        target.tracked_state(1, 0) = 0.0;
        target.tracked_state(2, 0) = fixed_vehicle_center(1);
        target.tracked_state(3, 0) = 0.0;
        target.tracked_state(4, 0) = fixed_vehicle_center(2);
        target.tracked_state(5, 0) = 0.0;
        target.tracked_state(8, 0) = fixed_armor_radius;
        target.tracked_state(9, 0) = 0.0;
        target.tracked_state(10, 0) =
            fixed_armor_height_difference;
        whole_state_ekf.constrain_to_yaw_state(target.tracked_state);
    }

    /**
     * @brief 限制旋转半径在合理范围内
     * @details 将估计的旋转半径限制在合理范围内
     */
    void Tracker::radium_limit()
    {
        // Geometry is fixed for this target: opposite armor centers are
        // 0.54 m apart, so every armor radius is 0.27 m and no pair differs.
        target.tracked_state(8, 0) = fixed_armor_radius;
        target.tracked_state(9, 0) = 0.0;
        target.tracked_state(10, 0) = fixed_armor_height_difference;
        whole_state_ekf.reset(target.tracked_state);
    }

    /**
     * @brief 检查扩展卡尔曼滤波器是否发散
     * @param attitude_yaw 机器人当前姿态偏航角
     * @return true表示检测到发散，需要重置滤波器
     * @details 根据估计的偏航角和偏航角速度检查整车模型是否发散
     */
    bool Tracker::check_ekf_divergence(const double attitude_yaw)
    {
        // 检查偏航角是否超出相机视野范围
        bool yaw_diverge = false;
        if (target.tracked_state(6, 0) > M_PI_2 - attitude_yaw || 
            target.tracked_state(6, 0) < -M_PI_2 - attitude_yaw) {
            yaw_diverge = true;
        }

        // 检查两种模型对偏航角速度估计的一致性
        if (abs((target.tracked_state(7, 0) - target.yaw_state(1, 0))) > yaw_speed_diverge_threshold) {
            yaw_speed_diverge_counter++;
        }
        else {
            yaw_speed_diverge_counter = 0;
        }

        bool yaw_speed_diverge = false;
        if (yaw_speed_diverge_counter > yaw_speed_diverge_counter_threshold) {
            yaw_speed_diverge_counter = 0;
            yaw_speed_diverge = true;

            std::cout << "Yaw speed diverge detected! Resetting EKF..." << std::endl;
        }

        return yaw_diverge || yaw_speed_diverge;
    }

} // namespace predict
