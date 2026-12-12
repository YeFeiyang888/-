#include "fire_control.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

static const double PI = 3.14159265358979323846;

// 有限值清洗：非法（NaN/Inf）时回退 fallback，否则夹到 [lo, hi]
static double sanitize_finite(double value, double lo, double hi, double fallback) {
    if (!std::isfinite(value)) return fallback;
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

static int sanitize_int(int value, int lo, int hi) {
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

// FireConfig 合法化：避免 max_rate<0 导致 std::clamp(lo>hi) 未定义行为、容差为 0 导致除零、
// min_distance > max_distance 导致永久不开火等配置错误（【关键】NaN 配置一律回退默认值）
static FireConfig sanitize_config(const FireConfig& in) {
    const FireConfig def;
    FireConfig out = in;

    out.fire_delay = sanitize_finite(in.fire_delay, 0.0, 1.0, def.fire_delay);
    out.pipeline_latency = sanitize_finite(in.pipeline_latency, 0.0, 1.0, def.pipeline_latency);
    out.tolerance_scale = sanitize_finite(in.tolerance_scale, 1e-3, 10.0, def.tolerance_scale);
    out.min_tolerance = sanitize_finite(in.min_tolerance, 0.0, 0.5 * PI, def.min_tolerance);
    out.dispersion_angle =
        sanitize_finite(in.dispersion_angle, 0.0, 0.5 * PI, def.dispersion_angle);
    out.fire_margin = sanitize_finite(in.fire_margin, 0.0, 0.99, def.fire_margin);
    out.release_margin = sanitize_finite(in.release_margin, 0.0, out.fire_margin, def.release_margin);
    // 【关键】NaN 走 fallback 时可能越过 fire_margin（如 fire_margin=0、release=默认0.05），
    // 造成阈值倒挂；这里强制夹回 [0, fire_margin]
    if (!(out.release_margin <= out.fire_margin)) out.release_margin = out.fire_margin;
    if (!(out.release_margin >= 0.0)) out.release_margin = 0.0;
    out.min_distance = sanitize_finite(in.min_distance, 0.0, 1e3, def.min_distance);
    out.max_distance = sanitize_finite(in.max_distance, out.min_distance, 1e3, def.max_distance);
    if (!(out.max_distance > out.min_distance)) out.max_distance = out.min_distance + 1e-3;
    out.max_fly_time = sanitize_finite(in.max_fly_time, 0.0, 10.0, def.max_fly_time);
    out.confirm_frames = sanitize_int(in.confirm_frames, 1, 1000);
    out.confirm_time_s = sanitize_finite(in.confirm_time_s, 0.0, 10.0, def.confirm_time_s);
    out.cooldown = sanitize_finite(in.cooldown, 0.0, 10.0, def.cooldown);
    out.max_rate = sanitize_finite(in.max_rate, 0.0, 1e4, def.max_rate);
    out.max_predict_horizon =
        sanitize_finite(in.max_predict_horizon, 0.0, 1.0, def.max_predict_horizon);
    out.max_aim_age = sanitize_finite(in.max_aim_age, 0.0, 10.0, def.max_aim_age);
    out.max_aim_jump = sanitize_finite(in.max_aim_jump, 0.0, PI, def.max_aim_jump);
    out.max_latency_mismatch =
        sanitize_finite(in.max_latency_mismatch, 0.0, 1.0, def.max_latency_mismatch);
    out.min_confidence = sanitize_finite(in.min_confidence, 0.0, 1.0, def.min_confidence);
    out.max_target_spin_rate =
        sanitize_finite(in.max_target_spin_rate, 0.0, 1e4, def.max_target_spin_rate);
    out.yaw_offset = sanitize_finite(in.yaw_offset, -PI, PI, 0.0);
    out.pitch_offset = sanitize_finite(in.pitch_offset, -0.5 * PI, 0.5 * PI, 0.0);
    out.fire_pulse = sanitize_finite(in.fire_pulse, 0.0, 1.0, def.fire_pulse);
    out.enable = in.enable;
    return out;
}

FireController::FireController(const FireConfig& config) : config_(sanitize_config(config)) {}

void FireController::set_config(const FireConfig& config) {
    const bool was_enabled = config_.enable;
    const int old_confirm_frames = config_.confirm_frames;
    const double old_confirm_time = config_.confirm_time_s;
    config_ = sanitize_config(config);

    // 配置变化会改变确认语义：清空旧的确认计数，避免沿用过时状态
    if (!config_.enable || !was_enabled || config_.confirm_frames != old_confirm_frames ||
        config_.confirm_time_s != old_confirm_time) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
    }
}

void FireController::reset() {
    // 【注意】只清目标确认，保留射频冷却：切目标不应绕过发射机构的射速限制
    confirm_count_ = 0;
    has_confirm_start_ = false;
    has_last_aim_ = false;
    has_last_now_ = false;
}

void FireController::reset_fire_state() {
    reset();
    has_fired_ = false;
    last_fire_time_ = 0.0;
}

FireResult FireController::decide(const GimbalState& gimbal, const AimTarget& aim, double now_s) {
    FireResult result;

    // 1) 时钟必须有限：NaN 会让 now - last_fire_time 的比较全部失效，从而绕过射频限制
    if (!std::isfinite(now_s)) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::INVALID_INPUT;
        return result;
    }

    // 2) 总开关
    if (!config_.enable) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::DISABLED;
        return result;
    }

    // 3) 云台输入必须全部为有限值（NaN 会绕过后续所有比较）
    if (!std::isfinite(gimbal.yaw) || !std::isfinite(gimbal.pitch) ||
        !std::isfinite(gimbal.yaw_rate) || !std::isfinite(gimbal.pitch_rate) ||
        !std::isfinite(gimbal.timestamp_s)) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::INVALID_INPUT;
        return result;
    }

    // 4) 目标有效性与全部数值字段的有限性
    if (!aim.valid) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::NO_TARGET;
        return result;
    }
    if (!std::isfinite(aim.yaw) || !std::isfinite(aim.pitch) || !std::isfinite(aim.distance) ||
        !std::isfinite(aim.fly_time) || !std::isfinite(aim.armor_width) ||
        !std::isfinite(aim.armor_height) || !std::isfinite(aim.timestamp_s) ||
        !std::isfinite(aim.launch_delay) || !std::isfinite(aim.confidence) ||
        !std::isfinite(aim.prediction_uncertainty) ||
        !std::isfinite(aim.target_angular_speed) || !(aim.armor_width > 0.0) ||
        !(aim.armor_height > 0.0)) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::INVALID_INPUT;
        return result;
    }

    // 5) 时钟回退：只清目标确认，**不清射频状态**。
    //    否则「开火 → 回退时钟 → 再前进」可以反复绕过冷却（实测可无限连发）
    if (has_fired_ && now_s < last_fire_time_ - 1e-6) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::INVALID_TIME;
        return result;
    }

    // 6) 数据新鲜度与「出膛时刻」一致性：
    //    命中时刻 = 观测时刻 + launch_delay，必须与 now + fire_delay 对齐；
    //    这样目标提前量（solve_moving 用的 launch_delay）与云台外推使用的是同一出膛时刻。
    const bool has_aim_time = aim.timestamp_s > 0.0;
    double gimbal_predict_dt = config_.fire_delay;  // 旧接口（无时间戳）的兼容路径
    if (has_aim_time) {
        if (aim.launch_delay < 0.0) {
            confirm_count_ = 0;
            has_confirm_start_ = false;
            result.reason = FireReason::INVALID_INPUT;
            return result;
        }
        const double age = now_s - aim.timestamp_s;
        if (!(age >= -1e-3 && age <= config_.max_aim_age)) {
            confirm_count_ = 0;
            has_confirm_start_ = false;
            result.reason = FireReason::STALE;
            return result;
        }
        const double muzzle_time = aim.timestamp_s + aim.launch_delay;
        const double expected_muzzle =
            aim.timestamp_s + config_.pipeline_latency + config_.fire_delay;
        const bool delay_mismatch =
            std::abs(muzzle_time - expected_muzzle) > config_.max_latency_mismatch;
        if (delay_mismatch || muzzle_time < now_s - 1e-3) {
            confirm_count_ = 0;
            has_confirm_start_ = false;
            result.reason = FireReason::STALE;
            return result;
        }
        // 云台状态外推的目标时刻：从云台采样时刻推到出膛时刻（含上行链路年龄）
        const double gimbal_epoch = gimbal.timestamp_s > 0.0 ? gimbal.timestamp_s : now_s;
        gimbal_predict_dt = muzzle_time - gimbal_epoch;
        if (!(gimbal_predict_dt >= -1e-3 && gimbal_predict_dt <= config_.max_predict_horizon)) {
            confirm_count_ = 0;
            has_confirm_start_ = false;
            result.reason = FireReason::STALE;
            return result;
        }
        if (gimbal_predict_dt < 0.0) gimbal_predict_dt = 0.0;
    }

    // 7) 距离 / 飞行时间 / 置信度
    if (!(aim.distance >= config_.min_distance && aim.distance <= config_.max_distance)) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::OUT_OF_RANGE;
        return result;
    }
    if (config_.max_fly_time > 0.0 && aim.fly_time > config_.max_fly_time) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::OUT_OF_RANGE;
        return result;
    }
    if (aim.confidence < config_.min_confidence) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::LOW_CONFIDENCE;
        return result;
    }
    if (config_.max_target_spin_rate > 0.0 &&
        !(std::abs(aim.target_angular_speed) <= config_.max_target_spin_rate)) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::TARGET_MANEUVER;
        return result;
    }

    // 8) 切目标 / 单帧大跳变：清空确认，避免旧目标的确认帧被新目标继承
    //    同一份数据在同一时刻被重复调用，不算新帧（有时间戳看时间戳，否则看 now_s）
    const bool new_aim_frame =
        has_aim_time
            ? !(last_aim_timestamp_ >= 0.0 && aim.timestamp_s <= last_aim_timestamp_ + 1e-9)
            : !(has_last_now_ && now_s <= last_now_s_ + 1e-9);
    if (has_last_aim_) {
        const bool track_changed =
            aim.track_id != 0 && last_track_id_ != 0 && aim.track_id != last_track_id_;
        const double yaw_jump = std::abs(ballistics_wrap_pi(aim.yaw - last_aim_yaw_));
        const double pitch_jump = std::abs(aim.pitch - last_aim_pitch_);
        if (track_changed || !(yaw_jump <= config_.max_aim_jump) ||
            !(pitch_jump <= config_.max_aim_jump)) {
            confirm_count_ = 0;
            has_confirm_start_ = false;
        }
    }
    last_aim_yaw_ = aim.yaw;
    last_aim_pitch_ = aim.pitch;
    last_aim_timestamp_ = aim.timestamp_s;
    last_track_id_ = aim.track_id;
    has_last_aim_ = true;
    has_last_now_ = true;
    last_now_s_ = now_s;

    // 9) 物理命中窗口：装甲板半宽/半高张角，扣除散布与预测不确定度后作为容差
    const double dist = aim.distance;
    const double half_w = 0.5 * aim.armor_width;
    const double half_h = 0.5 * aim.armor_height;
    const double safety = config_.dispersion_angle + std::max(aim.prediction_uncertainty, 0.0);
    double yaw_tol =
        std::max(std::atan(half_w / dist) * config_.tolerance_scale, config_.min_tolerance) -
        safety;
    double pitch_tol =
        std::max(std::atan(half_h / dist) * config_.tolerance_scale, config_.min_tolerance) -
        safety;
    // 兜底：容差必须是正有限值，否则 margin 会出现除零/NaN
    if (!(yaw_tol > 1e-6) || !std::isfinite(yaw_tol)) yaw_tol = 1e-6;
    if (!(pitch_tol > 1e-6) || !std::isfinite(pitch_tol)) pitch_tol = 1e-6;
    result.yaw_tolerance = yaw_tol;
    result.pitch_tolerance = pitch_tol;

    // 10) 云台姿态外推到出膛时刻
    double gimbal_yaw = gimbal.yaw + config_.yaw_offset;
    double gimbal_pitch = gimbal.pitch + config_.pitch_offset;
    if (config_.predict_gimbal) {
        // 角速度超限说明差分出现野值（例如未做 ±pi 回绕）：拒绝开火而不是钳位到假值
        if (!(std::abs(gimbal.yaw_rate) <= config_.max_rate) ||
            !(std::abs(gimbal.pitch_rate) <= config_.max_rate)) {
            confirm_count_ = 0;
            has_confirm_start_ = false;
            result.reason = FireReason::RATE_UNRELIABLE;
            return result;
        }
        const double pitch_limit = 0.5 * PI - 1e-3;
        gimbal_yaw = ballistics_wrap_pi(gimbal_yaw + gimbal.yaw_rate * gimbal_predict_dt);
        gimbal_pitch = std::clamp(
            gimbal_pitch + gimbal.pitch_rate * gimbal_predict_dt, -pitch_limit, pitch_limit);
    }
    if (!std::isfinite(gimbal_yaw) || !std::isfinite(gimbal_pitch)) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::INVALID_INPUT;
        return result;
    }

    // 11) 角度误差：yaw 走回绕，pitch 不是周期量、直接相减
    result.yaw_error = ballistics_wrap_pi(aim.yaw - gimbal_yaw);
    result.pitch_error = aim.pitch - gimbal_pitch;
    const double norm_yaw = std::abs(result.yaw_error) / yaw_tol;
    const double norm_pitch = std::abs(result.pitch_error) / pitch_tol;
    result.margin = 1.0 - std::max(norm_yaw, norm_pitch);
    // 【关键】NaN 安全：若 margin 仍为 NaN/Inf（理论上已被上面守卫拦住），这里再兜底拒绝
    if (!std::isfinite(result.margin)) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.margin = -1.0;
        result.reason = FireReason::INVALID_INPUT;
        return result;
    }

    // 12) 开火脉冲保持：fire_pulse 期间持续输出 fire=true，防止单帧下行丢包导致主控收不到
    if (config_.fire_pulse > 0.0 && has_fired_ && now_s < last_fire_time_ + config_.fire_pulse) {
        if (!(result.margin > config_.release_margin)) {
            confirm_count_ = 0;
            has_confirm_start_ = false;
            result.reason = FireReason::MISALIGNED;
            return result;
        }
        result.fire = true;
        result.fire_edge = false;
        result.reason = FireReason::OK;
        result.confirm_count = confirm_count_;
        return result;
    }

    // 13) 滞回：低于 release_margin 视为完全脱靶并清确认；介于两者之间保留确认但不计入新帧
    if (!(result.margin > config_.release_margin)) {
        confirm_count_ = 0;
        has_confirm_start_ = false;
        result.reason = FireReason::MISALIGNED;
        return result;
    }
    if (new_aim_frame) {
        if (confirm_count_ < config_.confirm_frames) confirm_count_++;
        if (!has_confirm_start_) {
            has_confirm_start_ = true;
            // 【关键】确认计时用「观测时刻」而非墙钟：同一份数据反复调用不会虚增确认时长
            confirm_start_time_ = has_aim_time ? aim.timestamp_s : now_s;
        }
    }
    result.confirm_count = confirm_count_;

    // 14) 开火余量：即便在容差内，也要留出 fire_margin 的散布/预测误差裕度
    if (!(result.margin > config_.fire_margin)) {
        result.reason = FireReason::MISALIGNED;
        return result;
    }

    // 15) 确认条件：优先使用持续时间判据（掉帧/变帧率时更稳定），否则按帧数
    const double confirm_clock = has_aim_time ? aim.timestamp_s : now_s;
    const bool confirmed =
        (config_.confirm_time_s > 0.0)
            ? (has_confirm_start_ && confirm_clock - confirm_start_time_ >= config_.confirm_time_s)
            : (confirm_count_ >= config_.confirm_frames);
    if (!confirmed) {
        result.reason = FireReason::WARMUP;
        return result;
    }

    // 16) 射频限制
    if (has_fired_ && now_s - last_fire_time_ < config_.cooldown) {
        result.reason = FireReason::COOLDOWN;
        return result;
    }

    result.fire = true;
    result.fire_edge = true;
    result.reason = FireReason::OK;
    has_fired_ = true;
    last_fire_time_ = now_s;
    confirm_count_ = 0;  // 开火后重新确认，避免连发时一直保持开火
    has_confirm_start_ = false;
    return result;
}

AimTarget fire_control_make_aim_target(const AimSolution& solution, double timestamp_s,
    double armor_width, double armor_height) {
    AimTarget aim;
    aim.valid = solution.solvable && solution.converged;
    aim.yaw = solution.yaw;
    aim.pitch = solution.pitch;
    aim.distance = solution.distance;
    aim.fly_time = solution.fly_time;
    aim.timestamp_s = timestamp_s;
    // 直接沿用解算时的延迟，避免调用方各传一个值导致提前量与云台外推不一致
    aim.launch_delay = solution.launch_delay;
    aim.armor_width = armor_width;
    aim.armor_height = armor_height;
    return aim;
}

GimbalRateEstimator::GimbalRateEstimator(double smoothing)
    : smoothing_(std::isfinite(smoothing) ? std::clamp(smoothing, 0.0, 1.0) : 1.0) {}

void GimbalRateEstimator::reset() {
    has_prev_ = false;
    yaw_ = 0.0;
    pitch_ = 0.0;
    yaw_rate_ = 0.0;
    pitch_rate_ = 0.0;
    time_ = -1.0;
    prev_yaw_ = 0.0;
    prev_pitch_ = 0.0;
    prev_time_ = 0.0;
}

void GimbalRateEstimator::update(double yaw, double pitch, double now_s) {
    if (!std::isfinite(yaw) || !std::isfinite(pitch) || !std::isfinite(now_s)) {
        reset();
        return;
    }

    yaw_ = yaw;
    pitch_ = pitch;
    time_ = now_s;

    if (!has_prev_) {
        has_prev_ = true;
        prev_yaw_ = yaw;
        prev_pitch_ = pitch;
        prev_time_ = now_s;
        yaw_rate_ = 0.0;
        pitch_rate_ = 0.0;
        return;
    }

    const double dt = now_s - prev_time_;
    // 重复时间戳/时钟回退/断流：清速率，避免出现 2*pi/dt 量级的野值
    if (!(dt > 1e-6) || dt > 0.2 || !std::isfinite(dt)) {
        prev_yaw_ = yaw;
        prev_pitch_ = pitch;
        prev_time_ = now_s;
        yaw_rate_ = 0.0;
        pitch_rate_ = 0.0;
        return;
    }

    // yaw 差分必须过 ±pi 回绕；pitch 在 [-pi/2, pi/2] 内，直接相减
    const double raw_yaw_rate = ballistics_wrap_pi(yaw - prev_yaw_) / dt;
    const double raw_pitch_rate = (pitch - prev_pitch_) / dt;
    if (!std::isfinite(raw_yaw_rate) || !std::isfinite(raw_pitch_rate)) {
        yaw_rate_ = 0.0;
        pitch_rate_ = 0.0;
    } else {
        yaw_rate_ = smoothing_ * raw_yaw_rate + (1.0 - smoothing_) * yaw_rate_;
        pitch_rate_ = smoothing_ * raw_pitch_rate + (1.0 - smoothing_) * pitch_rate_;
    }

    prev_yaw_ = yaw;
    prev_pitch_ = pitch;
    prev_time_ = now_s;
}

GimbalState GimbalRateEstimator::state() const {
    GimbalState s;
    s.yaw = yaw_;
    s.pitch = pitch_;
    s.yaw_rate = yaw_rate_;
    s.pitch_rate = pitch_rate_;
    s.timestamp_s = time_;
    return s;
}

EulerYPR fire_control_quaternion_to_ypr(double w, double x, double y, double z) {
    EulerYPR out;

    const bool finite_input =
        std::isfinite(w) && std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    if (!finite_input) {
        out.valid = false;
        out.yaw = std::numeric_limits<double>::quiet_NaN();
        out.pitch = out.yaw;
        out.roll = out.yaw;
        return out;
    }

    const double norm_sq = w * w + x * x + y * y + z * z;
    if (!(norm_sq > 1e-18) || !std::isfinite(norm_sq)) {
        // 零四元数/极大值溢出：明确标记非法并返回 NaN，让调用方的 finite 守卫拒绝
        out.valid = false;
        out.yaw = std::numeric_limits<double>::quiet_NaN();
        out.pitch = out.yaw;
        out.roll = out.yaw;
        return out;
    }

    const double norm = std::sqrt(norm_sq);
    w /= norm;
    x /= norm;
    y /= norm;
    z /= norm;

    // ZYX 顺序：先 yaw(z)，再 pitch(y)，最后 roll(x)
    out.yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));

    double sin_pitch = 2.0 * (w * y - z * x);
    sin_pitch = std::clamp(sin_pitch, -1.0, 1.0);  // 万向锁附近数值兜底
    out.pitch = std::asin(sin_pitch);

    out.roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    out.valid = std::isfinite(out.yaw) && std::isfinite(out.pitch) && std::isfinite(out.roll);
    return out;
}
