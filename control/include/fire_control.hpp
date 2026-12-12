#pragma once
#include <cstdint>

#include "ballistics.hpp"

// 云台当前姿态（云台系，yaw 右正、pitch 上正）
struct GimbalState {
    double yaw = 0.0;           // rad
    double pitch = 0.0;         // rad
    double yaw_rate = 0.0;      // rad/s，建议由 GimbalRateEstimator 估计
    double pitch_rate = 0.0;    // rad/s
    double timestamp_s = -1.0;  // s，该姿态的采样时刻（单调时钟）；<0 表示调用方未提供
};

// 解算出来的瞄准目标（已包含飞行时间提前量）
struct AimTarget {
    bool valid = false;
    double yaw = 0.0;             // rad
    double pitch = 0.0;           // rad
    double distance = 0.0;        // m
    double fly_time = 0.0;        // s，弹丸出膛到命中的飞行时间
    double armor_width = 0.135;   // m，默认小装甲板 135mm；大装甲板 230mm
    double armor_height = 0.112;  // m，默认小装甲板高度 112mm
    // 时间与身份信息：用于数据新鲜度、目标提前量一致性、切目标检测
    // 【契约】新调用必须填写 timestamp_s 与 launch_delay，且两者语义与 ballistics_solve_moving 一致；
    //         两者都 < 0 时才回退到旧的「无时间戳」兼容路径（无法做新鲜度与提前量一致性检查）
    double timestamp_s = -1.0;    // s，瞄准解所依据的观测时刻（单调时钟）
    double launch_delay = -1.0;   // s，观测时刻 → 弹丸出膛的总延迟（链路延迟 + 发射延迟）
    std::uint32_t track_id = 0;   // 目标/装甲板编号，0 表示未知（未知时不检测切目标）
    double confidence = 1.0;      // 目标置信度 [0, 1]
    double prediction_uncertainty = 0.0;  // rad，预测不确定度，会从容差中扣除
    double target_angular_speed = 0.0;    // rad/s，目标自转/小陀螺角速度估计，用于机动门限
};

struct FireConfig {
    bool enable = true;               // 总开关（对应协议里的 fire_advice 是否允许输出）
    double fire_delay = 0.03;         // s，判定/下发 → 弹丸真正出膛的延迟
    double pipeline_latency = 0.0;    // s，取图/跟踪/PnP → 当前决策的链路延迟，用于与 launch_delay 对齐
    double tolerance_scale = 1.0;     // 物理容差系数，>1 更宽松（会牺牲精度，通常保持 1.0）
    double min_tolerance = 0.0087;    // rad，容差下限（0.5°），约等于 8m 处小装甲板半宽张角
    double dispersion_angle = 0.0015;  // rad，弹丸散布等安全量，直接从角容差中扣除
    double fire_margin = 0.2;         // 归一化余量：margin > fire_margin 才真正开火（0~1）
    double release_margin = 0.05;     // 归一化余量：margin 低于此值清空目标确认（滞回）
    double min_distance = 0.5;        // m
    double max_distance = 8.0;        // m
    double max_fly_time = 1.0;        // s，飞行时间上限；<= 0 关闭
    int confirm_frames = 2;           // 连续满足条件多少帧才开火；<= 0 会被夹到 1
    double confirm_time_s = 0.0;      // s，> 0 时改用「持续确认时间」判据（优先于 confirm_frames）
    double cooldown = 0.10;           // s，两次开火的最小间隔（射频上限）
    bool predict_gimbal = true;       // 是否用角速度把云台姿态外推到出膛时刻
    double max_rate = 10.0;           // rad/s，角速度超过此值视为不可信并拒绝开火（不做钳位）
    double max_predict_horizon = 0.2;  // s，云台外推时域上限，超过视为数据不可信
    double max_aim_age = 0.1;         // s，瞄准数据的最大年龄（数据新鲜度）
    double max_aim_jump = 0.5;        // rad，单帧瞄准角跳变阈值，超过则清目标确认
    double max_latency_mismatch = 0.02;  // s，launch_delay 与 now+fire_delay 的最大允许偏差
    double min_confidence = 0.0;      // 目标置信度下限；<= 0 关闭
    double max_target_spin_rate = 0.0;  // rad/s，目标自转速度上限；<= 0 关闭（小陀螺可设 5~10）
    double yaw_offset = 0.0;          // rad，相机/云台安装 yaw 标定偏置
    double pitch_offset = 0.0;        // rad，相机/云台安装 pitch 标定偏置
    double fire_pulse = 0.0;          // s，> 0 时开火信号保持该时长（防单帧下行丢包）；<= 0 关闭
};

enum class FireReason : std::uint8_t {
    OK = 0,          // 可以开火
    DISABLED,        // 总开关关闭
    NO_TARGET,       // 没有有效目标
    OUT_OF_RANGE,    // 距离/飞行时间越界
    MISALIGNED,      // 角度超差
    WARMUP,          // 已对准，但连续帧数/确认时间不够
    COOLDOWN,        // 射频冷却中
    INVALID_INPUT,   // 输入含 NaN/Inf 或参数非法
    INVALID_TIME,    // 时钟回退等时间异常
    STALE,           // 瞄准数据过期，或提前量与出膛时刻不一致
    RATE_UNRELIABLE, // 云台角速度不可信（超限/野值）
    LOW_CONFIDENCE,  // 目标置信度不足
    TARGET_MANEUVER, // 目标机动过强（如小陀螺转速超过上限）
};

struct FireResult {
    bool fire = false;        // 本帧是否建议开火，直接写入下行包 fire_advice
    bool fire_edge = false;   // 开火上升沿（fire_pulse 保持期间只有首帧为 true）
    FireReason reason = FireReason::NO_TARGET;
    double yaw_error = 0.0;        // rad，出膛时刻的 yaw 误差（aim - gimbal）
    double pitch_error = 0.0;      // rad，出膛时刻的 pitch 误差（aim - gimbal）
    double yaw_tolerance = 0.0;    // rad，本帧生效的容差（已扣除散布/预测不确定度）
    double pitch_tolerance = 0.0;  // rad
    double margin = 0.0;           // 1 - max(|err|/tol)，需要 > fire_margin 才会开火
    int confirm_count = 0;         // 当前连续命中帧数
};

class FireController {
public:
    explicit FireController(const FireConfig& config = FireConfig());
    void set_config(const FireConfig& config);
    const FireConfig& config() const { return config_; }

    // 切目标/丢目标：只清「目标确认」，保留射频冷却（射频是发射机构属性，切目标不应解锁）
    void reset();
    // 上电/模式切换/时钟异常：目标确认与射频状态一起清
    void reset_fire_state();

    // now_s：单调时钟秒数，用于冷却计时、数据年龄与延迟一致性检查
    FireResult decide(const GimbalState& gimbal, const AimTarget& aim, double now_s);

private:
    FireConfig config_;
    int confirm_count_ = 0;
    bool has_fired_ = false;
    double last_fire_time_ = 0.0;
    bool has_confirm_start_ = false;
    double confirm_start_time_ = 0.0;
    bool has_last_aim_ = false;
    double last_aim_yaw_ = 0.0;
    double last_aim_pitch_ = 0.0;
    double last_aim_timestamp_ = -1.0;
    std::uint32_t last_track_id_ = 0;
    // 无时间戳兼容路径的去重：同一时刻重复调用不得重复累计确认帧
    bool has_last_now_ = false;
    double last_now_s_ = 0.0;
};

// 云台角速度估计器：调用方只需提供「姿态 + 采样时刻」，内部完成 ±pi 回绕差分、
// dt 合法性检查与一阶低通，避免调用方自己差分时在 ±pi 边界产生约 2*pi/dt 的野值。
class GimbalRateEstimator {
public:
    // smoothing：一阶低通系数，1.0 表示不滤波（直接用差分值）
    explicit GimbalRateEstimator(double smoothing = 1.0);

    void update(double yaw, double pitch, double now_s);
    GimbalState state() const;  // 最近一次 update 的姿态、角速度与采样时刻
    void reset();

private:
    double smoothing_ = 1.0;
    bool has_prev_ = false;
    double yaw_ = 0.0;
    double pitch_ = 0.0;
    double yaw_rate_ = 0.0;
    double pitch_rate_ = 0.0;
    double time_ = -1.0;
    double prev_yaw_ = 0.0;
    double prev_pitch_ = 0.0;
    double prev_time_ = 0.0;
};

// 由弹道解组装 AimTarget，避免调用方手工拷贝字段时漏字段
// 【关键】launch_delay 直接取自 solution.launch_delay，杜绝「解算提前量」与「云台外推延迟」
//         不一致却无人发现的情况（实测该错误可导致 12cm 脱靶）
// valid 只有在 solution.solvable && solution.converged 时才为 true
AimTarget fire_control_make_aim_target(const AimSolution& solution, double timestamp_s,
    double armor_width = 0.135, double armor_height = 0.112);

// 欧拉角（ZYX 顺序）→ 云台 yaw/pitch；roll 一般可直接忽略
struct EulerYPR {
    double yaw = 0.0;
    double pitch = 0.0;
    double roll = 0.0;
    bool valid = true;  // 输入四元数非法时为 false，此时角度为 NaN（上层必须拒绝）
};

// 【注意】这是 IMU 体系下的 ZYX 欧拉角，若相机/云台有安装旋转，需要再左乘安装矩阵；
// 若只是固定偏置，可在 FireConfig::yaw_offset / pitch_offset 中补偿。
// 【命名】带 fire_control_ 前缀，理由同 ballistics_wrap_pi：避免并入 rm_comm 后与其它模块重名
EulerYPR fire_control_quaternion_to_ypr(double w, double x, double y, double z);
