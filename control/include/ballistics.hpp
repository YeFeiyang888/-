#pragma once
#include <functional>
#include <vector>

// 弹道参数
struct BallisticParams {
    double gravity = 9.7833;     // m/s^2，比赛场地的实测重力
    double drag_k = 0.0;         // 1/m，二次阻力系数；0 表示真空模型（默认，与现有自瞄一致）
    double drag_dt = 4e-3;       // s，阻力模型的 RK4 积分步长（drag_k > 0 时生效）
    double drag_max_time = 20.0;  // s，阻力模型单次积分的时长上限（防止极端角度空转）
};

// 一次弹道解算的结果
struct BallisticSolution {
    bool solvable = false;      // 是否有解；false 时不要使用角度与时间
    double pitch = 0.0;         // rad，抬头为正，云台系
    double fly_time = 0.0;      // s，出膛到命中的飞行时间
    double impact_speed = 0.0;  // m/s，落点速度；真空模型按能量守恒为 sqrt(v0^2 - 2*g*h)
};

// 已知炮口初速、水平距离、高度差，解出仰角与飞行时间
// 真空模型下为解析解（低伸解）；drag_k > 0 时改用数值积分（真空解作种子 + 局部二分）
// 【输入契约】v0/distance/height/gravity/drag_k 必须为有限值，且 v0 > 0、distance >= 0、
//             gravity > 0、drag_k >= 0；任一不满足直接返回 solvable = false（NaN/Inf 不得穿透）
BallisticSolution ballistics_solve(
    double v0, double distance, double height, const BallisticParams& params = BallisticParams());

// 目标在某一时刻的预测状态：朝向 + 距离 + 高度差
struct AimPrediction {
    double yaw = 0.0;       // rad，目标方位角（云台系，右正）
    double distance = 0.0;  // m，水平距离，必须 >= 0
    double height = 0.0;    // m，目标相对炮口的高差
};

// 考虑飞行时间的迭代解
struct AimSolution {
    bool solvable = false;   // 是否可用；只有收敛时才会置 true
    bool converged = false;  // 迭代是否收敛（用尽迭代次数仍未收敛时保持 false）
    double yaw = 0.0;        // rad，最终方位角（对应「出膛时刻 + 飞行时间」的目标朝向）
    double pitch = 0.0;      // rad，最终仰角
    double fly_time = 0.0;   // s，出膛到命中的飞行时间
    double distance = 0.0;   // m，命中时刻目标的水平距离
    double height = 0.0;     // m，命中时刻目标的高差
    int iterations = 0;      // 实际迭代次数（失败时也保留，调试用）
    double residual = 0.0;   // s，最后一次迭代的命中时刻残差（调试用）
    // 【关键】本次解算实际使用的出膛延迟。组装 AimTarget 时必须用这个值，
    // 否则 decide 无法发现「解算提前量」与「云台外推延迟」不一致（实测可脱靶 12cm）
    double launch_delay = 0.0;
};

// predictor(t_ahead) 返回「当前时刻 + t_ahead」时目标的预测状态
// 【注意】predictor 必须只做运动预测、不能包含出膛延迟；出膛延迟由 launch_delay 参数表达
using AimPredictor = std::function<AimPrediction(double t_ahead)>;

// 移动目标迭代解：
//   命中时刻 = 当前时刻 + launch_delay + fly_time
//   即：首帧按 predictor(launch_delay) 预测，之后按 predictor(launch_delay + fly_time) 迭代，
//   返回的是「弹丸出膛后飞行时间终点」对应的瞄准角。
//   launch_delay 应等于「观测/解算时刻 → 弹丸出膛」的总延迟（链路延迟 + 发射延迟）。
// 不收敛时 solvable/converged 均为 false，iterations 保留最后一次的迭代信息。
AimSolution ballistics_solve_moving(
    double v0, const AimPredictor& predictor, const BallisticParams& params = BallisticParams(),
    double launch_delay = 0.0, int max_iterations = 16, double tol = 1e-4);

// 把角度归一化到 [-pi, pi)（wrap(pi) = -pi）；NaN/Inf 原样返回，由上层负责拒绝
// 【命名】故意带 ballistics_ 前缀而不是裸的 wrap_pi：本模块不使用 namespace，
//         通用名（wrap_pi 等）并入 rm_comm 后极易与其它模块的同类工具函数 ODR 冲突
double ballistics_wrap_pi(double angle);

// 数值积分用的单步状态（自检 / 可视化用）
struct ProjectileState {
    double t = 0.0;
    double x = 0.0;  // 水平位移
    double z = 0.0;  // 垂直位移
    double vx = 0.0;
    double vz = 0.0;
};

// 以给定仰角推进弹丸，返回离散轨迹；末尾状态的时间严格等于 t_end（末步会截断）
std::vector<ProjectileState> ballistics_simulate(
    double v0, double pitch, const BallisticParams& params = BallisticParams(), double t_end = 1.0,
    double dt = 1e-3);
