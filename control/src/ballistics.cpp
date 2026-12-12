#include "ballistics.hpp"

#include <algorithm>
#include <cmath>

static const double PI = 3.14159265358979323846;

// 积分状态：水平位移、垂直位移、水平速度、垂直速度
struct State {
    double x = 0.0;
    double z = 0.0;
    double vx = 0.0;
    double vz = 0.0;
};

static State deriv(const State& s, double gravity, double k) {
    double v = std::hypot(s.vx, s.vz);
    return {s.vx, s.vz, -k * v * s.vx, -gravity - k * v * s.vz};
}

static State advance(const State& s, const State& d, double h) {
    return {s.x + h * d.x, s.z + h * d.z, s.vx + h * d.vx, s.vz + h * d.vz};
}

// 单步 RK4
static State rk4_step(const State& s, double h, double gravity, double k) {
    const State k1 = deriv(s, gravity, k);
    const State k2 = deriv(advance(s, k1, h * 0.5), gravity, k);
    const State k3 = deriv(advance(s, k2, h * 0.5), gravity, k);
    const State k4 = deriv(advance(s, k3, h), gravity, k);

    State ns;
    ns.x = s.x + h * (k1.x + 2 * k2.x + 2 * k3.x + k4.x) / 6.0;
    ns.z = s.z + h * (k1.z + 2 * k2.z + 2 * k3.z + k4.z) / 6.0;
    ns.vx = s.vx + h * (k1.vx + 2 * k2.vx + 2 * k3.vx + k4.vx) / 6.0;
    ns.vz = s.vz + h * (k1.vz + 2 * k2.vz + 2 * k3.vz + k4.vz) / 6.0;
    return ns;
}

// 以 theta 仰角发射，RK4 积分到水平距离 target_x，输出落点状态
// t_max 由调用方按「距离 / 水平速度」自适应给出，避免高仰角时被固定 4s 误判不可达
static bool integrate_to_x(double v0, double theta, double target_x, const BallisticParams& p,
    double dt, double t_max, State& out, double& t_out) {
    if (!std::isfinite(theta) || !(dt > 0.0) || !(t_max > 0.0) || !(target_x > 0.0)) return false;

    State s{0.0, 0.0, v0 * std::cos(theta), v0 * std::sin(theta)};
    if (!std::isfinite(s.vx) || !std::isfinite(s.vz)) return false;

    double t = 0.0;
    while (t < t_max) {
        const State ns = rk4_step(s, dt, p.gravity, p.drag_k);
        if (!std::isfinite(ns.x) || !std::isfinite(ns.z) || !std::isfinite(ns.vx) ||
            !std::isfinite(ns.vz)) {
            return false;
        }

        if (ns.x >= target_x) {
            // 线性插值到恰好 target_x（RK4 单步内部近似线性，误差在 1e-6 m 量级）
            const double dx = ns.x - s.x;
            const double ratio = dx > 1e-12 ? (target_x - s.x) / dx : 0.0;
            out.x = target_x;
            out.z = s.z + ratio * (ns.z - s.z);
            out.vx = s.vx + ratio * (ns.vx - s.vx);
            out.vz = s.vz + ratio * (ns.vz - s.vz);
            t_out = t + ratio * dt;
            return std::isfinite(out.z) && std::isfinite(out.vx) && std::isfinite(out.vz) &&
                   std::isfinite(out.x) && std::isfinite(t_out);
        }

        s = ns;
        t += dt;
    }
    return false;
}

// 真空解析解（低伸解）。distance < 1e-4 时走近距直线极限，保证与解析分支在边界处连续。
static bool solve_vacuum(
    double v0, double distance, double height, const BallisticParams& p, BallisticSolution& out) {
    const double g = p.gravity;
    const double v2 = v0 * v0;

    // 几乎零距离：pitch = atan2(h, d)，飞行时间取直线极限 hypot(d, h) / v0
    if (distance < 1e-4) {
        // 竖直向上打不到：最高只能到 v0^2 / (2g)
        if (height > 0.0 && height > v2 / (2.0 * g)) return false;

        out.pitch = std::atan2(height, distance);
        out.fly_time = std::hypot(distance, height) / v0;
        out.impact_speed = std::sqrt(std::max(v2 - 2.0 * g * height, 0.0));
        out.solvable = true;
        if (!std::isfinite(out.pitch) || !std::isfinite(out.fly_time) ||
            !std::isfinite(out.impact_speed)) {
            out = BallisticSolution();
            return false;
        }
        return true;
    }

    const double disc = v2 * v2 - g * (g * distance * distance + 2.0 * height * v2);
    // 【关键】NaN 安全：disc 为 NaN 时 !(disc >= 0) 为真，直接判不可解
    if (!(disc >= 0.0)) return false;

    const double root = std::sqrt(disc);
    const double tan_pitch = (v2 - root) / (g * distance);
    const double pitch = std::atan(tan_pitch);
    const double c = std::cos(pitch);
    if (!(c > 1e-9)) return false;

    const double fly_time = distance / (v0 * c);
    // 能量守恒：落点高度 h 时的速度 sqrt(v0^2 - 2 g h)（h < 0 时更快，符合物理）
    const double impact_speed = std::sqrt(std::max(v2 - 2.0 * g * height, 0.0));
    if (!std::isfinite(pitch) || !std::isfinite(fly_time) || !std::isfinite(impact_speed)) {
        return false;
    }

    out.pitch = pitch;
    out.fly_time = fly_time;
    out.impact_speed = impact_speed;
    out.solvable = true;
    return true;
}

// 带阻力：以真空低伸解为种子，向「需要更大仰角」的方向扩展出变号区间，
// 再用试位法（Illinois）求根到 1e-6 rad 量级
// 【注意】这条路典型 20~25us、最坏约 80us（v0=15、8m），100Hz 主循环里默认不要开
static bool solve_with_drag(
    double v0, double distance, double height, const BallisticParams& p, BallisticSolution& out) {
    if (!std::isfinite(p.drag_dt) || !(p.drag_dt > 0.0) || !std::isfinite(p.drag_max_time) ||
        !(p.drag_max_time > 0.0)) {
        return false;
    }
    if (!(distance > 0.0)) return false;

    // 阻力只会让弹道更低：真空打不到的目标，阻力模型必然也打不到（可作为必要条件）
    BallisticSolution seed;
    if (!solve_vacuum(v0, distance, height, p, seed)) return false;

    const double theta_limit = 0.5 * PI - 0.01;
    const double dt = p.drag_dt;

    // f(theta) = z(水平距离 = distance) - height；命中条件为 f = 0
    auto eval = [&](double theta, double& f, State& st, double& t) -> bool {
        // 水平速度越小需要的积分时间越长；自适应上限避免高仰角被误判不可达
        const double cos_theta = std::max(std::cos(theta), 0.05);
        double t_max = 1.0 + 2.0 * distance / (v0 * cos_theta);
        t_max = std::min(t_max, p.drag_max_time);
        for (int attempt = 0; attempt < 3; ++attempt) {
            if (integrate_to_x(v0, theta, distance, p, dt, t_max, st, t)) {
                f = st.z - height;
                return std::isfinite(f);
            }
            if (t_max >= p.drag_max_time) return false;
            t_max = std::min(t_max * 1.5, p.drag_max_time);
        }
        return false;
    };

    State seed_state;
    double seed_time = 0.0;
    double seed_f = 0.0;
    const bool seed_ok = eval(seed.pitch, seed_f, seed_state, seed_time);
    if (seed_ok && std::abs(seed_f) < 1e-6) {
        out.pitch = seed.pitch;
        out.fly_time = seed_time;
        out.impact_speed = std::hypot(seed_state.vx, seed_state.vz);
        out.solvable = true;
        return std::isfinite(out.impact_speed);
    }

    // 找变号区间：一般阻力解需要比真空解更大的仰角，因此在种子点向上扩展；
    // 数值边界下若种子点偏高，则向下扩展。单个角度积分失败时继续尝试，不再 break。
    double theta_lo = seed.pitch;
    double theta_hi = seed.pitch;
    double f_lo = seed_ok ? seed_f : -1.0;  // 真空解处阻力弹道一定偏低，积分失败时按 f<0 处理
    double f_hi = 0.0;
    bool bracketed = false;
    double delta = 0.05;

    if (seed_ok && seed_f > 0.0) {
        double theta_pos = seed.pitch;  // 最近一个 f>0 的角度
        double f_pos = seed_f;
        double theta = seed.pitch;
        for (int i = 0; i < 64 && theta > -theta_limit; ++i) {
            theta = std::max(theta - delta, -theta_limit);
            double f = 0.0;
            State s2;
            double t2 = 0.0;
            // 单个角度积分失败不终止扫描：继续尝试更高/更低的角度，避免连带丢掉后面的解
            if (!eval(theta, f, s2, t2)) {
                delta = std::min(delta * 1.5, 1.2);
                continue;
            }
            if (f <= 0.0) {
                theta_lo = theta;
                f_lo = f;
                theta_hi = theta_pos;
                f_hi = f_pos;
                bracketed = true;
                break;
            }
            theta_pos = theta;
            f_pos = f;
            delta = std::min(delta * 1.5, 1.2);
        }
    } else {
        double theta = seed.pitch;
        for (int i = 0; i < 64; ++i) {
            theta = std::min(theta + delta, theta_limit);
            double f = 0.0;
            State s2;
            double t2 = 0.0;
            // 单个角度积分失败不终止扫描：继续尝试更高角度，避免连带丢掉后面的解
            if (!eval(theta, f, s2, t2)) {
                delta = std::min(delta * 1.5, 1.2);
                continue;
            }
            if (f >= 0.0) {
                theta_hi = theta;
                f_hi = f;
                bracketed = true;
                break;
            }
            theta_lo = theta;
            f_lo = f;
            if (theta >= theta_limit) break;
            delta = std::min(delta * 1.5, 1.2);
        }
    }

    if (!bracketed) return false;

    // 试位法（Illinois）求根：f 在括号内接近线性，通常 4~6 次积分即可收敛
    State candidate_state = seed_state;
    double candidate_time = seed_time;
    double theta_final = 0.5 * (theta_lo + theta_hi);
    for (int i = 0; i < 24; ++i) {
        const double denom = f_hi - f_lo;
        double candidate = 0.5 * (theta_lo + theta_hi);
        if (std::isfinite(denom) && denom > 1e-12) {
            candidate = theta_hi - f_hi * (theta_hi - theta_lo) / denom;
        }
        // 插值点必须落在括号内，否则退回二分（保证收敛）
        if (!(candidate > theta_lo && candidate < theta_hi)) {
            candidate = 0.5 * (theta_lo + theta_hi);
        }

        double f = 0.0;
        State s2;
        double t2 = 0.0;
        if (!eval(candidate, f, s2, t2)) return false;
        candidate_state = s2;
        candidate_time = t2;
        theta_final = candidate;

        if (std::abs(f) < 1e-5) break;
        if (f < 0.0) {
            theta_lo = candidate;
            f_lo = f;
            f_hi *= 0.5;  // Illinois 修正：抑制单侧停滞
        } else {
            theta_hi = candidate;
            f_hi = f;
            f_lo *= 0.5;
        }
        if (theta_hi - theta_lo < 1e-6) break;
    }

    out.pitch = theta_final;
    out.fly_time = candidate_time;
    out.impact_speed = std::hypot(candidate_state.vx, candidate_state.vz);
    if (!std::isfinite(out.pitch) || !std::isfinite(out.fly_time) ||
        !std::isfinite(out.impact_speed)) {
        out = BallisticSolution();
        return false;
    }
    out.solvable = true;
    return true;
}

double ballistics_wrap_pi(double angle) {
    // 非有限值原样返回：上层必须拒绝，不能把 NaN 洗成看似合法的 0
    if (!std::isfinite(angle)) return angle;
    // 归一化到 [-pi, pi)
    angle = std::fmod(angle + PI, 2.0 * PI);
    if (angle < 0.0) angle += 2.0 * PI;
    return angle - PI;
}

BallisticSolution ballistics_solve(
    double v0, double distance, double height, const BallisticParams& params) {
    BallisticSolution out;

    // 【关键】入口统一守卫：NaN/Inf 与非法参数一律返回不可解。
    // 否则 NaN 参与比较恒为 false，会绕过判别式、c 下限等全部判据得到 "solvable + NaN"。
    if (!std::isfinite(v0) || !std::isfinite(distance) || !std::isfinite(height) ||
        !std::isfinite(params.gravity) || !std::isfinite(params.drag_k)) {
        return out;
    }
    if (!(v0 > 1e-6) || distance < 0.0 || !(params.gravity > 0.0) || params.drag_k < 0.0) {
        return out;
    }

    BallisticSolution vacuum;
    const bool vacuum_ok = solve_vacuum(v0, distance, height, params, vacuum);

    // 近距时阻力可忽略，直接使用真空解（也让近距高差分支保持连续）
    if (distance < 1e-4) return vacuum_ok ? vacuum : BallisticSolution();

    if (params.drag_k > 0.0) {
        if (!vacuum_ok) return BallisticSolution();
        if (solve_with_drag(v0, distance, height, params, out)) return out;
        return BallisticSolution();
    }

    if (vacuum_ok) return vacuum;
    return BallisticSolution();
}

AimSolution ballistics_solve_moving(double v0, const AimPredictor& predictor,
    const BallisticParams& params, double launch_delay, int max_iterations, double tol) {
    AimSolution sol;
    if (!predictor) return sol;
    if (!std::isfinite(v0) || !std::isfinite(launch_delay) || !std::isfinite(tol)) return sol;
    if (!(v0 > 1e-6) || launch_delay < 0.0 || !(tol > 0.0)) return sol;

    const int max_iter = std::clamp(max_iterations, 1, 64);

    // 预测器返回值必须有限且距离非负，否则整个迭代解不可信
    auto valid_pred = [](const AimPrediction& p) {
        return std::isfinite(p.yaw) && std::isfinite(p.distance) && std::isfinite(p.height) &&
               p.distance >= 0.0;
    };

    // 首帧按「出膛时刻」预测：观测/解算延迟由 launch_delay 表达
    double t_epoch = launch_delay;
    AimPrediction pred = predictor(t_epoch);
    if (!valid_pred(pred)) return sol;
    BallisticSolution b = ballistics_solve(v0, pred.distance, pred.height, params);

    if (!b.solvable) {
        // 当前时刻无解不一定永远无解（目标正在进入射程）：按粗略飞行时间再做一次带提前量的试探
        const double t_guess = std::max(0.02, pred.distance / v0);
        if (!std::isfinite(t_guess) || t_guess > 10.0) return sol;
        const AimPrediction pred2 = predictor(launch_delay + t_guess);
        if (!valid_pred(pred2)) return sol;
        const BallisticSolution b2 = ballistics_solve(v0, pred2.distance, pred2.height, params);
        if (!b2.solvable) return sol;
        t_epoch = launch_delay + t_guess;
        pred = pred2;
        b = b2;
    }

    sol.launch_delay = launch_delay;

    for (int i = 0; i < max_iter; ++i) {
        sol.iterations = i + 1;
        sol.yaw = pred.yaw;
        sol.pitch = b.pitch;
        sol.fly_time = b.fly_time;
        sol.distance = pred.distance;
        sol.height = pred.height;

        // 本轮求得的命中时刻 = 出膛时刻 + 飞行时间；与上一轮预测时刻的差即残差
        const double t_next = launch_delay + b.fly_time;
        const double residual = std::abs(t_next - t_epoch);
        sol.residual = residual;

        if (std::isfinite(residual) && residual < tol) {
            sol.converged = true;
            sol.solvable = true;
            return sol;
        }

        // 预测时刻回退说明迭代在来回摆动：取中点抑制振荡，否则直接推进
        const double t_advance = (t_next < t_epoch) ? 0.5 * (t_epoch + t_next) : t_next;
        if (!std::isfinite(t_advance)) return sol;
        t_epoch = t_advance;

        pred = predictor(t_epoch);
        if (!valid_pred(pred)) return sol;
        b = ballistics_solve(v0, pred.distance, pred.height, params);
        if (!b.solvable) return sol;
    }

    // 迭代用尽仍未收敛：绝不能把未收敛的角度标成可解，保留 iterations/residual 供调试
    sol.solvable = false;
    sol.converged = false;
    return sol;
}

std::vector<ProjectileState> ballistics_simulate(
    double v0, double pitch, const BallisticParams& params, double t_end, double dt) {
    std::vector<ProjectileState> out;
    if (!std::isfinite(v0) || !std::isfinite(pitch) || !std::isfinite(t_end) ||
        !std::isfinite(dt) || !std::isfinite(params.gravity) || !std::isfinite(params.drag_k)) {
        return out;
    }
    if (!(v0 > 0.0) || !(dt > 0.0) || !(t_end > 0.0) || !(params.gravity > 0.0) ||
        params.drag_k < 0.0) {
        return out;
    }

    // 【关键】步数上限：t_end/dt 极端组合（如 1e9 / 1e-9）会让 reserve 抛 length_error，
    // 这里直接按非法参数处理，返回空轨迹而不是让异常穿透到调用方
    const double steps = std::ceil(t_end / dt);
    if (!std::isfinite(steps) || steps > 1e6) return out;

    out.reserve(static_cast<std::size_t>(steps) + 2);

    State s{0.0, 0.0, v0 * std::cos(pitch), v0 * std::sin(pitch)};
    double t = 0.0;
    out.push_back({t, s.x, s.z, s.vx, s.vz});

    while (t < t_end) {
        // 【关键】末步截断到 t_end，保证 traj.back().t 严格等于 t_end（自检因此可以收紧容差）
        const double h = std::min(dt, t_end - t);
        s = rk4_step(s, h, params.gravity, params.drag_k);
        if (!std::isfinite(s.x) || !std::isfinite(s.z) || !std::isfinite(s.vx) ||
            !std::isfinite(s.vz)) {
            return out;
        }
        t += h;
        out.push_back({t, s.x, s.z, s.vx, s.vz});
    }
    return out;
}
