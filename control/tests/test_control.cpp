#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <random>
#include <string>

#include "ballistics.hpp"
#include "fire_control.hpp"

static const double PI = 3.14159265358979323846;

static int g_failures = 0;

static void check(bool cond, const std::string& what) {
    std::printf("[%s] %s\n", cond ? " ok " : "FAIL", what.c_str());
    if (!cond) g_failures++;
}

static void check_near(double actual, double expect, double tol, const std::string& what) {
    const bool ok = std::abs(actual - expect) <= tol;
    std::printf("[%s] %s (actual=%.6f expect=%.6f tol=%.6f)\n", ok ? " ok " : "FAIL",
        what.c_str(), actual, expect, tol);
    if (!ok) g_failures++;
}

// 用数值积分验证解析解：以解出的仰角发射，飞到 fly_time 时应当落在 (distance, height)
static void verify_hit(double v0, double distance, double height) {
    const BallisticSolution sol = ballistics_solve(v0, distance, height);
    if (!sol.solvable) {
        check(false, "solve solvable");
        return;
    }

    const auto traj = ballistics_simulate(v0, sol.pitch, BallisticParams(), sol.fly_time, 1e-4);
    if (traj.empty()) {
        check(false, "simulate 返回非空轨迹");
        return;
    }
    const ProjectileState& end = traj.back();

    char buf[160];
    std::snprintf(buf, sizeof(buf), "hit d=%.1f h=%.1f pitch=%.4f t=%.4f -> x=%.6f z=%.6f",
        distance, height, sol.pitch, sol.fly_time, end.x, end.z);
    std::printf("       %s\n", buf);

    // 仿真末步已严格截断到 t_end，容差可以收紧到解析解的真实精度量级
    check_near(end.t, sol.fly_time, 1e-9, "impact t 严格等于 fly_time");
    check_near(end.x, distance, 1e-3, "impact x matches distance");
    check_near(end.z, height, 1e-3, "impact z matches height");
    check_near(std::hypot(end.vx, end.vz), sol.impact_speed, 1e-3, "impact_speed 与末速度一致");
}

int main() {
    std::printf("================ 弹道解算 ================\n");
    verify_hit(23.0, 5.0, 0.0);
    verify_hit(23.0, 3.0, 0.5);
    verify_hit(23.0, 7.0, -0.3);
    verify_hit(15.0, 4.0, 0.0);

    {
        const BallisticSolution s = ballistics_solve(23.0, 60.0, 0.0);
        check(!s.solvable, "60m 在 23m/s 下无解（超出射程）");
    }
    {
        const BallisticSolution s = ballistics_solve(23.0, 0.0, 0.5);
        check(s.solvable, "零距离有解");
        check(s.pitch > 0.0, "零距离且目标在上方时仰角为正");
        check(s.fly_time > 0.01, "零距离且目标在上方时飞行时间非 0（竖直段）");
    }
    {
        const BallisticSolution s1 = ballistics_solve(20.0, 6.0, 0.0);
        const BallisticSolution s2 = ballistics_solve(30.0, 6.0, 0.0);
        check(s2.pitch < s1.pitch, "初速越高所需仰角越小");
        check(s2.fly_time < s1.fly_time, "初速越高飞行时间越短");
    }
    {
        // 零距离分支与解析分支的连续性：d=5e-5 走近距分支，d=1e-4 走解析分支
        const BallisticSolution a = ballistics_solve(23.0, 5e-5, -0.5);
        const BallisticSolution b = ballistics_solve(23.0, 1e-4, -0.5);
        check(a.solvable && b.solvable, "零距离边界两侧均可解");
        check_near(a.pitch, b.pitch, 1e-3, "零距离分支与解析分支 pitch 连续");
        check_near(a.fly_time, b.fly_time, 1e-3, "零距离分支与解析分支 fly_time 连续");
    }
    {
        // 近距竖直极限：h > v0^2/(2g) 时打不到
        check(!ballistics_solve(23.0, 0.0, 30.0).solvable, "近距高差超过竖直极限时不可解");
    }
    {
        // 真空 impact_speed 按能量守恒，不再恒等于 v0
        const BallisticSolution s = ballistics_solve(23.0, 5.0, 0.5);
        const double expect = std::sqrt(23.0 * 23.0 - 2.0 * 9.7833 * 0.5);
        check_near(s.impact_speed, expect, 1e-9, "真空 impact_speed 能量守恒");
        check(s.impact_speed < 23.0, "向上打时落点速度小于初速");
    }

    std::printf("\n================ 弹道输入安全（NaN/Inf/非法参数） ================\n");
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();

        check(!ballistics_solve(nan, 5.0, 0.0).solvable, "NaN 初速 -> 不可解");
        check(!ballistics_solve(23.0, nan, 0.0).solvable, "NaN 距离 -> 不可解");
        check(!ballistics_solve(23.0, 5.0, nan).solvable, "NaN 高差 -> 不可解");
        check(!ballistics_solve(inf, 5.0, 0.0).solvable, "Inf 初速 -> 不可解");
        check(!ballistics_solve(23.0, inf, 0.0).solvable, "Inf 距离 -> 不可解");
        check(!ballistics_solve(1e200, 5.0, 0.0).solvable, "极大初速（平方溢出）-> 不可解");
        check(!ballistics_solve(-1.0, 5.0, 0.0).solvable, "负初速 -> 不可解");
        check(!ballistics_solve(23.0, -1.0, 0.0).solvable, "负距离 -> 不可解");

        BallisticParams p;
        p.gravity = 0.0;
        check(!ballistics_solve(23.0, 5.0, 0.0, p).solvable, "gravity=0 -> 不可解");
        p.gravity = nan;
        check(!ballistics_solve(23.0, 5.0, 0.0, p).solvable, "gravity=NaN -> 不可解");
        p = BallisticParams();
        p.drag_k = -0.02;
        check(!ballistics_solve(23.0, 5.0, 0.0, p).solvable, "drag_k<0 不再被静默当真空");
        p.drag_k = nan;
        check(!ballistics_solve(23.0, 5.0, 0.0, p).solvable, "drag_k=NaN -> 不可解");

        AimPredictor nan_pred = [](double) {
            AimPrediction q;
            q.distance = std::numeric_limits<double>::quiet_NaN();
            return q;
        };
        check(!ballistics_solve_moving(23.0, nan_pred).solvable, "NaN 预测器 -> 不可解");
    }

    std::printf("\n================ wrap_pi 边界语义 ================\n");
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        check_near(ballistics_wrap_pi(0.5 * PI), 0.5 * PI, 1e-12, "wrap_pi(pi/2)");
        check_near(ballistics_wrap_pi(PI), -PI, 1e-12, "wrap_pi(pi) = -pi（[-pi, pi) 语义）");
        check_near(ballistics_wrap_pi(-PI), -PI, 1e-12, "wrap_pi(-pi) = -pi");
        check_near(ballistics_wrap_pi(3.0 * PI), -PI, 1e-12, "wrap_pi(3pi) = -pi");
        check_near(ballistics_wrap_pi(-3.0 * PI), -PI, 1e-12, "wrap_pi(-3pi) = -pi");
        check_near(ballistics_wrap_pi(PI + 0.1), -PI + 0.1, 1e-12, "wrap_pi(pi+0.1)");
        check(std::isnan(ballistics_wrap_pi(nan)), "wrap_pi(NaN) 原样传播 NaN（上层拒绝）");
        check(std::isinf(ballistics_wrap_pi(inf)), "wrap_pi(Inf) 原样传播 Inf（上层拒绝）");
        check_near(ballistics_wrap_pi(2.0 * PI), 0.0, 1e-12, "2*pi 归一化为 0");
    }

    std::printf("\n================ 带阻力模型（可选） ================\n");
    {
        BallisticParams drag;
        drag.drag_k = 0.02;

        const BallisticSolution vac = ballistics_solve(23.0, 6.0, 0.0);
        const BallisticSolution drg = ballistics_solve(23.0, 6.0, 0.0, drag);
        check(drg.solvable, "阻力模型有解");
        check(drg.pitch > vac.pitch, "阻力模型需要更大的仰角");

        const auto traj = ballistics_simulate(23.0, drg.pitch, drag, drg.fly_time, 5e-4);
        if (traj.empty()) {
            check(false, "阻力仿真返回非空轨迹");
        } else {
            check_near(traj.back().t, drg.fly_time, 1e-9, "阻力仿真末点时间严格等于 fly_time");
            check_near(traj.back().x, 6.0, 5e-4, "阻力模型落点 x");
            check_near(traj.back().z, 0.0, 5e-4, "阻力模型落点 z");
            check_near(std::hypot(traj.back().vx, traj.back().vz), drg.impact_speed, 1e-3,
                "阻力 impact_speed 与仿真末速一致");
        }
    }
    {
        // 负高度近距：所需仰角低于旧实现的扫描下界 -0.25 rad，旧实现会漏解
        BallisticParams drag;
        drag.drag_k = 0.02;

        const BallisticSolution low1 = ballistics_solve(15.0, 0.5, -0.2, drag);
        check(low1.solvable, "阻力：d=0.5 h=-0.2 可解（负低伸角）");
        const BallisticSolution low2 = ballistics_solve(23.0, 1.0, -0.4, drag);
        check(low2.solvable, "阻力：d=1 h=-0.4 可解（负低伸角）");
        const BallisticSolution high = ballistics_solve(15.0, 1.0, 3.0, drag);
        check(high.solvable, "阻力：d=1 h=3 可解（大仰角）");

        if (low1.solvable) {
            const auto traj = ballistics_simulate(15.0, low1.pitch, drag, low1.fly_time, 5e-4);
            if (traj.empty()) {
                check(false, "负低伸角仿真返回非空轨迹");
            } else {
                check_near(traj.back().x, 0.5, 5e-4, "负低伸角落点 x");
                check_near(traj.back().z, -0.2, 5e-4, "负低伸角落点 z");
            }
        }
    }
    {
        // 包线扫描：真空可解的目标，阻力模型不应因扫描区间/积分时长误报无解
        BallisticParams drag;
        drag.drag_k = 0.02;
        const double v0s[] = {15.0, 18.0, 23.0, 30.0};
        int vacuum_ok = 0;
        int drag_missed = 0;
        for (double v0 : v0s) {
            for (int di = 1; di <= 8; ++di) {
                for (int hi = -4; hi <= 4; ++hi) {
                    const double d = static_cast<double>(di);
                    const double h = 0.125 * static_cast<double>(hi);
                    if (!ballistics_solve(v0, d, h).solvable) continue;
                    vacuum_ok++;
                    const BallisticSolution drg = ballistics_solve(v0, d, h, drag);
                    if (!drg.solvable) drag_missed++;
                }
            }
        }
        std::printf("       包线扫描：真空可解 %d 组，阻力误判无解 %d 组\n", vacuum_ok,
            drag_missed);
        check(vacuum_ok > 200, "包线扫描样本数足够");
        check(drag_missed == 0, "阻力模型在包线内不再漏掉真空可解的合法解");
    }

    std::printf("\n================ 随机样本：解析解 vs 数值积分 ================\n");
    {
        std::mt19937 rng(20240607u);
        std::uniform_real_distribution<double> dv(15.0, 30.0);
        std::uniform_real_distribution<double> dd(0.5, 8.0);
        std::uniform_real_distribution<double> dh(-1.0, 1.0);

        int solvable = 0;
        double max_err = 0.0;
        for (int i = 0; i < 300; ++i) {
            const double v0 = dv(rng);
            const double d = dd(rng);
            const double h = dh(rng);
            const BallisticSolution sol = ballistics_solve(v0, d, h);
            if (!sol.solvable) continue;
            solvable++;
            const auto traj = ballistics_simulate(v0, sol.pitch, BallisticParams(), sol.fly_time, 4e-4);
            if (traj.empty()) {
                max_err = 1e9;
                continue;
            }
            const double err =
                std::max(std::abs(traj.back().x - d), std::abs(traj.back().z - h));
            if (err > max_err) max_err = err;
        }
        std::printf("       随机样本 %d 组，可解 %d 组，最大落点误差 %.3e m\n", 300, solvable,
            max_err);
        check(solvable > 200, "随机样本多数可解（覆盖 0.5~8m 包线）");
        check(max_err < 1e-3, "随机样本解析解落点误差 < 1mm");
    }
    {
        // 仿真非法参数与末步截断
        check(ballistics_simulate(23.0, 0.0, BallisticParams(), 0.0, 1e-3).empty(),
            "t_end<=0 返回空轨迹");
        check(ballistics_simulate(23.0, 0.0, BallisticParams(), 1.0, 0.0).empty(),
            "dt<=0 返回空轨迹");
        check(ballistics_simulate(std::numeric_limits<double>::quiet_NaN(), 0.0,
                  BallisticParams(), 1.0, 1e-3)
                  .empty(),
            "NaN 初速返回空轨迹");
        const auto traj = ballistics_simulate(23.0, 0.2, BallisticParams(), 0.0031, 1e-3);
        check(!traj.empty() && std::abs(traj.back().t - 0.0031) < 1e-12,
            "仿真末步严格截断到 t_end");
    }

    std::printf("\n================ 移动目标迭代 ================\n");
    {
        // 目标以 3 m/s 迎面接近，初距 6 m
        AimPredictor predictor = [](double t) {
            AimPrediction p;
            p.yaw = 0.3;
            p.distance = 6.0 - 3.0 * t;
            p.height = 0.2;
            return p;
        };

        const AimSolution s = ballistics_solve_moving(23.0, predictor);
        check(s.solvable, "移动目标有解");
        check(s.converged, "移动目标迭代收敛");
        check(s.residual < 1e-4 + 1e-12, "移动目标残差小于收敛阈值");
        check(s.iterations >= 2, "移动目标需要迭代");
        std::printf("       3m/s 迎面（初距 6m）迭代 %d 次，残差 %.2e s\n", s.iterations,
            s.residual);
        check(s.distance < 6.0, "瞄准距离有提前量");
        check_near(s.yaw, 0.3, 1e-9, "yaw 来自预测器");

        // 固定点一致性：命中时刻的预测状态应与返回解一致
        const AimPrediction at_hit = predictor(s.fly_time);
        check_near(s.distance, at_hit.distance, 1e-3, "命中时刻距离与预测器一致");
        check_near(s.height, at_hit.height, 1e-9, "命中时刻高差与预测器一致");

        const auto traj = ballistics_simulate(23.0, s.pitch, BallisticParams(), s.fly_time, 1e-4);
        if (traj.empty()) {
            check(false, "移动目标仿真返回非空轨迹");
        } else {
            check_near(traj.back().x, s.distance, 1e-3, "移动目标解落点 x");
            check_near(traj.back().z, s.height, 1e-3, "移动目标解落点 z");
        }
    }
    {
        // 【blocker】出膛延迟必须进入目标提前量：横向 2 m/s、5 m、30ms 延迟
        const double target_speed = 2.0;
        const double target_distance = 5.0;
        AimPredictor lateral = [&](double t) {
            AimPrediction p;
            p.yaw = std::atan2(target_speed * t, target_distance);
            p.distance = target_distance;
            p.height = 0.0;
            return p;
        };

        const double delay = 0.03;
        const AimSolution s = ballistics_solve_moving(23.0, lateral, BallisticParams(), delay);
        check(s.solvable && s.converged, "带出膛延迟的横向移动目标收敛");

        const double hit_epoch = delay + s.fly_time;
        const double aim_y = target_distance * std::tan(s.yaw);
        const double target_y = target_speed * hit_epoch;
        check_near(aim_y, target_y, 1e-3, "瞄准方向对应「出膛+飞行」时刻的目标位置");
        check(std::abs(aim_y - target_y) < 0.01, "计入出膛延迟后横向落点偏差 < 1cm");

        // 旧行为（launch_delay=0）会漏掉 v_target * delay 的提前量
        const AimSolution old = ballistics_solve_moving(23.0, lateral);
        const double old_miss = std::abs(target_distance * std::tan(old.yaw) -
                                         target_speed * (delay + old.fly_time));
        std::printf("       漏算出膛延迟的横向偏差 %.4f m\n", old_miss);
        check(old_miss > 0.01, "漏掉 30ms 出膛延迟时横向偏差明显超过 1cm");
    }
    {
        // 迭代次数用尽仍未收敛：必须明确标记不可解，不能静默返回坏解
        AimPredictor headon14 = [](double t) {
            AimPrediction p;
            p.yaw = 0.0;
            p.distance = std::max(8.0 - 14.0 * t, 0.0);
            p.height = 0.0;
            return p;
        };
        const AimSolution bad = ballistics_solve_moving(15.0, headon14, BallisticParams(), 0.0, 1);
        check(!bad.solvable, "迭代次数不足 -> solvable=false");
        check(!bad.converged, "迭代次数不足 -> converged=false");
        check(bad.iterations == 1, "失败时保留 iterations 供调试");

        const AimSolution good = ballistics_solve_moving(15.0, headon14);
        check(good.solvable && good.converged, "迎头 14m/s 在默认迭代次数内收敛");
        std::printf("       迎头 14m/s 迭代 %d 次，残差 %.2e s\n", good.iterations, good.residual);

        // tol 非法（<=0）时必须拒绝，而不是永远不收敛后返回坏解
        AimPredictor still = [](double) {
            AimPrediction p;
            p.distance = 6.0;
            return p;
        };
        check(!ballistics_solve_moving(23.0, still, BallisticParams(), 0.0, 16, 0.0).solvable,
            "tol<=0 非法参数被拒绝");
    }
    {
        // 预测器中途返回 NaN：整体不可解
        int calls = 0;
        AimPredictor flaky = [&calls](double) {
            AimPrediction p;
            calls++;
            p.distance = (calls > 1) ? std::numeric_limits<double>::quiet_NaN() : 6.0;
            return p;
        };
        check(!ballistics_solve_moving(23.0, flaky).solvable, "预测器中途返回 NaN -> 不可解");
    }
    {
        // t=0 无解但带提前量后存在固定点：应先用粗略飞行时间重试初值
        AimPredictor incoming = [](double t) {
            AimPrediction p;
            p.distance = std::max(55.0 - 14.0 * t, 0.0);
            p.yaw = 0.0;
            p.height = 0.0;
            return p;
        };
        const AimSolution s = ballistics_solve_moving(23.0, incoming);
        check(s.solvable && s.converged, "t=0 无解但带提前量后有固定点（重试初值）");
        check(s.distance < 55.0, "重试初值确实包含提前量");
    }
    {
        AimPredictor impossible = [](double) {
            AimPrediction p;
            p.yaw = 0.0;
            p.distance = 80.0;
            p.height = 0.0;
            return p;
        };
        const AimSolution s = ballistics_solve_moving(23.0, impossible);
        check(!s.solvable, "不可解的移动目标会被标记");
    }

    std::printf("\n================ 开火决定 ================\n");
    {
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 2;
        cfg.cooldown = 0.10;

        FireController fc(cfg);
        GimbalState gimbal{0.0, 0.0, 0.0, 0.0};

        AimTarget aim;
        aim.valid = true;
        aim.yaw = 0.0;
        aim.pitch = 0.0;
        aim.distance = 5.0;
        aim.fly_time = 0.22;

        const FireResult r1 = fc.decide(gimbal, aim, 0.00);
        check(!r1.fire && r1.reason == FireReason::WARMUP, "第 1 帧 -> 预热");

        const FireResult r2 = fc.decide(gimbal, aim, 0.01);
        check(r2.fire && r2.reason == FireReason::OK, "第 2 帧 -> 开火");
        check(r2.fire_edge, "开火首帧带上升沿标志");

        const FireResult r3 = fc.decide(gimbal, aim, 0.02);
        check(!r3.fire, "开火后确认计数清零");

        const FireResult r4 = fc.decide(gimbal, aim, 0.03);
        check(!r4.fire && r4.reason == FireReason::COOLDOWN, "冷却中禁止第二发");

        // 冷却期间已在持续确认，冷却一结束就应当开火
        const FireResult r5 = fc.decide(gimbal, aim, 0.20);
        check(r5.fire, "冷却结束立即开火（已持续确认）");

        std::printf("       容差: yaw=%.4f rad (%.2f 度), pitch=%.4f rad, margin=%.3f\n",
            r2.yaw_tolerance, r2.yaw_tolerance * 57.2958, r2.pitch_tolerance, r2.margin);
    }

    {
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 1;

        FireController fc(cfg);
        GimbalState gimbal{0.0, 0.0, 0.0, 0.0};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;

        aim.yaw = 0.5;
        check(fc.decide(gimbal, aim, 0.0).reason == FireReason::MISALIGNED, "角度超差");

        aim.yaw = 0.0;
        aim.distance = 20.0;
        check(fc.decide(gimbal, aim, 0.0).reason == FireReason::OUT_OF_RANGE, "距离越界");

        aim.distance = 5.0;
        aim.valid = false;
        check(fc.decide(gimbal, aim, 0.0).reason == FireReason::NO_TARGET, "无目标");

        cfg.enable = false;
        fc.set_config(cfg);
        aim.valid = true;
        check(fc.decide(gimbal, aim, 0.0).reason == FireReason::DISABLED, "总开关关闭");
    }

    {
        // 云台超前预测：以 2 rad/s 转动，30ms 后应超前 0.06 rad
        FireConfig cfg;
        cfg.fire_delay = 0.03;
        cfg.confirm_frames = 1;
        cfg.predict_gimbal = true;

        FireController fc(cfg);
        GimbalState gimbal{0.0, 0.0, 2.0, 0.0};

        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        aim.yaw = 0.06;  // 正好等于 2 rad/s * 30ms
        aim.pitch = 0.0;

        check(fc.decide(gimbal, aim, 0.0).fire, "云台超前预测补偿 30ms 延迟");

        FireConfig no_lead = cfg;
        no_lead.predict_gimbal = false;
        FireController fc2(no_lead);
        check(!fc2.decide(gimbal, aim, 0.0).fire, "关掉超前预测后同样场景判为超差");
    }

    std::printf("\n================ 开火输入安全（NaN/Inf） ================\n");
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();

        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 1;
        cfg.predict_gimbal = false;
        FireController fc(cfg);

        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        check(fc.decide(gimbal, aim, 0.0).fire, "有限输入基线：对准即开火");

        auto expect_invalid = [&fc](const GimbalState& g, const AimTarget& a, double now,
                                 const char* what) {
            const FireResult r = fc.decide(g, a, now);
            check(!r.fire && r.reason == FireReason::INVALID_INPUT, what);
        };

        const double now = 1.0;
        {
            AimTarget bad = aim;
            bad.distance = nan;
            expect_invalid(gimbal, bad, now, "NaN distance -> INVALID_INPUT，绝不开火");
        }
        {
            AimTarget bad = aim;
            bad.yaw = nan;
            expect_invalid(gimbal, bad, now, "NaN aim.yaw -> INVALID_INPUT");
        }
        {
            AimTarget bad = aim;
            bad.pitch = inf;
            expect_invalid(gimbal, bad, now, "Inf aim.pitch -> INVALID_INPUT");
        }
        {
            AimTarget bad = aim;
            bad.armor_width = nan;
            expect_invalid(gimbal, bad, now, "NaN armor_width -> INVALID_INPUT");
        }
        {
            AimTarget bad = aim;
            bad.armor_height = nan;
            expect_invalid(gimbal, bad, now, "NaN armor_height -> INVALID_INPUT");
        }
        {
            GimbalState bad = gimbal;
            bad.yaw = nan;
            expect_invalid(bad, aim, now, "NaN gimbal.yaw -> INVALID_INPUT");
        }
        {
            GimbalState bad = gimbal;
            bad.yaw_rate = nan;
            expect_invalid(bad, aim, now, "NaN gimbal.yaw_rate -> INVALID_INPUT");
        }
        {
            GimbalState bad = gimbal;
            bad.pitch = inf;
            expect_invalid(bad, aim, now, "Inf gimbal.pitch -> INVALID_INPUT");
        }
        expect_invalid(gimbal, aim, nan, "NaN now_s -> INVALID_INPUT（冷却不能被绕过）");

        // 非有限输入必须清空确认：预热一帧 -> NaN 输入 -> 重新预热而不是直接开火
        FireConfig cfg2;
        cfg2.fire_delay = 0.0;
        cfg2.confirm_frames = 2;
        cfg2.predict_gimbal = false;
        FireController fc2(cfg2);
        GimbalState g2{};
        AimTarget a2;
        a2.valid = true;
        a2.distance = 5.0;
        check(fc2.decide(g2, a2, 0.0).reason == FireReason::WARMUP, "NaN 前先预热一帧");
        AimTarget bad2 = a2;
        bad2.distance = nan;
        check(fc2.decide(g2, bad2, 0.01).reason == FireReason::INVALID_INPUT, "NaN 帧被拒绝");
        check(fc2.decide(g2, a2, 0.02).reason == FireReason::WARMUP, "NaN 输入清空确认计数");
    }

    std::printf("\n================ 时钟回退 / 数据新鲜度 ================\n");
    {
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 1;
        cfg.cooldown = 10.0;

        FireController fc(cfg);
        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;

        check(fc.decide(gimbal, aim, 100.0).fire, "t=100 开火");
        const FireResult rolled = fc.decide(gimbal, aim, 1.0);
        check(!rolled.fire && rolled.reason == FireReason::INVALID_TIME,
            "时钟回退 -> INVALID_TIME，不会锁死也不会绕过冷却");
        // 【关键】回退不得清除射频状态，否则「开火→回退→前进」可以无限连发
        check(fc.decide(gimbal, aim, 101.0).reason == FireReason::COOLDOWN,
            "时钟恢复后仍在冷却，射频限制未被回退绕过");
        check(fc.decide(gimbal, aim, 111.0).fire, "冷却结束后可再次开火（不会锁死）");
    }
    {
        FireConfig cfg;
        cfg.fire_delay = 0.03;
        cfg.pipeline_latency = 0.0;
        cfg.confirm_frames = 1;
        cfg.predict_gimbal = false;

        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        aim.timestamp_s = 1.0;
        aim.launch_delay = 0.03;

        FireController fc(cfg);
        check(fc.decide(gimbal, aim, 1.0).fire, "时间戳+launch_delay 一致时可开火");

        FireController fc2(cfg);
        check(fc2.decide(gimbal, aim, 1.2).reason == FireReason::STALE, "瞄准数据过期 -> STALE");

        FireController fc3(cfg);
        AimTarget no_delay = aim;
        no_delay.launch_delay = -1.0;
        check(fc3.decide(gimbal, no_delay, 1.0).reason == FireReason::INVALID_INPUT,
            "有观测时刻却缺少 launch_delay -> INVALID_INPUT");

        FireController fc4(cfg);
        AimTarget wrong_delay = aim;
        wrong_delay.launch_delay = 0.0;  // 旧 solve_moving 行为：漏算出膛延迟
        check(fc4.decide(gimbal, wrong_delay, 1.0).reason == FireReason::STALE,
            "launch_delay 与 fire_delay 不一致 -> STALE（提前量漏算被拦截）");

        FireController fc5(cfg);
        check(fc5.decide(gimbal, aim, 0.5).reason == FireReason::STALE,
            "now 早于观测时刻 -> STALE");
    }
    {
        // 云台姿态按采样时间戳外推到出膛时刻（补偿上行链路年龄）
        FireConfig cfg;
        cfg.fire_delay = 0.03;
        cfg.pipeline_latency = 0.01;
        cfg.confirm_frames = 1;
        cfg.predict_gimbal = true;

        FireController fc(cfg);
        GimbalState gimbal{0.0, 0.0, 2.0, 0.0, 0.001};  // 采样于 t=1ms
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        aim.timestamp_s = 0.001;
        aim.launch_delay = 0.04;  // 链路 10ms + 发射 30ms
        aim.yaw = 0.08;           // 2 rad/s * 40ms

        check(fc.decide(gimbal, aim, 0.011).fire,
            "云台按采样时间戳外推到出膛时刻（含链路年龄）");
    }

    std::printf("\n================ 确认/去重/切目标/状态机 ================\n");
    {
        // 同一帧数据重复调用：确认只应累计一次
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 2;
        cfg.predict_gimbal = false;
        FireController fc(cfg);
        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        aim.timestamp_s = 1.0;
        aim.launch_delay = 0.0;

        check(fc.decide(gimbal, aim, 1.0).reason == FireReason::WARMUP, "同帧第 1 次调用 -> 预热");
        check(fc.decide(gimbal, aim, 1.0).reason == FireReason::WARMUP,
            "同一帧重复调用不累计确认（第 2 次仍预热）");

        AimTarget next = aim;
        next.timestamp_s = 1.01;
        const FireResult fire = fc.decide(gimbal, next, 1.01);
        check(fire.fire, "数据更新后才累计确认并开火");
    }
    {
        // 切目标：track_id 变化时清空确认，不继承旧目标帧
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 2;
        cfg.predict_gimbal = false;
        FireController fc(cfg);
        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        aim.timestamp_s = 2.0;
        aim.launch_delay = 0.0;
        aim.track_id = 1;

        check(fc.decide(gimbal, aim, 2.0).reason == FireReason::WARMUP, "目标 1 预热");
        AimTarget other = aim;
        other.track_id = 2;
        other.timestamp_s = 2.01;
        check(fc.decide(gimbal, other, 2.01).reason == FireReason::WARMUP,
            "切目标后确认清零（不继承旧目标确认）");
        AimTarget other2 = other;
        other2.timestamp_s = 2.02;
        check(fc.decide(gimbal, other2, 2.02).fire, "新目标连续两帧后开火");
    }
    {
        // 单帧角度大跳变：即使仍在容差内也要清确认
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 2;
        cfg.predict_gimbal = false;
        cfg.max_aim_jump = 0.005;
        FireController fc(cfg);
        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        aim.timestamp_s = 3.0;
        aim.launch_delay = 0.0;

        check(fc.decide(gimbal, aim, 3.0).reason == FireReason::WARMUP, "跳变前预热一帧");
        AimTarget jumped = aim;
        jumped.yaw = 0.008;  // 容差内（约 0.012 rad），但超过 max_aim_jump
        jumped.timestamp_s = 3.01;
        check(fc.decide(gimbal, jumped, 3.01).reason == FireReason::WARMUP,
            "单帧角度跳变 -> 清空确认（不直接开火）");
        AimTarget stable = jumped;
        stable.timestamp_s = 3.02;
        check(fc.decide(gimbal, stable, 3.02).fire, "跳变稳定后再确认两帧开火");
    }
    {
        // reset 只清确认、保留射频冷却
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 1;
        cfg.cooldown = 0.5;
        cfg.predict_gimbal = false;
        FireController fc(cfg);
        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;

        check(fc.decide(gimbal, aim, 0.0).fire, "首发开火");
        fc.reset();
        check(fc.decide(gimbal, aim, 0.001).reason == FireReason::COOLDOWN,
            "reset 只清确认，不绕过射频冷却");
        fc.reset_fire_state();
        check(fc.decide(gimbal, aim, 0.002).fire, "reset_fire_state 才清射频状态");
    }
    {
        // DISABLED 也要清确认，重新使能后不能少一帧确认直接开火
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 2;
        cfg.predict_gimbal = false;
        FireController fc(cfg);
        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;

        check(fc.decide(gimbal, aim, 0.0).reason == FireReason::WARMUP, "确认 1 帧");
        FireConfig off = cfg;
        off.enable = false;
        fc.set_config(off);
        check(fc.decide(gimbal, aim, 0.01).reason == FireReason::DISABLED, "关闭总开关");
        FireConfig on = cfg;
        on.enable = true;
        fc.set_config(on);
        check(fc.decide(gimbal, aim, 0.02).reason == FireReason::WARMUP,
            "重新使能后确认计数已清零（不直接开火）");
    }
    {
        // 角速度野值：超限拒绝开火而不是钳位造假
        FireConfig cfg;
        cfg.fire_delay = 0.03;
        cfg.confirm_frames = 1;
        cfg.predict_gimbal = true;
        cfg.max_rate = 10.0;
        FireController fc(cfg);
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        aim.yaw = 0.0;

        GimbalState fast{0.0, 0.0, 100.0, 0.0, -1.0};
        const FireResult r = fc.decide(fast, aim, 0.0);
        check(!r.fire && r.reason == FireReason::RATE_UNRELIABLE,
            "角速度超限 -> RATE_UNRELIABLE（不钳位后开火）");

        // 未做 ±pi 回绕的差分野值（约 628 rad/s）同样被拒绝
        GimbalState wrapped_noise{0.0, 0.0, 628.0, 0.0, -1.0};
        check(fc.decide(wrapped_noise, aim, 0.01).reason == FireReason::RATE_UNRELIABLE,
            "±pi 回绕野值 -> RATE_UNRELIABLE");
    }
    {
        // 置信度下限
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 1;
        cfg.predict_gimbal = false;
        cfg.min_confidence = 0.5;
        FireController fc(cfg);
        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        aim.confidence = 0.2;
        check(fc.decide(gimbal, aim, 0.0).reason == FireReason::LOW_CONFIDENCE,
            "低置信度目标 -> LOW_CONFIDENCE");

        FireController fc2(cfg);
        aim.confidence = 0.9;
        check(fc2.decide(gimbal, aim, 0.0).fire, "置信度足够时正常开火");
    }
    {
        // 目标机动门限：小陀螺转速过高时拒绝开火
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 1;
        cfg.predict_gimbal = false;
        cfg.max_target_spin_rate = 5.0;
        FireController fc(cfg);
        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        aim.target_angular_speed = 10.0;
        check(fc.decide(gimbal, aim, 0.0).reason == FireReason::TARGET_MANEUVER,
            "目标自转超过上限 -> TARGET_MANEUVER");

        FireController fc2(cfg);
        aim.target_angular_speed = 3.0;
        check(fc2.decide(gimbal, aim, 0.0).fire, "目标机动在门限内正常开火");
    }
    {
        // 开火脉冲保持：fire_pulse 内 fire 持续为 true，只有首帧带上升沿
        FireConfig cfg;
        cfg.fire_delay = 0.0;
        cfg.confirm_frames = 1;
        cfg.cooldown = 0.1;
        cfg.fire_pulse = 0.02;
        cfg.predict_gimbal = false;
        FireController fc(cfg);
        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;

        const FireResult edge = fc.decide(gimbal, aim, 0.0);
        check(edge.fire && edge.fire_edge, "脉冲首帧 fire=true 且为上升沿");
        const FireResult hold = fc.decide(gimbal, aim, 0.01);
        check(hold.fire && !hold.fire_edge, "fire_pulse 内保持开火（非上升沿）");
        const FireResult after = fc.decide(gimbal, aim, 0.05);
        check(!after.fire && after.reason == FireReason::COOLDOWN,
            "fire_pulse 结束后受射频冷却约束");
    }

    std::printf("\n================ 开火窗口物理含义 ================\n");
    {
        FireConfig cfg;  // 默认参数
        cfg.confirm_frames = 1;
        cfg.fire_delay = 0.0;
        cfg.predict_gimbal = false;
        FireController fc(cfg);
        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 8.0;  // 小装甲板半宽 6.75cm，物理张角约 0.00843 rad

        aim.yaw = 0.0136;  // 8m 处横向约 13.6cm，旧 min_tolerance=1° 会误开火
        const FireResult r = fc.decide(gimbal, aim, 0.0);
        check(!r.fire && r.reason == FireReason::MISALIGNED,
            "8m 处 13.6cm 偏差不开火（不再被 min_tolerance 吞掉）");
        check(r.yaw_tolerance <= std::atan(0.0675 / 8.0),
            "生效容差不大于物理半宽张角（已扣除散布）");
        check(r.yaw_tolerance > 0.0 && std::isfinite(r.margin), "容差与 margin 为正有限值");

        // 完全对准仍然可以开火
        FireController fc2(cfg);
        aim.yaw = 0.0;
        check(fc2.decide(gimbal, aim, 0.0).fire, "8m 完全对准时正常开火");
    }
    {
        // 非法配置必须被清洗：旧实现 max_rate<0 会让 std::clamp 的 lo>hi 触发未定义行为
        const double nan = std::numeric_limits<double>::quiet_NaN();
        FireConfig bad;
        bad.max_rate = -1.0;
        bad.confirm_frames = 0;
        bad.cooldown = -5.0;
        bad.fire_delay = nan;
        bad.min_distance = 10.0;
        bad.max_distance = 1.0;
        bad.tolerance_scale = 0.0;
        bad.min_tolerance = -1.0;

        FireController fc(bad);
        const FireConfig& c = fc.config();
        check(c.max_rate >= 0.0 && c.confirm_frames >= 1 && c.cooldown >= 0.0 &&
                  std::isfinite(c.fire_delay) && c.max_distance > c.min_distance &&
                  c.tolerance_scale > 0.0 && c.min_tolerance >= 0.0,
            "非法 FireConfig 被清洗为安全值");

        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 5.0;
        const FireResult r = fc.decide(gimbal, aim, 0.0);
        check(std::isfinite(r.margin) && std::isfinite(r.yaw_tolerance) &&
                  std::isfinite(r.pitch_tolerance),
            "清洗后的判定结果全部有限");
    }

    std::printf("\n================ 云台角速度估计器 ================\n");
    {
        GimbalRateEstimator est;
        est.update(0.0, 0.0, 0.0);
        est.update(0.1, 0.01, 0.01);
        check_near(est.state().yaw_rate, 10.0, 1e-9, "估计器 yaw 角速度");
        check_near(est.state().pitch_rate, 1.0, 1e-9, "估计器 pitch 角速度");
        check_near(est.state().timestamp_s, 0.01, 1e-12, "估计器输出采样时刻");

        // ±pi 回绕差分：3.0 -> -3.0 的真实差值是 +0.283 rad，不是 -6 rad
        est.reset();
        est.update(3.0, 0.0, 0.0);
        est.update(-3.0, 0.0, 0.01);
        check_near(est.state().yaw_rate, ballistics_wrap_pi(-6.0) / 0.01, 1e-6,
            "±pi 回绕差分不产生 2*pi/dt 野值");

        // dt<=0 或断流时清零速率，避免野值
        est.reset();
        est.update(0.0, 0.0, 1.0);
        est.update(1.0, 0.0, 1.0);
        check_near(est.state().yaw_rate, 0.0, 1e-12, "dt<=0 时清角速度");
        est.reset();
        est.update(0.0, 0.0, 0.0);
        est.update(1.0, 0.0, 1.0);
        check_near(est.state().yaw_rate, 0.0, 1e-12, "断流超过 0.2s 时清角速度");

        // 一阶低通
        GimbalRateEstimator half(0.5);
        half.update(0.0, 0.0, 0.0);
        half.update(0.1, 0.0, 0.01);
        check_near(half.state().yaw_rate, 5.0, 1e-9, "一阶低通平滑角速度");
    }

    std::printf("\n================ 四元数 ================\n");
    {
        const EulerYPR e = fire_control_quaternion_to_ypr(1.0, 0.0, 0.0, 0.0);
        check(e.valid, "单位四元数有效");
        check_near(e.yaw, 0.0, 1e-9, "单位四元数 yaw");
        check_near(e.pitch, 0.0, 1e-9, "单位四元数 pitch");

        const double h = 0.7071067811865476;
        const EulerYPR e90 = fire_control_quaternion_to_ypr(h, 0.0, 0.0, h);
        check_near(e90.yaw, 1.5707963267948966, 1e-6, "绕 z 轴 90 度");

        const EulerYPR e89 = fire_control_quaternion_to_ypr(h, 0.0, h, 0.0);
        check_near(e89.pitch, 1.5707963267948966, 1e-6, "绕 y 轴 90 度");

        // 非单位四元数先归一化
        const EulerYPR e2 = fire_control_quaternion_to_ypr(2.0, 0.0, 0.0, 0.0);
        check(e2.valid, "非单位四元数有效");
        check_near(e2.yaw, 0.0, 1e-9, "非单位四元数归一化后 yaw");
        check_near(e2.pitch, 0.0, 1e-9, "非单位四元数归一化后 pitch");

        // roll
        const double rh = 0.7071067811865476;
        const EulerYPR er = fire_control_quaternion_to_ypr(rh, rh, 0.0, 0.0);
        check_near(er.roll, 1.5707963267948966, 1e-6, "绕 x 轴 90 度 roll");

        // 非法输入：必须标记 valid=false 且返回 NaN（让上层有限性守卫拒绝），不能洗成 0
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        const EulerYPR qnan = fire_control_quaternion_to_ypr(nan, 0.0, 0.0, 0.0);
        check(!qnan.valid && std::isnan(qnan.yaw), "NaN 四元数标记非法并返回 NaN");
        const EulerYPR qinf = fire_control_quaternion_to_ypr(inf, inf, 0.0, 0.0);
        check(!qinf.valid && std::isnan(qinf.yaw), "Inf 四元数标记非法并返回 NaN");
        const EulerYPR qzero = fire_control_quaternion_to_ypr(0.0, 0.0, 0.0, 0.0);
        check(!qzero.valid, "零四元数标记非法");
    }

    std::printf("\n================ 第二轮回归 ================\n");
    {
        // 1) AimSolution 自带 launch_delay，make_aim_target 直接沿用，杜绝两处各传一个值
        AimPredictor pred = [](double) {
            AimPrediction p;
            p.yaw = 0.1;
            p.distance = 4.0;
            p.height = 0.0;
            return p;
        };
        const AimSolution sol = ballistics_solve_moving(23.0, pred, BallisticParams(), 0.04);
        check(sol.solvable, "solve_moving 带 launch_delay 可解");
        check_near(sol.launch_delay, 0.04, 1e-12, "解算结果携带 launch_delay");

        const AimTarget at = fire_control_make_aim_target(sol, 2.0);
        check_near(at.launch_delay, 0.04, 1e-12, "make_aim_target 沿用解算延迟");
    }
    {
        // 2) 无时间戳兼容路径：同一时刻重复调用，不得重复累计确认帧
        FireConfig cfg;
        cfg.confirm_frames = 2;
        FireController fc(cfg);

        GimbalState gimbal{};
        gimbal.yaw = 0.1;
        gimbal.pitch = 0.0;

        AimTarget legacy;
        legacy.valid = true;
        legacy.yaw = 0.1;
        legacy.pitch = 0.0;
        legacy.distance = 4.0;

        const FireResult a = fc.decide(gimbal, legacy, 1.0);
        const FireResult b = fc.decide(gimbal, legacy, 1.0);
        check(!a.fire && !b.fire, "兼容路径同一时刻重复调用不开火");
        check(b.confirm_count == a.confirm_count, "兼容路径重复调用不累计确认帧");
    }
    {
        // 3) confirm_time_s 不能用墙钟虚增：同一份数据反复调用永远不确认
        FireConfig cfg;
        cfg.confirm_time_s = 0.02;
        cfg.fire_delay = 0.03;
        cfg.pipeline_latency = 0.0;
        cfg.max_aim_age = 0.2;
        FireController fc(cfg);

        GimbalState gimbal{};
        gimbal.yaw = 0.0;
        gimbal.pitch = 0.0;
        gimbal.timestamp_s = 2.0;

        AimTarget aim;
        aim.valid = true;
        aim.yaw = 0.0;
        aim.pitch = 0.0;
        aim.distance = 4.0;
        aim.fly_time = 0.2;
        aim.timestamp_s = 2.0;
        aim.launch_delay = 0.03;

        bool any_fire = false;
        for (int i = 0; i < 5; i++) {
            any_fire = fc.decide(gimbal, aim, 2.0 + 0.001 * i).fire || any_fire;
        }
        check(!any_fire, "同一份数据重复调用不因墙钟推进而开火");
    }
    {
        // 4) 新数据持续推进时 confirm_time_s 正常开火
        FireConfig cfg;
        cfg.confirm_time_s = 0.02;
        cfg.fire_delay = 0.03;
        cfg.max_aim_age = 0.2;
        FireController fc(cfg);

        GimbalState gimbal{};
        AimTarget aim;
        aim.valid = true;
        aim.distance = 4.0;
        aim.fly_time = 0.2;
        aim.launch_delay = 0.03;

        bool fired = false;
        for (int i = 0; i <= 3; i++) {
            const double ts = 2.0 + 0.01 * i;
            gimbal.yaw = 0.0;
            gimbal.pitch = 0.0;
            gimbal.timestamp_s = ts;
            aim.yaw = 0.0;
            aim.pitch = 0.0;
            aim.timestamp_s = ts;
            fired = fc.decide(gimbal, aim, ts + 0.001).fire || fired;
        }
        check(fired, "新数据推进后 confirm_time_s 正常开火");
    }
    {
        // 5) set_config 改变确认语义时，必须清空旧确认起点
        FireConfig a;
        a.confirm_frames = 2;
        a.confirm_time_s = 0.0;
        FireController fc(a);

        GimbalState gimbal{};
        gimbal.yaw = 0.0;
        gimbal.pitch = 0.0;

        AimTarget aim;
        aim.valid = true;
        aim.yaw = 0.0;
        aim.pitch = 0.0;
        aim.distance = 4.0;

        const FireResult r1 = fc.decide(gimbal, aim, 1.0);
        check(!r1.fire && r1.confirm_count == 1, "首帧确认计数为 1");

        FireConfig b = a;
        b.confirm_time_s = 0.5;  // 切换确认模式
        fc.set_config(b);

        const FireResult r2 = fc.decide(gimbal, aim, 1.01);
        check(!r2.fire, "切换确认模式后旧确认被清空");
    }
    {
        // 6) 时钟回退不得绕过射频冷却
        FireConfig cfg;
        cfg.confirm_frames = 1;
        cfg.cooldown = 10.0;
        FireController fc(cfg);

        GimbalState gimbal{};
        gimbal.yaw = 0.0;
        gimbal.pitch = 0.0;

        AimTarget aim;
        aim.valid = true;
        aim.yaw = 0.0;
        aim.pitch = 0.0;
        aim.distance = 4.0;

        check(fc.decide(gimbal, aim, 100.0).fire, "t=100 正常开火");
        check(fc.decide(gimbal, aim, 50.0).reason == FireReason::INVALID_TIME, "t=50 判为时钟回退");
        check(fc.decide(gimbal, aim, 100.001).reason == FireReason::COOLDOWN,
            "回退后仍在冷却，未被绕过");
    }
    {
        // 7) NaN 的 release_margin 不能越过 fire_margin
        FireConfig cfg;
        cfg.fire_margin = 0.0;
        cfg.release_margin = std::numeric_limits<double>::quiet_NaN();
        FireController fc(cfg);
        check(fc.config().release_margin <= fc.config().fire_margin,
            "NaN release_margin 被夹回 fire_margin 以内");
    }
    {
        // 8) simulate 极端步数直接返回空，不能抛 length_error 穿透到调用方
        const std::vector<ProjectileState> traj =
            ballistics_simulate(23.0, 0.1, BallisticParams(), 1e9, 1e-9);
        check(traj.empty(), "极端步数直接返回空轨迹");
    }

    std::printf("\n================ 耗时 ================\n");
    {
        constexpr int kN = 20000;
        double sink = 0.0;

        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < kN; i++) {
            const BallisticSolution s = ballistics_solve(23.0, 4.0 + (i % 40) * 0.1, 0.0);
            sink += s.pitch;
        }
        const auto t1 = std::chrono::steady_clock::now();
        const double us = std::chrono::duration<double, std::micro>(t1 - t0).count() / kN;
        std::printf("       真空解: %.3f us/次  (%d 次)\n", us, kN);

        BallisticParams drag;
        drag.drag_k = 0.02;

        const auto t2 = std::chrono::steady_clock::now();
        for (int i = 0; i < 200; i++) {
            const BallisticSolution s = ballistics_solve(23.0, 4.0 + (i % 40) * 0.1, 0.0, drag);
            sink += s.pitch;
        }
        const auto t3 = std::chrono::steady_clock::now();
        const double us2 = std::chrono::duration<double, std::micro>(t3 - t2).count() / 200.0;
        std::printf("       阻力解: %.1f us/次  (200 次)\n", us2);

        // 最坏工况：v0=15、距离 8m
        const auto t4 = std::chrono::steady_clock::now();
        for (int i = 0; i < 100; i++) {
            const BallisticSolution s = ballistics_solve(15.0, 8.0, 0.0, drag);
            sink += s.pitch;
        }
        const auto t5 = std::chrono::steady_clock::now();
        const double us3 = std::chrono::duration<double, std::micro>(t5 - t4).count() / 100.0;
        std::printf("       阻力解最坏工况(v0=15,d=8): %.1f us/次  (100 次)\n", us3);

        if (sink < 0.0) std::printf("\n");
    }

    std::printf("\n================ 结果 ================\n");
    if (g_failures == 0) {
        std::printf("ALL PASSED\n");
        return 0;
    }
    std::printf("%d 项失败\n", g_failures);
    return 1;
}
