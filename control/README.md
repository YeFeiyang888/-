# RoboMaster 弹道解算与开火决定模块 (rm_control)

本项目是 RoboMaster 视觉系统的决策层模块。主要功能为：根据炮口初速与目标位置解算弹道
（仰角 + 飞行时间），判断云台是否已经对准目标，并给出开火建议 `fire_advice`，
最终由 `io` 层的串口下发给主控板。

*   **开发语言**：C++17
*   **跨平台支持**：Windows (开发调试) / Linux (比赛机)
*   **依赖库**：无（仅标准库，不依赖 OpenCV / Eigen）
*   **适用包线**：步兵/英雄，弹速 15~30 m/s，交战距离 0.5~8 m
*   **安全前提**：所有公开入口对 NaN/Inf 做统一守卫，非法输入一律返回「不可解/不开火」，
    绝不允许非法值穿透到 `fire_advice`

---

## 一、 数据流与模块架构

```text
[识别 / 跟踪组] ──(预测观测后 t 秒的目标)──▶ [ballistics_solve_moving]
                                                    │ 入参 launch_delay = 链路延迟 + 发射延迟
                                                    ▼ (瞄准角 yaw/pitch + fly_time + launch_delay)
                                               [FireController]
                                                    ▲
[主控板] ──(四元数 + 弹速)──▶ [io 层上行包] ────────┘ (云台姿态 + 角速度 + 采样时刻)
                                                    │
                                                    ▼ (fire_advice)
                                               [io 层下行包] ──(UART)──▶ [主控板]
```

### 【关键】时间基准必须对齐到「弹丸出膛时刻」

*   目标提前量：`ballistics_solve_moving(v0, predictor, params, launch_delay)` 内部按
    `命中时刻 = 当前时刻 + launch_delay + fly_time` 预测目标。
*   云台外推：`FireController::decide` 把云台姿态外推到
    `出膛时刻 = aim.timestamp_s + aim.launch_delay`。
*   `decide` 会校验 `aim.launch_delay` 是否与 `pipeline_latency + fire_delay` 一致，
    不一致（例如漏算出膛延迟）返回 `STALE` 拒绝开火。
*   **漏算 30 ms 出膛延迟的后果**：5 m 处 2 m/s 横向目标偏差约 6 cm，已经接近小装甲板半宽
    （6.75 cm），基本必失。自检中有对应数值断言。

---

## 二、 核心 API 与数据结构

### 1. 弹道解算（算法组对接）

```cpp
BallisticSolution ballistics_solve(
    double v0, double distance, double height,
    const BallisticParams& params = BallisticParams());
```

| 字段 | 类型 | 说明 |
| :-- | :-- | :-- |
| `solvable` | bool | 是否有解；`false` 表示超出射程/输入非法，**此时不要使用角度** |
| `pitch` | double | 仰角（rad），抬头为正 |
| `fly_time` | double | 飞行时间（s） |
| `impact_speed` | double | 落点速度（m/s）：真空模型按能量守恒 `sqrt(v0^2 - 2gh)` |

**输入契约**：`v0/distance/height/gravity/drag_k` 必须为有限值，且 `v0 > 0`、`distance >= 0`、
`gravity > 0`、`drag_k >= 0`；任一不满足（含 NaN/Inf、gravity<=0、drag_k<0）直接返回
`solvable = false`，不会静默回退到其它模型。

真空模型下的解析解，取**低伸解**（弹道更平、飞行更快）：

```text
判别式 Δ = v0⁴ − g·(g·d² + 2·h·v0²)
        Δ < 0  ->  打不到（NaN 安全：!(Δ >= 0) 即判不可解）
tanθ = (v0² − √Δ) / (g·d)
t_fly = d / (v0·cosθ)
```

近距（`distance < 1e-4 m`）走直线极限：`pitch = atan2(h, d)`、`t_fly = hypot(d,h)/v0`，
与解析公式在边界处连续；目标高于炮口且超过竖直极限 `v0²/(2g)` 时判不可解。

**空气阻力（可选）**：`BallisticParams::drag_k` 设为 0.02 左右即开启二次阻力模型。
实现为「真空解析解作种子 → 在种子附近动态扩展出变号区间 → 试位法（Illinois）求根」，
不再使用固定的 `[-0.25, 1.25] rad` 扫描区间，因此近距离负高差（所需仰角 < -14°）
与大仰角解都不会漏掉；积分时长按 `距离/水平速度` 自适应。
`drag_dt`（默认 4e-3 s）与 `drag_max_time`（默认 20 s）可在 `BallisticParams` 中调整。

### 2. 移动目标迭代（算法组对接）

```cpp
AimSolution ballistics_solve_moving(
    double v0, const AimPredictor& predictor,
    const BallisticParams& params = BallisticParams(),
    double launch_delay = 0.0,   // 观测/解算时刻 → 弹丸出膛的总延迟（链路 + 发射）
    int max_iterations = 16, double tol = 1e-4);

// predictor(t_ahead) 返回「当前时刻 + t_ahead」时目标的预测状态（只做运动预测，不含延迟）
```

| 字段 | 说明 |
| :-- | :-- |
| `solvable` / `converged` | 只有**收敛**时才为 true；迭代次数用尽未收敛时均为 false |
| `yaw` / `pitch` | 对应「出膛时刻 + 飞行时间」的瞄准角 |
| `fly_time` | 出膛到命中的飞行时间 |
| `distance` / `height` | 命中时刻目标的水平距离 / 高差 |
| `iterations` / `residual` | 实际迭代次数 / 最后一次残差（失败时也保留，便于调试） |
| `launch_delay` | 本次解算**实际使用**的出膛延迟；组装 `AimTarget` 时必须沿用这个值，不要另传一个 |

迭代策略：

*   首帧按 `predictor(launch_delay)` 预测（即「出膛时刻」的目标状态）；
*   之后按 `predictor(launch_delay + fly_time)` 迭代，收敛条件为相邻两次命中时刻差 < `tol`；
*   预测时刻回退（说明在振荡）时取中点抑制振荡；
*   首帧无解时先用粗略飞行时间 `d/v0` 做一次带提前量的试探，避免「目标正在进入射程」被误判死；
*   预测器返回 NaN/Inf/负距离时整体判不可解。

实测迭代次数（自检输出）：3 m/s 迎面、初距 6 m 约 **10 次**收敛；迎头 14 m/s（v0=15）约
**5 次**；默认上限 16 次是有余量的。**不要再用 8 次默认值**（旧版 3~3.5 m/s 迎头就已用满）。

### 3. 开火决定（电控组只需关心 `fire_advice`）

```cpp
FireResult FireController::decide(
    const GimbalState& gimbal, const AimTarget& aim, double now_s);
```

`AimTarget` 关键字段：

| 字段 | 说明 |
| :-- | :-- |
| `valid` | 目标有效（应来自 `solution.solvable`） |
| `yaw` / `pitch` / `distance` / `fly_time` | 瞄准解 |
| `timestamp_s` | **瞄准解所依据的观测时刻**（单调时钟），新调用必须填 |
| `launch_delay` | **观测时刻 → 出膛的总延迟**，必须与 `solve_moving` 的 `launch_delay` 相同 |
| `track_id` | 目标/装甲板编号，变化时自动清空确认，防止切目标继承旧确认 |
| `confidence` | 目标置信度 [0,1]，低于 `min_confidence` 不开火 |
| `prediction_uncertainty` | 预测不确定度（rad），会从容差中扣除 |
| `target_angular_speed` | 目标自转角速度（rad/s），用于小陀螺机动门限 |
| `armor_width` / `armor_height` | 装甲板尺寸：小装甲板 0.135 / 0.112 m，大装甲板 0.230 / 0.127 m |

`FireResult` 关键字段：

| 字段 | 说明 |
| :-- | :-- |
| `fire` | 本帧是否建议开火，直接写入下行包 `fire_advice` |
| `fire_edge` | 开火**上升沿**；配置 `fire_pulse` 后脉冲保持期间只有首帧为 true |
| `reason` | 不开火的原因，联调时打印出来排查 |
| `yaw_error` / `pitch_error` | 出膛时刻的角度误差（rad），定义是 `瞄准角 - 外推云台角` |
| `yaw_tolerance` / `pitch_tolerance` | 本帧生效的容差（rad），已扣除散布/预测不确定度 |
| `margin` | `1 - max(|err|/tol)`；需要 **> fire_margin** 才真正开火 |
| `confirm_count` | 当前连续确认帧数 |

`reason` 取值：

| 枚举 | 含义 |
| :-- | :-- |
| `OK` | 可以开火 |
| `DISABLED` | 总开关关闭（`FireConfig::enable = false`） |
| `NO_TARGET` | 没有有效目标 |
| `OUT_OF_RANGE` | 距离/飞行时间越界 |
| `MISALIGNED` | 角度超差（含余量不足） |
| `WARMUP` | 已对准，但连续确认帧数/确认时间不够 |
| `COOLDOWN` | 射频冷却中 |
| `INVALID_INPUT` | 输入含 NaN/Inf 或参数非法（**绝不会开火**） |
| `INVALID_TIME` | 时钟回退等时间异常（只清确认，**不清射频冷却**，防止回退绕过限速） |
| `STALE` | 瞄准数据过期，或提前量与出膛时刻不一致 |
| `RATE_UNRELIABLE` | 云台角速度不可信（超过 `max_rate`，不做钳位） |
| `LOW_CONFIDENCE` | 目标置信度不足 |
| `TARGET_MANEUVER` | 目标机动过强（自转速度超过 `max_target_spin_rate`） |

**开火窗口（物理含义）**：

```text
基础窗口   = max( atan(装甲板半宽/距离) × tolerance_scale, min_tolerance )
角容差     = 基础窗口 − dispersion_angle − prediction_uncertainty
开火条件①  = 角误差在容差内（margin > release_margin，否则清确认）
开火条件②  = margin > fire_margin（留出散布/预测误差裕度，不拿装甲板边缘赌命中）
开火条件③  = 连续 confirm_frames 帧（或 confirm_time_s 时长）都满足
开火条件④  = 射频冷却结束
```

*   默认 `min_tolerance = 0.0087 rad (0.5°)`，约等于 8 m 处小装甲板半宽张角，
    因此 **6~8 m 时容差基本等于物理窗口**；更近的距离由 `tolerance_scale` 控制。
*   默认 `fire_margin = 0.2`：实际允许的角误差约为容差的 80%，边缘不赌。
*   旧版 `min_tolerance=1°` 在大距离会吞掉物理窗口（8 m 处允许 14 cm，而装甲半宽只有
    6.75 cm），现已修正；`tolerance_scale=1.0` 时只会在近距离生效。
*   净效果：**`margin>0` 只代表落在「允许窗口」内，真正开火还要求 `margin>fire_margin`**，
    不要把 `margin>0` 当作「一定命中」。

判定流程：

1. 时钟/云台/目标全部数值字段的有限性守卫（NaN/Inf 直接 `INVALID_INPUT`，并清确认）
2. 总开关 → 目标有效 → 距离区间 → 飞行时间上限 → 置信度 → 目标机动门限
3. 数据新鲜度与延迟一致性：`now - timestamp <= max_aim_age`、
   `timestamp + launch_delay ≈ now + pipeline_latency + fire_delay`，否则 `STALE`
4. 切目标（`track_id` 变化）/ 单帧角度跳变（`max_aim_jump`）→ 清确认
5. 算容差；把云台姿态外推到出膛时刻（默认按云台采样时间戳外推，含上行链路年龄）
6. `yaw_error = ballistics_wrap_pi(aim.yaw - gimbal_yaw)`；`pitch_error = aim.pitch - gimbal_pitch`（pitch 不是周期量）
7. 确认/冷却/开火（含 `fire_pulse` 脉冲保持）

### 4. 与 io 层的对接（完整可复制示例）

```cpp
// 上行包解出云台姿态
EulerYPR euler = fire_control_quaternion_to_ypr(uplink.q_w, uplink.q_x, uplink.q_y, uplink.q_z);
if (!euler.valid) { /* 四元数非法，本帧不要开火 */ }

// 角速度不要自己差分：让估计器处理 ±pi 回绕、dt 异常、断流与低通
GimbalRateEstimator rate_estimator(0.6);  // 0.6 = 一阶低通系数
rate_estimator.update(euler.yaw, -euler.pitch, now_seconds());
GimbalState gimbal = rate_estimator.state();
gimbal.pitch = -euler.pitch;  // 【必须确认】按你的坐标系符号调整

// 延迟：link = 取图→当前决策的链路延迟；fire_delay = 决策→弹丸出膛
const double link_delay = 0.010;   // 用时间戳实测标定
const double launch_delay = link_delay + fire.config().fire_delay;

// 目标提前量：把 launch_delay 传给 solve_moving
AimSolution solution = ballistics_solve_moving(v0, predictor, BallisticParams(), launch_delay);
if (!solution.solvable) { /* 本帧无解 */ }

// 组装 AimTarget（helper 同时设置 valid = solvable && converged，
// 并直接沿用 solution.launch_delay，杜绝「两处各传一个值」导致提前量不一致）
AimTarget aim = fire_control_make_aim_target(solution, now_seconds(), 0.135, 0.112);
aim.track_id = tracked_id;
aim.confidence = tracked_confidence;

FireResult result = fire.decide(gimbal, aim, now_seconds());

pkt.target_valid    = aim.valid ? 1 : 0;
pkt.target_yaw      = aim.yaw;
pkt.target_pitch    = aim.pitch;
pkt.target_distance = aim.distance;
pkt.fire_advice     = result.fire ? 1 : 0;   // 建议电控按下行包解析为边沿触发
```

`now_seconds()` 必须用单调时钟：

```cpp
inline double now_seconds() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
```

`FireController` 的复位语义：

*   `reset()`：**只清目标确认**，保留射频冷却。切目标、丢目标、换装甲板时调用；
    切目标不应绕过发射机构的射速限制。
*   `reset_fire_state()`：目标确认 + 射频状态一起清。上电、模式切换、时钟异常时调用。
*   切换 `enable`、修改 `confirm_frames` 或 `confirm_time_s` 会自动清确认计数。

---

## 三、 参数怎么调

| 参数 | 默认 | 说明 |
| :-- | :-- | :-- |
| `fire_delay` | 0.030 s | 判定/下发→弹丸出膛延迟，用慢动作视频标定，**最影响命中率** |
| `pipeline_latency` | 0.0 s | 取图→当前决策的链路延迟，用于校验 `launch_delay` 一致性 |
| `tolerance_scale` | 1.0 | 物理容差系数；>1 会牺牲精度，通常保持 1.0 |
| `min_tolerance` | 0.0087 rad | 容差下限（0.5°），约 8 m 处小装甲板半宽张角 |
| `dispersion_angle` | 0.0015 rad | 弹丸散布等安全量，直接从角容差中扣除 |
| `fire_margin` | 0.2 | 归一化开火余量，`margin > 0.2` 才开火 |
| `release_margin` | 0.05 | 滞回下限，低于它清空确认 |
| `min_distance` / `max_distance` | 0.5 / 8 m | 射程窗口 |
| `max_fly_time` | 1.0 s | 飞行时间上限，防止远距离打移动目标时飞行太久 |
| `confirm_frames` | 2 | 连续**新数据帧**确认数；同一帧重复调用不重复计数 |
| `confirm_time_s` | 0.0 s | >0 时改用「持续确认时间」判据（帧率无关，推荐比赛用 0.02~0.03 s） |
| `cooldown` | 0.10 s | 射频上限（两次开火最小间隔），需按发射机构/兵种标定 |
| `predict_gimbal` | true | 是否把云台姿态外推到出膛时刻 |
| `max_rate` | 10 rad/s | 角速度可信上限；超过判 `RATE_UNRELIABLE` 而不是钳位 |
| `max_predict_horizon` | 0.2 s | 云台外推时域上限 |
| `max_aim_age` | 0.1 s | 瞄准数据最大年龄 |
| `max_aim_jump` | 0.5 rad | 单帧角度跳变阈值（切目标检测） |
| `max_latency_mismatch` | 0.02 s | `launch_delay` 与 `now+fire_delay` 的最大偏差 |
| `min_confidence` | 0.0 | 目标置信度下限，<=0 关闭 |
| `max_target_spin_rate` | 0.0 | 目标自转速度上限，<=0 关闭；打小陀螺建议 5~10 rad/s |
| `yaw_offset` / `pitch_offset` | 0 | 相机/云台安装角标定偏置 |
| `fire_pulse` | 0.0 s | >0 时开火信号保持该时长（防单帧下行丢包），建议与电控确认后设 0.02 s |

**确认帧数与时延**：`confirm_frames=2` 是「两个**新数据帧**」，100 Hz 下约 10~20 ms；
同一份 `aim` 重复调用不会重复累计。掉帧/变帧率场景建议改用 `confirm_time_s`。

**射频与热量**：`cooldown` 只做「两次开火最小间隔」限速，**不建模裁判系统热量/弹丸数**。
持续 10 Hz 是否过温取决于枪型与热量管理，需要按兵种标定 `cooldown`，或由主控按
`fire_advice` 自行做热量预算——**限速责任必须与电控确认**，不要默认 10 Hz 安全。

---

## 四、 编译、验证与集成

### 1. 独立构建与自检

**Linux（比赛机）**：

```bash
cmake -S control -B build
cmake --build build -j
cd build && ctest --output-on-failure
```

**Windows（Visual Studio / MSVC）**：

*   **源码含中文注释，MSVC 必须加 `/utf-8`**。用 CMake 构建时已自动添加；
    若手工新建 VS 工程，请在「属性 → 高级 → 字符集」设为 UTF-8，
    否则会报 C4819 并因注释字节按 936 代码页解析产生大量语法错误。
*   命令行构建：

```powershell
cmake -S control -B build -G "Visual Studio 17 2022"
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

**统一验证命令（WSL + g++ 严格告警）**：

```powershell
wsl -d Ubuntu-22.04 -- bash /mnt/c/Users/Lenovo/Documents/deepseek-harness/default-workspace/scripts/verify-control.sh
```

成功标志：输出 `RESULT=ALL_PASSED`，且编译段没有任何 warning（`-Wall -Wextra -Wpedantic`）。
自检覆盖：解析解/阻力解落点（容差 1e-3 m / 5e-4 m）、随机包线样本、NaN/Inf 输入、
wrap_pi 边界、移动目标收敛/不收敛、出膛延迟提前量（偏差 <1 cm）、开火状态机
（切目标/陈旧数据/时钟回退/同帧重复/reset/射频/脉冲）、四元数与角速度估计器。

可选硬化检查（提交前建议各跑一次）：

```bash
g++ -std=c++17 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer \
    -Icontrol/include control/src/*.cpp control/tests/test_control.cpp -o /tmp/test_san
/tmp/test_san
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror \
    -Icontrol/include control/src/*.cpp control/tests/test_control.cpp -o /tmp/test_werror
```

### 2. 接入 rm_comm

把 `control` 目录拷到工程根目录，在 `io/CMakeLists.txt` 里加两行：

```cmake
add_subdirectory(control)
target_link_libraries(rm_comm PRIVATE rm_control)
```

*   `rm_control` 通过 `target_compile_features(... PUBLIC cxx_std_17)` 自动传递 C++17 要求。
*   测试程序 **不会** 被生产构建顺带编译（只在独立构建或 `-DCONTROL_BUILD_TESTS=ON` 时构建）。
*   集成工程若想跑自检，在顶层 `CMakeLists.txt` 加 `enable_testing()`：
    `cmake -S rm_comm -B build -DCONTROL_BUILD_TESTS=ON && cmake --build build && ctest`

### 3. 与 io 模块的兼容性（已实测）

| 检查项 | 结论 |
| :-- | :-- |
| 类型名冲突 | 无。control 为 `AimTarget/BallisticParams/FireConfig/...`，io 为 `RawFrame/VisionToGimbalPacket/CameraBase/...` |
| 全局函数名 | 全部带 `ballistics_` / `fire_control_` 前缀，**没有**裸 `wrap_pi` / `solve` 这类通用名（早期别名已删除，避免 ODR 冲突） |
| 同一 TU 同时 include | 通过：`io/include` 与 `control/include` 同时加入头文件路径，`g++ -std=c++17 -Wall -Wextra -Wpedantic` 零告警 |
| 与协议结构体对接 | 通过：control 输出 → `VisionToGimbalPacket` → io 的 `Append_CRC8/CRC16`，24 字节帧与校验均正确 |
| CMake 集成 | 通过：`add_subdirectory(control)` + `target_link_libraries(rm_comm PRIVATE rm_control)`；集成模式不会编译测试程序 |
| 编译标准 | 双方均为 C++17，`cxx_std_17` 以 PUBLIC 方式传递 |
| 代码风格 | 与 io 一致：4 空格、花括号同行、无 namespace、成员尾下划线、`enum class : uint8_t` 全大写、`#pragma once` |
| MSVC | 双方都需 `/utf-8`（源文件含中文注释，否则按 GBK 解析报错） |

集成验证程序见工程根目录 `integration_test.cpp`：它同时 include 两套头文件，
用 control 解算并判定开火，再把结果封成 io 的协议帧做 CRC 校验。

### 4. 联调排错步骤

1.  **纯算法自检（无硬件）**：跑 `./build/test_control`，应输出 `ALL PASSED`。
2.  **角度符号核对**：云台摆到已知角度，串口打印 `fire_control_quaternion_to_ypr` 结果，
    确认 `yaw` 右转为正、`pitch` 抬头为正。**这一步错了后面全错。**
3.  **时间基准核对**：打印 `now - aim.timestamp_s`、`aim.launch_delay`、`fire_delay`，
    确认 `timestamp + launch_delay ≈ now + pipeline_latency + fire_delay`；
    若 `reason` 常为 `STALE`，多半是延迟没对齐。
4.  **开火门限标定**：固定靶、近距离，观察 `FireResult.margin` 随云台转动的变化，
    确认在准心附近确实由负变正，并留出 `fire_margin` 余量。
5.  **弹速核对**：用上行包 `bullet_speed`，若为 0 或异常（< 5 m/s）先回退到 23 m/s。

---

## 五、 性能与已知限制

### 1. 实测耗时（x86 开发机，-O2，仅参考量级）

| 工况 | 单次耗时 |
| :-- | :-- |
| 真空解析解 | 约 0.02 µs |
| 阻力解（可选，drag_k=0.02，典型 4~7 m） | 约 20~25 µs |
| 阻力解最坏工况（v0=15、8 m） | 约 80 µs（旧实现约 645 µs） |
| `decide` | 约 0.02 µs |

*   阻力路径仍是真空路径的 1000 倍量级；**默认关闭**，若要开启建议单独线程或降频/缓存。
*   `AimPredictor` 是 `std::function`：捕获较多变量时会堆分配。**建议 predictor 只构造一次
    并复用**，不要每帧重建。
*   自检中的 `ballistics_simulate` 已 `reserve`，且末步严格截断到 `t_end`。

### 2. 不建模 / 已知限制

1.  **相机-炮口基线视差**：模块内只有角度标定偏置（`yaw_offset/pitch_offset`），
    没有相机→炮口平移标定。`min_distance=0.5 m` 时即使 10 cm 基线也有约 11° 视差，
    近距离判据的物理意义会下降。**建议联调时把实测基线/近距补偿在上游 PnP 或
    `aim.distance/height` 中修正**，或把有效交战距离限制在 1 m 以上。
2.  **云台外推只做一阶角速度**：未建模角加速度；`max_rate` 超限直接拒绝开火。
    `predict_gimbal=false` 时完全不做延迟补偿，文档/联调需明确。
3.  **目标机动**：只提供 `max_target_spin_rate` 粗门限与 `prediction_uncertainty` 收缩容差，
    没有按小陀螺相位/延迟分档预测（参考工程按转速切 high/low speed delay 的做法未实现）。
4.  **未建模的量**：风、弹丸自转、摩擦轮掉速、枪管形变、下行丢包。
5.  **时间戳/身份字段**：若调用方不填 `aim.timestamp_s/launch_delay`，模块回退到旧的
    「无时间戳」兼容路径，此时**无法**做数据新鲜度与提前量一致性检查——新代码务必填。
6.  `FireReason` 为 `uint8_t` 枚举，新增值只追加、不复用旧值。
