# MimicOpensource 动作部署指南

本文档介绍如何在 Q1 机器人上部署和运行基于 MimicOpensource 的 RL 动作（站起 `STAND_UP`、躺下 `LIE_FACE_UP`）。MimicOpensource 动作通过 ONNX 策略模型 + NPZ 轨迹数据实现全身动作模仿。

> **适用范围：** Q1_t2d0 机器人，MimicOpensourceV2RLController runner。

---

## 1. 概述

**配套训练框架：** 如需自行训练 RL 策略模型，请参考 [qyro_rl_mjlab](https://github.com/qyroTech/qyro_rl_mjlab) — 适配本框架的开源训练框架，支持 MuJoCo 仿真环境，可直接导出 ONNX 模型 + NPZ 轨迹。

MimicOpensource 是一套基于模仿学习（Mimic Learning）的全身动作策略，核心组件：

| 组件 | 格式 | 说明 |
|------|------|------|
| ONNX 策略模型 | `.onnx` | 119 维观测 → 22 维动作输出，50Hz 推理 |
| NPZ 轨迹数据 | `.npz` | 参考动作的关节位置/速度/躯干四元数序列 |
| YAML 配置 | `.yaml` | PD 增益、关节映射、策略参数 |

当前内置两个 MimicOpensource 动作：

| 动作名 | 功能 | 模型文件 | 轨迹文件 |
|--------|------|---------|---------|
| `STAND_UP` | 面朝上平躺 → 站立 | `q1_getUp_v4.0_20260708.onnx` | `q1_getUp_v4.0_20260708.npz` |
| `LIE_FACE_UP` | 站立 → 面朝上躺下 | `q1_lie_v1.1_20260709.onnx` | `q1_lie_v1.1_20260709.npz` |

---

## 2. 前置条件

- 机器人已通过 APP 切换至 **开发者模式 → 高级开发模式 → 运动控制 → 低层运控开发**
- 机器人与开发 PC 处于同一局域网，可互相 `ping` 通
- 已完成框架基础安装（参见 [README.md](../README.md) 第 4 节「快速开始」）

---

## 3. 文件清单与目录结构

### Python 框架（mc_framework_q1）

```
examples/configs/
├── scheduler/
│   ├── action_setting.yaml        # ← STAND_UP / LIE_FACE_UP 的 runner 映射
│   ├── action_ruler.yaml          # ← 动作切换规则
│   └── action_sequence.yaml       # ← 动作序列编排
├── actions/
│   ├── mimic_opensource_v2_config.yaml   # ← 公共配置（PD增益、策略参数）
│   ├── damping.yaml                      # ← 阻尼安全配置
│   ├── biped_stand_default.yaml          # ← 位控站立配置
│   └── zero_torque.yaml                  # ← 零力矩配置
└── assets/
    ├── rl_models/                        # ← ONNX 策略模型
    │   ├── q1_getUp_v4.0_20260708.onnx
    │   └── q1_lie_v1.1_20260709.onnx
    └── npz/                              # ← NPZ 轨迹数据
        ├── q1_getUp_v4.0_20260708.npz
        └── q1_lie_v1.1_20260709.npz
```

---

## 4. 配置说明

### 4.1 action_setting.yaml — 动作映射

每个 MimicOpensource 动作需要指定 runner 名称、公共配置文件路径、以及差异参数（motion_name、model_path、trajectory_path）：

**示例：**

```yaml
transition_actions:
  STAND_UP:
    - runners:
        - name: mimic_opensource_v2          # runner 注册名
          cfg_path: ../actions/mimic_opensource_v2_config.yaml   # 公共配置
          motion_name: LYING_FACE_UP_GET_UP_OS                   # 动作标识
          model_path: ../assets/rl_models/q1_getUp_v4.0_20260708.onnx
          trajectory_path: ../assets/npz/q1_getUp_v4.0_20260708.npz
      period_ms: 2     # 500Hz 控制循环
      priority: 0
      cpu_affinity: []

  LIE_FACE_UP:
    - runners:
        - name: mimic_opensource_v2
          cfg_path: ../actions/mimic_opensource_v2_config.yaml
          motion_name: STANDING_TO_LYING_FACE_UP
          model_path: ../assets/rl_models/q1_lie_v1.1_20260709.onnx
          trajectory_path: ../assets/npz/q1_lie_v1.1_20260709.npz
      period_ms: 2
      priority: 0
      cpu_affinity: []
```


> **字段说明：**
> - `name`：runner 注册名（如 `mimic_opensource_v2`）
> - `cfg_path`：公共配置文件路径（相对 action_setting.yaml 位置）
> - `motion_name`：动作标识，用于日志和调试
> - `model_path`：ONNX 模型路径（相对 cfg_path 所在目录）
> - `trajectory_path`：NPZ 轨迹路径（相对 cfg_path 所在目录）
> - `period_ms`：控制周期，2ms = 500Hz

### 4.2 mimic_opensource_v2_config.yaml — 公共配置

STAND_UP 和 LIE_FACE_UP 共用此文件，主要配置段：

```yaml
BaseConfig:
  dt: 0.002             # 500Hz 控制周期
  seq: [...]            # 22 个关节名称列表
  action_scale: [...]   # 22 个动作缩放系数（通常全 0.25）

StandUpConfig:
  duration_to_default_pos: 3.0    # Homing 阶段持续时间（秒）
  skip_homing: true               # 跳过 Homing 阶段，直接从当前位姿开始策略推理
  default_pos: [...]              # 22 个关节默认位置
  kps: [...]                      # 22 个关节刚度
  kds: [...]                      # 22 个关节阻尼
  mimic:
    face_up:
      dt: 0.02                    # 策略推理周期（50Hz）
      obs_clip: 100.0             # 观测值裁剪范围
      action_clip: 100.0          # 动作值裁剪范围
      transition_window_duration: 0.4   # 过渡窗口混合时长
```



### 4.3 action_ruler.yaml — 切换规则

定义动作间的合法切换路径。MimicOpensource 动作相关的规则：

```yaml
common_rules:
  allow_all_switch_to:
    - DAMPING_DEFAULT    # 任何动作都可以切回阻尼安全态
    - LIE_FACE_UP
    - ZERO_TORQUE        # 任何动作都可以切到零力矩

action_rules:
  STAND_UP:
    next_actions:
      - BIPED_STAND_DEFAULT

  BIPED_STAND_DEFAULT:
    next_actions:
      - LIE_FACE_UP
      - STAND_UP

  LIE_FACE_UP:
    next_actions:
      - STAND_UP
      - ZERO_TORQUE
```

> **扩展切换规则**：使用官方功能扩展包后，`STAND_UP` 还可切换到 `MC_CORE_WALK_RUN`、`MC_CORE_BLIND_TERRAIN`、`MC_CORE_WBC` 等基座模型动作。详见 [官方功能扩展包部署指南](官方功能扩展包部署指南.md)。

### 4.4 action_sequence.yaml — 动作序列

编排一系列动作按时间顺序播放：

```yaml
default:
  actions:
    - action: "STAND_UP"
      duration_sec: 7          # 最大执行时间，策略完成会提前退出
    - action: "BIPED_STAND_DEFAULT"
      duration_sec: 5
    - action: "LIE_FACE_UP"
      duration_sec: 9
  end_action: "ZERO_TORQUE"    # 序列结束后进入零力矩
```

---

## 5. 部署步骤

### 5.1 独立部署

#### 开发 PC 端运行（推荐调试）

```bash
# 1. 确保 aimdk_msgs 已编译
source /opt/ros/humble/setup.bash
source install/setup.bash

# 2. 确保机器人面朝上平躺在地面

# 3. 运行默认序列（STAND_UP → 站立 → LIE_FACE_UP → ZERO_TORQUE）
python3 examples/run_q1.py --configs examples/configs --sequence default
```

#### 大脑板端侧部署

```bash
# ── 开发 PC 端 ──

# 1. 交叉编译 aimdk_msgs
./build.sh

# 2. 打包整个项目
cd ..
tar -czvf mc_framework_q1.tar.gz mc_framework_q1/

# 3. 传输至大脑板
scp mc_framework_q1.tar.gz run@<大脑板IP>:~/

# ── 大脑板端 ──
ssh run@<大脑板IP>

# 4. 解压并安装
cd ~
tar -xzvf mc_framework_q1.tar.gz
cd mc_framework_q1
pip3 install -e . -i https://pypi.tuna.tsinghua.edu.cn/simple
source install/setup.bash

# 5. 运行
python3 examples/run_q1.py --sequence default
```

### 5.2 联动部署（走跑/WBC/越障）

> 行走、WBC 等动作需要 Python 和 C++ mc_core_q1 同时运行，通过共享内存协作。此部分仅支持端侧部署，详见 [官方功能扩展包部署指南](官方功能扩展包部署指南.md)。

---

## 6. 运行验证

### 6.1 预期日志输出

**Python 框架：**

```
[MimicV2] configure: action=STAND_UP, motion=LYING_FACE_UP_GET_UP_OS, model=...
[MimicV2] loading ONNX model...
[MimicV2] ONNX session created
[MimicV2] loading trajectory: ...q1_getUp_v4.0_20260708.npz
[MimicV2] trajectory loaded: XXX frames
[MimicV2] bumpless transfer: last_joint_cmd initialized
[MimicV2] first-frame inference done (warmup)
[MimicV2] pre_run_once complete, policy ready; entering homing phases
[MimicV2] entering mimic phase: motion=LYING_FACE_UP_GET_UP_OS
```

### 6.2 验证清单

| 检查项 | 预期结果 | 排查方法 |
|--------|---------|---------|
| ONNX 模型加载 | `[MimicV2] ONNX session created` | 检查 model_path 是否正确，文件是否存在 |
| NPZ 轨迹加载 | `trajectory loaded: XXX frames` | 检查 trajectory_path，确认 .npz 文件完整 |
| 关节状态反馈 | 无 `Missing joints` 错误 | 确认 ROS2 通信正常，`/aima/hal/joint/state` 有数据 |
| 策略推理正常 | 无 `non-finite output` 错误 | 检查模型版本是否匹配机器人型号 |
| 动作完成 | 日志显示 exit → 切换到下一动作 | 检查 `exit_check()` 是否返回 true |

---

## 7. 部署新 MimicOpensource 动作

如需部署新的 MimicOpensource 动作（如俯卧撑、挥手等），按以下步骤操作：

### 7.1 准备资源文件

将训练好的 ONNX 模型和 NPZ 轨迹文件放入 assets 目录：

```bash
cp my_new_action.onnx  examples/configs/assets/rl_models/
cp my_new_action.npz   examples/configs/assets/npz/
```

### 7.2 在 action_setting.yaml 添加动作映射

```yaml
transition_actions:
  MY_NEW_ACTION:
    - runners:
        - name: mimic_opensource_v2
          cfg_path: ../actions/mimic_opensource_v2_config.yaml
          motion_name: MY_NEW_ACTION_NAME
          model_path: ../assets/rl_models/my_new_action.onnx
          trajectory_path: ../assets/npz/my_new_action.npz
      period_ms: 2
      priority: 0
      cpu_affinity: []
```

### 7.3 在 action_ruler.yaml 添加切换规则

```yaml
action_rules:
  MY_NEW_ACTION:
    next_actions:
      - STAND_UP
      - BIPED_STAND_DEFAULT
      - DAMPING_DEFAULT

  # 在其他动作中也添加指向 MY_NEW_ACTION 的路径
  STAND_UP:
    next_actions:
      - MY_NEW_ACTION    # ← 新增
      # ... 其他已有的 next_actions
```

### 7.4 在 action_sequence.yaml 编排序列（可选）

```yaml
my_demo:
  actions:
    - action: "STAND_UP"
      duration_sec: 10
    - action: "MY_NEW_ACTION"
      duration_sec: 15
    - action: "LIE_FACE_UP"
      duration_sec: 10
  end_action: "ZERO_TORQUE"
```

### 7.5 运行测试

```bash
# 先吊起机器人测试！
python3 examples/run_q1.py --sequence my_demo
```

---

## 8. 参数调优

### 8.1 PD 增益调整

`kps` 和 `kds` 直接影响力控表现。调整建议：

| 关节组 | kps 范围 | kds 范围 | 说明 |
|--------|---------|---------|------|
| 髋关节（hip） | 20-40 | 1.0-2.0 | 大关节，需要较高刚度 |
| 膝关节（knee） | 20-40 | 1.0-2.0 | 承重关节 |
| 踝关节（ankle） | 15-25 | 1.0-2.0 | 影响平衡 |
| 腰部（waist） | 30-80 | 1.5-3.5 | 高刚度保持躯干稳定 |
| 肩/肘关节 | 15-25 | 1.0-2.0 | 上肢较低刚度 |

> **调参原则：** 刚度不够会导致跟踪误差大、动作松软；阻尼不够会导致振荡。建议从当前默认值出发，每次调整 ±10%。

### 8.2 action_scale 调整

`action_scale` 控制策略输出到目标位置的映射强度。默认全 0.25。

- 增大 → 动作幅度更大、更快
- 减小 → 动作幅度更小、更柔和

### 8.3 Homing 阶段调整

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `duration_to_default_pos` | 3.0s | 从初始位姿到默认位姿的插值时间 |
| `skip_homing` | true | 跳过 Homing 阶段，直接从当前位姿开始策略推理 |

> **何时开启 Homing：** 当初始位姿与策略期望差异较大时（如机器人不在标准躺姿），开启 Homing 可以先将关节平滑移动到默认位姿，再启动策略。

---

## 9. 安全机制

### 9.1 重力保护（Gravity Guard）

当检测到机器人倾斜角度超过阈值时，自动切换到阻尼模式：

```yaml
# mimic_opensource_v2_config.yaml 中可配置
mimic:
  face_up:
    gravity_guard:
      enable: true
      threshold_deg: 30.0
      count_threshold: 1
      target_action: DAMPING_DEFAULT
```

### 9.2 退出安全

| 场景 | 独立运行行为 |
|------|------------|
| Ctrl+C 中断（站立姿态） | 执行 `LIE_FACE_UP` 安全躺下 |
| Ctrl+C 中断（已躺下姿态） | 直接进入 `DAMPING_DEFAULT` |
| 策略完成 | `exit_check()` 返回 true → 切换下一动作 |
| 重力保护触发 | 请求切换到 `DAMPING_DEFAULT` |

> **联动模式下的退出安全**：与 mc_core_q1 联动运行时，退出流程还包括通过共享内存通知 C++ 交出控制权。详见 [官方功能扩展包部署指南](官方功能扩展包部署指南.md) 的退出安全章节。

### 9.3 DampingRunner vs ZeroTorqueRunner

| Runner | kp | kd | 用途 |
|--------|----|----|------|
| `damping` | 0 | 5.0 | 安全停机，关节有粘性阻尼缓慢减速 |
| `zero_torque` | 0 | 0 | 完全零力矩，关节自由运动（布娃娃模式） |

---

## 10. 常见问题

| 问题 | 原因 | 解决方法 |
|------|------|---------|
| `FileNotFoundError: q1_getUp_v4.0_*.onnx` | 模型文件缺失 | 确认 `assets/rl_models/` 目录下有对应 .onnx 文件 |
| `Missing joints in state feedback` | ROS2 通信异常 | 检查 `/aima/hal/joint/state` topic 是否有数据 |
| `non-finite output at [i]` | ONNX 推理输出异常 | 检查初始位姿是否合理，模型版本是否匹配 |
| 机器人起身后直接摔倒 | 缺少站立动作衔接 | 在序列中添加 `BIPED_STAND_DEFAULT` 动作 |
| 动作执行过程中突然进入阻尼态 | 重力保护触发 | 检查 IMU 数据，调高 `threshold_deg` 或关闭 gravity_guard |
| LIE_FACE_UP 时机器人直接倒下 | Homing 阶段干扰 | 确保 `skip_homing: true`，策略直接从当前位姿开始 |

---
