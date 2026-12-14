# mc_framework_q1

面向 Q1 机器人的 Python 二次开发运控框架，通过 ROS2/DDS 直连 HAL，支持 500Hz 控制循环、ONNX 策略推理和多 Runner 编排。

> 当前示例配置聚焦 `Q1_t2d0` 机器人。

---

## 1. 特性

- **500Hz 高频控制**：Python 进程通过 DDS 直连 HAL，三线程架构（通信/发布/控制）确保低延迟
- **Clean Architecture**：四层清洁架构（entities / common / use_cases / adapters），领域逻辑与 IO 解耦
- **多 Runner 架构**：支持 MimicOpensource、RL 策略、位控站立、阻尼安全等多种 Runner 类型
- **ONNX 模型推理**：内置 ONNX Runtime，支持 50Hz 策略推理 + 500Hz 控制循环
- **动作序列编排**：通过 YAML 配置定义动作序列、切换规则、Runner 映射，无需修改代码
- **Runner 预加载**：启动时预创建所有 Runner，切换瞬间完成
- **安全停机机制**：站立姿态 Ctrl+C 自动执行躺下动作，重力保护自动切换阻尼模式
- **灵活部署方式**：支持开发 PC 远程调试和机器人大脑板本地运行

---

## 2. 架构概览

框架采用 **Clean Architecture（清洁架构）** 四层结构，依赖方向严格从外向内：

```text
┌─────────────────────────────────────────────────────────────┐
│                    Clean Architecture 四层结构                │
├─────────────────────────────────────────────────────────────┤
│                                                              │
│  ┌──────────────┐                                           │
│  │  entities    │  领域层 — 纯业务逻辑，无 IO                │
│  │              │  RunnerBase、JointState、ImuState、        │
│  │              │  CmdData 值对象                            │
│  └──────────────┘                                           │
│           ↑                                                  │
│  ┌──────────────┐                                           │
│  │   common     │  基础设施层 — 共享工具和抽象                │
│  │              │  HalInterface、CmdCache、ThreadContext、   │
│  │              │  配置类型、YAML 加载器                      │
│  └──────────────┘                                           │
│           ↑                                                  │
│  ┌──────────────┐                                           │
│  │  use_cases   │  业务逻辑层 — 编排和调度                    │
│  │              │  ActionScheduler、TransitionValidator、    │
│  │              │  ActionSequencer、RunnerFactory、Slot      │
│  └──────────────┘                                           │
│           ↑                                                  │
│  ┌──────────────┐                                           │
│  │  adapters    │  适配器层 — 具体实现                        │
│  │              │  Ros2Hal、CmdCache、各类 Runner 实现       │
│  │              │  (Damping、ZeroTorque、Classic、RL、       │
│  │              │   LieDown、McCoreBridge)                   │
│  └──────────────┘                                           │
│                                                              │
└─────────────────────────────────────────────────────────────┘
```

**三线程模型：**

```text
┌─────────────┐      ┌─────────────┐      ┌─────────────┐
│ comm_thread │      │ pub_thread  │      │ ctrl_thread │
│  (通信线程)  │      │ (发布线程)   │      │ (控制线程)   │
├─────────────┤      ├─────────────┤      ├─────────────┤
│ hal.spin()  │      │ 500Hz 固定  │      │ 动态周期     │
│ DDS 回调    │      │ CmdCache→HAL│      │ slot.tick() │
│ 更新传感器  │      │             │      │ scheduler   │
└─────────────┘      └─────────────┘      └─────────────┘
```

**数据流：**

```text
ROS2 DDS → comm_thread → SensorBuffer → ctrl_thread → slot.tick(js, imu)
                                                              ↓
                                                    Runner.run(js, imu)
                                                              ↓
                                                    Runner.publish(pos, kp, kd)
                                                              ↓
                                                         CmdCache.write()
                                                              ↓
pub_thread (500Hz) → CmdCache.read() → hal.publish_command() → ROS2 DDS
```

| 层 | 目录 | 职责 | 依赖方向 |
|---|---|---|---|
| **entities** | `robot_mc_fw/entities/` | 纯领域类型：RunnerBase、值对象 | 无外部依赖 |
| **common** | `robot_mc_fw/common/` | 基础设施：HAL 接口、配置类型、线程模型、工具函数 | 依赖 entities |
| **use_cases** | `robot_mc_fw/use_cases/` | 业务逻辑：ActionScheduler、TransitionValidator、RunnerFactory | 依赖 entities + common |
| **adapters** | `robot_mc_fw/adapters/` | 具体实现：Ros2Hal、各类 Runner、CmdCache | 依赖所有内层 |

详细的数据流、配置层和 Runner 调度，请阅读 [运行架构](docs/运行架构.md)。

---

## ⚠️ 安全须知

### 运行安全

- **Ctrl+C 安全退出**：如果机器人处于站立状态，会主动执行躺下动作后再退出。
- 确保机器人已通过 APP 切换至低层运控开发模式（原生 `mc` 会自动关闭）后再运行 Python 运控脚本。
- 未充分验证的新模型、新 CSV 或新 runner 必须先吊起测试。
- 保证机器人初始姿态与动作预期接近，避免上电或切换瞬间产生大扭矩。
- 复杂动作前清理周围空间，避免肢体扫到障碍物。

### 数据安全

- **OTA 升级前务必备份 `/home/run` 目录**。机器人 OTA 会清空 `/home/run` 下的所有文件，而运控框架（含 `mc_framework_q1`）通常部署在该目录下。升级前请将整个目录拷贝到其他位置备份，OTA 完成后恢复。

---

## 3. 前提条件

### 硬件要求

- **机器人**：Q1_t2d0
- **运行平台**：
  - 开发 PC：Ubuntu 22.04，x86_64 架构
  - 大脑板：Ubuntu 22.04，ARM64 架构

### 软件环境

- **ROS2**：Humble
- **Python**：3.10.12
- **编译工具**：colcon、CMake 3.16+、GCC 11.4.0

### 网络要求

- 机器人与运行端处于同一局域网，可互相 `ping` 通
- 机器人已通过 APP 切换至低层运控开发模式（原生 `mc` 会自动关闭）

详细的系统选型、硬件配置、Python 环境、网络与安全要求，请先阅读 [推荐系统配置要求说明](docs/推荐系统配置要求说明.md)。

---

## 4. 快速开始

### 4.1 切换机器人开发模式

机器人默认工作在"标准生产模式"，该模式下外部设备无法直接发现机器人节点，**网口也无法连接**。在进行二次开发前，您必须先手动切换至"开发者模式"：

1. **确保手机 APP 已连接机器人**：打开手机上的 qyro 控制 APP，确认已成功连接到目标机器人。
2. **进入开发者功能设置**：在手机 APP 中进入「设置」页面，找到「开发者功能」按钮并点击进入。
3. **阅读启用须知**：首次进入会弹出「二次开发功能启用须知」，须知中说明开启开发者功能后将**不再享受维保服务**，请仔细阅读后确认开启。
4. **选择开发者模式**：在运行模式选项中选择「开发者模式」（默认为「标准模式」）。
5. **选择开发层级**：选择「高级开发模式」，打开**低层运控**。
6. **选择领域与能力**：在领域设置中勾选「**运动控制**」→「**低层运控开发**」。
7. **保存配置**：点击「保存配置」按钮。
8. **生效**：对机器人**重新上下电**使配置生效。

> **退出开发者模式**：回到「开发者功能」页面，将运行模式切换回「标准模式」，点击「保存配置」后对机器人重新上下电。原生 `mc` 会自动恢复。

### 4.2 编译与安装

> **推荐：** 请从 [https://dev.qyro.com/download](https://dev.qyro.com/download) 滚动页面到下方区域下载官方 docker_x86_cross_arm 和 docker_x86_native_x86 镜像，内置完整的编译环境、ROS2 Humble 和 Python 依赖，无需手动配置环境。

#### 方式 A：x86 编译（开发 PC 端运行）

在 x86 开发 PC 上编译，适合配合 MuJoCo 仿真环境（[sim_mujoco](https://dev.qyro.com/download)）进行离线调试和验证：

```bash
cd <项目根目录>    # 即 setup.py 所在目录
chmod +x ./build.sh
./build.sh
source install/setup.bash    # 每次打开新终端都需要执行
pip3 install -e . -i https://pypi.tuna.tsinghua.edu.cn/simple
```

> `build.sh` 会自动 source ROS2 环境、清理旧构建产物并编译 `aimdk_msgs` 包。建议将 `source install/setup.bash` 追加到 `~/.bashrc` 中。

> **仿真调试：** 建议在真机部署前，在 MuJoCo 仿真环境中验证动作策略，降低真机调试风险。

#### 方式 B：交叉编译（大脑板端侧部署）

大脑板为 ARM64 架构，需在 x86 开发 PC 上使用交叉编译 Docker 镜像编译后，将整个项目传输至大脑板：

**Step 1：在开发 PC 上交叉编译**

```bash
cd <项目根目录>
chmod +x ./build.sh
./build.sh    # 在交叉编译 Docker 镜像内运行，输出 ARM64 架构产物
```

**Step 2：将整个项目传输至大脑板**

```bash
# 在开发 PC 上打包
cd <项目根目录>/..
tar -czvf mc_framework_q1.tar.gz mc_framework_q1/

# 传输至大脑板，替换尖括号中内容后也要删除尖括号
scp -i <密钥> mc_framework_q1.tar.gz run@<大脑板IP>:~/

# 在大脑板上解压
ssh -i <密钥> run@<大脑板IP> "cd ~ && tar -xzvf mc_framework_q1.tar.gz && rm mc_framework_q1.tar.gz"
```

**Step 3：在大脑板上安装 Python 包**

```bash
ssh -i <密钥> run@<大脑板IP>
cd ~/mc_framework_q1
source install/setup.bash
```

> 建议将 `source install/setup.bash` 追加到大脑板的 `~/.bashrc` 中。

### 4.3 运行 Q1 示例

```bash
python3 examples/run_q1.py
```

指定配置包和序列（序列定义见 `examples/configs/scheduler/action_sequence.yaml`）：

```bash
python3 examples/run_q1.py --configs examples/configs --sequence default
```

> **⚠️ 起身前放置机器人：** 执行站起动作前，请将机器人**面朝上平躺**放置于地面，否则起身动作可能异常。

> **⚠️ 风险提示：首次运行务必做好安全保护**
>
> `default` 序列仅包含开源动作（起身 + 站立 + 躺下）。请在运行前：
> - 确保机器人已安全吊挂，或有人员随时准备扶住机器人
> - 清理周围人员、障碍物和易损物品
> - 准备好急停或断电手段

### 4.4 进阶：使用官方基座模型（走跑/WBC/越障）

如果您涉及的动作需要使用官方的基座模型（如走跑、WBC 全身控制、越障行走等），请注意以下事项：

1. **端侧部署 mc_core**：官方基座模型通过 `mc_core_q1` 闭源进程提供，该进程通过 POSIX 共享内存与运控框架通信，**仅支持在同一台设备上运行**（共享内存无法跨机器/跨仿真环境使用）。详见 [官方功能扩展包部署指南](docs/官方功能扩展包部署指南.md)。

2. **调试建议**：在开发调试阶段，建议使用配置文件中**位控站立**（`biped_stand_default`）的姿态信息作为开发调试的初始姿态，避免动作部署后初始位置偏差过大导致安全风险，同时也便于后续无缝接入部署到设备中。

3. **仿真验证**：开源动作（起身/站立/躺下）可在仿真环境（[sim_mujoco](https://dev.qyro.com/download)）中充分验证，但基座模型的走跑/WBC/越障能力需要在真实设备上测试。

---

## 5. 详细文档

| 文档 | 内容 |
|------|------|
| [工程结构](docs/工程结构.md) | 完整目录树、各模块说明、配置文件位置 |
| [运行架构](docs/运行架构.md) | 数据流图、配置层、Runner 调度 |
| [MimicOpensource 动作部署指南](docs/MimicOpensource动作部署指南.md) | ONNX 动作部署、参数调优、安全机制 |
| [推荐系统配置要求说明](docs/推荐系统配置要求说明.md) | 系统选型、硬件配置、网络与安全要求 |
| [接入说明](docs/接入说明.md) | API 参考、Runner 生命周期、YAML 配置详解 |
| [官方功能扩展包部署指南](docs/官方功能扩展包部署指南.md) | 端侧部署 mc_core_q1、共享内存通信、走跑/WBC/越障（基座模型） |

> 二开用户通常只需要修改 `examples/configs` 下的 YAML 文件和资源（动作序列、动作参数、切换规则等）。

---

## 6. 二次开发

### 添加 MimicOpensource 动作

如需添加 MimicOpensource 类型的动作（ONNX 推理 + NPZ 轨迹跟踪，如起身、躺下），**无需修改 Python 代码**，详见 [MimicOpensource 动作部署指南](docs/MimicOpensource动作部署指南.md)。

### 通用动作添加流程

1. 将模型或轨迹资源放到 `assets/`
2. 在 `actions/` 新增 Runner 配置 YAML
3. 如需新 Runner，在 `examples/runners/` 中继承 `RunnerBase` 实现生命周期（`configure(cfg)` / `init()` / `pre_run_once(js, imu)` / `run(js, imu)` / `exit_check()` / `after_exit()`）
4. 在 `examples/runners/registry.py` 注册 Runner name（使用 `lambda pf: MyRunner(pf)` 格式）
5. 在 `scheduler/action_setting.yaml` 增加 action 到 Runner 的映射
6. 在 `scheduler/action_ruler.yaml` 增加切换规则
7. 在 `scheduler/action_sequence.yaml` 中编排动作顺序

> **新架构要点**：Runner 通过 `run(self, js, imu)` 参数接收传感器数据，通过 `self.publish()` 发布命令，不直接接触 ROS2。详见 [接入说明](docs/接入说明.md)。

---

## 7. 相关项目

| 项目 | 说明 |
|------|------|
| [sim_mujoco](https://dev.qyro.com/download) | MuJoCo 仿真环境，用于动作策略的离线调试与验证 |
| [qyro_rl_mjlab](https://github.com/qyroTech/qyro_rl_mjlab) | 适配本框架的开源训练框架，支持 MuJoCo 仿真环境和 ONNX 模型导出 |

---


