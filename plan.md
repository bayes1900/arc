# 仿真贴近真机改造计划

> 目标：让 `arc` 的抓取仿真在**定位、飞控、感知、执行、时序**五个层面尽量复现真机，
> 使“仿真里能抓”成为“真机上能抓”的可靠前兆。
>
> 当前阶段：提案，待实施。
> 适用平台：四旋翼 + 4-DoF 臂 + 平行夹爪，PX4，uXRCE-DDS，LIO，双 RGB-D 相机，夹爪力反馈。

---

## 1. 背景

当前仿真已经能做到真实接触抓取：

```text
状态机到 DONE(11)
plant 打印 CYCLE_RESET_OBJECT
物体 z 从 0.743 升到 0.850（约 10.7 cm）
```

但它和真机之间还有五类“理想化”：

| 理想化 | 当前仿真 | 真机 |
|---|---|---|
| 定位 | plant 真值 `/odom_world` | LIO，10 Hz LiDAR + IMU，有漂移和延迟 |
| 飞控 | plant 内部理想 PD | PX4，uXRCE-DDS，分配器 + 电机 |
| 目标 | bridge 用物体真值合成 | 双 RGB-D 相机 + 检测 + 6D 位姿估计 |
| 夹爪 | 位置伺服，无 effort | 位置控制 + 电流/力反馈 |
| 时序 | 零延迟、固定 100 Hz | 网络抖动、传感器延迟、控制周期抖动 |

本计划逐项消除这些理想化，并为未来的全驱动构型（旋翼可转动）预留接口。

---

## 2. 目标链路

改造完成后，仿真应复现这条链路：

```text
┌────────────────────┐        ┌────────────────────┐
│ LIO                 │        │ 机身 RGB-D 相机      │
│ /lio/odom_0         │        │ /sensor/camera_front │
└─────────┬──────────┘        └─────────┬──────────┘
          │ world ← base_link            │ RGB + depth
          │                              ▼
          │                    ┌────────────────────┐
          │                    │ 分割 + 几何拟合      │
          │                    │ /tracking/output    │
          │                    └─────────┬──────────┘
          │                              │ Detection3DArray
          ▼                              ▼
┌──────────────────────────────────────────────────┐
│ grasp_node                                        │
│  TargetTracker → GraspMission → MPC               │
│  Underact / FullyAct                              │
│  输出：force / thrust / torque / joint / gripper   │
└─────────┬──────────────────────────┬──────────────┘
          │ wrench                    │ joint + gripper
          ▼                           ▼
┌────────────────────┐        ┌────────────────────┐
│ PX4 SITL            │        │ 机械臂 / 夹爪        │
│ uXRCE-DDS           │        │ ROS 2 直连           │
│ thrust + torque     │        │ effort 回传          │
└─────────┬──────────┘        └─────────┬──────────┘
          │ actuator_motors              │ JointState.effort
          ▼                              ▼
┌──────────────────────────────────────────────────┐
│ Isaac Lab plant                                   │
│  旋翼模型 → 力/力矩 → 真实接触物理                  │
└──────────────────────────────────────────────────┘
```

关键原则：

- 抓取仍然是**真实接触**，不做 kinematic attach / teleport；
- 主抓取路径仍然**不用 IK**，MPC 直接输出关节目标；
- 所有新增能力都有独立开关，可一键回到当前干净仿真。

---

## 3. 已确认的决策

| 决策 | 结论 |
|---|---|
| 当前构型 | 标准四旋翼（`quad_scorpion`），使用 `Underact` |
| 未来构型 | 可能出现不同全驱动构型（如旋翼可转动），使用 `FullyAct` |
| 真机 airframe | 尚未确定，先用临时标准四旋翼 PX4 配置，留好替换接口 |
| 定位 | 项目内 LIO（LiDAR + IMU），不是 plant 真值 |
| 飞控 | PX4 SITL，接口走 **uXRCE-DDS `thrust_and_torque`** |
| 相机 | 先用仿真 RGB-D 相机（机身 + 腕部），真机型号/外参待定 |
| 视觉 | 从零实现，**无物体 mesh 先验**，靠 RGB-D 分割 + 几何拟合 |
| 夹爪 | 先用当前仿真的位置伺服 + joint effort，真机反馈待定 |
| 目标链路 | 检测/位姿估计 → `Detection3DArray` → 现有 `TargetTracker` |

### 3.1 为什么选 uXRCE-DDS

`PX4` 的 MAVLink `SET_ATTITUDE_TARGET` 只接受姿态 + 推力，不接受力矩；
`uXRCE-DDS` 的 `OffboardControlMode.thrust_and_torque` 同时接受 3D 推力和 3D 力矩，
并且绕过 PX4 姿态环，直接进 `control_allocator`。

这与 MPC 的输出语义完全匹配：

| 构型 | MPC | thrust_body | torque_body |
|---|---|---|---|
| 标准四旋翼 | Underact | `(0, 0, thrust)` | `torque(3)` |
| 全驱动 | FullyAct | `R^T · force` | `torque(3)` |

`amg` 项目已经用这条链路跑通，代码可直接复用。

### 3.2 “无物体 mesh”意味着什么

真机实验前不知道物体的 mesh、尺寸和位姿，所以视觉不能依赖：

- 已知 CAD 模型；
- 人工标注的 3D bounding box；
- 预先训练的物体专用检测器。

因此主路径改成**无模型几何**：

```text
RGB-D
  → 2D 分割（文本提示或颜色）
  → mask 内点云
  → 去桌面/背景
  → 几何拟合（圆柱 / PCA / 最小包围盒）
  → 物体中心 + 主轴 + 尺寸
  → 抓取位姿
```

这样做的代价：

- 对称物体（圆柱）绕轴旋转不可观测，但抓取只需要轴线对齐；
- 透明、反光、无纹理物体深度缺失；
- 复杂形状只能得到近似包围盒。

对应的分层策略：

| 阶段 | 物体假设 | 方法 |
|---|---|---|
| 短期 | 圆柱（当前物体） | 点云圆柱拟合 |
| 中期 | 任意凸物体 | PCA + 最小包围盒 |
| 长期 | 任意形状 | AnyGrasp / GraspNet 直接生成抓取 |

FoundationPose 保留为**可选增强**：如果能拿到 mesh 或 3D bbox，再启用；
不作为第一版的主路径。

---

## 4. 设计原则

### 4.1 为未来全驱动预留

不要把“四旋翼”写死。所有和构型相关的量放进一份 `vehicle.yaml`：

```yaml
vehicle:
  name: quad_scorpion
  mass: 4.4069
  inertia: [0.02, 0.02, 0.04]
  rotors:
    - {position: [ 0.17,  0.17, 0.0], axis: [0, 0, -1], ct: 1.0, km: -0.02, max_thrust: 23.0}
    - {position: [-0.17,  0.17, 0.0], axis: [0, 0, -1], ct: 1.0, km:  0.02, max_thrust: 23.0}
    - {position: [-0.17, -0.17, 0.0], axis: [0, 0, -1], ct: 1.0, km: -0.02, max_thrust: 23.0}
    - {position: [ 0.17, -0.17, 0.0], axis: [0, 0, -1], ct: 1.0, km:  0.02, max_thrust: 23.0}
```

同一份配置用于：

- plant 的旋翼力/力矩模型；
- PX4 airframe 的 `CA_ROTORn_*` 参数；
- `Px4Allocation` 的归一化 `scale`；
- MPC 的 `max_thrust` / `max_torque`。

未来旋翼可转动时，只需：

1. 修改 `axis` 和 `position`；
2. 切换 `mpc_backend: fullyact`；
3. 重新生成 PX4 airframe；
4. 重新标定 `scale`。

### 4.2 分层开关

每个 Phase 都加一个配置开关，默认可以回到当前基线：

```yaml
use_px4: false
use_lio: false
use_camera: false
use_effort: false
use_timing_noise: false
```

---

## 5. 分阶段计划

### Phase 0：基线与接口对齐（约 1 周）

**目标**：把当前成功配置冻结成可重复的基线，确认所有外部接口。

#### 任务

| # | 任务 | 产出 |
|---|---|---|
| 0.1 | 冻结当前 `underact + 真值 + 理想 PD` 配置 | `bringup/config/grasp_baseline.yaml` |
| 0.2 | 写批量回归脚本 | `sim/scripts/tools/run_regression.py` |
| 0.3 | 固定随机种子，跑 10 次 | 成功率、失败状态分布、物体峰值高度 |
| 0.4 | rosbag2 记录所有话题 | `sim/scripts/tools/record_bag.sh` |
| 0.5 | 确认 PX4 版本 / airframe / uXRCE-DDS | 记录到 `doc/grasp-12-hardware.md` |
| 0.6 | 确认相机内参、安装位置 | 记录到 `bringup/config/camera.yaml` |
| 0.7 | 确认夹爪 effort 量纲和范围 | 记录到 `bringup/config/gripper.yaml` |

#### 验收

```text
一条命令跑 10 次
输出：成功率、失败状态分布、物体峰值高度
结果与当前手工跑的一致
```

---

### Phase 1：PX4 uXRCE-DDS 闭环（约 1–2 周）

**目标**：用真 PX4 SITL 替代 plant 的理想 PD，让 wrench 真正经过分配器和电机。

#### 1.1 复用 amg 的桥

| 新文件 | 来源 | 作用 |
|---|---|---|
| `sim/scripts/bridge/px4_alloc_bridge.py` | `amg/ros2_ws/src/am_bridge/am_bridge/px4_alloc_bridge.py` | UDP wrench ↔ uXRCE-DDS |
| `sim/scripts/plant/px4_hil_bridge.py` | `amg/amg/platform/px4_hil_bridge.py` | HIL_SENSOR / HIL_GPS / 锁步 |
| `sim/scripts/common/px4_transform.py` | `amg/amg/platform/px4_transform.py` | ENU↔NED、FLU↔FRD、归一化 |
| `ros2_ws/src/px4_msgs` | `amg/ros2_ws/src/px4_msgs` | PX4 消息定义 |

#### 1.2 plant 改造

`sim/scripts/plant/run_ua_quad_plant.py`：

| 改动 | 说明 |
|---|---|
| 删除直接施加 force/torque 的路径 | 改为 `apply_rotor_wrench` |
| 新增旋翼模型 | 电机一阶延迟、推力系数、反扭矩、饱和 |
| 新增 `--px4` 模式 | 从 `vehicle.yaml` 读旋翼参数 |
| 新增 IMU/GPS 合成 | 从刚体状态生成 `HIL_SENSOR` / `HIL_GPS` |
| 新增锁步 | PX4 时钟 = 物理步 |
| 保留 `--direct` 模式 | 用于回归对比 |

#### 1.3 飞控接口

`sim/scripts/bridge/isaac_uam_bridge.py`：

- 新增 `command_source:=px4`；
- 把 `UamCommand` 转成 `[torque(3), thrust(3)]`；
- 通过 UDP 发给 `px4_alloc_bridge`；
- 从 `px4_alloc_bridge` 接收 `actuator_motors`，转发给 plant。

MPC 输出映射：

```text
Underact:
  thrust_body = [0, 0, command.thrust]
  torque_body = command.torque

FullyAct:
  thrust_body = R_base^T * command.force
  torque_body = command.torque
```

#### 1.4 验收

```text
PX4 能 arm、进 OFFBOARD、悬停 30 s
3D 力跟踪误差 < 0.5 N
torque 跟踪误差 < 0.1 N·m
一轮抓取到 DONE
与基线对比，失败模式可解释
```

#### 风险

- `Px4Allocation.scales` 算错 → 力矩比例错误；
- 锁步不稳 → EKF 发散；
- 电机模型和 PX4 分配器不匹配 → 悬停抖动。

---

### Phase 2：LIO 闭环（约 1 周）

**目标**：把 `/odom_world` 真值换成 LIO 输出。

#### 2.1 plant 改造

| 改动 | 说明 |
|---|---|
| 发布 `/global_map` | 地面、桌面、墙、杂物点云 |
| 发布 `/sensor/lidar_0` | 16 线、10 Hz、带噪声和运动畸变 |
| 发布 `/sensor/imu_0` | 200 Hz，白噪声 + 偏置随机游走 |
| 场景加特征 | 当前只有地面 + 小桌面，LIO 会退化 |

#### 2.2 启动 LIO

`bringup/launch/isaac_grasp.launch.py` 增加：

```python
lidar_render_node:
  lidar_rate: 10.0
  lidar_rings: 16
  lidar_azimuth_samples: 900
  range_noise_std: 0.01
  motion_distortion: true

lio_node:
  config_file: bringup/config/lio.yaml
  lidar_topic: /sensor/lidar_0
  imu_topic: /sensor/imu_0
  odom_topic: /lio/odom_0
  initial_pose: [home_x, home_y, home_z, 0, 0, 0, 1]
```

#### 2.3 grasp_node 接 LIO

- `odom_world` remap 到 `/lio/odom_0`；
- 处理 LIO 的 `frame_id` 和初始化；
- 安全检查增加“LIO 丢失”分支。

#### 2.4 注入误差

| 误差 | 注入方式 |
|---|---|
| LiDAR 外参 | 平移 1–2 cm、旋转 0.2–0.5° |
| IMU 外参 | 平移 1 cm、旋转 0.5° |
| 时间偏移 | 5–20 ms |
| LIO 漂移 | 通过场景退化和噪声自然产生 |

#### 2.5 验收

```text
关掉真值 odom，只用 LIO 能完成抓取
记录 LIO 漂移（位置/姿态）和成功率
LIO 丢失/退化时，安全层能 HOLD
```

---

### Phase 3：视觉闭环（约 3–4 周）

**目标**：把“物体位姿 = plant 真值”换成“双 RGB-D 相机 → 分割 → 无模型几何位姿估计”。

真机相机和物体 mesh 都未定，所以分三步走：

| 子阶段 | 感知源 | 目的 |
|---|---|---|
| 3a | plant 真值 + 噪声/延迟 | 先验证控制链路对感知误差的鲁棒性 |
| 3b | 仿真 RGB-D + 分割 + 几何拟合 | 验证无模型视觉链路 |
| 3c | 真机相机（后续替换） | 域迁移和参数标定 |

这是本次改造的重点，详见第 6 节。

#### 验收

```text
3a：真值加噪声后，抓取成功率与基线差距可解释
3b：关掉真值通道，只用仿真相机 + LIO 能完成抓取
     物体中心误差 < 2 cm
     圆柱轴线方向误差 < 5°
     遮挡 1 s 能恢复
     物体位置随机 ±5 cm 仍能抓
3c：换真机相机后，只需改 camera.yaml，不改控制代码
失败时能区分“没分割到”“分割到但拟合错”“拟合对但控制失败”
```

---

### Phase 4：夹爪力反馈（约 3–5 天）

**目标**：打通 effort 链路，让验证器不再只依赖物体高度。

#### 4.1 plant 改造

- 读夹爪 joint effort（Isaac Lab `joint_effort` / `applied_torque`）；
- UDP state 增加 `joint_effort[6]`；
- `effort_limit_sim` 从 1000 N 改成真实夹爪量级。

#### 4.2 bridge 改造

- `JointState.effort` 填 6 个关节的 effort；
- 可选：新增 `grasp/gripper_state` 话题，带滤波后的 effort。

#### 4.3 验证器改造

`arc/include/grasp/mission/graspverifier.h`：

- 打开 `verify_require_effort`；
- effort 低通滤波；
- 双阈值 + 持续时间；
- 与物体上升融合：

```text
secured = objectRise > minRise
          AND effort > closeThreshold
          AND holdTime > stableDuration
```

#### 4.4 验收

```text
空夹、夹住、夹飞三种情况的 effort 曲线可区分
验证器不误判
抓取仍能到 DONE
```

---

### Phase 5：时序与通信真实化（约 1 周）

| 改动 | 说明 |
|---|---|
| UDP 延迟 | 0–20 ms，可配置 |
| UDP 抖动 | ±5 ms |
| UDP 丢包 | 0–1% |
| ROS QoS | 与真机一致 |
| 控制周期抖动 | ±2 ms |
| 时间同步 | 检查 `header.stamp` 与仿真时钟 |
| 端到端延迟预算 | 目标时间戳 → 命令时间戳 P50/P95 |

验收：

```text
延迟注入下不振荡、不频繁 MPC_FAIL
成功率下降可解释
```

---

### Phase 6：任务流程与故障注入（约 1 周）

| 改动 | 说明 |
|---|---|
| 起飞/降落 | probe 从直接 START 改成 takeoff → hover → grasp → land |
| PLACE 补全 | 下降 → 释放 → 后退 |
| PX4 failsafe | offboard 丢失、LIO 丢失、通信中断 → HOLD / LAND |
| 电池电压 | 电压下降 → 推力上限下降 |
| 急停 | `/safety/estop` 全链路联调 |

验收：

```text
每类故障都能进入预期状态
不出现“仿真没事、真机炸机”的路径
```

---

## 6. 视觉子系统详细设计

### 6.1 总体选择

真机没有检测/位姿估计节点，也没有物体 mesh，所以视觉栈从零实现，主路径是**无模型几何**：

```text
RGB-D 相机
  → 2D 分割（GroundingDINO + SAM2 / 颜色+深度）
  → mask 内点云
  → 去桌面/背景（RANSAC 平面）
  → 聚类（DBSCAN）
  → 几何拟合（圆柱 / PCA / 最小包围盒）
  → 物体中心 + 主轴 + 尺寸
  → Detection3DArray
  → /tracking/output
  → 现有 isaac_ros_target_bridge.py
  → TargetPose
  → grasp_node
```

为什么不直接把 FoundationPose 当主路径：

| 方案 | 需要物体 mesh | 需要 3D bbox | 适合当前阶段 |
|---|---|---|---|
| FoundationPose | 是（或 3D bbox） | 是（无 mesh 时） | 否 |
| DOPE / CenterPose | 需要训练/模型 | 否 | 否 |
| **点云几何拟合** | **否** | **否** | **是** |
| AnyGrasp / GraspNet | 否 | 否 | 长期 |

分层策略：

```text
3a  GroundTruthNoiseDetector
    plant 真值 + 噪声 + 延迟 + 丢帧
    只验证控制链路

3b  RGB-D 分割 + 几何拟合
    当前圆柱：拟合轴线、中心、半径
    通用凸物体：PCA + 最小包围盒

3c  可选增强
    拿到 mesh 后接 FoundationPose
    或接 AnyGrasp 直接生成抓取
```

`playground/isaac_ros_pose_estimation` 仍然保留为参考：

- 它的 `Detection2DToMask`、`FoundationPoseNode` 接口设计可以借鉴；
- 它的 Isaac Sim 相机输入方式可以借鉴；
- 但第一版不依赖它，避免被 mesh 和 TensorRT 部署卡住。

### 6.2 相机配置

两路 RGB-D：

| 相机 | 位置 | 用途 | 话题 |
|---|---|---|---|
| `camera_front` | 机体前方 | 远距离发现物体 | `/sensor/camera_front/*` |
| `camera_wrist` | EE 工具附近 | 近距离对齐/抓取 | `/sensor/camera_wrist/*` |

每路发布：

```text
/sensor/camera_front/color/image_rect
/sensor/camera_front/color/camera_info
/sensor/camera_front/depth/image_rect
/sensor/camera_front/depth/camera_info
```

参数：

```yaml
width: 640
height: 480
fps: 30
fx: 387.229
fy: 387.229
cx: 321.046
cy: 243.449
min_depth: 0.1
max_depth: 3.0
depth_noise_std: 0.005
```

安装外参（示例，按真机标定）：

```yaml
camera_front:
  parent: base_link
  xyz: [0.12, 0.0, 0.02]
  rpy: [0.0, 0.0, 0.0]

camera_wrist:
  parent: ee_tool
  xyz: [0.0, 0.0, 0.05]
  rpy: [0.0, 0.0, 0.0]
```

### 6.3 Isaac Lab 相机实现

在 `run_ua_quad_plant.py` 中增加：

```python
from isaaclab.sensors import CameraCfg, Camera

frontCameraCfg = CameraCfg(
    prim_path="/World/Robot/base_link/camera_front",
    update_period=1.0 / 30.0,
    width=640,
    height=480,
    data_types=["rgb", "distance_to_image_plane", "semantic_segmentation"],
    colorize_semantic_segmentation=True,
)
```

发布为 ROS 2 话题：

- `rgb` → `sensor_msgs/Image`；
- `distance_to_image_plane` → `sensor_msgs/Image`（32FC1，米）；
- `semantic_segmentation` → `sensor_msgs/Image`（用于遮挡和调试）；
- `camera_info` → `sensor_msgs/CameraInfo`。

注意：

- Isaac Lab 的 `distance_to_image_plane` 是沿光轴的深度，不是射线距离；
- 需要确认相机坐标系：Isaac 相机默认 +X 向前、+Y 向左、+Z 向上，ROS 是 +Z 向前、+X 向右、+Y 向下；
- 发布前要做坐标和深度转换。

### 6.4 手眼标定

两条链：

```text
camera_front → base_link
camera_wrist → ee_tool
```

真机标定流程：

1. 打印/放置标定板；
2. 采集 20–30 组不同位姿；
3. 用 `cv2.calibrateHandEye` 求外参；
4. 写入 `bringup/config/camera.yaml`。

仿真注入误差：

| 误差 | 范围 |
|---|---|
| 平移 | 1–3 mm |
| 旋转 | 0.2–0.5° |
| 时间偏移 | 5–20 ms |

### 6.5 无模型位姿估计节点图

主路径不依赖 mesh，节点图如下：

```text
RGB + depth + camera_info
  → segmentation_node
      - GroundingDINO：文本提示 "cylinder" / "object"
      - SAM2：把 bbox 变成 mask
      - 或颜色+深度阈值（快速验证）
  → mask 内点云
  → 去桌面/背景
      - RANSAC 拟合桌面平面
      - 去掉平面附近点和超出工作空间的点
  → DBSCAN 聚类
      - 取最大簇作为目标
  → geometry_pose_node
      - 圆柱：拟合轴线、中心、半径、高度
      - 通用：PCA + 最小包围盒
  → pose_to_detection
  → /tracking/output
```

#### 圆柱拟合

当前物体是圆柱，拟合步骤：

1. 从 mask + depth 反投影得到点云 `P`；
2. RANSAC 去掉桌面平面；
3. 对剩余点做 PCA：
   - 最大特征值方向 = 圆柱轴线 `a`；
   - 中心 = 点云质心在垂直于 `a` 的平面上的投影；
4. 用 `a` 和中心把点投影到 2D 平面，拟合圆，得到半径 `r`；
5. 沿 `a` 方向取最小/最大投影，得到高度 `h`；
6. 输出：
   - `position`：圆柱中心；
   - `orientation`：轴线 `a` 与夹爪闭合方向的组合；
   - `dimensions`：`2r × 2r × h`。

#### 对称性处理

圆柱绕轴线的旋转不可观测，所以：

- 不输出完整的 6D 姿态；
- 只输出轴线方向；
- 抓取 yaw 由 `grasp_yaw` 和夹爪几何决定；
- `TargetPose` 的 orientation 填一个与轴线一致的规范姿态。

#### 通用物体

如果物体不是圆柱：

- PCA 得到三个主轴；
- 最小包围盒得到尺寸；
- 位置 = 包围盒中心；
- 姿态 = 主轴构成的旋转矩阵（符号需要消歧）；
- 如果形状太复杂，退化到“只给位置”，姿态由接近方向决定。

#### 可选：FoundationPose

如果后续能拿到：

- 物体 mesh，或
- 3D bounding box 尺寸，

再启用 FoundationPose：

```text
RGB + depth + mask + mesh
  → FoundationPoseNode
  → 6D pose
```

它的输出适配和几何拟合完全一样，都走 `pose_to_detection`，所以可以随时替换，不影响下游。

### 6.6 输出适配

新建 `arc_perception/pose_to_detection.py`：

```text
位姿估计输出 {position, orientation, dimensions, score}
  → Detection3D
     - header.frame_id = camera frame
     - bbox.center = position
     - bbox.size = dimensions
     - results[0].hypothesis.class_id = "target"
     - results[0].hypothesis.score = score
  → Detection3DArray
  → /tracking/output
```

现有的 `isaac_ros_target_bridge.py` 会：

- 把位姿从 camera frame 变到 `world`；
- 估计速度；
- 发布 `TargetPose`。

`TargetPose` 目前只有位姿，没有尺寸。如果后续抓取需要尺寸，
可以在 `arcmsgs/msg/TargetPose.msg` 增加：

```text
geometry_msgs/Vector3 dimensions
float32 axis_x
float32 axis_y
float32 axis_z
```

第一版可以只用 `position + orientation`，尺寸由 `GraspController` 的固定参数处理。
这样不需要改 `grasp_node` 的核心逻辑。

### 6.7 延迟、丢帧、遮挡

| 现象 | 实现 |
|---|---|
| 检测延迟 | 50–150 ms 队列 |
| 丢帧 | 1–5% 随机丢弃 |
| 自遮挡 | segmentation 把机械臂像素标为无效 |
| 物体被夹爪挡住 | 腕部相机近距离深度缺失 |
| 目标短暂丢失 | 连续 3–5 帧无检测，触发 `TargetTracker` 丢失 |

### 6.8 误差链

目标误差由五项叠加：

```text
LIO 漂移
  + 手眼外参误差
  + 检测框误差
  + 位姿估计误差
  + 时间同步误差
  = 最终目标位置误差
```

要求：

- 五项分别可配；
- 每次只开一项，测量对成功率的影响；
- 最终给出“误差预算表”，指出真机最可能的瓶颈。

### 6.9 视觉验收

分层验收：

| 层级 | 判据 |
|---|---|
| 分割 | mask IoU > 0.8（与仿真真值 mask 对比） |
| 单帧位置 | 固定物体，中心误差 < 2 cm |
| 单帧轴线 | 圆柱轴线方向误差 < 5° |
| 单帧尺寸 | 半径误差 < 1 cm，高度误差 < 2 cm |
| 静态场景 | 物体随机 ±5 cm，检测成功率 > 95% |
| 遮挡 | 机械臂遮挡 1 s，能恢复 |
| 深度缺失 | 透明/反光区域缺失时，能用剩余点拟合 |
| 闭环 | 只用视觉 + LIO，抓取成功率 ≥ 80% |
| 失败分析 | 能区分“没分割到”“拟合错”“控制失败” |

注意：圆柱绕轴旋转不可观测，所以不把“完整 6D 姿态误差”作为验收指标，
只看轴线方向和中心位置。

---

## 7. 文件级改动清单

### 7.1 新增

| 文件 | 作用 | Phase |
|---|---|---|
| `bringup/config/vehicle.yaml` | 构型参数（旋翼位置/轴向/系数） | 1 |
| `bringup/config/camera.yaml` | 相机内参、外参、噪声 | 3 |
| `bringup/config/gripper.yaml` | 夹爪 effort 阈值、量纲 | 4 |
| `sim/scripts/bridge/px4_alloc_bridge.py` | UDP ↔ uXRCE-DDS | 1 |
| `sim/scripts/plant/px4_hil_bridge.py` | HIL 传感器/时钟 | 1 |
| `sim/scripts/common/px4_transform.py` | 坐标/归一化 | 1 |
| `perception/`（新 ROS 2 包 `arc_perception`） | 检测/分割/位姿，仿真和真机共用 | 3 |
| `perception/arc_perception/segmentation_node.py` | GroundingDINO + SAM2 / 颜色分割 | 3 |
| `perception/arc_perception/geometry_pose_node.py` | 点云去背景 + 拟合 + 位姿 | 3 |
| `perception/arc_perception/pose_to_detection.py` | 统一输出 Detection3DArray | 3 |
| `perception/config/perception.yaml` | 分割/拟合阈值 | 3 |
| `perception/launch/perception.launch.py` | 启动感知节点 | 3 |
| `sim/scripts/perception/camera_publisher.py` | Isaac 相机 → ROS 2 话题 | 3 |
| `sim/scripts/perception/groundtruth_noise_detector.py` | 3a：真值 + 噪声 | 3 |
| `sim/scripts/tools/run_regression.py` | 批量回归 | 0 |
| `sim/scripts/tools/record_bag.sh` | rosbag 记录 | 0 |
| `ros2_ws/src/px4_msgs` | PX4 消息 | 1 |

### 7.2 修改

| 文件 | 改动 | Phase |
|---|---|---|
| `sim/scripts/plant/run_ua_quad_plant.py` | 旋翼模型、相机、IMU、LiDAR、effort | 1/2/3/4 |
| `sim/scripts/bridge/isaac_uam_bridge.py` | PX4 指令、相机话题、effort | 1/3/4 |
| `sim/scripts/bridge/isaac_ros_target_bridge.py` | 接真实检测；支持尺寸/轴线 | 3 |
| `msgs/msg/TargetPose.msg` | 可选：增加 `dimensions` / `axis` | 3 |
| `bringup/launch/isaac_grasp.launch.py` | 加 lidar/lio/camera/px4/perception 节点 | 1/2/3 |
| `bringup/config/grasp.yaml` | 视觉、力反馈、PX4 参数 | 1/3/4 |
| `bringup/config/lio.yaml` | LIO 参数 | 2 |
| `sim/include/graspnode.h` | odom remap、effort、PX4 接口 | 1/2/4 |
| `arc/include/grasp/perception/targettracker.h` | 视觉延迟/异常值 | 3 |
| `arc/include/grasp/mission/graspverifier.h` | effort + 视觉融合 | 4 |
| `sim/CMakeLists.txt` | 安装新脚本 | 1/3 |
| `doc/grasp-07-simulation.md` | 更新数据流 | 全部 |
| `doc/grasp-08-config.md` | 更新参数 | 全部 |

---

## 8. 里程碑

| 里程碑 | 判据 | 对应 Phase |
|---|---|---|
| M0 | 基线 10 次回归可复现 | 0 |
| M1 | PX4 uXRCE-DDS 悬停 + 一轮抓取 | 1 |
| M2 | 只用 LIO 完成抓取 | 2 |
| M3a | 真值+噪声视觉链路完成抓取 | 3 |
| M3b | 分割 + 几何拟合，中心误差 < 2 cm、轴线误差 < 5° | 3 |
| M3c | 只用相机 + LIO 完成抓取 | 3 |
| M3d（可选） | 拿到 mesh 后，FoundationPose 替换几何拟合 | 3 |
| M4 | effort 验证器工作 | 4 |
| M5 | 延迟/丢包/故障注入下 20 次统计 | 5/6 |

---

## 9. 回归与回退

### 9.1 每次改动的最小回归

```text
构建 grasp_node
10 个测试套件、54 项单测
30 s 悬停 + 一轮抓取
对比 baseline：成功率、物体峰值高度、MPC_FAIL 次数
```

### 9.2 二分规则

- 一次只改一个 Phase；
- 一次只改一组参数；
- 不要同时改感知源和飞控接口；
- 出问题先回退到上一个开关状态，再逐项打开。

### 9.3 必须保留的开关

```yaml
use_px4: false
use_lio: false
use_camera: false
use_effort: false
use_timing_noise: false
```

任何一个开关打开后失败，都能在 1 分钟内回到基线。

---

## 10. 风险

| 风险 | 影响 | 缓解 |
|---|---|---|
| PX4 `scale` 算错 | 力矩比例错误，抓取失败 | 先做悬停/阶跃测试，对比 `actuator_motors` |
| 锁步不稳 | EKF 发散、PX4 不 arm | 参考 amg 的 `HIL_SENSOR` 时间戳 |
| LIO 场景退化 | 位姿漂移，抓取偏 | 加墙面/杂物，或 LIO + 动捕融合 |
| 分割质量差 | 点云混入背景，位姿偏 | 深度阈值 + RANSAC 平面 + 最大簇 |
| 圆柱对称性 | 绕轴旋转不可观测 | 只输出轴线，抓取 yaw 由夹爪决定 |
| 透明/反光物体 | 深度缺失，拟合失败 | 多视角融合，或用腕部相机补点 |
| 相机未定 | 外参/内参返工 | 参数全部放 `camera.yaml`，仿真先用临时值 |
| 无物体 mesh | FoundationPose 不可用 | 主路径用几何拟合，FoundationPose 仅可选 |
| GPU 争用 | Isaac + 分割模型显存不足 | 降低分辨率/帧率，或分割跑在独立进程 |
| 视觉延迟 | 目标跟踪滞后 | 用 `TargetTracker` 预测，加延迟补偿 |
| 相机外参误差 | 系统性偏差 | 手眼标定 + 误差注入 + 在线校正 |
| 一次改太多 | 回归无法定位 | 严格按 Phase 和开关推进 |

---

## 11. 当前假设与后续替换点

已确认：真机相机未定、视觉从零实现、夹爪先用仿真、airframe 未定、物体 mesh 未知。
因此第一版采用以下临时设置，全部通过配置隔离，后续可替换：

| 项目 | 第一版临时设置 | 未来替换 |
|---|---|---|
| 相机 | 仿真 RGB-D，640×480@30，内参先用 `vio_calib.yaml` | 真机相机型号/外参 |
| 视觉 | GroundingDINO + SAM2，或颜色+深度分割；几何拟合 | FoundationPose / AnyGrasp |
| 夹爪 | 仿真 joint effort，位置伺服 | 真机电流/力反馈 |
| airframe | 标准四旋翼临时配置 | 真机 airframe / 全驱动构型 |
| 物体 | 圆柱几何拟合 | 任意形状（PCA/包围盒/抓取网络） |
| 定位 | 仿真 LIO | 真机 LIO 标定 |

仍需确认，但不阻塞启动：

1. 真机相机大致安装位置：前视、下视还是腕部；
2. 物体是否总是圆柱，还是需要支持任意形状；
3. 夹爪 effort 是否可以从真机读取；
4. PX4 固件版本和当前 airframe；
5. 真机相机与机载电脑的带宽/帧率限制。

---

## 12. 推荐执行顺序

```text
Phase 0  基线与接口对齐
Phase 1  PX4 uXRCE-DDS
Phase 2  LIO
Phase 3  视觉（3a 真值+噪声 → 3b 无模型几何 → 3c 闭环）
Phase 4  力反馈
Phase 5  时序
Phase 6  任务/故障
```

Phase 2 和 Phase 3 可以并行，分别解决“飞机在哪”和“物体在哪”。
Phase 1 建议先做，因为它决定 wrench 能否完整落地，是后续所有验证的前提。