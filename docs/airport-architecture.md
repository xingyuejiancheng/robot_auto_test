# 机场无杆牵引系统架构

任务从关闭的 RWY 09 牵引起点出发，把飞机双前轮送到 A12 或 B07 停止线。只允许车组前进。**导航使用双天线 RTK 固定解与真北航向。** 当前闭环由 Gazebo 生成带噪声的接收机报文，实机接口仅用于只读检查。下文中的尺寸、质量、噪声和阈值均为默认仿真配置。

[实车迁移指南](airport-migration.md)给出了两套 launch、ROS 消息约定、标定方法和试验顺序。仿真与实车通过 [Frame 和 Cycle](../simulation/airport/application/cycle.py) 共用测量与保护逻辑。实车任务不注入虚拟地图、机位或 Nav2 控制器。

[运行与验收](airport.md) · [项目入口](../README.md) · [机场代码](../simulation/airport/)

## 整体分层

| 层 | 入口 | 输入与责任 | 输出 |
|---|---|---|---|
| 通用回归 | [run.mjs](../run.mjs)、[fleet.mjs](../fleet.mjs)、[transport.py](../transport.py) | Node.js 管理 JSON 场景、超时与断言，Python 对接 ROS 2 和 MQTT | 设备会话、证据、报告 |
| 仿真运行时 | [compose.yaml](../simulation/compose.yaml)、[gazebo.sh](../examples/gazebo.sh) | ROS 2 Jazzy、Gazebo Harmonic、Nav2 与 C++ 插件。分流 TurtleBot3、阿克曼底盘和机场任务 | 对应仿真进程 |
| 机场应用 | [batch.py](../simulation/airport/batch.py)、[mission.py](../simulation/airport/application/mission.py)、[tow.xml](../simulation/airport/application/tow.xml) | 按机位选路，控制阶段切换、传感器有效性、故障注入、动作结果及验收 | 目标、控制请求、任务终态 |
| 实车观测 | [real.launch.py](../simulation/airport/launch/real.launch.py)、[sensors.py](../simulation/airport/adapters/sensors.py)、[shadow.py](../simulation/airport/application/shadow.py) | 只读 ROS 传感器、标定和同步、可选 WheelEstimate 对照 | 诊断与配对帧 JSONL |
| 纯算法 | [algorithms](../simulation/airport/algorithms/)、[mppi.hpp](../simulation/controller/mppi.hpp) | 坐标解算、碰撞几何、机轮角度、载荷估计、视觉分类、多目标跟踪、限速和采样优化 | 后轴位姿、候选轨迹、障碍、保护决策 |
| Gazebo 适配 | [world.py](../simulation/airport/adapters/world.py)、[handling.py](../simulation/airport/adapters/handling.py)、[physics.py](../simulation/airport/adapters/physics.py)、[rtk.py](../simulation/airport/adapters/rtk.py) | 创建 SDF、运行 DART、施加执行器命令，生成接收机数据并采集传感器 | NMEA、轮速、关节角、力、激光、RGB、验收真值 |
| Nav2 适配 | [navigation.py](../simulation/airport/adapters/navigation.py)、[planner.cpp](../simulation/airport/adapters/planner.cpp)、[controller.cpp](../simulation/airport/adapters/controller.cpp) | 启动并激活三个生命周期节点，转换 TF、动作、消息与算法结构 | 全局路径与带时戳的速度指令 |
| 验收与展示 | [verify.py](../simulation/airport/application/verify.py)、[presentation](../simulation/airport/presentation/) | 从报文独立重算位置，检查报警、让行及抱轮记录，按归档重建视图 | JUnit、JSON、离线三维回放 |

机场批次单独启动 Python 进程和 Gazebo 物理世界。通用设备回归与机场任务共用仓库、容器工具和部分求解器，机场控制环无需 MQTT 或 Node.js。算法层不启动 ROS 或 Gazebo。相机特征由 NumPy 和 OpenCV 计算。

## 一次任务的数据流

```mermaid
flowchart TD
  Goal[机位任务] --> Check[车组扫掠预检]
  Check -->|不可行| Block[拒绝出发]
  Check -->|可行| Grip[抱轮台架对准 合拢 举升 保持]
  Grip --> Gate[定位准入]
  R[双天线 GGA + HDT] --> Fix[质量校验和天线杆臂补偿]
  Fix --> Gate
  Gate -->|固定解| BT[bt_navigator / NavigateToPose]
  BT --> Plan[planner_server / ApronPlanner]
  Plan -->|FollowPath| Control[controller_server / TowController MPPI]
  Fix -->|后轴 TF| Control
  Control -->|cmd_vel| Guard[独立限速和停车保护]
  Fix -->|无效时锁停| Guard
  Guard --> Rig[Gazebo 阿克曼车与客机]
  Rig -->|仿真接收机| R
  Rig -->|轮速与关节角| Control
  Rig -->|偏角与关节力| Guard
  Rig -->|激光与 RGB| Vision[聚类 相机识别 多目标跟踪]
  Vision -->|预测占用| Control
  Vision -->|逐人让行| Guard
  Rig -->|世界真值| Score[扫掠和停位验收]
  Score -->|到位验收通过| Release[落轮 松开 退出]
  Score --> Evidence[轨迹 报警 JUnit 回放]
```

## 1. 夹持和任务准入

1. 先用完整车组包络评估候选路线。封路时直接返回 BLOCKED。
2. 独立 Gazebo 台架模拟 1.4 m 进给、两侧各 0.24 m 合拢、托板举升和保持。双轮附在独立的 5 t 垂直导向负载上，托板靠接触传力。每 50 ms 读取五个移动关节，各目标误差小于 3 mm 且连续六次满足才进入下一步。任一步超时即失败。
3. 牵引世界将前轮固定在托架上，前轮离地 0.18 m。客机主轮自由滚动，单一竖直关节 nose 允许车体与机身相对转动。车组出发前必须取得有效定位。
4. 仅当 Nav2 成功、车辆停稳且实测停位和净空验收通过，才在已举升初态的台架中验证落轮、松开和退出。故障保持夹持。台架和牵引分别仿真，尚未实现同一世界中的动态挂接、闭锁强度验证或车轮脱落试验。

## 2. RTK 定位如何进入导航

[解算器](../simulation/airport/algorithms/rtk.py)只接受成对的 GGA 和 HDT。GGA 提供天线经纬度和定位质量，HDT 提供相对真北顺时针的航向。双天线让静止时也能确定车头方向。HDT 缺少独立基线解状态，实车还需读取接收机厂商的定向质量标志。

| 检查项 | 仿真策略 |
|---|---|
| 坐标 | 示例 WGS84 原点 31°N、118°E，东为 x，北为 y。局部曲率近似限原点周围 300 m。天线相对后轴向前 2.8 m、向左 0.15 m |
| 质量 | NMEA 校验和、字段和范围有效，定位质量等于 4，卫星至少 8 颗，HDOP 在 (0, 2]，差分龄期在 [0, 2] 秒 |
| 时序 | 两报文到达时间差不超过 50 ms，数据年龄不超过 300 ms。相邻时戳与 GGA UTC 同步前进，间隔不超过 350 ms，允许跨午夜 |
| 跳变 | 相邻间隔 Δt 秒内，后轴位移不超过 3Δt + 0.08 米，航向变化不超过 0.5Δt + 0.02 弧度 |
| 失效 | 起步前拒绝启动导航。行驶中停止更新导航位姿，目标速度归零，按制动能力停车并锁存。无 AMCL、仿真真值或纯轮速接管 |

```text
车头 yaw = 90° − HDT + 安装修正
后轴位置 = 天线局部东、北坐标 − R(yaw) × [前向偏移, 左向偏移]
夹持点 = 后轴位置 − 1.64 × [cos(yaw), sin(yaw)]
机身航向 = yaw − 编码器偏角
```

定位以 10 Hz 生成，每 0.2 秒控制一次。使用扫描时刻的解算位置投影感知数据，再用当前解算位置控制。仿真噪声设置为单轴 8 mm、航向 0.055° 标准差。后轮关节位移差分提供速度，夹持编码器量化到 0.1°。世界真值用于接收机信号生成、场景触发和效果验收。

## 3. 导航、控制与过载保护

| 接口 | 用途 |
|---|---|
| odom → base_link | 固定于测量原点的局部坐标系到牵引车后轴。此处 odom 是局部 ENU，没有额外 map → odom 校正 |
| base_link → aircraft | 平移 −1.64 m，旋转为机身相对车体的角度 |
| /odom、/airport/obstacles | ROS 2 Odometry 与 PoseArray，提供车速、位姿及预测障碍中心 |
| /navigate_to_pose、/compute_path_to_pose、/follow_path | 任务目标进入行为树，先规划再跟踪 |
| /cmd_vel | TwistStamped 线速度和偏航角速度，执行前必须经过应用保护 |
| /airport/scan、/airport/rgb、/airport/load | Gazebo Transport 激光、RGB、关节力，直接由 Python 适配器订阅 |

**规划。** 应用依次预检六条五次多项式连接线，最小净空低于 1.5 m 或偏角超过 32° 时剔除，优先选择平缓路线。Nav2 的 ApronPlanner 从实际定位起点向 A12 (160, 32) 或 B07 (160, −32) 生成 321 个路径点，再用车组模型逐段复核。插件使用场地矩形和已通过预检的连接线，不支持任意起点、倒车、临时绕行或通用机场地图搜索。

**采样。** TowController 截取最近点起最多 15 个路径点，每次从当前轮速、牵引车方向 θ 和机身方向 ψ 初始化 192 条样本。每条预测 16 步，每步 0.2 秒。轴距 2.36 m，夹持点后偏 d = 1.64 m，主轮距离 L = 13.6 m。按无侧滑近似更新。

```text
Δθ = Δs tan(δ) / 轴距
β  = θ − ψ
Δψ = (Δs sin β − d Δθ cos β) / L
F估计(kN) = 质量(t) × hypot((v新 − v旧) / Δt, v新 × Δψ / Δt)
```

[每步代价](../simulation/airport/algorithms/towing.hpp)包含路径偏差、航向、速度、平滑度、偏角四次项、机身偏航增量、低净空及估计惯性力。按 50 t 估算，超过 36 kN 加大惩罚，达到 72 kN 或 32° 直接淘汰。对车体、托架、前轮、机身、发动机、翼面和尾翼用分离轴检查，保留 0.25 m 加角点运动余量，加权后的轨迹再验一次。

**执行。** 将线速度与偏航角速度转为等效前轮转角，再按轮距分配左右转向与后轮转速。5 ms 物理步内限制转向和加减速。保护器独立检查制动距离与静态障碍，用关节水平合力的周期峰值和实测偏角执行预警、限速或锁停。估算惯性力不等于载荷传感器读数，不能用于适航定限。机轮角来自夹持关节编码器，相机负责人员识别。

## 4. 人员识别和让行

1. 5 Hz 激光共 1081 束，共置相机为 640×320。两者相差超过 15 ms、相机年龄超过 230 ms 或力信号超过 120 ms 时触发保护。
2. 将激光转换至局部地图，排除已知静态表面及 15 cm 误差带，聚类提取人员尺度的候选。在标定相机上投影候选。用 6×12 RGB 岭回归模型识别仿真地勤，同时运行 OpenCV HOG 行人 SVM。任一模型命中均记录，原始分数和 HOG 结果分别保留。
3. 一对一最近邻关联生成轨迹 ID，平滑估计速度，短时丢失最多外推四帧。当前、0.5 秒和 1 秒后的中心一起送入 MPPI，作为保守占用。相机未确认的激光候选也参与制动。
4. 在指定的南向北横穿区，对前方 30 m 内进入航线两侧 22 m 范围的每个 ID 独立锁存。必须重新观测到对应 ID 从北侧离开才解除。丢失 ID 会持续等待直到任务超时。该规则尚未覆盖任意方向、长时间遮挡、未知大障碍或贴近墙面的人。

## 5. 复现与上车前的差距

每个任务进程独立运行，ROS 2 使用墙钟，控制器请求 10 Hz。每次物理推进后等待带新时戳的命令，墙钟频率不代表实时性能。命令超时或 Nav2 失败按任务失败处理。检查 nav2.log、rtk.jsonl、run.json、capture.json、release.json 和同帧 scan.json / camera.png，按[运行说明](airport.md)复算。

进入现场前，应先在静止车辆上复测原点、杆臂、真北偏置、授时和基线质量，录取多路径与差分断链数据，再在封闭空场验证轮速、IMU、独立急停和制动距离。还需校准实测力与预测力、完整抱轮机构、实拍人员数据和机场通行规则。仓库不提供实车执行器驱动或上线授权。
