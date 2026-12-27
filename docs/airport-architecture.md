# 无杆牵引架构

机场子系统位于 [simulation/airport](../simulation/airport/)。通用场景执行器、MQTT、TurtleBot3 与独立阿克曼车保留各自入口。

| 层 | 代码 | 职责 |
|---|---|---|
| 应用 | [mission.py](../simulation/airport/application/mission.py)、[batch.py](../simulation/airport/batch.py) | 选择机位、发起任务、注入故障、执行保护和验收、管理进程 |
| 算法 | [algorithms](../simulation/airport/algorithms/)、[公共 MPPI](../simulation/controller/mppi.hpp) | 车组几何、候选规划与扫掠、视觉分类、制动保护、概率采样和代价 |
| 仿真适配 | [world.py](../simulation/airport/adapters/world.py)、[physics.py](../simulation/airport/adapters/physics.py) | 建立 SDF、执行 DART 物理步、接收 Gazebo Transport 消息 |
| 导航适配 | [navigation.py](../simulation/airport/adapters/navigation.py)、[controller.cpp](../simulation/airport/adapters/controller.cpp) | ROS 2 生命周期、TF、动作客户端、Nav2 控制器插件 |
| 展示 | [presentation](../simulation/airport/presentation/) | 读取 SDF 和归档，离线重建三维模型及轨迹，显示识别快照 |

算法代码不依赖 ROS、Gazebo 或仿真回放。数值和图像处理使用 NumPy、OpenCV。应用拥有场景和验收条件，适配层负责运行时对象。控制器头文件只引用 C++ 标准库和通用求解器。

```mermaid
flowchart LR
  Mission[牵引任务] --> Plan[车组可行路径]
  Plan -->|FollowPath| Nav[Nav2 controller_server]
  Nav --> MPPI[TowController]
  MPPI -->|cmd_vel| Safe[限速与制动]
  Safe --> Rig[四轮底盘与抱轮托架]
  Rig -->|关节编码器与里程计| Nav
  Rig -->|RGB 与激光| Detect[测距聚类和图像分类]
  Detect -->|障碍位置| MPPI
  Detect --> Safe
  Rig -->|关节力与偏转角| Safe
  Rig --> Truth[世界位姿和人物真值]
  Truth --> Audit[扫掠与终点验收]
  Audit --> Report[JUnit 与离线回放]
```

## 位姿和时间约定

采用右手坐标系，x 向前，y 向左，z 向上。后轴中点为 base_link。夹持点在后轴后方 d，客机主轮距夹持点 L。初始状态已夹紧并举升，双前轮相对牵引车固定。唯一连接关节 nose 绕竖直轴转动，主起落架自由滚动。夹持点在机身坐标系原点。

- Gazebo 以 5 ms 为物理步长。激光和相机各 5 Hz，允许两者相差 15 ms。关节力为 200 Hz 水平合力的控制周期峰值，超过 120 ms 未更新触发停车。
- 本阶段从仿真位姿生成 odom → base_link 和 /odom 速度，属于理想定位。base_link → aircraft 使用仿真关节位置量化到 0.1°。通过独立的车体与机身位姿差检查符号和量化误差。行人位置真值只服务于场景驱动、碰撞和识别验收，不参与激光或相机分类。
- ROS 2 端使用墙钟，控制器目标频率 10 Hz。每次物理推进 0.2 s 后先发布位姿与观测，再取带新时间戳的速度指令。墙钟和仿真时间分开记录，命令数可大于物理控制帧数。软件渲染或 CPU 争用可能出现控制周期告警。超时或 Nav2 失败使任务失败，不切换到脚本跟踪器。

## 导航与采样

规划器依次评估六条平滑连接线，检查机身、发动机、机翼、尾翼、鼻轮、托架和牵引车。候选余量小于 1.5 m 或预计偏角超过 32° 时剔除。通过检查的全路径交给 Nav2 的 /follow_path。控制器从最近点开始截取最多 15 个路径点，读取运动学和地图参数、TF 及 /airport/obstacles。机场插件直接使用静态矩形与传感器障碍几何。当前未启用 AMCL、BT Navigator 和通用 Nav2 全局规划器。

[采样状态](../simulation/airport/algorithms/towing.hpp)在每个样本开始时独立初始化。牵引车方向为 θ，飞机方向为 ψ，弧长为 Δs，只允许前进。使用主轮无侧滑近似。

```text
Δθ = Δs tan(δ) / 轴距
β  = θ − ψ
Δψ = (Δs sin β − d Δθ cos β) / L
前轮位置 = 后轴位置 − d (cos θ, sin θ)
```

每次求解采样 192 条轨迹，每条 16 步，步长 0.2 s。在路径、航向、速度和控制平滑代价外，加入归一化铰接角四次项、机身偏航增量平方及低净空惩罚。投影分离轴间距低于运动余量加 0.25 m 或偏角达到 32° 时淘汰样本。加权平均后的轨迹再次检验。若无可用解则报告 Nav2 控制错误。应用层还会在当前曲率和制动距离上做独立检查。

## 感知边界

/airport/scan 为 1081 束 GPU 激光，/airport/rgb 为共置的 640×320 相机。扫描点按采样位姿变换到地图，剔除已知静态表面及 15 cm 离散误差带。对剩余簇按尺寸初筛，在相机平面投影并缩放成 6×12 RGB 特征。线性岭回归分类器区分本场地的地勤人员和设备箱，低对比区域不确认。/airport/load 为夹持关节力矩消息。三路均来自 Gazebo Transport。

人员确认用于语义标注和验收。所有符合尺寸的激光候选都会进入预测和横穿让行逻辑，视觉未确认不能放行。横穿区只覆盖单人自南向北，观测丢失保持刹车。地图误差带可能遮蔽紧贴建筑物的目标。未验证雨雾、多人员、未知车型、任意方向横穿或真实机场环境。
