# 四轮阿克曼 · Gazebo Harmonic

在仓库根目录执行。使用 ROS 2 Jazzy，运行时只需本地资源。不要连接真实底盘。本例向 /cmd_vel 发送指令，Compose 已关闭外部网络。

## 运行

```sh
docker compose -f simulation/compose.yaml build nav
docker compose -f simulation/compose.yaml run --rm nav ackermann drive
docker compose -f simulation/compose.yaml run --rm nav ackermann bicycle turn
docker compose -f simulation/compose.yaml run --rm nav ackermann stock navigation
```

如果已经下载上一版 robot-nav.tar.zst，可复用它的 Gazebo 和 Nav2 依赖。旧镜像单独运行仍是差速车。以下方案用当前仓库覆盖镜像中的运行器和脚本，宿主机需有新版源码。

```sh
docker load -i robot-nav.tar.zst
mkdir -p results
docker compose -f simulation/offline.yaml run --rm nav ackermann drive
docker compose -f simulation/offline.yaml run --rm nav ackermann bicycle turn
```

| 入口 | 功能 |
|---|---|
| ackermann drive | 仅底盘物理、ROS 桥接和测量，依次直行、左转、右转和停车 |
| ackermann bicycle turn | 自研 MPPI 驱动，前进 2.1 m、左移 0.5 m，目标航向 0.47 rad |
| ackermann stock turn | 官方 MPPI 驱动，目标同上 |
| ackermann bicycle navigation | 直线 1.5 m，改用 stock 也可 |
| stock navigation | 保留原 TurtleBot3 差速模型 |

在四轮车上，官方 MPPI 使用 35 步、640 个样本、0.1 秒步长，并提前启用航向与路径姿态代价。自研控制器沿用 20 步和 384 个样本。两套配置用于功能回归，计算预算不同。

## 结构和坐标系

[模型生成器](../simulation/ackermann/model.py) 导出的 SDF 含 7 个 link 和 6 个转动关节。车体原点在后轴中心的地面投影，x 向前，y 向左，z 向上。前轮由左右独立的转向节带动，绕局部 y 自由滚动，后轮由 Gazebo 的 AckermannSteering 系统驱动。两只后轮共享纵向指令，转速按轮距分配。模型包含质量、惯量、轮胎与车身碰撞体、360° 激光雷达。

| 参数 | 当前值 |
|---|---:|
| 轴距 / 轮距 | 1.00 / 0.64 m |
| 轮胎半径 / 宽度 | 0.15 / 0.085 m |
| 车身、两转向节与四轮总质量 | 47 kg |
| 单轨最大等效转角 | 0.4 rad |
| 单个转向节硬限位 | ±0.48 rad |
| 理论最小转弯半径 | 2.37 m |
| 起始位姿 | (-2, -0.5, 0) |

以上为仿真假设。修改车型需要同步检查碰撞体、惯量、雷达静态变换、转向限位、控制器和代价地图。Harmonic 插件使用 L/sin(limit) 限制半径，单轨模型使用 L/tan(δ)。生成器据此换算参数。该模型未标定实车轮胎特性、转向间隙或电机延迟。

## 单独查看车辆

```sh
python3 simulation/ackermann/model.py results/arena
gz sdf -k results/arena/model.sdf
gz sim -r results/arena/arena.sdf
```

第一条命令仅依赖 Python 标准库。后两条要有本地 Gazebo Harmonic，最后一条需图形桌面。arena.sdf 已嵌入车辆，model.sdf 是供其他场地使用的独立模型。地面、非对称地标和静态栅格来自同一份几何数据。无桌面环境可直接打开 drive 测试生成的 index.html，按时间拖动查看关节与位姿回放。回放是俯视示意图。

## 如何判断真实转向

drive 在不启用激光渲染的物理模式下发送 0.4 m/s，转向角速度分别为 ±0.15 rad/s。按 R=v/ω、δ=atan(L/(R±T/2)) 计算期望转角，后轮角速度为 (v±Tω/2)/r，其中 L 为轴距，T 为轮距，r 为轮胎半径。换向后前 3 s 为过渡段，原始数据仍写入 drive.json。稳态每个样本检查转角和驱动轮速度，检查前后轮转动、直行速度与停车。通过世界位姿的弦长和航向增量估计半径，允许相对偏差 8%。若未达到稳态、仿真无消息或异常退出，命令返回非零。

Nav2 使用激光和 AMCL 定位，Smac Hybrid-A* 按 Dubins 前进模型规划，两个 MPPI 控制器共用矩形 footprint。/odom 来自车轮与转向关节，/truth 来自独立的 Gazebo OdometryPublisher，仅用于验收。验收同时检查 TF 定位误差、世界位姿误差与位移，世界终点误差上限 0.25 m，世界航向误差上限 0.25 rad。当前验收不证明任意路径安全。自研局部控制仍依赖膨胀代价地图中心点采样，尚缺完整车身扫掠碰撞验证。

```sh
python3 simulation/compare.py results/*.ackermann.* > comparison.csv
```

比较脚本需要 Node.js 24。报告中 worldErrorM 和 worldYawErrorRad 分别为世界位置误差与航向误差。归档中的 /truth 时间戳为仿真秒，世界轨迹条目依次为时间、x、y、yaw。与以零为起点的轮式里程计区分。查看单次导航结果可打开相应 UUID 目录下的 index.html。
