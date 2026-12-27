# Nav2 MPPI 容器回归

本文介绍原有差速底盘基准。独立四轮模型请看[阿克曼底盘](ackermann.md)。

项目使用 ROS 2 Jazzy、Gazebo Harmonic、Nav2 的 tb3_sandbox 和 TurtleBot3 Waffle。容器包含 Node.js 24、运行器、Python 动作客户端、ROS 与 Gazebo 桥接、地图、模型和已编译的插件。使用软件渲染，无需桌面或宿主机 ROS。只在隔离仿真中使用。

## 从仓库根目录运行

准备 Linux Docker 和 Compose v2。实验环境为 2 个 CPU 核心、8 GiB 内存。建议为构建预留 20 GB 磁盘，VFS 存储驱动会重复复制层。构建需联网拉取软件包，运行时 Compose 禁用外部网络，只有 results 目录映射到宿主机。

```sh
export SOURCE_REVISION=$(git rev-parse HEAD)
docker compose -f simulation/compose.yaml build nav
docker compose -f simulation/compose.yaml run --rm nav stock navigation
docker compose -f simulation/compose.yaml run --rm nav bicycle navigation
docker compose -f simulation/compose.yaml run --rm nav stock bend
docker compose -f simulation/compose.yaml run --rm nav bicycle bend
```

使用离线镜像时，以 `docker load -i robot-nav.tar.zst` 替换构建步骤。离线包面向 Linux amd64，包含本次容器文件系统与项目运行文件，未上传镜像仓库。也可不用 Compose，直接运行以下命令。

```sh
mkdir -p results
docker run --rm --init --network none --shm-size 512m \
  -v "$PWD/results:/project/results" robot-regression-nav:jazzy bicycle navigation
```

两个场景均从地图坐标 (-2.0, -0.5, 0) 出发。navigation 目标为 (-0.5, -0.5, 0)，bend 目标为 (-0.5, -0.38, 0.16)，单位为米和弧度。后者只指定带偏转的终点，路径由 Nav2 规划。每条命令启动独立环境，等待世界文件、定位、里程计、节点和控制器就绪，发一个目标并清理进程。首次启动可能需要一两分钟。

## 验收和故障定位

每个目录包含解析后的 params.yaml、target.json、mission.json、gazebo.log、shutdown.log 和带 UUID 的报告目录。检查命令退出码，若生命周期服务超时，会向独立进程组发送 SIGINT，保留 shutdown.log 并在 CSV 标注回退。逐个核对启动和正常退出的 PID，缺失退出记录或进程崩溃均判失败。可在宿主机安装 Node.js 24 和 Python 3 后对指定目录重新校验并导出 CSV。

```sh
python3 simulation/compare.py results/stock.* results/bicycle.* > comparison.csv
```

只传入本轮的目录即可避免混用历史版本。输出区分执行失败、报告不一致、证据缺失和退出异常。全通过返回 0。单条用例的 index.html 展示请求、响应、断言和原始轨迹，junit.xml 可以直接导入 CI。

- 运行器读取 controller_server 的 FollowPath.plugin，检查动作 SUCCEEDED、仿真时钟推进、里程计移动、位置误差及耗时。bend 另验航向误差。校验器从轨迹点重算路径长度，从最后的 TF 位姿重算误差。
- 位置误差依据 map 到 base_link 的定位估计。轨迹是 odom 坐标系下的时间、x 和 y，最短采样间隔 50 ms。两者坐标原点不同。仿真时间和墙钟耗时分别记录。结果不证明无碰撞。
- 启动超时先查 gazebo.log 中的世界加载、传感器、TF 和 lifecycle。导航超时检查进度检测器、碰撞监视器及规划器。等待结果超时会尝试取消目标。脚本保留首个失败，不自动重跑。
- 默认机器人的物理模型为差速底盘。阿克曼约束施加在控制指令层，未模拟实际转向连杆、轮胎侧偏或舵机延迟。仅凭两个短程场景不能比较整体优劣。

## 控制器设计

[原 ROS 1 仓库](https://github.com/xingyuejiancheng/mppi_control_sim/tree/653fa15749d8f43f22b3f7b3018fc8731f68b9ec/catkin_ws/src/ackermann_navigation) 使用 catkin、独立话题和模拟里程计。这里保留单轨模型与采样优化思路，在 ROS 2 中重新实现 nav2_core::Controller 插件，原仓库不受影响。

| 原实现中的问题 | 新插件如何处理 |
|---|---|
| 轨迹评分后重新生成噪声，导致样本与权重不对应 | 保存实际约束后的候选控制序列，减去最小代价后归一化并加权 |
| 正态分布已设置标准差，采样后又乘以标准差 | 标准正态噪声只缩放一次，配置键与读取代码一致 |
| 控制代价针对标称序列，采样间没有差异 | 对每条候选序列计算速度和转向变化代价 |
| 每周期从当前速度重建标称序列 | 将上周期优化序列左移一步，保留热启动并用横向偏差和目标朝向引导转角采样 |
| 正最小速度影响停车 | 允许零速度，近目标降低期望速度，限制加速度和转角变化 |
| 未独立复查加权后的路线 | 从局部膨胀代价地图取快照，拒绝未知、越界和高风险栅格，复查加权轨迹 |

stock 使用 nav2_mppi_controller::MPPIController 的 Ackermann 模型，bicycle 使用 regression::Controller。统一 10 Hz、384 条样本、20 步、0.1 秒步长和 0.45 m/s 前进速度上限。轴距 1 米、最大转角 0.4 弧度，对应约 2.37 米最小转弯半径。官方插件允许低速后退以修正越界，自研插件仅前进，二者代价函数也不同。需要公平基准时应进一步对齐运动约束、重复试验并报告失败率。自研插件针对短程局部跟踪，长路径应先裁剪并建立近邻索引。障碍代价使用膨胀栅格的中心点检查，不能替代完整车身扫掠检查。

独立算法测试可执行 `g++ -std=c++17 -O2 simulation/controller/test.cpp -o /tmp/test_mppi && /tmp/test_mppi`。它检查固定随机种子、控制变化边界、到达、左右转的横向位移与航向、全阻塞和非法配置。源码镜像固定 ROS 基础镜像摘要，APT 软件包随时间更新，离线包适合复现本轮依赖。
