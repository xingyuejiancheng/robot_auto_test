# 机场无杆牵引 · RWY 09

在虚构的关闭跑道上开始。假设牵引车已经夹紧并举升前起落架。双前轮离地 0.18 m，主轮自由滚动。目标是把前轮停到 A12 或 B07 停止线。当前未模拟驶入抱轮、夹紧、举升和释放过程。仿真中所有尺寸、质量与预警阈值均为测试假设，禁止用于真实飞机操作或安全定限。

[分层架构、数据流和 MPPI 公式](airport-architecture.md)

## 准备和运行

在仓库根目录执行，使用 Docker Compose 和 Python 3.10+。离线源码包已经包含 inputs，可跳过第一组命令。GitHub 版本从配套仓库校验并复制客机低模，使用独立工作目录以保留已有检出。

```sh
git clone https://github.com/xingyuejiancheng/aircraft_angle_detection.git ../airport-perception
git -C ../airport-perception switch --detach 2c7f29449ae6a601058954827e7759fef3a9b212a2cc598a90f0ab47ef14657a
python3 -m simulation.airport.assets ../airport-perception
```

[输入清单](../simulation/airport/inputs.json)固定 19 个分材质 OBJ 的 Git 对象 ID。客机外观来自配套项目转换的 [tevy CC0 模型](https://github.com/xingyuejiancheng/aircraft_angle_detection/blob/main/visualization/apron/assets/airliner/README.md)。车体、抱轮机构和铰接均在本仓库生成，无需旧的有杆车网格。

```sh
python3 -m simulation.airport.assets
docker compose -f simulation/compose.yaml build nav
docker compose -f simulation/compose.yaml run --rm nav airport
docker compose -f simulation/compose.yaml run --rm nav airport crossing load
```

镜像基于 Jazzy + Harmonic。启动后关闭外部网络。已有带编译工具、OpenCV、Gazebo 和 Nav2 的旧版开发镜像时，可用 `docker compose -f simulation/offline.yaml run --rm nav airport` 挂载新版源码。启动器检测到镜像控制器与源码不一致会在临时目录重建插件。直接在已安装依赖的 Jazzy 容器中可执行 `bash examples/gazebo.sh airport`。保证同一 ROS_DOMAIN_ID 内只有一个机场任务。

## 六组回归

| 参数 | 预期终态 | 验收 |
|---|---|---|
| arrival | ARRIVED | A12，Nav2 返回成功，停稳 |
| crossing | ARRIVED | B07，识别横穿人员至少三帧，实测停车，恢复后到位 |
| closed | BLOCKED | 规划阶段拒绝出发，不启动控制器 |
| angle | ANGLE | 测试阈值 5° / 10°，先预警后锁停 |
| load | LOAD | 测试阈值 8 / 20 kN，分段加速，关节水平合力先预警后锁停 |
| blind | SENSOR | 第 8 s 起在适配器输出端丢弃相机帧，须触发制动 |

- 后轴目标 (160, ±32) m，前轮目标 (158.36, ±32) m。Nav2 后轴目标容差 0.17 m。停稳验收要求前轮与后轴误差各小于 0.4 m，飞机航向误差小于 1.5°。实测分段扫掠间距下界须为正，此为保守的二维近似。
- 常规预警和报警分别为 15° / 32° 与 36 / 72 kN。预警限速 1.45 m/s，低于预警值的 88% 解除。报警锁停至新任务。力传感器水平合力不代表结构应力、疲劳寿命或适航限值。
- 在 results/airport.随机串 中打开 index.html。WebGL 可切换抱轮近景和整机视角，俯视可查看碰撞包络。识别按钮定位一帧带框的 Gazebo RGB 快照，随附 scan.json 保存同一时刻距离数据。三维展示按位姿重建，轮胎转动与行人动作简化。打开某个场景目录的 airport.sdf 只能查看初始布置。
- 每个批次写入 JUnit、summary.json、原始 run.json 和各进程日志，失败或超时返回非零。常规 GitHub CI 运行几何、保护和 MPPI 测试。完整场景回归在仿真容器运行。

## 重训相机分类器

在配置好 ROS 2 和 Gazebo 的容器内执行。原始样本是一组着橙色反光背心的地勤人员和一组设备箱，在不同距离和方位各生成 96 帧。每四帧留出一帧，余下 144 帧拟合分类器。验证只覆盖同一仿真资产的不同位置，不能外推到真实行人。

```sh
for split in workers bins fit; do
  python3 -m simulation.airport.application.train "$split" results/learning
done
```

训练输出写到 results/learning/worker.json。经复核后再替换 algorithms/worker.json。部署权重随仓库提供，无需运行训练命令。
