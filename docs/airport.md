# 机场牵引回归 · RWY 09

封闭的虚构机场，用于工程回归。假设跑道已关闭、牵引作业获准，牵引杆与飞机前轮已连接。任务结束于机位前轮停止线。场景不含空管、脱挂、推离、倒车入位、运行中的航班或真人。禁止据此操作实车或确定航空器安全限值。

## 准备配套项目

在本仓库根目录执行。需要 Python 3.10+ 和 Docker Compose。配套仓库使用独立的工作目录，保留已有检出和修改。已下载含 inputs 的离线源码包可跳过克隆，直接执行不带路径的校验命令。

```sh
git clone https://github.com/xingyuejiancheng/aircraft_angle_detection.git ../airport-perception
git -C ../airport-perception switch --detach 2c7f29449ae6a601058954827e7759fef3a9b212a2cc598a90f0ab47ef14657a
python3 -m simulation.airport.assets ../airport-perception
python3 -m simulation.airport.assets
```

[输入清单](../simulation/airport/inputs.json)锁定 31 个文件的 Git 对象 ID。准备脚本仅复制通过校验的文件到本地 simulation/airport/inputs。此目录不提交，构建时随 simulation 进入容器。保留配套工程各自的版权和许可，未将其源码重新许可为本仓库的 MIT。牵引车和双发窄体机使用该项目转换的 tevy CC0 低模，见[牵引车说明](https://github.com/xingyuejiancheng/aircraft_angle_detection/blob/main/visualization/apron/assets/README.md)和[飞机说明](https://github.com/xingyuejiancheng/aircraft_angle_detection/blob/main/visualization/apron/assets/airliner/README.md)。

## 执行与复盘

```sh
docker compose -f simulation/compose.yaml build nav
docker compose -f simulation/compose.yaml run --rm nav airport
docker compose -f simulation/compose.yaml run --rm nav airport crossing load
```

使用上一版离线镜像时执行 `docker load -i robot-nav.tar.zst`，再从配好 inputs 的新版仓库执行 `docker compose -f simulation/offline.yaml run --rm nav airport`。离线配置将当前仓库只读挂载进容器。两种模式均禁用外部网络。在已安装依赖的 Jazzy 环境内也可执行 `bash examples/gazebo.sh airport`。运行时使用 Gazebo Harmonic 的 gz.sim8、gz.transport13、gz.msgs10、gz.math7 以及 g++。每个用例使用独立的进程和 GZ_PARTITION。

结果位于 results/airport.随机串。浏览器直接打开 index.html，选择场景、拖动时间或切换包络。summary.json 与 junit.xml 供自动化汇总。每个场景保存日志、SDF、OBJ 和 run.json，任一失败或超时返回非零。保留同目录网格后可用 `gz sim airport.sdf` 查看初始布置。闭环控制由 Python 驱动，单独打开 SDF 不会执行任务。常规 CI 的 Python 测试覆盖几何、规划与保护逻辑，完整物理回归需执行上方命令。

| 参数 | 预期结果 | 验收重点 |
|---|---|---|
| arrival | ARRIVED | 绕开货物和登机梯，停靠 A12 |
| crossing | ARRIVED | B07 路线上检测横穿者，实测停车并恢复 |
| closed | BLOCKED | 所有连接线被阻挡，规划阶段拒绝启动 |
| angle | ANGLE | 测试限值降为 5° / 10°，先预警再锁停 |
| load | LOAD | 测试限值降为 8 / 20 kN，分段加速验证真实仿真关节力触发 |
| blind | SENSOR | 第 8 秒起移除前轮点云，须在该帧触发保护并停车 |

## 结构与判定

- [场地和车组](../simulation/airport/world.py)采用米、秒和弧度。牵引车后轴从原点朝 +X 出发，目标为 (160, ±32)。前轮停止点为 (153.56, ±32)。车身 13 t，飞机机体 50 t，牵引杆 5 m，飞机前主轮距 13.6 m。两个偏航铰链、四轮阿克曼驱动及自由滚动的飞机双前轮与主轮由 Gazebo DART 解算。网格是外观层，碰撞体和惯量经简化。
- [选路](../simulation/airport/plan.py)在六条五次曲线中逐条预测牵引杆与机身滞后，保留具备 1.5 m 规划余量的路线。[MPPI](../simulation/airport/tracker.cpp)复用本仓库 C++ 控制核心，在 5 Hz 更新转向。纵向速度独立受限，最高 2.2 m/s。定位直接读仿真位姿，未使用 Nav2 定位或 ROS 2 导航动作。当前只适用于给定方向和机位。
- 牵引车、杆、前轮、机身、发动机、机翼及尾翼采用定向矩形。分离轴检查涵盖选路、当前曲率制动预测及实测分段扫掠。扫掠对位姿和人员位置线性插值，并扣除采样间运动余量。报告给出平面保守间距下界，不代表三维精确接触距离。前轮与后轴到各自目标误差均需小于 0.4 m，机身航向误差小于 1.5°，停稳且全程无包络侵入。
- [横穿保护](../simulation/airport/safety.py)根据场景几何合成 180° 单线扫描，扣除静态地图并聚类识别人形尺寸候选。横穿者以 1.4 m/s 从南向北通过。探测后保持制动，丢失目标不会解除，观察到其越过机翼余量后才恢复。只覆盖单个指定横穿区，未验证多人、恶劣天气、遮挡下首次识别或相机语义分类。
- 前轮点云由配套项目 LidarScene 以 2.5 Hz 合成，双圆柱拟合给出相对车体的轮角，再用仿真相对航向变换到机身系。每 0.2 s 与独立关节读数比对，包含保持帧的最大误差须小于 2°。仿真扫描简化了牵引杆及机身遮挡。关节力来自 Gazebo 的 200 Hz 力矩传感器，以每控制周期接收到的水平合力峰值计算，力数据超时 120 ms 锁停。该值不能代表前起落架结构应力或疲劳寿命。
- 常规仿真预警 / 报警为 15° / 32° 和 36 / 72 kN。预警限速至 1.45 m/s，回落至预警阈值的 88% 以下才解除。报警锁停至新任务。上述数值均为回归假设，需结合具体机型维修手册、牵引装置额定值、传感器标定和独立安全系统才能讨论现场适用性。
