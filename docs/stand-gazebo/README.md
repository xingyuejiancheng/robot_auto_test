# Gazebo 连续作业验收

[八场景汇总与完整命令](summary.json)　·　[车机误差与停稳测量](measurements.json)　·　[主场景物理记录](detour/run.json.gz)　·　[相机与激光同步样本](detour/worker.json)　·　[实测软件版本](packages.txt)

每次任务启动一个 Gazebo Harmonic 服务器，DART 以 5 ms 步长连续解算，控制器每 200 ms 更新一次。两个独立模型从初始位置开始，一直保留到撤离或故障停稳。只有横穿人员与封路设施由场景脚本更新位置。牵引车和飞机没有位姿重置、焊接或阶段间状态移植。仿真器在规划时暂停物理时钟，未验收算法的硬实时性。仅供民用仿真研究。

## 复现

在仓库根目录运行。已配置 Ubuntu 24.04、Gazebo Harmonic 的 Python 接口、DART、Ogre2、OpenCV 的主机可直接执行。输出目录使用新路径，批次脚本拒绝覆盖已有用例目录。可在脚本命令末尾列出用例名，例如 `north90 a12`。

```sh
bash simulation/run.sh airport stand --target -95 -35 45 --crossing \
  --closure -58 10 3 3 --out results/demo
python3 -m simulation.airport.stand_check --out results/stand-suite
python3 -m simulation.airport.presentation.stand_report results/stand-suite results/stand-suite.html
```

另提供精简容器配方。此次在独立 Ubuntu 24.04 容器中按相同依赖分步安装、挂载仓库并直接执行以上入口。由于当前网络的证书代理和空间限制，没有另建完整 ROS 镜像，也没有从零复测 Dockerfile 构建。容器内使用 CPU 软件渲染。

```sh
docker build -f simulation/airport/Harmonic.Dockerfile -t airport-harmonic .
mkdir -p results
docker run --rm --network none -v "$PWD/results:/project/results" airport-harmonic \
  --target -95 -35 45 --crossing --closure -58 10 3 3 --out results/one
docker run --rm --network none -v "$PWD/results:/project/results" --entrypoint python3 \
  airport-harmonic -m simulation.airport.stand_check --out results/suite
```

在本地只读复核归档可用以下命令，无需 Gazebo。打开回放可拖动时间、跳转阶段、比较旧路和改道结果。俯视图按记录重绘，下面是相机快照，相机数据实际参与接近和人员识别。可点击曲线查看对应的载荷、铰接角、夹爪与轮胎接触状态。直接传入单个用例目录也能生成回放。

```sh
python3 -m simulation.airport.presentation.stand_report docs/stand-gazebo /tmp/stand.html
python3 -m unittest discover -s tests -p 'test_airport_stand_archive.py' -v
```

## 输入和边界

- `--target X Y YAW` 指定牵引车**后轴中心**的世界坐标（米）和从 +X 逆时针旋转的角度（度）。JSON 保存弧度。目标在规划前写入 request.json，要求车、机朝向相同，飞机前轮目标沿目标航向后移 1.64 米。独立验收后轴、前轮各小于 0.4 米，车机各小于 1.5°。验收后才允许落轮，松爪后再次核对。撤离后的牵引车不再用机位位姿评分。
- `--gap` 为初始接近距离（2–12 米）。初始飞机前轮中心为 (-1.64, 0)，牵引车沿同一中心线朝 +X。对准利用已知宽度 0.46 米的绿色标记测距。仅验证共线接近，横向偏差过大或标记丢失停车。没有机型识别或无标记机轮定位。
- `--obstacle X Y L W` 可反复提供轴对齐障碍物，位置为中心。地图地面为 800 米见方，目标在 270 米半径内，RTK 接收器超出 300 米锁停。规划器从实测 RTK 和铰接角构造起点，搜索前向连接曲线及带换向的铰接弯道，检查机翼、机尾等扫掠。有限搜索可能漏解，无法承诺所有数学可行的机位都能到达。
- `--crossing` 在已测绘的横道模拟单人自南向北穿越。尾部相机和激光共同判断，投影裁片由仓库的合成工人分类器评分，HOG 结果另外记录。分类为正会提前扩大停车区，激光近区独立防护。按照跟踪编号等候，丢帧不能解除等待。相机与激光位姿来自仿真，投影沿用原分类器的简化平面标定。未验证任意人群、全向感知或真实机场光照。
- `--closure X Y L W` 是**阻断原路线的测试事件**。车组离开抱轮原点 6 米后，下发一次模拟道路封闭通知并把实体障碍移到地图上，保留至结束。从停稳后的新定位重新搜索。此专项验收要求初始路径与封区相交，新路径间距下界至少 1.5 米。封路坐标来自仿真场务消息，未通过图像推断。若只是普通固定障碍，使用 `--obstacle`。
- `--fault marker|blind|rtk` 分别移除机轮标记、丢弃尾部 RGB 回调、把定位质量降为非固定解。故障单例应返回非零。批次脚本还核对预期故障码、停稳和无后续运动指令。运行目录里的 run.json 为原始记录，仓库归档用 gzip 无损压缩。离线测试改变规划终点、航向和实测终点，确认验收会拒绝。
- 物理模型用刚体、简化机翼/机身和球形等效前轮。后轮与前轮转向关节由伺服驱动，飞机主轮自由滚动，双托块侧向合拢并靠接触举升。MPPI 用仿真双天线 RTK 和关节角反馈控制，机位验收和接触联锁使用仿真测量。保护阈值为测试假设。未验证真实轮胎、液压系统、制动距离或实车。该入口不调用 Nav2 或 MuJoCo，旧有 17 个 Gazebo 场景未计入本次结果。

## 记录与结果

主用例的计划在 26.5 秒产生。28.3 秒横穿人员触发停车，尾部相机累计 148 帧分类阳性。29.1 秒车组停稳，跟踪等待期间共停稳 110 帧。确认清空后恢复原计划，52.5 秒实测车速绝对值重新超过 0.2 m/s。57.9 秒触发封路，59.9 秒从停稳点重新规划并换向绕行（原计划 533 步，替代计划 665 步），168.3 秒完成入位，203.3 秒完成撤离。原轨迹相对封区的扫掠间距下界为 -3.13 米，新轨迹为 3.74 米，执行过程最小值为 3.68 米，限制部件是机翼。负值表示保守包络发生重叠。停车时飞机前轮中心误差为 2.03 cm，牵引车后轴误差为 1.36 cm，撤离后托架与前轮相距 7.97 m。角度和载荷保护始终保留，接触、停车和释放按相邻采样复核。

| 用例 | 结果 | 说明 |
| --- | --- | --- |
| [detour](detour/metrics.json) | COMPLETE | (-95, -35, 45°)，人员停车后继续，封路后改道。后轴误差 1.36 cm，飞机航向误差 0.145° |
| [mirror](mirror/metrics.json) | COMPLETE | (-78, 20, -30°)，初始距离 4 m。后轴误差 2.96 cm，飞机航向误差 0.010° |
| [north90](north90/metrics.json) | COMPLETE | (80, 100, 90°)，后轴误差 24.35 cm，飞机前轮误差 24.82 cm，飞机航向误差 0.045°，峰值 37.77 kN |
| [a12](a12/metrics.json) | COMPLETE | (160, 32, 0°)，八个固定障碍，后轴误差 23.41 cm，前轮误差 23.85 cm，飞机航向误差 0.015°，最小扫掠间距下界 1.78 m |
| [blocked](blocked/metrics.json) | BLOCKED | 途中封闭目标，重规划无解，保持抱轮停稳 |
| [camera](camera/metrics.json) | SENSOR | 尾部图像失效后锁停 |
| [position](position/metrics.json) | RTK | 取消固定解后锁停 |
| [no_tag](no_tag/metrics.json) | VISION | 标记缺失，保持静止 |

90° 和 A12 机位采用较缓的常规制动。两个机位的停车位置误差较大，仍在原 0.4 米限值内。最终版 A12 在 277.7 秒完成撤离，峰值水平载荷为 37.77 kN。未做统计重复性或极端条件验收。

测试基线为 `797c795e629f685ccff4f10ac93a3e808b760d104d90fb8315e0faf184cc7b25`。集成版本为 `e19bd27ec2f65f992fc9e3c159124e3748cb3fe74c784837403e33dec3e3dd00`。最终八个用例的仿真和控制代码均为 `85e5a35d8aac5199b478378aadc0d4e701fdb4bb976dd9d76e0d679e9e209684`。其后 `0c70f215343d7f28bb4e0661059322cde1e72c2c46f5f096b252323945df7ac3` 仅新增离线回放文件。源码表列出各用例进程启动时的版本。汇总按用例合并两次启动的输出，保留每次实际执行的命令和输出目录。首轮运行 detour 后调整了低速常规制动，故用更新后重跑的 detour 记录。其余用例均在调整后启动独立的 Gazebo 子进程。[源码版本对照](source.txt)按运行目录列出。时间均为仿真时间。无人员、无障碍场景的 actualGap 只反映远处待命的场景模型，不用来评价实际净空。

### A12 与直角转弯调试记录

```sh
bash simulation/run.sh airport stand --target 80 100 90 --out results/stand-north
bash simulation/run.sh airport stand --target 160 32 0 \
  --obstacle 186 0 18 142 --obstacle 26 69 41 14 --obstacle 66 0 9 8 \
  --obstacle 68 9 6 4 --obstacle 109 56 10 4 --obstacle 142 8 12 3 \
  --obstacle 159 51 6 3 --obstacle 98 -12 14 4 --out results/stand-A12
```

沿用原有 A12 地图的八个平面障碍物，场景中统一为 3 米高箱体。初版在急弯预警后突然减速，载荷超过 72 kN，[原始失败记录](a12-load/run.json.gz)保留。版本 `76ffa0163867b5bb62b9cfb39a9d7cb272155c2968dbf20d1bc6554faccb3c9f` 预看约 5 米内的计划铰接角，接近预警角时提前减速至 0.8 m/s，未提高原有载荷和铰接角阈值。

[同一请求的复测记录](a12b/run.json.gz)显示，峰值水平载荷从 106.62 kN 降至 49.98 kN，最大铰接角为 22.67°，机翼与登机梯包络的最小间距下界为 1.71 m。车辆在 210.9 秒完成撤离，入位时后轴误差 2.84 cm，飞机航向误差 0.020°。该组数据属于调试版本，单独保留，未计入表中最终结果。

直角转弯测试的[初版记录](north-load/run.json.gz)显示，第二次进弯减速时达到 89.31 kN。改为在停车时根据下一段轨迹选用速度上限，同一行驶方向内，只要计划铰接角达到 15° 就全段限速 0.8 m/s。这样通过了两个弯，但[入位停车](north-stop/run.json.gz)时的载荷仍达到 75.78 kN，故保持抱轮且停止，未通过验收。最终版本在这些路段提前制动，常规减速度设为 0.4 m/s²，人员等待、封路和故障制动始终保留 0.8 m/s²。未放宽载荷或姿态验收标准。

## 独立复核

[归档测试](archive-tests.txt)在带 OpenCV 的仿真容器内运行。测试重新读取原始 PNG 和激光扫描数据，计算标记距离、人员位置与分类分数。保持激光点不变并将测试输入替换为黑帧后，分类不再报告人员。另以两帧中点插值传感器位姿，重放同一组投影和跟踪数据。保留视觉评分时，每帧等待标志及跟踪编号都与物理记录一致，首次因人员停车的指令出现在 28.3 秒。去除视觉评分后，单靠激光的同一判断在 31.5 秒触发。3.2 秒差异只适用于这次离线判断复核，未重跑无视觉的物理轨迹。测试还根据 NMEA 重新定位，检查封路时的新旧轨迹、接触状态和停车指令，并复算四次完整作业的 MPPI 输出。向规划终点或实测位置注入偏差、单独改变计划航向，验收均拒绝。

[主机回归](tests.txt)在带 MuJoCo 的环境运行，51 项通过，包含 [10 项 RTK 回归](rtk-tests.txt)。另有 9 项归档测试在带 OpenCV 的容器中单独执行，均通过。将基线和当前代码分别加载，使用同一份配套模型，分别为 A12、B07、p01、p05 生成原入口的 SDF，得到[相同的文件校验值](legacy-sdf.sha256)。这一检查只确认共享车轮代码没有改变这四个场景的 SDF。[规划回归](kinematic.txt)为独立的 14 个运动学用例，未计入 Gazebo 验收数。

```sh
PYTHONPATH=tests:. python3 -m unittest -v test_ackermann test_airport test_airport_cycle test_airport_pushback test_airport_report test_airport_routes test_airport_stand test_messages test_rtk test_simulation
bash simulation/run.sh airport route simulation/airport/routes.json --out results/routes
bash simulation/run.sh airport route simulation/airport/signed_routes.json --out results/signed
```
