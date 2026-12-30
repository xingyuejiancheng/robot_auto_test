<a id="top"></a>

# 机器人仿真与回归测试 · 项目架构与文件说明

[xingyuejiancheng/robot_auto_test](https://github.com/xingyuejiancheng/robot_auto_test/tree/feature/stand-replan) · 分支 `feature/stand-replan` · [提交 `34842986712d`](https://github.com/xingyuejiancheng/robot_auto_test/commit/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95) · 2026-12-30

[01 从任务找到入口](#overview) · [02 沿着一次 A12 作业读懂重规划](#stand) · [03 机场各模式和底盘如何共用代码](#modes) · [04 消息回归与车型矩阵](#messages) · [05 怎么运行和复核结果](#run) · [06 改功能时先看哪些文件](#changes) · [07 逐文件索引](#files)

<a id="overview"></a>

## 01 从任务找到入口

**这个项目用仿真和回归测试回答两个问题。设备收到命令后是否按预期回应？车和飞机实际走过的路径、停下的位置及触发保护的时机是否符合要求？** 前者主要看消息和断言，后者还要读物理状态、传感器记录和独立验收结果。

如果你要读这个分支的**机位重规划**，先打开 [run.sh 的 stand 分支](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/run.sh#L41-L45)，再看 [stand.py 的控制循环](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand.py#L31) 和 [routing.py 的路径搜索](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/routing.py#L168)。想看机器人消息回归，直接从 [run.mjs](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/run.mjs) 进入。查单个文件时跳到[文件索引](#files)。

### 一张图看清三条调用链

```text
机场任务    simulation/run.sh airport
           ├─ stand ──────────→ stand.py → Pilot → StandRig → stand_verify.py
           ├─ route ──────────→ route.py → search / move / sweep
           ├─ cycle ──────────→ cycle.py → MuJoCo → 直道回放
           └─ 其他机场参数 ───→ batch.py → mission.py → verify.py

底盘仿真    simulation/run.sh
           ├─ ackermann drive → drive.sh → measure.py → drive.json
           └─ 导航模式 ───────→ profile.py → ROS 2 / Gazebo / Nav2
                                             ↓ 调用 run.mjs external
消息回归    run.mjs ──────────→ targets.mjs ──→ engine.mjs → 单次报告
           fleet.mjs ────────→ 车型包与分组 ──→ engine.mjs → 分组合并
                                                ├─ demo → fixture.mjs
                                                └─ 其他 → transport.py
```

**共用关系决定了改动范围。** 底盘导航把 Nav2 当作已有目标，复用消息引擎的超时和证据校验。机场应用由 Python 直接调度。分阶段的前进牵引和通用单车导航可共用 C++ 求解器，连续作业和双向推出则共用 Python 转向控制器。

### 按目标选入口

下表中的仿真参数均接在 `bash simulation/run.sh` 之后。无参数时走 TB3 的 `stock navigation`。

| 想验证的行为 | 入口或参数 | 先读的实现 | 主要结果 |
|---|---|---|---|
| 连续抱轮、让行、改道、释放 | `airport stand`，可选 `--apron` | [stand.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand.py) | request、run、metrics 和相机样本 |
| 新目标能否规划、封路能否绕开 | `airport route 请求文件` | [route.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/route.py) | 每个用例一个 JSON |
| 直道夹爪接触和释放联锁 | `airport cycle` | [cycle.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/cycle.py) | 模型、轨迹、HTML |
| 分阶段牵引或推出 | `airport`、`airport pushback`、`airport all` | [batch.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/batch.py#L77-L89) | 批次 JSON、JUnit、回放 |
| 四轮转角、轮速和实际转弯半径 | `ackermann drive` | [measure.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/ackermann/measure.py) | drive.json、俯视回放 |
| 官方与自研 MPPI 的导航表现 | `[ackermann] stock` 或 `[ackermann] bicycle` | [profile.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/profile.py) | 参数、日志、会话、对比 CSV |
| 命令和回执是否匹配 | `node run.mjs demo` 等 | [engine.mjs](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/engine.mjs) | 每槽位详情、汇总、HTML、JUnit |
| 不同车型版本能否通过同组测试 | `node fleet.mjs plan` 等 | [fleet.mjs](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/fleet.mjs) | 分组 JSON、合并报告 |

### 哪些目录算一个包

仓库只有一个带 `package.xml` 的 ROS 2 包 [regression_mppi](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/package.xml)。它用 CMake 构建，向 Nav2 注册三个插件。其余目录按功能组织。Python 从仓库根目录用 `python3 -m simulation.airport.…` 导入模块，Node 用 `.mjs` 相对导入。当前树里没有 `package.json`、`pyproject.toml` 或 `__init__.py`，无需逐目录执行 npm 安装或 Python 打包。

| 目录 | 包含文件数 | 负责的部分 |
|---|---:|---|
| [根目录](#dir-root) | 15 | 入口、项目说明、消息测试容器和默认场景 |
| [.github/](#dir-github-workflows) | 1 | GitHub Actions 工作流 |
| [assets/](#dir-assets) | 5 | 车型目录与版本路线包 |
| [examples/](#dir-examples) | 10 | 协议接入示例、旧命令入口和 demo 样例 |
| [scenarios/](#dir-scenarios) | 4 | 消息生命周期与三套导航任务 |
| [src/](#dir-src) 和 [simulators/](#dir-simulators) | 5 + 1 | 通用运行器、Nav2 客户端、消息级设备模型 |
| [simulation/](#dir-simulation) | 77 | 运行环境、控制器、四轮底盘和机场仿真。其中 [airport/](#dir-simulation-airport) 占 54 个文件 |
| [tests/](#dir-tests) | 15 | Node 与 Python 回归测试 |
| [docs/](#dir-docs) | 195 | 7 篇根层指南和 5 组专题材料，含历史轨迹、截图、模型和测试日志 |

计数包含子目录，根目录一行只计根层文件。全树共 **37 个子目录、328 个文件**。下文中的路径相对仓库根目录，进入机场章节后省略公共前缀 `simulation/airport/`。

<a id="stand"></a>

## 02 沿着一次 A12 作业读懂重规划

**先分清 A12 指的是起点还是终点。** [带航站楼的演示](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/README.md) 从 A12 廊桥机位推出，交接点称为 B15，牵引车后轴目标是 (−95, −35, 45°)。[简化 a12 用例](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12/request.json) 则把 A12 当作目的地，目标为 (160, 32, 0°)。分析误差和障碍前先看各自的 `request.json`。

### 入口和四层职责

| 位置 | 负责的问题 | 在本例中的协作 |
|---|---|---|
| [application/](#dir-simulation-airport-application) | 任务现在处于哪个阶段，什么时候能动 | `stand.main` 解析目标和事件，`simulate` 组织控制循环，`stand_verify.verify` 复核原始目标 |
| [algorithms/](#dir-simulation-airport-algorithms) | 怎样定位、找路、跟踪、制动 | `Receiver` 解算后轴位姿，`TailWatch` 判断等待，`Pilot` 找路和跟踪，`Guard` 锁存故障 |
| [adapters/](#dir-simulation-airport-adapters) | 怎样把命令作用到仿真世界，又怎样读回测量 | `stand_world.world` 写 SDF 场景，`StandRig` 推进物理，`SimulatedRTK` 生成定位报文 |
| [presentation/](#dir-simulation-airport-presentation) | 如何解释已记录的作业 | `stand_report` 复核并生成通用回放，`field_scene` 处理特定 A12 记录，网页和视频分别消费它 |

[main](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand.py#L302-L356) 先把命令行目标写入请求文件，再建世界和车组。`--target X Y YAW` 的坐标单位是米，角度从 +X 逆时针计算，命令行用**度**，JSON 和 `Stand.yaw` 用**弧度**。`--obstacle` 定义初始矩形障碍，`--closure` 预告一次途中封路，四个数都是中心 x、中心 y、长、宽。`--apron` 另加载 23 个固定占用区和观察相机。

### 控制循环每 0.2 秒做什么

1. **读回测量。** [StandRig](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/stand_rig.py#L198-L218) 以 5 ms 物理步推进，通常 40 步更新一次控制。应用读取车速、编码器、角度、水平载荷、前轮接触和图像时间。规划期间物理时间暂停。
2. **构造状态。** [SimulatedRTK](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/rtk.py) 从仿真真值合成两条 NMEA 报文。`GGA` 给出位置和定位质量，`HDT` 给出真北航向。[Receiver.fix](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/rtk.py#L90) 做质量、时间、跳变和天线偏移检查。`train_state` 再用关节偏角还原车组姿态。
3. **判断是否允许动作。** 对接时用 [docking](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/stand_control.py#L13) 从绿色定位板估计距离。推出时用机尾激光、RGB 和 [TailWatch](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/stand_control.py#L36) 跟踪人员。保护模块检查传感器有效性、载荷、折叠风险与扫掠。
4. **按阶段发命令。** 首次规划或地图变化时，必须等车组停稳、无人等待且无锁停，才创建 [Pilot](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/stand_control.py#L96)。它按前后方向分段，在每段上选速度并调用 Python MPPI 求转角。MPPI 会采样多组未来控制，按预测误差和约束加权选择当前动作。
5. **保存证据。** `frames` 记录这一帧的观测、状态、指令与保护原因，`plans` 记录每次搜索使用的起点、目标、障碍和候选步序列。执行结束先写原始记录，再验收并生成指标。

控制定位使用解算结果。仿真真值还用于生成接收机数据、人员投影所需的传感器位姿、场景事件、接触检查及实际到位评分。区分这两类数据，才能判断一个偏差来自定位、跟踪还是物理执行。

### 七个阶段和一个成功终态

| 阶段 | 正在做什么 | 进入下一步前检查什么 |
|---|---|---|
| `APPROACH` | 倒车接近定位板 | 标记可靠，对接间隙绝对值小于 3 mm，停稳且双轮着地 |
| `CLAMP` | 双侧夹爪合拢 | 两侧行程达标，飞机前轮仍着地，车组停稳 |
| `LIFT` | 托板承载并举升 | 双侧支撑可靠，高度接近 0.18 m，车轮和托架位置相符 |
| `PUSH` | 规划、跟踪、让行、改道 | 没有失锁或保护故障，路径完成且实测车机位姿满足原始目标 |
| `LOWER` | 放下前轮、恢复制动 | 两轮着地，托块不再承载，托板回到底部 |
| `OPEN` | 松开双侧夹爪 | 夹爪退回且停稳，再次检查入位精度 |
| `RETREAT` | 牵引车独立撤离约 8 m | 飞机不漂移，前轮持续着地，撤离通道和距离满足要求 |

正常转段需要连续 3 个周期满足条件。`COMPLETE` 是最终结果，最后一帧的阶段仍可为 `RETREAT`。发生锁停时，系统持续发零速并等到停稳，`result` 记录首次故障。详见[状态机实现](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand.py#L132-L299)。

### 人员等待和封路分别改变什么

| 事件 | 代码行为 | 在轨迹里怎么确认 |
|---|---|---|
| 人员横穿 `--crossing` | 按跟踪 ID 保留等待，丢失观测不会直接放行。确认清空后继续原计划 | `hold=true` 时命令为零。等待结束后，`plan` 编号不变且速度重新上升 |
| 途中封路 `--closure` | PUSH 阶段距原点超过 6 m 时把障碍加入地图并部署实体，置 `replan=true`。制动后用新定位重建 Pilot | `plans[1].start` 的前三项应等于停车帧的 `estimate`。封闭区只在第二张规划地图中出现，目标保持不变 |
| 搜索没有可行路线 | 保持夹持并锁停为 `BLOCKED` | 可能已有第二条规划记录，但其 `steps` 为空，不能据计划条数断言绕行成功 |
| 相机、定位或标记失效 | `blind`、`rtk`、`marker` 分别触发 `SENSOR`、`RTK`、`VISION` | 检查第一帧非空的 `trip`、之后的 `command` 和末帧 `stopped` |

[封路注入](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand.py#L122-L131) 来自预设事件。[重新规划](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand.py#L184-L217) 调用 [search](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/routing.py#L168)，先试前向平滑曲线，再试正反向弯道与换向组合。长距离倒车遇障时还可尝试偏置中间点。每个候选都要经 [move 和 sweep](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/planning.py) 检查转向、车机偏角、机翼机尾等部件间距。搜索空间有限，`BLOCKED` 只说明当前算法未找到合格路线。

### 用归档检验自己的理解

以下数字来自[机坪请求](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/request.json)、[服务器日志](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/server.log)、[压缩轨迹](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/run.json.gz)和[验收结果](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/metrics.json)。这次历史仿真使用的代码版本为 `848692d7c1b7`。当前分支保留了这份记录。

| 仿真时刻 | 观察到的行为 | 对应证据 |
|---|---|---|
| 0.5–25.7 s | 接近、合拢、举升 | `approach.png`、`aligned.png` 以及接触和升降数据 |
| 26.5 s | 首次规划，单段倒车 | `PLAN 26.5 [-1] 533` |
| 28.3–51.5 s | 等待地勤，随后按原计划恢复 | 148 帧视觉命中，等待期间 110 帧停稳 |
| 57.9–59.9 s | 封路后停车，先前进再倒车绕行 | `PLAN 59.9 [1, -1] 665` |
| 168.3 s | 车机入位并停稳 | 后轴误差约 1.24 cm，飞机航向误差约 0.147° |
| 203.3 s | 放轮、松爪、撤离完成 | 托架与前轮相距约 7.97 m，全程共 1,015 帧 |

**读懂三个间距。** [专项验收](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand_verify.py#L99) 对同一个封闭区复算原路径 `oldGap` 约 −3.13 m 和替换路径 `newGap` 约 3.74 m，要求前者不大于 0、后者至少 1.5 m。负数表示保守包络重叠。实际全程的 `actualGap` 约 3.47 m，限制位置是机身与 A12 廊桥。这是不同对象的测量，不能把三个数当作同一个指标。

到位按 [Stand.matches](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/routing.py#L22) 评分。牵引车后轴和飞机前轮位置误差分别小于 0.4 m，车、机两者的航向误差各小于 1.5°。飞机前轮目标沿指定航向从后轴目标后移 1.64 m。应取推出末段及释放时的姿态判定，牵引车撤离后的坐标不代表停位误差。

<a id="modes"></a>

## 03 机场各模式和底盘如何共用代码

### 五种机场运行方式

| 命令中的机场参数 | 任务模型 | 控制与判断 | 覆盖范围 |
|---|---|---|---|
| `airport stand` | 一次作业始终在一个 Gazebo 世界 | 视觉对接、接触举升、Python 搜索与 MPPI、释放撤离 | 单次自定义请求，或通过 [stand_check](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/stand_check.py) 运行八例 |
| `airport route` | 理想执行器按空间距离前进 | `search → move → sweep`，用事件注入封路、等待和换向 | [基础七例](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/routes.json)与[双向七例](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/signed_routes.json)，没有真实时间、相机或物理接触 |
| `airport cycle` | 单个 MuJoCo 直道世界 | 纵向、俯仰、夹爪、托板和轮胎接触 | 正常、短距、合拢故障、松爪故障，不承担二维改道 |
| `airport` | 独立台架与 Gazebo 牵引世界 | 前进预检，Nav2 路径与 C++ MPPI，独立保护 | 默认七例，可点名如 `airport crossing load` |
| `airport pushback` | 分阶段台架与可双向运动的 Gazebo 车组 | Python 生成带正负距离的路径，跟踪并预测折叠风险 | `p01` 至 `p10`，覆盖直线、转弯、机尾让行和停稳换向 |

[批次选择逻辑](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/batch.py#L77-L89) 中，**`airport all` 仅合并 7 项前进和 10 项推出**。另有可单点运行的 `airport auto_offset`，用 `signed_search` 生成横移路线。它以及 `stand`、`route`、`cycle` 都不计入那 17 项。`airport route` 已在 [run.sh](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/run.sh#L51-L54) 实现，即使帮助文字没有列出它。

### 分阶段任务怎样跑完一例

1. [batch.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/batch.py) 校验客机资源，为每个场景启动独立进程。单例从 [mission.run](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/mission.py#L30-L45) 分发，父进程还会检查 SDF，并对成功记录复核。
2. 前进牵引先用 `planning.plan` 在有限的连接线中预检。封路时可直接返回 `BLOCKED`，不会产生导航帧。可行时 [handling.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/handling.py) 在独立台架验证抱轮，接着在已经锁定的车组模型中导航。
3. [navigation.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/navigation.py) 让 Nav2 以 RTK 后轴位姿为输入，发布坐标变换、里程计和障碍信息。[tow.xml](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/tow.xml) 先调用 `ApronPlanner` 生成路径，再由 `TowController` 给出指令。保护层还能限制或截停该指令。
4. 双向推出改走 [application/pushback.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/pushback.py)，使用 [algorithms/pushback.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/pushback.py) 的控制器和制动预测。两种分阶段流程只有通过到位判定才会在台架验证释放。

前进七例中，`arrival` 和双人横穿 `crossing` 期望 `ARRIVED`。`closed`、`load`、`angle`、`rtk_loss`、`blind` 依次期望 `BLOCKED`、`LOAD`、`ANGLE`、`RTK`、`SENSOR`。推出用例中 `p08` 期望 `FOLD`。**场景故障码描述观测，`passed` 描述观测和证据是否满足该用例的预期。**

### 三个 Nav2 插件的装配关系

| [plugin.xml](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/plugin.xml) 中的名称 | 实现 | 何时调用 |
|---|---|---|
| `regression::Controller` | [controller/plugin.cpp](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/plugin.cpp) | 底盘选择 `bicycle` 时，把局部代价地图和参考路径交给单轨 MPPI |
| `regression::ApronPlanner` | [airport/adapters/planner.cpp](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/planner.cpp) | 分阶段前进牵引，在 odom 坐标系构造机位路径 |
| `regression::TowController` | [airport/adapters/controller.cpp](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/controller.cpp) | 前进牵引，用 [towing.hpp](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/towing.hpp) 预测机身、载荷与净空 |

[同一构建目标](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/CMakeLists.txt) 将三个实现链接到 `regression_mppi`。[mppi.hpp](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/mppi.hpp) 提供 C++ 求解器。底盘 `stock` 使用 Nav2 自带的 `nav2_mppi_controller::MPPIController`。调整 `stand` 的转向采样，应看 Python 的 `Controller.solve` 和 `Pilot.command`。

### 底盘独立测量与导航测试

- **测量真实轮组响应。** [drive.sh](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/ackermann/drive.sh) 生成场景，直接下发直行、左右转和停车。`measure.py` 用关节与世界位姿检查稳态转角和半径。此路径不依赖 Nav2 规划。
- **验证导航结果。** [profile.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/profile.py) 按车型和控制器生成参数、目标与任务。`run.sh` 启动 Gazebo 和 Nav2，再用 `run.mjs external` 下发任务。TB3 支持 `navigation` 与 `bend`，阿克曼还支持 `turn`。阿克曼导航会额外核对 `/truth` 世界轨迹。
- **比较两次运行。** [compare.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/compare.py) 从每个运行目录核实会话、插件、目标成功日志和清理状态。比较时对齐车型、场景与配置，保留 CSV 中未完成或失败的行。

<a id="messages"></a>

## 04 消息回归与车型矩阵

### 一条请求如何变成一条测试结果

[run.mjs](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/run.mjs) 读原始场景 → [targets.mjs](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/targets.mjs) 确定槽位 → [engine.execute](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/engine.mjs) 启动每个槽位的子进程 → [report.publish](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/report.mjs) 生成可读报告 → [verify-report.mjs](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/verify-report.mjs) 独立复查原始事件。

| 模式 | 默认会话数 | 谁响应 | 常见用途 |
|---|---:|---|---|
| `demo` | 4 | [fixture.mjs](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/fixture.mjs) 的本地状态机 | 快速验证流程，协议名只是标签，不联网 |
| `transport` | 4 | [transport.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/transport.py) 通过 ROS 2 或 MQTT 与 [Robot](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulators/robot.py) 通信 | 验证真实协议与模拟设备，ROS 2 域号为 31、33，MQTT 按主题隔离 |
| `external` | 1 | 配置指定的 MQTT、ROS 2 设备或 Nav2 Action 服务 | 连接已启动的隔离端点。不会代为创建或重置设备 |

**槽位之间并行，槽位内部串行。** 子进程以每行一个 JSON 对象通信。启动时先发 `environment_ready`，每步先后发 `sent` 和 `received`。引擎分配 `requestId`，重复或不匹配的协议回执记为 `ignored`。`expected` 中列出的字段逐项精确匹配，`limits` 中每个值是数值上限。首次断言失败后该槽位停止下发下一步。

以 [lifecycle.json](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/scenarios/lifecycle.json) 为例，启动成功后再次启动应被拒绝，状态仍为 `RUNNING`。再暂停、恢复、取消并查询状态。四个会话各执行六步，正常共得到 24 条匹配回执。随附的 [examples/demo](#dir-examples-demo) 则是单步样例，只含四条回执。

### 车型版本怎样进入 CI

[fleet.mjs](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/fleet.mjs) 从 [catalog.json](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/assets/catalog.json) 选择计划，组装用例后直接调用引擎。每个组共用一个环境会话，依次测试合法路线与未知路线。设备模型单独维护可用路线，避免直接照抄用例预期。

| 组名 | 协议 | 默认 release | legacy |
|---|---|---|---|
| `mobile-ros` | ROS 2，域号 41 | Trailbot 2.0，demo-loop | Trailbot 1.0，legacy-loop |
| `station-mqtt` | MQTT | Dockbot 1.1，demo-loop | Dockbot 1.0，legacy-dock |

[verify.yml](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/.github/workflows/verify.yml) 的 `verify` 作业执行常规测试、独立 C++ 测试和容器协议回归。另一条链为 `plan → group → fleet-summary`。合并会检查组是否缺失或多出、计划和车型包摘要、源码版本、会话与请求标识。transport 组还要求 `FLEET_JOB` 和 `FLEET_JOB_PREFIX` 对应本次 CI 运行。完整 Gazebo 任务需另行运行。

<a id="run"></a>

## 05 怎么运行和复核结果

下面的命令从**项目检出目录的根目录**执行，使用 Bash 语法。每次为 `--out` 选择新路径。先用无需机器人或物理引擎的示例熟悉文件，再选择所需的仿真环境。

### 不启动 Gazebo 的三个例子

**1. 检查通用引擎。** 使用 Node.js 24，无需安装 npm 依赖。前两行新跑六步场景，最后一行验证仓库自带的单步样例。

```bash
dir=$(node run.mjs demo scenarios/lifecycle.json)
node verify-report.mjs "$dir" demo scenarios/lifecycle.json
node verify-report.mjs examples/demo demo case.json
```

**2. 跑路线算法。** 使用 Python 3.10+。第一组的 `detour.json` 和 `blocked.json` 分别展示成功改道与完全封闭。第二组增加倒车和换向。对应的公开启动方式是 `bash simulation/run.sh airport route 请求文件 --out 输出目录`。

```bash
python3 -m simulation.airport.application.route simulation/airport/routes.json --out results/routes
python3 -m simulation.airport.application.route simulation/airport/signed_routes.json --out results/signed
```

**3. 从已提交的记录重建回放。** 下面生成的是通用俯视回放，能比较两条规划、地勤停车、载荷和接触状态。进入页面后可点“人员停车”“启用新路径”“最近间距”。

```bash
mkdir -p results
python3 -m simulation.airport.presentation.stand_report docs/apron-demo results/a12.html
python3 -m simulation.airport.presentation.stand_report docs/stand-gazebo results/stand-suite.html
```

### 选择仿真环境

| 用途 | 准备工作 | 入口或说明 |
|---|---|---|
| ROS 2、MQTT 消息测试 | 根目录 [compose.yaml](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/compose.yaml) 启动 broker 与 runner | [设备接入](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/integration.md) |
| TB3、阿克曼或分阶段机场任务 | [simulation/compose.yaml](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/compose.yaml) 构建 nav，运行时禁用外网。机场批次先准备配套模型 | [导航基准](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/simulation.md)、[机场准备](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/airport.md) |
| 连续作业 | Ubuntu 24.04、Gazebo Harmonic Python 接口、DART、Ogre2、OpenCV、NumPy，或用专门的 [Harmonic.Dockerfile](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/Harmonic.Dockerfile) | [stand 环境及八例套件](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/README.md) |
| MuJoCo 直道 | 在独立 Python 环境安装 [cycle.txt](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/cycle.txt) | `bash simulation/run.sh airport cycle --out results/cycle-demo` |
| A12 三维回放或短片 | 先备齐配套网格和 NumPy，视频还依赖 Pillow、ModernGL、EGL、FFmpeg 和字体 | [机坪演示与分镜说明](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/README.md) |

**客机资源单独准备。** [inputs.json](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/inputs.json) 固定配套仓库 `aircraft_angle_detection` 的修订和 19 个网格。按 [airport.md](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/airport.md) 取得对应版本后，`python3 -m simulation.airport.assets ../airport-perception` 会核验并复制。无路径参数时只检查本地缓存。用于镜像时应在构建前准备。普通 `stand` 可用简化模型，开启 `--apron`、分阶段机场批次和 A12 三维重建需要配套资源。

**重跑 A12 实例。** 以下命令适用于上述 Gazebo 依赖和客机资源都已就绪的 Linux 环境。移除 `--apron` 后使用简化场地，测得的最近障碍可能变化。

```bash
bash simulation/run.sh airport stand --apron --target -95 -35 45 --crossing \
  --closure -58 10 3 3 --out results/apron-new
python3 -m simulation.airport.presentation.stand_report results/apron-new results/apron-new.html
```

### 按输出类型选校验工具

| 输出来自哪里 | 先看哪里 | 怎么复核 |
|---|---|---|
| run.mjs | `results/UUID/summary.json`，再按 details 打开槽位 JSON | `node verify-report.mjs 目录 模式 原始场景`，external 再给原始目标文件 |
| fleet.mjs | `fleet-results/` 或 `RESULTS_DIR` 下的每组 JSON | `node fleet.mjs merge 目录 模式`，保持计划、源码和 CI 任务前缀一致 |
| 底盘导航 | 外层的 params、target、mission、gazebo.log、shutdown.log，内层的 nav2-0.json | `python3 simulation/compare.py 运行目录`，可追加其他目录 |
| 阿克曼 drive | `results/drive.*/drive.json` | 比较各段 expected 和 measured，再看清理日志和 index.html |
| 分阶段机场批次 | `results/airport.*/summary.json` 的 results 数组、单例日志和 run.json | `python3 -m simulation.airport.application.verify 批次目录` |
| 连续作业 stand | 同一目录的 request、run、metrics，归档可为 run.json.gz | `stand_report` 会对照请求调用 `stand_verify.verify`。它也能读取 `stand_check` 的按场景名分组汇总 |
| route / cycle | route 看每个场景的 plans、trace、final。cycle 看 run.json 的 transitions、trace | 对照请求和预期终态。cycle 的 index.html 展示接触、动作与停机阶段 |

**注意退出码的含义。** `stand` 单次运行只有 `COMPLETE` 返回 0，故障停稳会返回 1。`stand_check` 若预期就是故障，还会核对停止原因、退出码、请求与指标，整例仍可通过。通用消息引擎里的 `BLOCKED` 则表示环境没有就绪。`FAIL` 是断言不符，`TIMEOUT` 是超时，`ERROR` 是执行异常。`verify-report.mjs` 用于复核全通过报告，失败时先读槽位事件和标准错误。

**适用范围。** 机场几何、视觉模型和保护参数基于仿真，不能据此推断实车性能。`external` 会向指定端点真实发送命令，测试结束不保证设备自行停机。接收机检查工具 `rtk_check.py` 只读。报告能复核记录的一致性，不能证明数据来源。

<a id="changes"></a>

## 06 改功能时先看哪些文件

| 你想改什么 | 第一个落点 | 同步检查 |
|---|---|---|
| 给连续任务换一个终点 | 单次用 `--target`，长期回归改 [stand_check.CASES](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/stand_check.py) | [Stand.matches](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/routing.py#L22) 与 [stand_verify](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand_verify.py) 使用同一请求坐标 |
| 封路后选不出绕行路线 | [stand.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand.py#L122) 查触发和停稳，再查 [routing.search](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/routing.py#L168) | 比较两次 plans 的 start、objects 和 steps，运行 [路线测试](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_airport_routes.py) |
| 地勤离开后车辆仍等待 | [TailWatch.update](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/stand_control.py#L36) | 查 vision.pending 和原始 worker 样本，检查 [Tracker](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/tracking.py) 是否丢失同一 ID |
| 到位误差或载荷过高 | [Pilot.command](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/stand_control.py#L115) 和 [StandRig](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/stand_rig.py) | 对照速度段、制动、夹角、接触。用 [a12-load](#dir-docs-stand-gazebo-a12-load)、[a12b](#dir-docs-stand-gazebo-a12b)、[a12](#dir-docs-stand-gazebo-a12) 区分三次控制版本 |
| 新增机坪障碍或改造场景 | [adapters/apron.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/apron.py) | 同步占用区和物理碰撞体，用 [机坪测试](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_airport_apron.py) 核对生成文件与真实扫掠 |
| 修改 Nav2 求解器 | [mppi.hpp](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/mppi.hpp) 及相应插件 | 更新 [独立测试](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/test.cpp)。新增编译输入时同步 [build.sh](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/build.sh) 的摘要清单 |
| 新增协议或目标参数 | [targets.mjs](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/targets.mjs)、[transport.py](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/transport.py) | 核对引擎事件协议、请求关联和超时，补 [消息测试](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_messages.py) 与 [引擎测试](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/engine.test.mjs) |
| 新增车型版本 | [catalog.json](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/assets/catalog.json) 和 [packs](#dir-assets-packs) | 用独立设备规则检验路线，分别检查 demo 的 fixture 和 transport 的 Robot，再验证合并拒绝错误版本 |
| 修改回放和报告 | 通用消息改 [src/report.mjs](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/report.mjs)，机场按 [presentation](#dir-simulation-airport-presentation) 选模板 | 检查旧记录、无帧封路、图像缺失和错误目标拒绝。A12 专项渲染器固定了任务条件和分镜时间 |

### 阅读原始记录时常用的字段

| 记录 | 字段与单位 |
|---|---|
| 连续任务 `state` | 九个量按三组 (x, y, yaw) 排列。下标 0–2 为牵引车后轴，3–5 为托架，6–8 为飞机前轮中心和机身航向，位置用米、航向用弧度 |
| 连续任务 `estimate` / `angle` / `load` | 解算后轴位姿、车机相对偏角（度）和一个周期内的水平载荷峰值（kN） |
| 连续任务 `plan` / `leg` / `index` | 已生成的计划数、当前行驶方向段和段内跟踪点。`plan` 从 1 开始计数，`plans` 数组下标从 0 开始 |
| 连续任务 `gap` / `hold` / `replan` / `trip` | 间距下界及限制部件与对象、人员等待、等待重新规划、锁存故障。普通等待解除后能继续，锁停保留到任务结束 |
| 消息报告 `events` / `results` | 前者记录事件时序和载荷，后者给出每步请求、实际响应及 checks。多步排查应看完整数组，顶层 request 和 response 只摘录第一步 |

### 本说明的核对范围

核对了指定提交的完整文件树及各模块实现，读取了 13 份连续作业压缩轨迹。离线检查覆盖 Node 演示和随附报告、两组共 14 个运动学用例、A12 回放重建。运行 `test_airport_routes.py`、`test_airport_stand.py`、`test_airport_stand_archive.py`、`test_airport_apron.py` 共 24 项，其中 22 项通过，缺少 OpenCV 和配套网格各跳过 1 项。未重新运行完整 Gazebo、ROS 2、MQTT 或 MuJoCo 环境。历史结果的版本以各归档的 source.txt 或 README 为准。

<a id="files"></a>

## 07 逐文件索引

按目录列出全部 328 个文件。每个文件只在下表中登记一次，单击文件名可以打开这一提交里的原文件。目录标题后的数字只计该层直接包含的文件。

- **根目录与消息回归**　[仓库根目录](#dir-root) · [.github/workflows](#dir-github-workflows) · [src](#dir-src) · [simulators](#dir-simulators) · [assets](#dir-assets) · [assets/packs](#dir-assets-packs) · [scenarios](#dir-scenarios) · [examples](#dir-examples) · [examples/demo](#dir-examples-demo)
- **仿真与机场**　[simulation](#dir-simulation) · [simulation/controller](#dir-simulation-controller) · [simulation/ackermann](#dir-simulation-ackermann) · [simulation/airport](#dir-simulation-airport) · [simulation/airport/application](#dir-simulation-airport-application) · [simulation/airport/algorithms](#dir-simulation-airport-algorithms) · [simulation/airport/adapters](#dir-simulation-airport-adapters) · [simulation/airport/presentation](#dir-simulation-airport-presentation) · [simulation/airport/presentation/field](#dir-simulation-airport-presentation-field)
- **测试与资料**　[tests](#dir-tests) · [docs](#dir-docs) · [docs/stand-replan-results](#dir-docs-stand-replan-results) · [docs/signed-results](#dir-docs-signed-results) · [docs/cycle-results](#dir-docs-cycle-results) · [docs/stand-gazebo](#dir-docs-stand-gazebo) · [docs/apron-demo](#dir-docs-apron-demo)
- **连续作业实测**　[detour](#dir-docs-stand-gazebo-detour) · [mirror](#dir-docs-stand-gazebo-mirror) · [north90](#dir-docs-stand-gazebo-north90) · [a12](#dir-docs-stand-gazebo-a12) · [blocked](#dir-docs-stand-gazebo-blocked) · [camera](#dir-docs-stand-gazebo-camera) · [position](#dir-docs-stand-gazebo-position) · [no_tag](#dir-docs-stand-gazebo-no-tag) · [a12-load](#dir-docs-stand-gazebo-a12-load) · [a12b](#dir-docs-stand-gazebo-a12b) · [north-load](#dir-docs-stand-gazebo-north-load) · [north-stop](#dir-docs-stand-gazebo-north-stop)

<a id="dir-root"></a>

### 仓库根目录 · 15 个文件

根目录放对外命令、消息测试容器和项目约定。第一次接触仓库先看 README，再选 run、fleet 或 simulation/run.sh。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`README.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/README.md) | 项目入口 | 按牵引、底盘、消息、车型四种用途给出准备步骤、执行命令和证据位置。 |
| [`CONTRIBUTING.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/CONTRIBUTING.md) | 开发约定 | 定义子进程逐行 JSON 协议、验证清单和修改插件、回放时需要同步的文件。 |
| [`RESEARCH.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/RESEARCH.md) | 设计背景 | 解释 ROS 2 集成测试、Gazebo、Robot Framework 和 Actions 矩阵如何影响车型分组设计。 |
| [`LICENSE`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/LICENSE) | MIT | 说明使用、修改和再分发本仓库代码的授权条件与免责条款。 |
| [`.gitignore`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/.gitignore) | Git | 排除本地结果、Python 缓存、gazebo.log 和另行准备的机场模型目录。 |
| [`.dockerignore`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/.dockerignore) | Docker 构建上下文 | 过滤两类结果目录、Git 元数据及 Python 缓存，保留已准备的机场输入。 |
| [`run.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/run.mjs) | 单场景入口 | 读场景和目标，校验 Nav2 参数，并行执行各槽位，保存原始用例、详情和汇总，再发布 HTML 与 JUnit。 |
| [`case.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/case.json) | 默认单步用例 | 请求启动 demo-loop，期望 start 被 accepted，超时 15 秒。省略场景路径时由 run.mjs 读取。 |
| [`fleet.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/fleet.mjs) | plan / group / merge | 把车型计划展开成 CI 矩阵，每组复用一个会话。合并时复查分组、车型包、版本、任务标识及证据。 |
| [`fixture.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/fixture.mjs) | demo 子进程 | 只在本机模拟可用路线和 IDLE、RUNNING 等状态迁移，通过标准流回复，不连接 ROS 2 或 MQTT。 |
| [`transport.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/transport.py) | exchange / mqtt / ros2 | 把引擎请求转为真实协议消息，按 requestId 匹配回执。可启动独立设备，Nav2 请求转交 src/navigation.py。 |
| [`verify-report.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/verify-report.mjs) | 单次运行复核 | 从 case.json 和原始事件重算断言，核对并发时间、槽位及汇总，按配置追加插件和运动轨迹检查。 |
| [`Dockerfile`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/Dockerfile) | runner 镜像 | 把 Node 24、ROS 2 Jazzy、Paho MQTT 与消息测试代码装入同一镜像，默认执行 transport。 |
| [`compose.yaml`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/compose.yaml) | broker / runner | 用健康检查等待 Mosquitto，就绪后运行测试容器，把 /project/results 映射到宿主机。 |
| [`mosquitto.conf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/mosquitto.conf) | 测试代理配置 | 在 1883 端口允许匿名连接。根 Compose 未向宿主机发布该端口，仅用于隔离测试。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-github-workflows"></a>

### .github/workflows/ · 1 个文件

`.github/` 只包含这套工作流。GitHub 在推送和拉取请求时运行常规验证与车型分组任务。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`verify.yml`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/.github/workflows/verify.yml) | verify / plan / group / fleet-summary | 核对检出版本，跑 Node、Python、C++ 及协议测试。按车型矩阵分发任务，下载各组归档再合并报告。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-src"></a>

### src/ · 5 个文件

通用回归核心。Node 模块负责场景、进程、判定和展示，Python 文件负责 Nav2 动作通信。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`engine.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/engine.mjs) | steps / execute / evaluate / verify | 规范化步骤，启动子进程并管理期限。逐字段比较 expected，检查 limits 上限，复核时从事件重新计算结果。 |
| [`targets.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/targets.mjs) | targets | 为 demo、transport 创建四个独立槽位，为 external 校验单个目标的协议、主题、域号、超时和可用字段。 |
| [`navigation.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/navigation.py) | navigate | 等待 Nav2、TF 和指定插件就绪，发送 NavigateToPose。记录里程计、可选世界真值、运动时长与终点误差。 |
| [`telemetry.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/telemetry.mjs) | verifyMotion / verifyWorldMotion | 从轨迹重算长度、位移和归一化航向误差，区分里程计与 Gazebo 世界坐标的证据。 |
| [`report.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/src/report.mjs) | publish | 把会话状态、耗时与详情写成可展开的 index.html 和每会话一条的 junit.xml，转义文本以供展示。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-simulators"></a>

### simulators/ · 1 个文件

消息级设备模型只维护设备自身状态。测试预期由引擎持有，便于发现收发双方的差异。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`robot.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulators/robot.py) | Robot.reply | 根据车型版本选合法路线，处理启动、暂停、恢复、取消和查询。缓存相同原始请求的回复，供 transport 与独立设备模式调用。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-assets"></a>

### assets/ · 1 个文件

这组资产描述车型和版本。机场客机网格另由 simulation/airport/assets.py 准备。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`catalog.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/assets/catalog.json) | plans / packs / cases | 定义 release、legacy 两套计划，把 mobile-ros 和 station-mqtt 组关联到车型包与 start、reject 用例。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-assets-packs"></a>

### assets/packs/ · 4 个文件

每个文件给一个车型版本提供启动路线。fleet.mjs 核对车型、版本与文件摘要后，用路线替换目录中的 pack 占位值。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`dockbot-1.0.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/assets/packs/dockbot-1.0.json) | legacy · station-mqtt | Dockbot 1.0 使用 legacy-dock，验证旧版停靠路线。 |
| [`dockbot-1.1.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/assets/packs/dockbot-1.1.json) | release · station-mqtt | Dockbot 1.1 使用 demo-loop，供新版 MQTT 分组运行。 |
| [`trailbot-1.0.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/assets/packs/trailbot-1.0.json) | legacy · mobile-ros | Trailbot 1.0 使用 legacy-loop，验证旧版移动路线。 |
| [`trailbot-2.0.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/assets/packs/trailbot-2.0.json) | release · mobile-ros | Trailbot 2.0 使用 demo-loop，供新版 ROS 2 分组运行。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-scenarios"></a>

### scenarios/ · 4 个文件

场景文件给出请求和预期。底盘仿真通过 profile.py 派生带插件与运动断言的 mission.json。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`lifecycle.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/scenarios/lifecycle.json) | 六步消息回归 | 启动、拒绝重复启动、暂停、恢复、取消、查询。每步默认 5 秒，检验状态能否跨步骤保持。 |
| [`navigation.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/scenarios/navigation.json) | 直行目标 | 向地图坐标 (−0.5, −0.5) 导航，预期 SUCCEEDED，限制位置误差与执行时长。 |
| [`bend.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/scenarios/bend.json) | 缓左弯 | 目标 (−0.5, −0.38)，航向 0.16 rad，校验终点位置、角度和耗时，适用于两种底盘。 |
| [`turn.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/scenarios/turn.json) | 阿克曼转弯 | 目标 (0.1, 0)，航向 0.47 rad。启动脚本仅允许 ackermann 选择该场景。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-examples"></a>

### examples/ · 4 个文件

示例目标给 external 模式提供连接参数。示例目录下还保留旧启动入口和一份可直接复核的报告。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`gazebo.sh`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/examples/gazebo.sh) | 兼容入口 | 把所有参数原样交给 simulation/run.sh，便于既有脚本继续使用旧路径。 |
| [`mqtt.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/examples/mqtt.json) | MQTT 目标 | 给出本地 broker、QoS、TLS 开关和命令、响应主题。使用前确认地址指向隔离环境。 |
| [`ros2.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/examples/ros2.json) | ROS 2 目标 | 示例 DDS 域号为 31，通过两条主题传递 std_msgs/String 包装的 JSON。 |
| [`nav2.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/examples/nav2.json) | Nav2 目标模板 | 指定 /navigate_to_pose、map 坐标系和启动期限。仿真配置器再写入预期插件等字段。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-examples-demo"></a>

### examples/demo/ · 6 个文件

随仓库保存的单步 demo 输出，可用 verify-report.mjs 复核。文件名的协议前缀是槽位标识，演示进程不使用网络。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`case.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/examples/demo/case.json) | 场景快照 | 保存这次启动任务的原始输入，可和根目录 case.json 对照。 |
| [`summary.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/examples/demo/summary.json) | 会话汇总 | 列出四个槽位的结果、场景摘要、运行标识和各自的详情路径。 |
| [`ros2-0.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/examples/demo/ros2-0.json) | 槽位 0 | 第一组 ROS 2 标签的事件、请求与回执，域号配置为 31。 |
| [`mqtt-1.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/examples/demo/mqtt-1.json) | 槽位 1 | 第一组 MQTT 标签的独立会话，保存事件时序、断言和进程退出信息。 |
| [`ros2-2.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/examples/demo/ros2-2.json) | 槽位 2 | 第二组 ROS 2 标签的会话，域号配置为 33，便于核对隔离和请求 ID。 |
| [`mqtt-3.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/examples/demo/mqtt-3.json) | 槽位 3 | 第二组 MQTT 标签的独立会话，可与槽位 1 比较命名空间和回执。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-simulation"></a>

### simulation/ · 11 个文件

仿真启动和资源管理。先看 run.sh 的参数分流，再看具体车辆或机场目录。下列脚本中的 ROS 生命周期关闭与进程组清理用于底盘任务。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`run.sh`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/run.sh) | 仿真总入口 | 选择 TB3、阿克曼或机场流程。stand、cycle、route 提前转交 Python，其余机场任务经过插件检查再进 batch.py。 |
| [`Dockerfile`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/Dockerfile) | nav 镜像 | 在 Jazzy 上安装 Nav2、Gazebo 桥接、图像处理与编译依赖，运行 build.sh 并打包源码，入口为 simulation/run.sh。 |
| [`compose.yaml`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/compose.yaml) | nav 在线构建配置 | 从仓库根构建镜像。容器运行时关闭外网，映射 results 并传递源码版本。 |
| [`offline.yaml`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/offline.yaml) | nav 离线配置 | 仅用已有镜像，将当前检出挂到 /project 且设为只读，单独挂载可写的 results。 |
| [`build.sh`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/build.sh) | 构建与校验 | 先跑独立 C++ 求解器测试，再用 CMake 安装插件，写入机场插件构建输入摘要 towing.sha256。 |
| [`profile.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/profile.py) | 导航参数生成 | 读取 Jazzy 默认参数，配置 stock 或 bicycle 控制器、车型和任务，生成 params.yaml、target.json、mission.json。 |
| [`gz-wait.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/gz-wait.py) | Gazebo 启动包装 | 在特定 gz sim 启动命令前等待本地 SDF 完整且可解析，随后转交真实的 gz 可执行文件。 |
| [`shutdown.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/shutdown.py) | Nav2 生命周期 | 请求 navigation 和 localization 管理器关闭，再尝试先停止同进程组的 Gazebo 服务端。 |
| [`process_group.sh`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/process_group.sh) | stop_launch_group | 对 setsid 建立的进程组依次尝试 INT、TERM、KILL，回收启动进程，避免干扰下一次仿真。 |
| [`check_exit.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/check_exit.py) | check_exit | 从 gazebo.log 比较启动和正常退出的 PID 集合，检查崩溃及 shutdown.log 中的异常。 |
| [`compare.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/compare.py) | read_result | 读取一个或多个导航目录，复核会话、插件日志及清理结果，输出含失败行的 CSV 对比表。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-simulation-controller"></a>

### simulation/controller/ · 6 个文件

仓库中唯一声明 package.xml 的 ROS 2 包 regression_mppi。它将这里的单车插件和机场目录中的两个 C++ 插件编译到同一个共享库。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`package.xml`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/package.xml) | ROS 包清单 | 声明包名、0.1.0 版本、ament_cmake 构建类型，以及 Nav2、pluginlib 和 TF2 依赖。 |
| [`CMakeLists.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/CMakeLists.txt) | 共享库构建 | 将 plugin.cpp 与机场 adapters 下的 controller.cpp、planner.cpp 编进 regression_mppi，导出插件描述并安装。 |
| [`plugin.xml`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/plugin.xml) | pluginlib 注册表 | 声明两个 nav2_core::Controller 实现与一个 GlobalPlanner 实现，供 Nav2 按运行时名称加载。 |
| [`plugin.cpp`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/plugin.cpp) | regression::Controller | 读取单车参数，将 Nav2 路径、姿态和代价地图接入单轨 MPPI，把求解结果转换为速度命令。 |
| [`mppi.hpp`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/mppi.hpp) | Config / MPPI.solve | 实现采样、车辆预测、轨迹打分和加权求解，约束车速、加速度及转向。可传入 Towing 模型计算车组代价。 |
| [`test.cpp`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/controller/test.cpp) | 独立 C++ 测试 | 验证固定种子、直线接近、双向转弯、运动限制、不可行路径和错误配置，同时调用 testTowing。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-simulation-ackermann"></a>

### simulation/ackermann/ · 6 个文件

同一套四轮模型支持两种实验。drive 直接测量转角和轮速，导航模式让 Nav2 发送速度命令并核对运动结果。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`model.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/ackermann/model.py) | world / generate | 按轴距、轮距、车轮和转向关节生成 arena.sdf，导航模式另备与障碍物对齐的占据栅格地图。 |
| [`arena.launch.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/ackermann/arena.launch.py) | generate_launch_description | 拉起无界面 Gazebo 和 ROS 桥，桥接指令、关节、世界真值和里程计。导航时再接激光、TF 与 Nav2。 |
| [`drive.sh`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/ackermann/drive.sh) | 底盘验收入口 | 生成纯物理场景并校验 SDF，启动测量，成功后生成回放，最后清理进程组并检查日志。 |
| [`measure.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/ackermann/measure.py) | main | 发出直行、左转、右转、停车指令，用稳态关节与世界位姿检查转向角、半径、轮速，写 drive.json。 |
| [`replay.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/ackermann/replay.py) | render | 读取 drive.json，把记录嵌入模板并输出可离线查看的 index.html。 |
| [`replay.html`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/ackermann/replay.html) | 俯视回放模板 | 显示实测车身轨迹、车轮方向和各测试阶段，供对照指令与关节运动。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-simulation-airport"></a>

### simulation/airport/ · 8 个文件

机场功能根目录管理启动、输入和专项批次。具体流程在 application，控制计算在 algorithms，外部系统接入在 adapters，离线展示在 presentation。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`batch.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/batch.py) | 分阶段批次 | 展开前进、推出或点名用例，逐例启动有超时限制的独立进程，检查 SDF 和记录，生成汇总、JUnit 与回放。 |
| [`stand_check.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/stand_check.py) | 连续作业套件 | 定义八组命令和预期终态，逐次调用公开 stand 入口，比对运行退出码、请求、实测轨迹与指标，写 summary.json。 |
| [`assets.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/assets.py) | prepare | 从配套检出复制或就地核对客机模型。逐项检查 Git 对象摘要，返回 simulation/airport/inputs 缓存路径。 |
| [`inputs.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/inputs.json) | 模型清单 | 锁定 aircraft_angle_detection 版本和 19 个分材质 LOD2 网格的对象 ID。仓库只跟踪清单。 |
| [`Harmonic.Dockerfile`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/Harmonic.Dockerfile) | stand 专用镜像 | 用 Ubuntu 24.04、Harmonic、DART、Ogre2 与 OpenCV 构建环境，入口已含 airport stand，不需要 ROS 图。 |
| [`routes.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/routes.json) | 七项基础路线 | 给 route 模式提供 A12、B07、自定义位姿、动态改道、堵死和两种人员等待事件。 |
| [`signed_routes.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/signed_routes.json) | 七项双向路线 | 增加倒车、直角、反向起步、横移、换向改道、长倒车改道和倒车封闭测试，正负步长表示行进方向。 |
| [`cycle.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/cycle.txt) | MuJoCo 依赖 | 固定直道接触试验使用的 mujoco 3.3.7，由 cycle 单独安装使用。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-simulation-airport-application"></a>

### simulation/airport/application/ · 10 个文件

应用层决定一次任务如何开始、何时切换阶段、何时停下以及如何判断通过。先按入口选对任务，再读对应的验收函数。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`stand.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand.py) | main / simulate | 解析连续作业请求，在同一世界驱动七个阶段。处理横穿、封路、故障和相机采样，保存 request.json、run.json 及 metrics.json。 |
| [`stand_verify.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/stand_verify.py) | verify / path_gap | 按原始目标核对帧序、停稳、接触、实际到位和撤离。重算封路前后规划间距，检查人员等待后原计划恢复。 |
| [`route.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/route.py) | simulate | 按距离推进理想车组，注入人员、轨迹和新增障碍事件。写每例的计划、动作轨迹与终态，按 expected 判断命令成败。 |
| [`mission.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/mission.py) | CASES / run / mission | 分阶段批次的单例入口。七个前进场景走预检、台架、RTK、Nav2 和保护循环，其他用例转发给 pushback。到位通过才验证释放。 |
| [`tow.xml`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/tow.xml) | Nav2 行为树 | 前进牵引用的顺序节点，先以 Apron 计算路径，再让 Tow 跟踪，使用 stop 目标检查和 progress 进度检查。 |
| [`pushback.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/pushback.py) | mission | 执行分阶段双向推出。读取尾部扫描与前向阻挡，管理让行、换向和预测制动，用 Python 控制器驱动 Gazebo 车组。 |
| [`verify.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/verify.py) | verify / verify_telemetry | 复核分阶段批次，依据 NMEA、控制帧、扫掠、抱轮和释放文件检查结果，另有推出与双人让行断言。 |
| [`cycle.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/cycle.py) | simulate | 在 MuJoCo 中连续执行直道接近到撤离，按接触和关节状态转段，支持 jam、stuck 故障并写模型、记录与回放。 |
| [`rtk_check.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/rtk_check.py) | receive / audit | 从 JSONL 或实时 NMEA 流只读检查双天线报文，按原点、杆臂、航向偏置输出后轴东、北坐标和航向。 |
| [`train.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/application/train.py) | collect / fit | 从仿真地勤和设备样本采集图像特征，拟合岭回归分类器。留出验证达到要求后写出 worker.json。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-simulation-airport-algorithms"></a>

### simulation/airport/algorithms/ · 12 个文件

算法层处理几何、定位、感知、跟踪、路径和控制。大多数模块能脱离物理引擎单测。两个 C++ 头文件由 Nav2 插件或独立测试引用。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`vehicle.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/vehicle.py) | BASE / OFFSET / MAIN | 统一轴距、轮距、轮半径、夹持点偏移、飞机主轮距离、举升高度与扫描器几何，供算法和场景共用。 |
| [`planning.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/planning.py) | move / clearance / sweep / plan | 推进铰接车组，用部件包络计算静态和连续扫掠间距。另提供 A12、B07 简化障碍及前进路线预检。 |
| [`routing.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/routing.py) | Stand.matches / search | 定义后轴目标和车机到位条件。先试前向连接，再枚举正反向弯道及换向组合，长距离倒车遇阻时可尝试偏置中间点。 |
| [`stand_control.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/stand_control.py) | docking / TailWatch / Pilot | 从绿色标记估计对接距离，按机尾跟踪 ID 保持停车。把路径按方向分段重采样，管理限速、换向和 MPPI 跟踪。 |
| [`pushback.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/pushback.py) | mission_route / Controller.solve / brake_risk | 定义 p01 至 p10 和 auto_offset，生成有方向的参考轨迹。提供 Python 转向采样优化与制动风险预测，供 stand 复用。 |
| [`safety.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/safety.py) | detect / Guard | 过滤已知表面并聚类激光点，处理角度、载荷与传感器失效。Guard 记住首次锁停原因，limit 另为前进路径投影制动距离。 |
| [`rtk.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/rtk.py) | Survey / Receiver.fix / train_state | 检查 GGA 与 HDT 的质量、时间和跳变，用原点、杆臂和真北航向换算后轴位姿，再结合铰接角构造车组状态。 |
| [`perception.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/perception.py) | cloud / features / Fusion.project | 把激光候选投影进 RGB 图，提取裁片并计算分类分数，另记 HOG 结果。原始激光候选也会交给跟踪器。 |
| [`worker.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/worker.json) | 地勤分类模型 | Fusion 读取的权重、偏置和训练统计。与现场记录中保存检测框和激光数据的同名文件用途不同。 |
| [`tracking.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/tracking.py) | Track / Tracker / Crossing | 一对一关联相邻扫描，估计速度并短时预测。Crossing 按编号登记横穿者，跟踪丢失时保留等待。 |
| [`towing.hpp`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/towing.hpp) | Towing.step | 为 C++ MPPI 预测机身偏航、估计惯性载荷并检查车组包络，用代价或不可行标记约束候选运动。 |
| [`test_towing.hpp`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/algorithms/test_towing.hpp) | testTowing | 由 controller/test.cpp 调用，覆盖载荷、偏航、折叠、机翼间距和求解器在有无障碍时的反应。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-simulation-airport-adapters"></a>

### simulation/airport/adapters/ · 11 个文件

适配层连接 Gazebo、Nav2、MuJoCo 和 NMEA 数据源。world 生成场景，rig 推进物理并读写传感器与执行器，二者要按实验配对。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`stand_world.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/stand_world.py) | tractor / aircraft / world | 生成连续作业 stand.sdf，车与飞机是独立模型，靠托块接触举升。按参数加入标记、封路设施和机坪模型。 |
| [`stand_rig.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/stand_rig.py) | StandRig.advance / fresh | 按固定步数推进 Harmonic，处理夹爪、托板、轮胎接触、力、相机、激光和编码器，更新人员与封路位置。 |
| [`apron.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/apron.py) | obstacles / Mesh / airfield | 定义 A12 机坪的 23 个固定占用区，构造航站楼、廊桥、客机与车辆网格。物理场景和离线展示共用几何。 |
| [`world.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/world.py) | convoy / wheels / world | 生成分阶段任务的 airport.sdf，包含已锁定车组、人员、机坪与传感器。基本几何与车轮构造也供连续场景使用。 |
| [`physics.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/physics.py) | Rig | 以 DART 同步推进分阶段牵引车组，驱动轮组，采集关节力、位姿、图像和激光。部分驱动与传感器方法被 StandRig 复用。 |
| [`handling.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/handling.py) | stand / run | 在独立 Gazebo 台架验证双轮承载、合拢举升或落轮退出。为 capture、release 两个阶段写 SDF 与关节记录。 |
| [`rtk.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/rtk.py) | SimulatedRTK.sample / paired | 用仿真真值合成带噪声的 GGA、HDT，可注入非固定解。另把实时报文按时间配对，交给算法层解算。 |
| [`navigation.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/navigation.py) | parameters / Navigation | 生成 nav2.yaml，管理三个 Nav2 节点和行为树。发布定位 TF、里程计及障碍点，发送牵引目标并读取新速度命令。 |
| [`planner.cpp`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/planner.cpp) | regression::ApronPlanner | Nav2 全局规划插件，按已预检的连接线、起点和机位生成 odom 路径，沿途复查车组约束。 |
| [`controller.cpp`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/controller.cpp) | regression::TowController | Nav2 牵引控制插件，取路径前瞻点、飞机相对姿态与带时间戳的障碍观测，调用带 Towing 模型的 C++ MPPI。 |
| [`cycle.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/adapters/cycle.py) | model_xml | 生成 MuJoCo 的直道模型 XML，定义纵向运动、飞机俯仰、升降托板、双夹爪、前轮与地面接触。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-simulation-airport-presentation"></a>

### simulation/airport/presentation/ · 10 个文件

按记录类型选择展示工具。分阶段批次用 report，普通连续作业用 stand_report，A12 专项三维和视频用 field 系列，直道试验由 cycle.py 直接填充模板。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`report.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/report.py) | html / rebuild | 将分阶段批次的 SDF、模型、激光相机样本、台架记录和判定打包。重建默认写 review.html，保护原始 index.html。 |
| [`report.html`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/report.html) | 分阶段回放模板 | 组合任务选择、俯视地图、三维画面、阶段、仪表与台架曲线，显示失败场景和日志位置。 |
| [`viewer.js`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/viewer.js) | 三维视图 | 为分阶段报告初始化 WebGL，上传几何并按帧绘制车辆、飞机和场景，处理视角模式。 |
| [`telemetry.js`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/telemetry.js) | eventsFor / plot / drawScan | 从逐帧数据找事件与极值，支持时间跳转、曲线比较、扫描图和 CSV 导出。 |
| [`cycle.html`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/cycle.html) | 直道物理回放 | 接收 cycle.py 注入的 __RUN__，随时间绘制托架、轮胎和阶段，展示接触与举升过程。 |
| [`stand_report.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/stand_report.py) | read_run / playback / report | 优先读取 run.json，否则解压 run.json.gz。对照请求复核单例或已通过的套件，嵌入图像和轨迹生成独立 HTML。 |
| [`stand.html`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/stand.html) | 连续作业回放模板 | 展示新旧路径、人员与障碍、速度和载荷等曲线、轮胎接触和对接快照，支持按时间检查状态变化。 |
| [`field_scene.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/field_scene.py) | read_mission / scenery / transforms | 核对特定 A12 任务，生成机坪与车机几何，插值实测位姿并定义视频分镜。可另验配套 LOD0 网格。 |
| [`field_replay.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/field_replay.py) | package / build | 把 A12 网格、运动矩阵、帧数据、相机原图与着色器打包进单文件 WebGL 2 页面。 |
| [`field_movie.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/field_movie.py) | Stage / Display / main | 用 EGL 与 ModernGL 渲染 A12 分镜，叠加指标后经 FFmpeg 编码无声 MP4。指定 --samples 则生成分镜拼图。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-simulation-airport-presentation-field"></a>

### simulation/airport/presentation/field/ · 3 个文件

A12 离线回放使用的浏览器模板和着色器。网页与视频渲染器共用同一套顶点和片元计算。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`replay.html`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/field/replay.html) | WebGL 2 回放模板 | 解码嵌入的场景与帧数据，控制时间、相机、路径叠加，并可切换到固定机位的 Gazebo 原图。 |
| [`scene.vert`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/field/scene.vert) | 顶点着色器 | 把模型顶点与法线变换到世界坐标，计算投影位置，向片元阶段传递颜色和材质编号。 |
| [`scene.frag`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/simulation/airport/presentation/field/scene.frag) | 片元着色器 | 计算光照、阴影、反射、道面纹理和远景雾效，决定每个片元的显示颜色。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-tests"></a>

### tests/ · 15 个文件

3 个 Node 测试文件和 12 个 Python 测试文件。这里大部分测试读取静态配置、模拟输入或历史证据。C++ 求解器测试另放在 simulation 目录。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`engine.test.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/engine.test.mjs) | 引擎与配置 | 验证数值阈值、错误场景与目标的提前拒绝，以及超时后不再发送下一条命令。 |
| [`evidence.test.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/evidence.test.mjs) | 证据完整性 | 在临时副本中改动回执、事件、退出码或结果条数，检验单次验证和车型合并能发现不一致。 |
| [`telemetry.test.mjs`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/telemetry.test.mjs) | 运动证据 | 核对里程计长度、终点误差和跨 ±π 的航向差，确保世界轨迹可独立证明运动。 |
| [`test_messages.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_messages.py) | 消息关联 | 验证错序或重复回执的关联、等待超时，以及旧版车型的路线约束。 |
| [`test_simulation.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_simulation.py) | 仿真启动与退出 | 核对所有启动的子进程是否正常退出，检查新旧启动命令、无效参数拒绝及脚本语法。 |
| [`test_ackermann.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_ackermann.py) | 四轮模型 | 检查转向与传动关节配置、生成的物理模型和栅格地图是否对齐。 |
| [`test_airport.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_airport.py) | 机场基础能力 | 检查机翼机尾间距、帧间穿越、封路、激光聚类、遮挡、夹持结构及保护滞回与锁停。 |
| [`test_airport_routes.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_airport_routes.py) | 路线与改道 | 检查阻断与绕行、人员等待与丢失、目标偏差、带方向的路线和 MPPI 理想执行反馈。 |
| [`test_airport_stand.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_airport_stand.py) | 连续作业逻辑 | 检查航向跨界、车机无永久连接、异向目标、人员丢失保持等待，以及验收目标独立性。 |
| [`test_airport_stand_archive.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_airport_stand_archive.py) | 连续作业归档 | 重读八场景及调试轨迹，复算定位、改道、视觉等待、控制输出与制动结果，并注入错误检查验收。原始图像测试依赖 OpenCV。 |
| [`test_airport_apron.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_airport_apron.py) | A12 机坪专项 | 检查 1,015 帧作业的位姿与 41 张观察图关联，重算占用区扫掠。已准备客机模型时另重建世界核对文件摘要。 |
| [`test_airport_cycle.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_airport_cycle.py) | 直道 MuJoCo | 检查接近至撤离的连续性、载荷转移与夹爪故障联锁。未安装 MuJoCo 时跳过。 |
| [`test_airport_pushback.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_airport_pushback.py) | 分阶段推出 | 检查参考方向、初始偏差修正、机尾制动、障碍过滤、换向联锁和翼面让行范围。 |
| [`test_airport_report.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_airport_report.py) | 批次报告与异常 | 验证归档判定、相机同步、旧字段兼容、让行与运动证据，以及超时后清理进程组。 |
| [`test_rtk.py`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/tests/test_rtk.py) | 定位及相关联锁 | 验证杆臂换算、跨午夜、时序与跳变拒绝、报文审计，还覆盖双人让行、独立台架和行为树。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs"></a>

### docs/ · 7 个文件

根层的七篇指南分别回答如何准备、如何运行、如何解释结果。子目录保存不同版本的历史证据及两份专题说明。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`architecture.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/architecture.md) | 总览 | 说明消息、底盘与分阶段机场任务怎样复用引擎、容器和 C++ 求解器，并列出不同结果的校验入口。 |
| [`airport.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/airport.md) | 机场运行 | 准备配套客机资源、启动机场批次、复核报文和阅读报告的操作手册，含连续任务的交叉链接。 |
| [`airport-architecture.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/airport-architecture.md) | 前进牵引闭环 | 详解台架、RTK、Nav2、车组 MPPI、感知与保护。文中关于只前进和分世界运行的限定针对该流程。 |
| [`pushback.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/pushback.md) | 分阶段推出 | 记录 p01 至 p10 的覆盖范围、双向控制、机尾让行、保护条件与历史测量。 |
| [`ackermann.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/ackermann.md) | 底盘专项 | 解释四轮模型、独立转向、drive 测量判定、Nav2 导航和离线回放。 |
| [`simulation.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/simulation.md) | 导航基准 | 介绍 Jazzy 与 Gazebo 镜像、两种控制器、场景选择、日志排查和 CSV 结果比较。 |
| [`integration.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/integration.md) | 协议接入 | 说明独立模拟设备与外部客户端的接线方式、主题、消息格式、MQTT 配置和实验性 Nav2 目标。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-replan-results"></a>

### docs/stand-replan-results/ · 10 个文件

基础运动学版本的七例归档。每个 JSON 保存计划、按步动作与终态。这里的步数没有固定的仿真秒数。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`A12.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-replan-results/A12.json) | ARRIVED · 1 次规划 | 使用简化 A12 障碍，从原点前进至后轴目标 (160, 32, 0)。记录 320 条动作。 |
| [`B07.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-replan-results/B07.json) | ARRIVED · 1 次规划 | 使用 B07 镜像障碍，前进至后轴目标 (160, −32, 0)。记录 320 条动作。 |
| [`blocked.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-replan-results/blocked.json) | BLOCKED · 2 次规划 | 第 30 步加入长墙，替换路线搜索失败后停在原地。记录 31 条动作。 |
| [`crossing.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-replan-results/crossing.json) | ARRIVED · 1 次规划 | 第 30 至 33 步由布尔事件暂停，第 34 步恢复原路线。记录 204 条动作。 |
| [`custom.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-replan-results/custom.json) | ARRIVED · 1 次规划 | 从偏置起点和非零航向接入自定义目标 (190, 40, 0.16 rad)。记录 380 条动作。 |
| [`detour.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-replan-results/detour.json) | ARRIVED · 2 次规划 | 第 30 步加入道路障碍，原计划失效，从停车点改道到 (200, 0)。记录 401 条动作。 |
| [`pedestrian.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-replan-results/pedestrian.json) | ARRIVED · 1 次规划 | 按人员轨迹 ID 让行，中间丢失一次观测仍等待，确认离开才继续。记录 203 条动作。 |
| [`run.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-replan-results/run.txt) | 批次输出 | 逐项列出终态、规划次数和最终后轴位姿，便于与各 JSON 的 final 字段对照。 |
| [`source.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-replan-results/source.txt) | 版本记录 | 标记这组路线结果对应的源码提交 e0cdc898e4a3。 |
| [`tests.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-replan-results/tests.txt) | 测试日志 | 记录该版本运行的回归项和结果，便于追溯算法改动。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-signed-results"></a>

### docs/signed-results/ · 18 个文件

双向运动学版本的 14 例归档，包含基础七例及另外七例。signed 表示路径步长有正负号，和文件签名无关。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`A12.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/A12.json) | ARRIVED · 1 次规划 | 使用简化 A12 障碍，从原点前进至后轴目标 (160, 32, 0)。记录 320 条动作。 |
| [`B07.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/B07.json) | ARRIVED · 1 次规划 | 使用 B07 镜像障碍，前进至后轴目标 (160, −32, 0)。记录 320 条动作。 |
| [`blocked.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/blocked.json) | BLOCKED · 2 次规划 | 第 30 步加入长墙，替换路线搜索失败后停在原地。记录 31 条动作。 |
| [`crossing.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/crossing.json) | ARRIVED · 1 次规划 | 第 30 至 33 步由布尔事件暂停，第 34 步恢复原路线。记录 204 条动作。 |
| [`custom.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/custom.json) | ARRIVED · 1 次规划 | 从偏置起点和非零航向接入自定义目标 (190, 40, 0.16 rad)。记录 380 条动作。 |
| [`detour.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/detour.json) | ARRIVED · 2 次规划 | 第 30 步加入道路障碍，原计划失效，从停车点改道到 (200, 0)。记录 401 条动作。 |
| [`north.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/north.json) | ARRIVED · 1 次规划 | 到达 (80, 100)，终点车机朝向北方，检查 90° 航向变化。记录 724 条动作。 |
| [`offset.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/offset.json) | ARRIVED · 1 次规划 | 保持最终朝向不变，经换向完成 15 m 横移。记录 751 条动作。 |
| [`opposite.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/opposite.json) | ARRIVED · 1 次规划 | 以 π 弧度朝向起步，用换向组合到达 (90, 40, 0)。记录 1512 条动作。 |
| [`pedestrian.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/pedestrian.json) | ARRIVED · 1 次规划 | 按人员轨迹 ID 让行，中间丢失一次观测仍等待，确认离开才继续。记录 203 条动作。 |
| [`reverse.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/reverse.json) | ARRIVED · 1 次规划 | 从 x=150 直线倒至 x=110，检查负步长方向。记录 200 条动作。 |
| [`reverseClosed.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/reverseClosed.json) | BLOCKED · 2 次规划 | 倒车中第 30 步封住目标附近，第二次搜索无可行路径。记录 31 条动作。 |
| [`reverseDetour.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/reverseDetour.json) | ARRIVED · 2 次规划 | 长距离倒车中第 40 步封路，检查重新搜索及多次换向。记录 1363 条动作。 |
| [`shiftDetour.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/shiftDetour.json) | ARRIVED · 2 次规划 | 横移途中第 15 步出现封路，换向改道后到达同一目标。记录 756 条动作。 |
| [`run.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/run.txt) | 批次输出 | 逐项列出终态、规划次数和最终后轴位姿，便于与各 JSON 的 final 字段对照。 |
| [`source.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/source.txt) | 版本记录 | 标记这组路线结果对应的源码提交 6168cc5b69ce。 |
| [`tests.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/tests.txt) | 测试日志 | 记录该版本运行的回归项和结果，便于追溯算法改动。 |
| [`gaps.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/signed-results/gaps.txt) | 封路前后对比 | 记录 detour、shiftDetour、reverseDetour 的换向次数及原计划、替代计划相对封闭区的扫掠间距。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-cycle-results"></a>

### docs/cycle-results/ · 10 个文件

MuJoCo 直道抱轮试验的历史记录，四个场景使用独立 JSON 文件。当前 cycle 命令每次把单次记录命名为 run.json。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`nominal.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/cycle-results/nominal.json) | COMPLETE | 基准任务从相距 8 m 开始，推出 12 m，保存完整七次阶段切换及接触轨迹。 |
| [`short.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/cycle-results/short.json) | COMPLETE | 缩短到 4 m 初始间隔、6 m 推出距离，记录另一组完整作业。 |
| [`jam.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/cycle-results/jam.json) | JAW_FAULT | 右夹爪在合拢时失效，记录无法进入正常举升的故障路径。 |
| [`stuck.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/cycle-results/stuck.json) | JAW_FAULT | 到释放阶段才禁用右夹爪驱动力，记录无法正常松爪的停机状态。 |
| [`model.xml`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/cycle-results/model.xml) | MuJoCo 模型 | 归档直道试验的机体、关节、托架和接触参数，可与 adapters/cycle.py 生成结果对照。 |
| [`index.html`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/cycle-results/index.html) | 已生成回放 | 内嵌基准轨迹的离线演示，可直接查看时序和接触变化。 |
| [`exit.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/cycle-results/exit.txt) | 命令状态 | 前两次成功退出为 0，jam 与 stuck 故障退出为 1，供核对故障处理。 |
| [`source.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/cycle-results/source.txt) | 试验源码版本 | 记录生成直道试验数据的提交标识。 |
| [`replay-source.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/cycle-results/replay-source.txt) | 回放源码版本 | 单独保存生成回放页面的代码版本，便于区分数据与展示改动。 |
| [`tests.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/cycle-results/tests.txt) | 历史测试日志 | 记录当次 Python 回归及理想距离步进下的 MPPI 反馈结果。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo"></a>

### docs/stand-gazebo/ · 10 个文件

连续作业的八例验收和四份调试归档。summary.json 只统计正式八例，a12-load、a12b、north-load、north-stop 用于追溯迭代。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`README.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/README.md) | 连续作业指南 | 说明环境准备、参数、通过条件、八项结果、调试历史及独立复核方法。 |
| [`summary.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/summary.json) | 八例汇总 | 保存实际命令、预期、退出码、观察终态、指标与 passed。stand_report 以它选择套件成员。 |
| [`measurements.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/measurements.json) | 测量明细 | 按场景记录样本数、峰值载荷、停车速度、目标偏差、净空限制部件或故障时刻。 |
| [`source.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/source.txt) | 各次运行版本 | 把正式场景与历史调试目录分别映射到实测时使用的代码提交。 |
| [`packages.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/packages.txt) | 环境快照 | 记录 Gazebo、DART、Ogre2、Mesa、NumPy 与 OpenCV 的实测包版本。 |
| [`tests.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/tests.txt) | 主机测试日志 | 保存当时主机侧 Python 回归的覆盖项和运行结果。 |
| [`archive-tests.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/archive-tests.txt) | 归档复核 | 保存仿真容器内对原始记录、图像、改道和控制输出的专项检查日志。 |
| [`rtk-tests.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/rtk-tests.txt) | 定位专项 | 保存 RTK 报文与时序检查以及相关任务联锁的测试结果。 |
| [`kinematic.txt`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/kinematic.txt) | 运动学对照 | 列出 14 个 route 用例的终态、计划次数和终点，独立于八项物理验收。 |
| [`legacy-sdf.sha256`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/legacy-sdf.sha256) | 模型摘要 | 记录 A12、B07、p01、p05 四个旧入口模型的 SDF 摘要，用于检查共用车轮代码改动的影响。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-detour"></a>

### docs/stand-gazebo/detour/ · 9 个文件

正式验收 · 人员让行与封路改道 · COMPLETE。目标 (−95, −35, 45°)。先等地勤通过，再因持续封路从停稳位置换路。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/detour/request.json) | 人员让行与封路改道 · 输入 | 记录人员让行与封路改道的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/detour/stand.sdf) | Gazebo 世界 | 保存人员让行与封路改道使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/detour/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/detour/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`worker.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/detour/worker.json) | 地勤检测记录 | 保留高分检测框、采样时刻、传感器位姿和激光距离，可与 worker.png 一起复算。 |
| [`worker.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/detour/worker.png) | 机尾 RGB 图像 | 保存检测地勤时的原始图，供分类和可视化复核。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/detour/run.json.gz) | COMPLETE · 1,015 帧 | 人员让行与封路改道的压缩轨迹，含 2 次规划记录。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/detour/metrics.json) | COMPLETE · 指标 | 作业历时 203.3 s，后轴误差 1.36 cm，峰值载荷 57.11 kN。另含封路前后间距。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/detour/server.log) | 控制日志 | 按时间列出人员让行与封路改道的阶段、测量和最终结果，配合轨迹定位动作切换。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-mirror"></a>

### docs/stand-gazebo/mirror/ · 7 个文件

正式验收 · 镜像目标 · COMPLETE。初始间隔 4 m，目标 (−78, 20, −30°)，检查另一侧接入。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/mirror/request.json) | 镜像目标 · 输入 | 记录镜像目标的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/mirror/stand.sdf) | Gazebo 世界 | 保存镜像目标使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/mirror/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/mirror/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/mirror/run.json.gz) | COMPLETE · 630 帧 | 镜像目标的压缩轨迹，含 1 次规划记录。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/mirror/metrics.json) | COMPLETE · 指标 | 作业历时 126.3 s，后轴误差 2.96 cm，峰值载荷 44.29 kN。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/mirror/server.log) | 控制日志 | 按时间列出镜像目标的阶段、测量和最终结果，配合轨迹定位动作切换。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-north90"></a>

### docs/stand-gazebo/north90/ · 7 个文件

正式验收 · 直角转弯 · COMPLETE。目标 (80, 100, 90°)，在同向弯道路段提前减速并完成撤离。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north90/request.json) | 直角转弯 · 输入 | 记录直角转弯的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north90/stand.sdf) | Gazebo 世界 | 保存直角转弯使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north90/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north90/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north90/run.json.gz) | COMPLETE · 1,227 帧 | 直角转弯的压缩轨迹，含 1 次规划记录。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north90/metrics.json) | COMPLETE · 指标 | 作业历时 245.7 s，后轴误差 24.35 cm，峰值载荷 37.77 kN。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north90/server.log) | 控制日志 | 按时间列出直角转弯的阶段、测量和最终结果，配合轨迹定位动作切换。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-a12"></a>

### docs/stand-gazebo/a12/ · 7 个文件

正式验收 · 简化 A12 入位 · COMPLETE。使用八个矩形障碍，目标 (160, 32, 0°)。这里的 A12 是终点。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12/request.json) | 简化 A12 入位 · 输入 | 记录简化 A12 入位的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12/stand.sdf) | Gazebo 世界 | 保存简化 A12 入位使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12/run.json.gz) | COMPLETE · 1,387 帧 | 简化 A12 入位的压缩轨迹，含 1 次规划记录。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12/metrics.json) | COMPLETE · 指标 | 作业历时 277.7 s，后轴误差 23.41 cm，峰值载荷 37.77 kN。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12/server.log) | 控制日志 | 按时间列出简化 A12 入位的阶段、测量和最终结果，配合轨迹定位动作切换。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-blocked"></a>

### docs/stand-gazebo/blocked/ · 7 个文件

正式验收 · 途中堵死 · BLOCKED。障碍覆盖目标，第二次搜索无解，保持夹持停稳。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/blocked/request.json) | 途中堵死 · 输入 | 记录途中堵死的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/blocked/stand.sdf) | Gazebo 世界 | 保存途中堵死使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/blocked/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/blocked/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/blocked/run.json.gz) | BLOCKED · 175 帧 | 途中堵死的压缩轨迹，含 2 次规划记录，第二次没有可行步序列。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/blocked/metrics.json) | BLOCKED · 指标 | 记录 BLOCKED 锁停原因和 stopped 标志，用于核对保护是否生效。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/blocked/server.log) | 控制日志 | 按时间列出途中堵死的阶段、测量和最终结果，配合轨迹定位首次锁停。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-camera"></a>

### docs/stand-gazebo/camera/ · 7 个文件

正式验收 · 尾部图像故障 · SENSOR。blind 丢弃 RGB 回调，记录传感器失效锁停。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/camera/request.json) | 尾部图像故障 · 输入 | 记录尾部图像故障的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/camera/stand.sdf) | Gazebo 世界 | 保存尾部图像故障使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/camera/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/camera/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/camera/run.json.gz) | SENSOR · 150 帧 | 尾部图像故障的压缩轨迹，含 1 次规划记录。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/camera/metrics.json) | SENSOR · 指标 | 记录 SENSOR 锁停原因和 stopped 标志，用于核对保护是否生效。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/camera/server.log) | 控制日志 | 按时间列出尾部图像故障的阶段、测量和最终结果，配合轨迹定位首次锁停。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-position"></a>

### docs/stand-gazebo/position/ · 7 个文件

正式验收 · 定位故障 · RTK。rtk 注入非固定解，记录定位失效锁停。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/position/request.json) | 定位故障 · 输入 | 记录定位故障的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/position/stand.sdf) | Gazebo 世界 | 保存定位故障使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/position/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/position/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/position/run.json.gz) | RTK · 150 帧 | 定位故障的压缩轨迹，含 1 次规划记录。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/position/metrics.json) | RTK · 指标 | 记录 RTK 锁停原因和 stopped 标志，用于核对保护是否生效。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/position/server.log) | 控制日志 | 按时间列出定位故障的阶段、测量和最终结果，配合轨迹定位首次锁停。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-no-tag"></a>

### docs/stand-gazebo/no_tag/ · 6 个文件

正式验收 · 缺少标记 · VISION。marker 移除绿色定位板，接近首帧触发视觉锁停。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/no_tag/request.json) | 缺少标记 · 输入 | 记录缺少标记的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/no_tag/stand.sdf) | Gazebo 世界 | 保存缺少标记使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/no_tag/approach.png) | 接近图像 | 首帧缺少对接标记，可与正常场景的绿色定位板对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/no_tag/run.json.gz) | VISION · 1 帧 | 缺少标记的压缩轨迹，含 0 次规划记录。未进入夹持。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/no_tag/metrics.json) | VISION · 指标 | 记录 VISION 锁停原因和 stopped 标志，用于核对保护是否生效。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/no_tag/server.log) | 控制日志 | 按时间列出缺少标记的阶段、测量和最终结果，配合轨迹定位首次锁停。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-a12-load"></a>

### docs/stand-gazebo/a12-load/ · 7 个文件

历史调试 · A12 过载初版 · LOAD。急弯减速时载荷超过阈值，保留首轮失败过程。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12-load/request.json) | A12 过载初版 · 输入 | 记录A12 过载初版的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12-load/stand.sdf) | Gazebo 世界 | 保存A12 过载初版使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12-load/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12-load/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12-load/run.json.gz) | LOAD · 185 帧 | A12 过载初版的压缩轨迹，含 1 次规划记录。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12-load/metrics.json) | LOAD · 指标 | 记录 LOAD 锁停原因和 stopped 标志，用于核对保护是否生效。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12-load/server.log) | 控制日志 | 按时间列出A12 过载初版的阶段、测量和最终结果，配合轨迹定位首次锁停。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-a12b"></a>

### docs/stand-gazebo/a12b/ · 7 个文件

历史调试 · A12 中间复测 · COMPLETE。提前按计划铰接角降速，记录同一请求的改进结果，供比较控制策略。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12b/request.json) | A12 中间复测 · 输入 | 记录A12 中间复测的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12b/stand.sdf) | Gazebo 世界 | 保存A12 中间复测使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12b/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12b/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12b/run.json.gz) | COMPLETE · 1,053 帧 | A12 中间复测的压缩轨迹，含 1 次规划记录。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12b/metrics.json) | COMPLETE · 指标 | 作业历时 210.9 s，后轴误差 2.84 cm，峰值载荷 49.98 kN。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/a12b/server.log) | 控制日志 | 按时间列出A12 中间复测的阶段、测量和最终结果，配合轨迹定位动作切换。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-north-load"></a>

### docs/stand-gazebo/north-load/ · 7 个文件

历史调试 · 直角转弯过载 · LOAD。初版在第二次进弯减速时触发载荷保护。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-load/request.json) | 直角转弯过载 · 输入 | 记录直角转弯过载的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-load/stand.sdf) | Gazebo 世界 | 保存直角转弯过载使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-load/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-load/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-load/run.json.gz) | LOAD · 587 帧 | 直角转弯过载的压缩轨迹，含 1 次规划记录。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-load/metrics.json) | LOAD · 指标 | 记录 LOAD 锁停原因和 stopped 标志，用于核对保护是否生效。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-load/server.log) | 控制日志 | 按时间列出直角转弯过载的阶段、测量和最终结果，配合轨迹定位首次锁停。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-stand-gazebo-north-stop"></a>

### docs/stand-gazebo/north-stop/ · 7 个文件

历史调试 · 直角入位停车过载 · LOAD。按整段限速已能通过两个弯，终点停车时仍触发载荷保护。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-stop/request.json) | 直角入位停车过载 · 输入 | 记录直角入位停车过载的原始目标、间距、障碍、横穿与故障参数，作为验收依据。 |
| [`stand.sdf`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-stop/stand.sdf) | Gazebo 世界 | 保存直角入位停车过载使用的实体、物理插件、关节和传感器配置。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-stop/approach.png) | 接近图像 | 保存对接相机的首帧，用来检查初始间距与标记识别。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-stop/aligned.png) | 对准图像 | 保存合拢夹爪之前的视觉对准结果，可与本目录 approach.png 对照。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-stop/run.json.gz) | LOAD · 1,045 帧 | 直角入位停车过载的压缩轨迹，含 1 次规划记录。可复查控制指令、定位与轮胎接触。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-stop/metrics.json) | LOAD · 指标 | 记录 LOAD 锁停原因和 stopped 标志，用于核对保护是否生效。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/stand-gazebo/north-stop/server.log) | 控制日志 | 按时间列出直角入位停车过载的阶段、测量和最终结果，配合轨迹定位首次锁停。 |

[返回索引](#files) · [回到开头](#top)

<a id="dir-docs-apron-demo"></a>

### docs/apron-demo/ · 55 个文件

A12 廊桥出发至 B15 交接点的单次机坪任务。下列 41 张 gazebo 图片来自固定观察相机。阶段由同一时刻的控制帧确定，后半程车辆可能已离开视野。首图实际时刻为 0.01 s，文件名保留一位小数。

| 文件 | 关键符号或用途 | 职责与关联 |
|---|---|---|
| [`README.md`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/README.md) | A12 到 B15 | 描述机坪、任务时间线、历史结果、运行依赖和三维回放、短片的生成方式。 |
| [`request.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/request.json) | 输入 | 固定目标、初始 6 m 间距、单人横穿、持续封路和 23 个机坪占用矩形。 |
| [`world.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/world.json) | 世界文件清单 | 保存当时生成的 SDF 和网格的 SHA-256 摘要。准备模型后可重建并逐文件比对。 |
| [`run.json.gz`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/run.json.gz) | COMPLETE · 1,015 帧 | 保存两次规划、逐帧车机姿态、轮组、接触、地勤和观察图文件名。三维回放与验收都依赖它。 |
| [`metrics.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/metrics.json) | 验收指标 | 保存 203.3 s 的作业结果，包括后轴误差、载荷、人员等待、封路前后净空和实际最小间距。 |
| [`server.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/server.log) | 运行日志 | 记录阶段、两次 PLAN 的时刻与方向序列以及最终 RESULT。 |
| [`approach.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/approach.png) | 接近相机 | 起始位置的对接图像，用于读取绿色标记和距离。 |
| [`aligned.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/aligned.png) | 对准相机 | 合拢前的标记近景，可与接近首帧对照。 |
| [`worker.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/worker.png) | 机尾相机 | 地勤横穿时保留的 RGB 样本，和同名 JSON 配对。 |
| [`worker.json`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/worker.json) | 地勤检测证据 | 记录样本时间、检测框与得分、传感器位姿和激光扫描，供回放叠加及离线复核。 |
| [`views.jpg`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/views.jpg) | 分镜拼图 | 把依据实测轨迹重建的 15 个三维镜头排在一张图中，用于快速了解作业全过程。 |
| [`tests-host.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/tests-host.log) | 主机记录 | 记录归档制作时的主机测试、通过项和跳过项。 |
| [`tests-gazebo.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/tests-gazebo.log) | 仿真容器记录 | 记录带 OpenCV 的环境内对连续作业归档的补充检查，与主机日志有重复项。 |
| [`tests-viewer.log`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/tests-viewer.log) | 浏览器记录 | 记录回放启动、视角与时间切换、固定相机显示和窄屏溢出检查。 |
| [`gazebo-0000.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0000.0.png) | 0.01 s · APPROACH | 固定相机原图，对应任务记录中的对位接近阶段。 |
| [`gazebo-0005.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0005.0.png) | 5 s · APPROACH | 固定相机原图，对应任务记录中的对位接近阶段。 |
| [`gazebo-0010.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0010.0.png) | 10 s · APPROACH | 固定相机原图，对应任务记录中的对位接近阶段。 |
| [`gazebo-0015.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0015.0.png) | 15 s · CLAMP | 固定相机原图，对应任务记录中的夹爪合拢阶段。 |
| [`gazebo-0020.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0020.0.png) | 20 s · LIFT | 固定相机原图，对应任务记录中的举升前轮阶段。 |
| [`gazebo-0025.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0025.0.png) | 25 s · LIFT | 固定相机原图，对应任务记录中的举升前轮阶段。 |
| [`gazebo-0030.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0030.0.png) | 30 s · PUSH | 固定相机原图，对应任务记录中的等待地勤通过，保持停车阶段。 |
| [`gazebo-0035.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0035.0.png) | 35 s · PUSH | 固定相机原图，对应任务记录中的等待地勤通过，保持停车阶段。 |
| [`gazebo-0040.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0040.0.png) | 40 s · PUSH | 固定相机原图，对应任务记录中的等待地勤通过，保持停车阶段。 |
| [`gazebo-0045.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0045.0.png) | 45 s · PUSH | 固定相机原图，对应任务记录中的等待地勤通过，保持停车阶段。 |
| [`gazebo-0050.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0050.0.png) | 50 s · PUSH | 固定相机原图，对应任务记录中的等待地勤通过，保持停车阶段。 |
| [`gazebo-0055.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0055.0.png) | 55 s · PUSH | 固定相机原图，对应任务记录中的地勤通过后沿第一条路线继续倒车阶段。 |
| [`gazebo-0060.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0060.0.png) | 60 s · PUSH | 固定相机原图，对应任务记录中的封路改道后执行第二条路线的前进段阶段。 |
| [`gazebo-0065.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0065.0.png) | 65 s · PUSH | 固定相机原图，对应任务记录中的封路改道后执行第二条路线的前进段阶段。 |
| [`gazebo-0070.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0070.0.png) | 70 s · PUSH | 固定相机原图，对应任务记录中的封路改道后执行第二条路线的前进段阶段。 |
| [`gazebo-0075.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0075.0.png) | 75 s · PUSH | 固定相机原图，对应任务记录中的封路改道后执行第二条路线的前进段阶段。 |
| [`gazebo-0080.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0080.0.png) | 80 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0085.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0085.0.png) | 85 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0090.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0090.0.png) | 90 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0095.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0095.0.png) | 95 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0100.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0100.0.png) | 100 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0105.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0105.0.png) | 105 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0110.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0110.0.png) | 110 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0115.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0115.0.png) | 115 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0120.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0120.0.png) | 120 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0125.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0125.0.png) | 125 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0130.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0130.0.png) | 130 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0135.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0135.0.png) | 135 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0140.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0140.0.png) | 140 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0145.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0145.0.png) | 145 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0150.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0150.0.png) | 150 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0155.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0155.0.png) | 155 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0160.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0160.0.png) | 160 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0165.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0165.0.png) | 165 s · PUSH | 固定相机原图，对应任务记录中的换向后沿第二条路线倒车入位阶段。 |
| [`gazebo-0170.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0170.0.png) | 170 s · LOWER | 固定相机原图，对应任务记录中的放下前轮阶段。 |
| [`gazebo-0175.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0175.0.png) | 175 s · LOWER | 固定相机原图，对应任务记录中的放下前轮阶段。 |
| [`gazebo-0180.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0180.0.png) | 180 s · LOWER | 固定相机原图，对应任务记录中的放下前轮阶段。 |
| [`gazebo-0185.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0185.0.png) | 185 s · LOWER | 固定相机原图，对应任务记录中的放下前轮阶段。 |
| [`gazebo-0190.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0190.0.png) | 190 s · OPEN | 固定相机原图，对应任务记录中的松开夹爪阶段。 |
| [`gazebo-0195.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0195.0.png) | 195 s · RETREAT | 固定相机原图，对应任务记录中的牵引车撤离阶段。 |
| [`gazebo-0200.0.png`](https://github.com/xingyuejiancheng/robot_auto_test/blob/34842986712d408f7bb97853eccf40763f4a7955cfcf23f7697d7fbe7a218f95/docs/apron-demo/gazebo-0200.0.png) | 200 s · RETREAT | 固定相机原图，对应任务记录中的牵引车撤离阶段。 |

[返回索引](#files) · [回到开头](#top)
