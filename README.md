# TowLab · 机器人仿真与回归测试

一台机场牵引车带着飞机绕过新出现的障碍。**它是否先停稳再换路线？机翼有没有越过净距限制？采样中断时，还能给出通过结论吗？** TowLab 把运行轨迹、事件和断言放在同一条时间轴上，可以回到任意一帧复核。

[下载 90 秒演示视频](docs/media/towlab.mp4?raw=true) · [下载离线交互报告](examples/towlab.html?raw=true) · [运行指南](docs/workbench.md) · [规划器](docs/freeplan.md) · [故障复现](docs/exploration.md)

[![停车后重规划。左侧为车组和路径，右侧为当前帧及关键事件，底部为速度曲线](docs/media/towlab.png)](docs/media/towlab.mp4?raw=true)

## 用一分钟复核一次停车

下载上方 HTML 报告后用浏览器打开，无需安装依赖。点击右侧的“已停稳”和下一条“生成第 2 条路径”，检查两帧速度，再点场景标题切换到“采样丢失”。要修改参数和重跑，下载仓库后在根目录启动工作台。需要 Python 3.10+，无需 ROS 2、Docker 或外部服务。

```sh
python3 -m workbench
```

Windows 可双击 `start.cmd`，Linux 和 macOS 可运行 `./start.sh`。启动器会打开本机页面。使用 `python3 -m workbench --check` 可直接复核下表。

| 随附记录 | 要验证的条件 | 本次结果 |
|---|---|---|
| 常规牵引 | 以指定位置、航向到达且停稳 | 通过。行驶 187.15 m |
| 途中加障 | 停稳后切换路线，车组扫掠保持净距 | 通过。16.5 s 检出障碍，18.5 s 停稳，19.5 s 切换，最小净距下界 4.60 m |
| 道路封闭 | 找不到可行绕行路径时受阻停车 | 通过。行驶 33 m 后停稳，保留阻断事件 |
| 采样丢失 | 即使终点符合要求，最大采样间隔也不得超过 2 s | **未通过**。合成记录缺 3 帧，间隔达到 4 s |

前三条来自离线运动学仿真。最后一条用于检验工具能否发现损坏的记录。完整的测试批次要求它准确触发“采样连续”失败。

## 从故障到回归用例

一次种子为 42 的扰动试验暴露了制动末段的问题。车速已降到约 0.04 m/s，仿真仍推进近半米，两帧间隔达到 **25.17 秒**。缩小用例后，按剩余制动距离截短最后一步，同一用例的最大间隔降至 **1.00 秒**，验收上限仍为 2 秒。[复现过程](docs/exploration.md) · [对应测试](tests/test_freeplan.py)

```mermaid
flowchart TD
  A["场景参数与验收条件"] --> B["离线牵引仿真"]
  C["参数扰动与反例简化"] --> B
  B --> D["按采样帧复算断言"]
  E["只读遥测或合成记录"] --> D
  D --> F["轨迹回放与历史对比"]
  D --> G["JSON、JUnit 与离线报告"]
  D -->|保留相同失败组合| C
```

- **设计场景**　输入起终点位置与航向，添加静态障碍和途中出现的障碍。规划器检查车身、机翼等七部分的扫掠范围，尝试在停车后绕行。[模型与搜索限制](docs/freeplan.md)
- **查找问题**　批量改变姿态、间距和障碍时机，保存首个反例，尝试移除无关条件。默认使用规则诊断，可选本机模型提出复测建议。[操作示例](docs/exploration.md)
- **持续验证**　`python3 -m workbench.regress` 生成逐场景 JSON、JUnit 和可离线查看的 HTML。安装 Node.js 24 后加 `--messages`，可一并校验四个本地消息会话。[接入自定义清单与单向遥测](docs/workbench.md)

自定义位姿规划目前只覆盖前进牵引与途中新增的静止障碍，搜索有预算上限。它和下方 Gazebo / Nav2 闭环使用不同入口。仿真结果不能证明实车制动、感知或安全性能。工作台不发设备控制命令。

## ROS 2、Gazebo 与消息回归

仓库还提供机场牵引与推出、差速和阿克曼底盘、ROS 2 / MQTT 消息回归及按车型版本组织的 CI 测试。项目标识为 `robot-simulation-regression`，沿用 [robot_auto_test](https://github.com/xingyuejiancheng/robot_auto_test) 仓库和 [MIT](LICENSE) 许可。

| 想验证什么 | 从哪里开始 | 主要证据 |
|---|---|---|
| 牵引飞机能否到位、遇到地勤是否让行、故障时是否锁停 | [机场运行与验收](docs/airport.md) · [算法和数据流](docs/airport-architecture.md) | 三维回放、传感器记录、逐帧状态和 JUnit |
| 车辆转角、轮速和实际运动是否一致 | [阿克曼底盘](docs/ackermann.md) | 关节数据和俯视回放 |
| 两种 MPPI 的轨迹、耗时和终点误差 | [Nav2 基准](docs/simulation.md) | 会话报告和 CSV 对比 |
| 一组指令能否在多种设备和版本上一致执行 | [本地演示](#本地消息回归) · [协议接入](docs/integration.md) · [车型回归](#车型回归) | 请求、回执和断言明细 |

[总体架构、入口与证据格式](docs/architecture.md) · [贡献与验证](CONTRIBUTING.md) · [CI](.github/workflows/verify.yml)

**使用边界**　机场、车辆和地勤数据均为仿真设定。机场接收机检查接口只读，牵引控制仅供仿真。通用运行器的 `external` 模式会向指定设备发送命令，需要隔离环境和独立安全措施。

## 机场无杆牵引

[飞机推出与双向作业](docs/pushback.md)新增十个 Gazebo 场景，覆盖左右 90° 转弯、机尾让行、折叠保护和停稳换向。使用 `airport pushback` 运行新场景，`airport all` 运行全部 17 组。

在关闭跑道上将飞机牵引至 A12 或 B07。Gazebo 台架验证抱轮举升，双天线 RTK 仿真报文提供牵引车定位。Nav2 NavigateToPose 调用机场规划插件和车组 MPPI，预测机身航向、机轮偏角、载荷及翼尖扫掠。激光与 RGB 联合跟踪两名地勤人员。七组回归覆盖到位、双人让行、封路、偏角、过载、相机丢帧和 RTK 浮点解。每批输出三维回放、原始报文和 JUnit。

从仓库根目录执行。先按[准备步骤](docs/airport.md#准备和运行)校验配套客机模型，再构建镜像。需要 Docker Compose v2 和 Python 3.10+。

```sh
python3 -m simulation.airport.assets
docker compose -f simulation/compose.yaml build nav
docker compose -f simulation/compose.yaml run --rm nav airport crossing load
```

打开本次输出的 `results/airport.*/index.html`。[交互回放](docs/airport.md#交互回放与排查)支持逐帧查看转向、速度、间距与传感器状态，点击事件或曲线定位，跨场景对比并导出 CSV。先看 `crossing` 中两名地勤依次离开时的车速，再看 `load` 中的预警和锁停。后者预期终态为 `LOAD`，按预期停车也可通过验收。省略 `crossing load` 运行全部七组。改动源码或模型后请重新构建镜像。

## 四轮阿克曼底盘

[四轮模型、仿真与验收说明](docs/ackermann.md)。Gazebo 原生转向系统驱动两只后轮、两只前轮独立转向。先做底盘几何测试，再由 Nav2 控制车辆，比较轮式里程计、地图定位和世界位姿。

```sh
docker compose -f simulation/compose.yaml build nav
docker compose -f simulation/compose.yaml run --rm nav ackermann drive
docker compose -f simulation/compose.yaml run --rm nav ackermann bicycle turn
```

## Gazebo 导航回归

[运行容器和比较两种 MPPI 控制器](docs/simulation.md)。在无界面 Gazebo 中启动 Nav2，验证仿真时间、控制器、运动轨迹与终点误差。使用官方控制器或本仓库的 C++ 单轨模型插件。

```sh
docker compose -f simulation/compose.yaml build nav
docker compose -f simulation/compose.yaml run --rm nav bicycle navigation
```

## 本地消息回归

只需 Node.js 24，无需安装 npm 依赖。在仓库根目录执行以下命令。

```sh
dir=$(node run.mjs demo scenarios/lifecycle.json)
node verify-report.mjs "$dir" demo scenarios/lifecycle.json
echo "$dir/index.html"
```

预期输出为 `Verified 4 sessions and 24 responses`。打开 index.html 可以逐组查看事件时间和断言。四个本地子进程各执行一次启动、重复启动拒绝、暂停、恢复、取消和状态查询。demo 不连接网络。也可直接校验[随附的单步报告](examples/demo/)。

```sh
node verify-report.mjs examples/demo demo case.json
```

### 验证失败路径

复制 [case.json](case.json)，将 request.route 改为 unknown-route，保留期望 accepted。执行 `node run.mjs demo bad.json` 应返回 1。输出目录中的详细报告会展示实际值 rejected。报告校验命令仅对全通过且一致的证据返回 0。

## 选择运行方式

| 模式 | 设备 | 依赖 |
|---|---|---|
| demo | 本地独立模拟进程 | Node.js 24 |
| transport | 每个槽位启动独立的消息级设备模型 | Docker Compose，ROS 2 Jazzy 和 Mosquitto |
| external | 仅运行一个客户端，连接已有设备 | Python 3 与对应协议依赖 |

### 真实协议与模拟设备

```sh
docker compose up -d --wait broker
docker compose build runner
docker compose run --rm -T runner node run.mjs transport scenarios/lifecycle.json
docker compose down
```

容器输出 /project/results/UUID，宿主机对应 results/UUID。用 `node verify-report.mjs results/UUID transport scenarios/lifecycle.json` 检查。ROS 2 使用 DDS domain 31、33，MQTT 共享 broker，各槽位使用独立 Topic。Compose 的匿名 broker 未发布宿主机端口，仅用于隔离测试。

### 接入自己的设备

先阅读[外部接入与导航仿真](docs/integration.md)。external 会真实发送命令，只在隔离环境及已授权的目标上使用。支持 MQTT JSON、ROS 2 std_msgs/String JSON 和实验性 Nav2 NavigateToPose。自定义消息需自行转换。

```sh
node run.mjs external scenarios/lifecycle.json examples/mqtt.json
node run.mjs external scenarios/lifecycle.json examples/ros2.json
```

## 车型回归

[目录](assets/catalog.json)定义 release 和 legacy 计划。车型资产决定下发路径，模拟器独立维护允许的路径。每组共享一次环境，首个失败终止后续步骤。

```sh
export FLEET_PLAN=legacy RESULTS_DIR=results/legacy
node fleet.mjs plan
node fleet.mjs group mobile-ros demo
node fleet.mjs group station-mqtt demo
node fleet.mjs merge "$RESULTS_DIR" demo
unset FLEET_PLAN RESULTS_DIR
```

release 使用 Trailbot 2.0 和 Dockbot 1.1，legacy 使用两个 1.0 版本。每次运行请使用新的目录。CI 的 transport 分组还要求 FLEET_JOB 为「运行前缀:组名」，合并时传入 FLEET_JOB_PREFIX。SOURCE_REVISION 可绑定源码提交。缺失、额外、混用计划或校验失败的组都会使合并失败，仍生成汇总。

## 场景和报告

- 单步见 [case.json](case.json)，多步见 [lifecycle.json](scenarios/lifecycle.json)。id 唯一，timeoutMs 为 1 到 600000 的整数，可在步骤覆盖。request.command 必填，requestId 由引擎分配。
- expected 按字段精确比较，至少一个字段。limits 按字段校验数值上限，缺失和非数值均失败。步骤依次执行，等待与请求 ID 对应的回执。每步仅消费一条匹配回执，其他消息记录为 ignored。
- 每次运行产生 summary.json、原始场景、槽位详情、index.html 和 junit.xml。JUnit 每个会话一条记录。PASS 表示全通过，FAIL 表示断言不符，BLOCKED 表示环境未就绪，TIMEOUT 表示超时，ERROR 表示执行或证据异常。
- 证据校验重算断言并核对事件顺序、请求、响应、进程结果和配置。建议传入仓库原始场景及外部配置进行比对。报告没有数字签名，不能证明来源真实性。日志可能含设备数据，分享前请审查。

## 如何判断验证范围

默认 [CI](.github/workflows/verify.yml) 覆盖程序测试、控制算法、模拟设备通信和车型矩阵。完整 Gazebo 场景需要单独执行。每次运行保留对应的场景、版本和报告，按[证据说明](docs/architecture.md#如何复核结果)选择校验工具。设计背景见[多车型回归调研](RESEARCH.md)。
