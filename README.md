# Robot Scenario Regression

用同一份 JSON 场景复测 ROS 2 和 MQTT 设备，在 CI 中按车型和版本分组执行。Node.js 24 管理步骤、超时、断言和证据，Python 负责通信。项目采用 [MIT](LICENSE) 许可，示例均使用合成数据。

## 机场无杆牵引

[从 RWY 09 到 A12 / B07 的运行与验收](docs/airport.md) · [分层设计与数据流](docs/airport-architecture.md) · [仿真、实车传感器接入与调参](docs/airport-migration.md)

在关闭跑道上将飞机牵引至 A12 或 B07。Gazebo 台架验证抱轮举升，双天线 RTK 仿真报文提供牵引车定位。Nav2 NavigateToPose 调用机场规划插件和车组 MPPI，预测机身航向、机轮偏角、载荷及翼尖扫掠。激光与 RGB 联合跟踪两名地勤人员。七组回归覆盖到位、双人让行、封路、偏角、过载、相机丢帧和 RTK 浮点解。每批输出三维回放、原始报文和 JUnit。实车入口支持 RTK、激光、相机、轮速、铰接角、载荷的只读联调与录包回放，驾驶和抱轮执行仅供仿真。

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

## 五分钟跑通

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

## 开发与范围

[贡献及测试](CONTRIBUTING.md) · [设计调研](RESEARCH.md) · [CI](.github/workflows/verify.yml)

当前内置模型验证消息和任务状态，无法评估真实运动安全性。Nav2 容器仿真单独运行，默认 CI 验证通信和控制算法。后续计划包括轨迹与碰撞指标、基线对比、更多设备协议和资源调度。历史 [v0.1 流水线](https://github.com/xingyuejiancheng/robot_auto_test/actions/runs/50777493376) 仅对应旧实现。
