# Scenario Regression

用一份场景定义验证两种设备接口。两个合成设备收到启动请求后按相同规则返回回执，运行器匹配请求 ID，并比较预期和实际字段。项目从零实现，示例数据均为合成数据。

## 架构目标

本项目探索一种面向机器人回归的执行架构。场景定义描述需要验证的行为，运行器负责环境与任务编排，传输适配器负责与设备通信，证据层记录执行条件和结果。这样可以在加入车型、接口或环境时复用验证逻辑，并保留对执行来源的核查能力。

[现有框架调研与设计取舍](RESEARCH.md)

```mermaid
flowchart LR
  P[发布回归计划] --> A[按车型和版本解析资产包]
  A --> M[Actions 矩阵调度]
  M --> R[Runner A: Trailbot ROS 2 会话]
  M --> Q[Runner B: Dockbot MQTT 会话]
  R --> RC[接受与拒绝用例]
  Q --> QC[接受与拒绝用例]
  RC --> E[组报告与运行证据]
  QC --> E
  E --> S[校验版本、环境和证据并汇总]
```

发布计划选择 Trailbot 2.0 与 Dockbot 1.1。其他版本包可独立维护。每组启动一次消息级设备仿真会话，顺序执行成功和拒绝用例。工作流把两个组分配给独立的 GitHub-hosted runner，再在汇总作业核对源码提交、资产包摘要、会话和用例结果。

在本地可用模拟传输核对计划和汇总格式：

```sh
node fleet.mjs plan
node fleet.mjs group mobile-ros demo
node fleet.mjs group station-mqtt demo
node fleet.mjs merge fleet-results demo
```

## 完整回归实测

[GitHub Actions 第 7 次运行](https://github.com/xingyuejiancheng/robot_auto_test/actions/runs/50777050234) 的真实传输汇总通过。被测提交为 `52e8cb18d5ce`，资产目录索引 SHA-256 为 `50221bfeaee2a9c0079d3e3432763302866fd4115a0bb2f853d1aa8ed627fd46`。

| 车型资产 | 矩阵作业 | 环境启动 | 通过用例 |
| --- | --- | ---: | --- |
| Trailbot 2.0 | mobile-ros · ROS 2 Jazzy | 1 | 启动接受、未知路径拒绝 |
| Dockbot 1.1 | station-mqtt · MQTT/Mosquitto | 1 | 启动接受、未知路径拒绝 |

汇总结果为 **2 个矩阵作业、2 次环境启动、4 条通过用例**。组报告包含资产包路径和摘要、运行和作业标识、环境会话、请求与回执。完整报告见 [verified-fleet-report](https://github.com/xingyuejiancheng/robot_auto_test/actions/runs/50777050234/artifacts/17427239030)。两个作业报告了相同主机名。此结果验证独立矩阵作业间的分发与归集，物理主机身份未作证明。

## 单 runner 四路传输验证

[GitHub Actions 第 3 次运行](https://github.com/xingyuejiancheng/robot_auto_test/actions/runs/50774522074) 通过，验证提交为 `8d15f7a6f71e`。

- ROS 2 Jazzy 两路，DDS domain 为 31 和 33。MQTT 两路，通过同一个 Mosquitto broker 使用独立 Topic 前缀。
- 四路执行时间重叠，各自使用唯一请求 ID，回执对应正确，配置断言全部通过。
- 校验器确认被测提交、用例 SHA-256、步骤事件、断言和独立报告一致。完整证据见该运行的 `regression-results` 产物。

## 本地演示

需要 Node.js 24。在项目目录执行：

```sh
node run.mjs demo
```

演示模式使用独立的本地设备进程模拟两种接口，适合快速验证执行、断言和报告。它不启动 ROS 2 或 MQTT broker。

## ROS 2 和 MQTT 实际传输

需要 Docker 和 Docker Compose。首次执行需要拉取镜像与安装依赖。

```sh
docker compose up -d --wait broker
docker compose run --build --rm runner
docker compose down
```

ROS 2 使用 Jazzy 和两个 rclpy 节点模拟设备命令与回执。MQTT 使用 Mosquitto broker，测试端与设备端分别建立连接。Compose 内的 broker 未发布宿主机端口，仅供演示使用。

运行器输出结果目录后可执行 `node verify-report.mjs results/<run-id> transport`。校验器检查四个槽位的运行时间重叠、独立的请求 ID 和命名空间、两路 ROS 2 的 DDS domain 配置，以及用例摘要、断言、事件和独立报告的一致性。GitHub Actions 同样执行这项检查并保留结果。

## 随附演示

[演示结果](examples/demo/) 是本地 `demo` 模式的真实输出，覆盖同一用例四路并行执行。它记录了本地进程模拟的结果，ROS 2 和 MQTT 实际传输由上面的 Compose 流程验证。

```sh
node verify-report.mjs examples/demo demo
```

## 看结果

- **用例复用**。`case.json` 定义输入、预期字段和超时。两种传输共用它，设备根据收到的请求决定回执，运行器独立完成判定。
- **并行隔离**。每次并发启动四个子进程，每种传输各两路。ROS 2 槽位拥有不同 DDS domain，每次运行的 Topic 路径也不同。MQTT 使用本次运行 UUID 与槽位组成的 Topic 前缀，共享 broker 时仍能区分消息。结果目录以运行 UUID 隔离。
- **结果追溯**。标准输出打印 `results/<run-id>`。目录包含原始用例、`summary.json` 以及四份槽位报告。报告记录用例 SHA-256、可选的 `SOURCE_REVISION`、接口、槽位、请求与回执、事件时间、断言期望与实际值、超时和退出状态。任一路失败，进程返回非零退出码。

可复制 `case.json`，把 `request.route` 改成未知路径并保留预期状态 `accepted`。通过 `node run.mjs demo path/to/case.json` 运行，就能在报告里检查 `accepted` 与实际 `rejected` 的差异。

## 设计范围

首版验证的是设备是否正确接收并应答任务指令。ROS 2 设备是消息级仿真。下一步可通过单独的适配器接入 Gazebo 或真实设备，并用同一运行器验证任务状态变化。等场景数量增长后，再加入按设备版本加载场景包和进程级容量调度。

## 许可证

[MIT](LICENSE)
