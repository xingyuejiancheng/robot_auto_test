# Scenario Regression

用一份场景定义验证两种设备接口。两个合成设备收到启动请求后按相同规则返回回执，运行器匹配请求 ID，并比较预期和实际字段。项目从零实现，示例数据均为合成数据。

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
