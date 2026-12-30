# 贡献与验证

使用 Node.js 24 与 Python 3.10+，从仓库根目录运行。

```sh
node --test tests/*.test.mjs
python3 -m unittest discover -s tests
docker compose config --quiet
```

提交前按 README 验证正常场景和失败场景。新增协议应包含请求关联、丢包、重复和异常退出测试。修改报告结构时更新 examples/demo 快照和损坏报告用例。

## TowLab 工作台

运行 `python3 -m workbench.regress --messages` 后，核对 `summary.json`、`junit.xml` 和 `index.html`。最后一个丢帧案例应在页面中保持红色，预期失败清单只包含“采样连续”。新增实测适配器时，用合成样本覆盖缺帧、时间倒序和来源标注，不要提交设备日志。

浏览器交互改动可运行 `python3 tests/browser_smoke.py`。它使用临时数据库和随机本机端口，自动检查障碍显隐、播放、丢帧、对比、批量复测、导入和离线导出。加 `--no-browser` 可由测试环境自行打开输出的本机地址。请保持页面在前台直到显示自检结果。

当规划器、验收逻辑或页面变化时，用 `python3 -m workbench --export results/new-example.html` 生成新快照，在浏览器中复核，再更新 `examples/towlab.html`。不要用日常历史导出的文件更新公开示例。

## 边界

run.mjs 和 fleet.mjs 负责选择目标、计划和资产。src/engine.mjs 管理进程与断言，src/report.mjs 生成 HTML 和 JUnit。transport.py 按模式连接模拟器或外部系统。simulators/robot.py 维护独立设备行为，禁止读取测试期望。

worker 通过标准输入接收每行一个包含 request、timeoutMs 的 JSON 对象，标准输出只允许 NDJSON，日志写标准错误。先发 environment_ready（payload.transport），每步发 sent 和 received（payload 为原始消息）。非匹配回执用 ignored 标记原因。stdin 关闭后清理资源，正常退出码 0，超时 124。父进程另设启动、步骤和关闭期限。

CI 在 push 与 pull_request 时验证框架、模拟场景、容器通信和矩阵汇总。排查失败时先下载 regression-results 或 fleet-report，打开 index.html，再按请求 ID 查看原始事件。外部设备和 Nav2 需单独验收。

## 仿真改动

先根据[总体架构](docs/architecture.md)选择测试范围。以下检查不启动 ROS 或 Gazebo，需 Bash、Compose v2 和支持 C++17 的编译器。

```sh
docker compose -f simulation/compose.yaml config --quiet
docker compose -f simulation/offline.yaml config --quiet
for script in simulation/run.sh simulation/process_group.sh simulation/ackermann/drive.sh examples/gazebo.sh; do
  bash -n "$script" || exit 1
done
g++ -std=c++17 -O2 simulation/controller/test.cpp -o /tmp/test_mppi && /tmp/test_mppi
```

修改求解器或插件时，同时检查通用单轨模型和牵引模型。插件新增构建输入时同步更新 [build.sh](simulation/build.sh) 中的文件清单，确保离线镜像能发现源码变更。修改机场验收或回放时，用[机场批次](docs/airport.md)覆盖到位、让行、故障和无帧的封路场景，保留原始记录用于复核。新增入口时同步更新启动器帮助和[运行说明](docs/architecture.md)。
