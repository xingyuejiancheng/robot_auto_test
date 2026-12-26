# 贡献与验证

使用 Node.js 24 与 Python 3.10+，从仓库根目录运行。

```sh
node --test tests/*.test.mjs
python3 -m unittest discover -s tests
docker compose config --quiet
```

提交前按 README 验证正常场景和失败场景。新增协议应包含请求关联、丢包、重复和异常退出测试。修改报告结构时更新 examples/demo 快照和损坏报告用例。

## 边界

run.mjs 和 fleet.mjs 负责选择目标、计划和资产。src/engine.mjs 管理进程与断言，src/report.mjs 生成 HTML 和 JUnit。transport.py 按模式连接模拟器或外部系统。simulators/robot.py 维护独立设备行为，禁止读取测试期望。

worker 通过标准输入接收每行一个包含 request、timeoutMs 的 JSON 对象，标准输出只允许 NDJSON，日志写标准错误。先发 environment_ready（payload.transport），每步发 sent 和 received（payload 为原始消息）。非匹配回执用 ignored 标记原因。stdin 关闭后清理资源，正常退出码 0，超时 124。父进程另设启动、步骤和关闭期限。

CI 在 push 与 pull_request 时验证框架、模拟场景、容器通信和矩阵汇总。排查失败时先下载 regression-results 或 fleet-report，打开 index.html，再按请求 ID 查看原始事件。外部设备和 Nav2 需单独验收。
