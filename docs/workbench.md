# TowLab 运行和复核指南

[项目主页](../README.md) · [自定义位姿与重规划](freeplan.md) · [批量探索](exploration.md) · [设备消息回归](integration.md)

## 先看一条能复核的结论

从仓库根目录运行 `python3 -m workbench`。Windows 可以双击 `start.cmd`，Linux 和 macOS 可以运行 `./start.sh`。工作台只依赖 Python 3.10+ 标准库与现代浏览器。若浏览器未自动打开，访问终端中的本机地址。按 Ctrl+C 停止服务。

1. 首页默认显示“动态避障 · 停车重规划”。拖动时间轴到 16.5 秒前后，观察新增障碍。点右侧事件跳到 18.5 秒和 19.5 秒，两帧的速度都应为零。切换到间距曲线，检查全程最小净距下界。
2. 点击场景名称，选择“道路封闭 · 安全停车”。此例预期受阻。除了停稳，还要有活动障碍和与末帧同一时刻的阻断事件。打开“场景参数”，只把期望改为“到达”，重新运行。相同轨迹会得到不同验收结果。
3. 选择“采样丢失 · 反例”。点击速度曲线的橙色区间，查看缺帧时段。数据来自合成序列，第 2 秒到第 6 秒之间缺失了三次采样。这段时间车辆位置未知，工作台会隐藏车组和帧读数。
4. 进入“记录对比”，选择两条记录，核对来源、场景、预期、失败断言和差值。配置、预期或来源不同会提示不可直接归因于版本变化。差值等于对比值减去基准值。
5. 在“批量验证”中选择“标准牵引”，保留种子 42、试验 6 次。打开首个反例和简化用例，查看删掉哪些障碍后仍然无法到达。[复现步骤和局部边界](exploration.md)说明如何用脚本重复这次试验。

空格控制播放，左右键切换相邻采样帧。可拖动地图、放大并点击曲线定位。时间轴使用数据时间，切换播放倍速不会改变验收结果。地图用实线和虚线区分已回放轨迹和后续记录。它展示的是已保存的执行结果，不代表控制器提前知道后续障碍。

## 三种运行方式

| 入口 | 可做什么 | 如何保留证据 |
|---|---|---|
| [单文件报告](../examples/towlab.html) | 下载后双击打开。离线拖动、对比、查看参数 | 可另存各条记录的 JSON。不能发起新试验 |
| `python3 -m workbench` | 调整场景、批量探索、导入遥测和管理历史 | 默认保存到 `results/towlab/history.sqlite3`，页面及导出的离线报告取最近 24 条 |
| `python3 -m workbench.regress` | 执行已审定的场景清单，检查退出码 | 每批新建目录，包含 `index.html`、`summary.json`、`junit.xml` 和逐场景 JSON |

本地服务仅监听 `127.0.0.1`，默认端口 8765。可用 `--port 0` 自动选端口、`--no-browser` 禁止自动打开页面、`--history results/review.sqlite3` 隔离不同项目。两份启动脚本默认自动选择端口。每次运行追加新记录。版本标识包含运动学和验收源码摘要，既有记录保留原判定。导入时显示数据提供者声明的版本。需要精确追溯时请另外保存源码提交号和原始数据。

**分享前检查内容。** 网页上的“离线报告”包含近期记录及其中的坐标、事件、场景和版本。只分享公开案例时，用下面的 `--export` 命令重新生成干净的四场景快照，不读取已有历史。

```sh
python3 -m workbench --check
python3 -m workbench --export results/examples-only.html
python3 -m workbench.regress --messages --out results/acceptance
```

`--messages` 会额外调用 Node.js 24 的本地消息回归，执行并校验四个会话。省略它只跑牵引回归。输出目录及导出文件应使用新路径。`--check` 与默认批次要求三个正例通过，丢帧反例恰好触发“采样连续”失败。单条记录保留红色，JUnit 检查的是测试工具有没有正确检出这次故障。

## 将发现的场景加入持续回归

选择“导出数据”，在当前目录保存为 `run.json`。检查配置和预期后，提取下次要用的场景清单。只有仿真配置可以按下例复算。导入的实机数据需单独留存和复核。

```sh
python3 - <<'PY'
import json
from pathlib import Path
record = json.loads(Path("run.json").read_text(encoding="utf-8"))
assert record["source"] == "simulation"
entry = {k: record[k] for k in ("name", "config", "expected")}
with open("reviewed.json", "x", encoding="utf-8") as out:
    json.dump([entry], out, ensure_ascii=False, indent=2)
PY
python3 -m workbench.regress --manifest reviewed.json
```

每批支持 1 至 64 个场景。自定义清单没有预期失败豁免，任一断言失败则批次返回 1。清单无效或输出路径冲突返回 2。若只想复算单条场景，将 `config` 对象单独保存为 `config.json`，运行 `python3 -m workbench --run config.json --expected arrived`。封路预期使用 `blocked`。场景的坐标、航向、障碍和预算详见[规划器说明](freeplan.md)。

## 接入单向遥测

先用合成数据走一遍采集、校验、导入流程。以下命令无需接入机器人。

```sh
python3 -m workbench.capture --demo results/bench
python3 -m workbench.capture --manifest results/bench/manifest.json --input results/bench/stream.jsonl --output results/bench/run.json
```

在“导入记录”中选择 `run.json`。同一入口也能下载合成数据模板。文件格式以 [capture.py](../workbench/capture.py) 和 [core.py](../workbench/core.py) 为准。

| 字段 | 约定 |
|---|---|
| 清单 | `name`、`version`、`source`、`config`、`expected`。预期和阈值由测试方事先设定 |
| 数据来源 | `synthetic` 为合成，`hil` 为台架，`hardware` 为实机。后两者由提供方声明。工作台生成的记录使用 `simulation` |
| 流格式 | 每行一个 JSON 对象，`seq` 从 0 逐条加 1。每条另含 `frame`、`event` 或最终的 `outcome` 三者之一 |
| 采样帧 | `t` 从 0 开始，单位秒且严格递增。`x,y` 为牵引车后轴中点坐标，单位米。`yaw,airYaw` 为车、机朝向，单位度。`speed` 单位 m/s。`plan` 从 1 开始，停稳切换时加 1 |
| 事件 | `t,kind,message`，按时间排序且与帧同戳。`change` 还需 `index` 指向配置中的新增障碍，编号从 0 开始。拒绝通行用 `blocked` |
| 限制 | 流中每条最多 8192 字节，总量最多 3 MiB，最多 7000 帧和 256 个事件。网页单文件导入上限为 3 MiB |

可省略 `--input` 从标准输入读取，或在有 ROS 2、`rclpy` 和 `std_msgs` 的隔离台架使用 `--ros-topic /test/tow_telemetry --seconds 120` 替换 `--input 文件`。适配器须把每条 JSON 封装为一个 `std_msgs/msg/String` 消息。该订阅端不下发控制指令。缺失终态、序号断裂或格式错误会中止采集。

**复核范围。** 导入时忽略上游提供的通过标记、净距和汇总，按本仓库车组几何重算。默认场景使用 2 m/s 速度上限、32° 夹角上限和 2 秒最大采样间隔。到达时检查位置误差不超过 0.4 m、航向误差不超过 1.5°、末速绝对值不超过 0.01 m/s。另有运动一致性、路径切换、障碍注入和扫掠检查，容差详见[验收代码](../workbench/core.py)。这些是示例验收条件。实机接入前需另行确认坐标系、时间同步、几何、阈值、信号可信度和现场试验流程。真实制动能力、通信时延和安全性能仍需独立验证。

### 用 ROS 2 复核采集链路

[订阅集成测试](../tests/ros_observer.py)在独立容器中生成 9 个采样帧和 1 个终态消息，通过随机命名的本地 ROS 2 话题发给单独的采集进程。收到消息后逐帧核对数据、来源、终态和 6 m 里程。本测试的发布端只发合成遥测，和工作台的只读采集端分开运行。以下命令从仓库根目录执行，需要 Docker Compose v2。

```sh
docker compose build runner
docker compose run --rm -T --no-deps \
  -v "$PWD/workbench:/project/workbench:ro" \
  -v "$PWD/simulation/airport/algorithms:/project/simulation/airport/algorithms:ro" \
  -v "$PWD/tests:/project/tests:ro" \
  runner python3 tests/ros_observer.py
```

这项验证覆盖 ROS 2 消息传输与解析，不涉及真实传感器、物理制动或硬件在环。
