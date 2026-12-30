# 机器人仿真与回归测试架构

[项目入口](../README.md) · [机场控制闭环](airport-architecture.md) · [设备接入](integration.md) · [开发和测试](../CONTRIBUTING.md)

## 为什么放在同一仓库

机场牵引车和独立底盘共用单轨 MPPI 求解器、Nav2 插件包和 Gazebo 运行环境。底盘导航复用通用回归引擎下发目标和核对回执。修改一次求解器即可同时运行两类算法测试并构建同一版镜像。机场任务需要逐周期推进物理世界，直接由 Python 调度，不经过通用消息运行器。

项目名称中的“仿真”包含底盘、机场车组和消息级设备模型。“回归”指用相同输入、明确的预期和可复核的记录检查版本变化。Gazebo 的常规牵引任务限定在虚构的关闭跑道和两个机位，驾驶功能只用于仿真。

## 本地工作台与闭环仿真的分工

[工作台](workbench.md)以 `python3 -m workbench` 启动。`workbench/server.py` 只在本机提供界面和 SQLite 历史，`workbench/core.py` 复算验收条件。输入可以来自[前进牵引规划器](freeplan.md)或 `workbench/capture.py` 的只读记录。规划器和验收器复用 `planning.py` 的车组几何，二者一致仍不能排除模型本身的偏差。

[批量探索](exploration.md)只调用本地运动学仿真，对实际终态和失败断言组合相同的首例进行简化。已审核的场景交给 `workbench/regress.py` 生成逐帧 JSON、JUnit 与 HTML。可选的 `--messages` 调用 `run.mjs demo` 和 `verify-report.mjs`，不会选择外部设备。实时传感器、执行器、Nav2 控制器与机场三维环境仍走下面的独立入口。

## 从入口找到实现

```mermaid
flowchart TD
  S["simulation/run.sh"] --> A["airport · Python 批次"]
  S --> D["ackermann drive · 底盘测量"]
  S --> N["TB3 或阿克曼 · Nav2 导航"]
  N --> R["run.mjs external"]
  F["fleet.mjs group"] --> E["src/engine.mjs"]
  U["run.mjs"] --> E
  R --> E
  E --> L["fixture.mjs · 本地演示"]
  E --> T["transport.py · ROS 2 / MQTT / Nav2"]
  A --> H["机场任务与报文验收"]
  H --> P["机场离线回放"]
  D --> Q["底盘关节回放"]
  E --> V["会话证据"]
  V --> W["verify-report.mjs 或 fleet.mjs merge"]
```

| 入口 | 输入与职责 | 运行条件 |
|---|---|---|
| [simulation/run.sh](../simulation/run.sh) `airport [CASE ...]` | [任务清单](../simulation/airport/application/mission.py)定义机位和预期终态。[batch.py](../simulation/airport/batch.py)逐项启动独立进程，校验 SDF 和记录后汇总 | 仿真镜像和[固定版本的客机模型](airport.md#准备和运行) |
| `ackermann drive` | [drive.sh](../simulation/ackermann/drive.sh)依次发出直行、左右转和停车指令，[measure.py](../simulation/ackermann/measure.py)用关节和世界位姿复核转向 | 仿真镜像，独立于 Nav2 目标测试 |
| `[ackermann] stock` 或 `[ackermann] bicycle` | [profile.py](../simulation/profile.py)从 Jazzy 参数、[目标模板](../examples/nav2.json)和[场景](../scenarios/)生成单次配置。默认使用 TB3，指定 ackermann 切换四轮车 | 仿真镜像，调用 Node.js 与 Python 客户端 |
| [run.mjs](../run.mjs) | 从 JSON 场景创建一次运行，[targets.mjs](../src/targets.mjs)选择设备和隔离参数，[engine.mjs](../src/engine.mjs)管理会话和断言 | demo 仅需 Node.js 24；transport 另需通信环境；external 连接已有设备 |
| [fleet.mjs](../fleet.mjs) | 从[车型目录](../assets/catalog.json)和车型包生成分组，共用回归引擎，合并前检查版本和证据 | demo 或 transport，组间可以分配到不同 CI 机器 |

从仓库根目录执行 `bash simulation/run.sh --help` 查看命令，不需要 ROS。旧的 [examples/gazebo.sh](../examples/gazebo.sh) 将参数原样转发，已有脚本和挂载当前源码的旧镜像仍可沿用原入口。

## 构建与依赖边界

[推出任务](pushback.md)和前进牵引各有独立控制循环。两者共用机场批次、Gazebo 物理模型、RTK、台架、扫掠检查和回放。推出控制器在 Python 内采样带方向的空间轨迹，原有 Nav2 插件继续用于前进牵引。

- [根目录 Compose](../compose.yaml)包含通信测试的 broker 和 runner。设备模拟器在 [simulators/](../simulators/) 中，只处理请求和自身状态。场景期望由引擎持有，验证器从原始事件重算结果。
- [仿真 Compose](../simulation/compose.yaml)构建 nav 镜像，运行时关闭外部网络。新镜像内含构建时的代码和模型，宿主机映射结果目录。[离线配置](../simulation/offline.yaml)改为只读挂载工作区，单独挂载可写的 results。机场启动时核对插件源码清单，必要时临时编译。
- [regression_mppi](../simulation/controller/plugin.xml) 是 ROS 包和共享库标识。`regression::Controller`、`regression::TowController`、`regression::ApronPlanner` 是 Nav2 按配置加载的插件名。仓库名称独立于这些运行时接口。通用 [mppi.hpp](../simulation/controller/mppi.hpp) 接收可选的牵引模型，[towing.hpp](../simulation/airport/algorithms/towing.hpp) 实现飞机几何和载荷代价。机场的算法、适配、应用和展示层见[详细架构](airport-architecture.md)。
- 通用导航和底盘测量分别用 `setsid` 启动 ROS 进程组。导航先请求生命周期关闭，两条路径再用[公共脚本](../simulation/process_group.sh)停止组内进程并[逐项核对退出日志](../simulation/check_exit.py)。机场批次有独立的子进程期限和清理逻辑。

## 如何复核结果

先看命令退出码，再进入本次运行打印的目录。不同任务都可能生成同名的 `summary.json`，请用对应的校验器。以下命令中的目录变量代表本次输出路径。

| 结果 | 复核方法 | 故障定位 |
|---|---|---|
| `results/airport.*/` | `python3 -m simulation.airport.application.verify "$batch"` | 先看每个场景的 passed 和 result，再看同名日志、场景目录下的 run.json、rtk.jsonl 和台架记录。封路应在导航前结束 |
| `results/drive.*/` | 查看 drive.json 和 index.html，核对 [drive 验收条件](ackermann.md#如何判断真实转向) | 从 gazebo.log 和 shutdown.log 区分物理测量失败和进程退出异常 |
| `results/控制器.车型.随机串/` | `python3 simulation/compare.py "$run"` | 保留 params.yaml、target.json、mission.json、日志及子目录下的原始会话 |
| `results/UUID/` | `node verify-report.mjs "$dir" demo scenarios/lifecycle.json`，模式和场景要与运行一致，external 另传目标配置 | 以 requestId 关联请求、回执、忽略记录和断言 |
| `fleet-results/` 或指定的分组目录 | `node fleet.mjs merge "$groups" demo`，保持原计划、模式和版本环境变量 | 检查分组是否缺失、混入旧结果或与源码和车型包不一致 |

机场的 `BLOCKED` 表示规划拒绝出发，封路回归可因此通过。通用会话的 `BLOCKED` 表示设备环境未就绪，会导致回归失败。展示页只读取结果。归档时保留原始目录，并记录源码版本、模型来源、控制器和运行参数。跨版本比较时应对齐任务、坐标系、速度限制和采样预算。
