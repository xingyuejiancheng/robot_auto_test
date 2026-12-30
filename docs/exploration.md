# 扰动试验、反例复测和局部边界

本工具调用[本地牵引仿真器](../simulation/airport/algorithms/freeplan.py)与[独立验收逻辑](../workbench/core.py)。它不向设备发送指令，也不需要 ROS 或 Docker。以下命令使用 Python 3.10+，从仓库根目录执行。输出文件采用独占创建，再次执行时请换用新的文件名。

## 在批量试验中发现问题

```sh
python3 -m workbench.explore --preset nominal --seed 42 --count 6 --output results/campaign.json
python3 -m workbench.explore --replay results/campaign.json --output results/replayed.json
python3 -m workbench.triage --run results/replayed.json
```

第一条命令对场景施加六组扰动。第二条只重跑保存在报告中的简化反例，输出完整轨迹、事件、逐项断言和复测结果。第三条使用本地规则解释失败窗口。若没有反例，报告中的 `first` 和 `minimized` 都为 `null`，此时无需复测。

在开发时的示例运行中，第二组加入了一个动态障碍。场景原本要求到位，仿真结果为受阻停车。删除全部三个静态障碍后仍能复现。此时首先需要确认新障碍出现后是否仍存在满足车组约束的通道。单凭这次停车不能判定控制器有缺陷。

| 报告字段 | 如何解读 |
|---|---|
| `base`、`generator`、`seed`、`version` | 原始配置、扰动策略版本、随机种子及执行版本。跨版本复查首例请保留原始 JSON。 |
| `samples`、`first_index` | 每组扰动类别、实际终态和验收结果。序号从 1 开始。 |
| `trials`、`failures`、`outcomes` | 已执行的扰动数、未满足原要求的数量、各终态频次。简化过程另计。 |
| `signature` | 实际终态与全部失败断言名称。未通过的原因可能不同，简化时只保留同一组合。 |
| `first`、`minimized` | 第一个未通过的配置和预算内得到的简化配置。 |
| `complete`、`exhausted` | 随机试验数是否足额、是否触及时间或简化次数上限。二者可能同时为真。 |
| `replay.sameFailure` | 当前运行是否重现原失败组合。为假时还要查看 `passed`，也可能出现了新问题。 |

默认轮流扰动终点航向和净距、障碍出现时机、静态障碍、障碍位置。配置没有可移动的障碍时会生成新障碍。简化器尝试成组移除障碍，再恢复原始终点和净距，每次重新验收。结果是同一失败组合的较小用例，不保证全局最小，也不保证根因相同。

用 `--config path/to/scenario.json --expected arrived` 可以替换预置场景。自定义文件只放 `start`、`goal`、`obstacles`、`changes` 和 `margin`，格式同 `base`。若要求受阻停车，显式指定 `--expected blocked`。CLI 搜索默认 60 秒，可指定 `--seconds` 为 1 到 3600，`--count` 为 1 到 1000，最多尝试 24 次简化。工作台最多 12 组和 8 次简化。工作台探索器在 12 秒后停止调度新试验，进行中的仿真及首例、简化例的复测可增加实际耗时。搜索命令成功表示生成了报告，自动化流程仍需检查结果字段。

## 固定其他参数，找出一对通过和未通过的样本

```sh
python3 -m workbench.explore --preset detour --bracket 0.29 0.33 --output results/boundary.json
python3 -m workbench.explore --replay results/boundary.json --output results/boundary-case.json
```

`--bracket` 单独调整 `changes[0].at`，即首个动态障碍出现时，车组已走路程占初始路径总长的比例。先验证两个端点，再最多对半缩小八次，每次保留判定相反的两端。报告包含全部样本、`passing` 配置和 `counterexample` 配置，复测使用后者。此模式不使用随机种子和批量试验次数。

在一次 `detour` 仿真中，比例为 0.32390625 的样本绕行到位，0.3240625 的样本受阻停车。这是一对局部样本。事件在离散步长内触发，比例保留的小数位不能代表真实定位精度。变化出现得很晚时车辆可能已通过障碍，结果可能再次变为通过。工具拒绝两端判定相同的区间，但区间内部仍可能有失败窗口。若要调查多个窗口，请分段选取端点。

## 真实调试案例：终点到位仍未通过验收

开发时，`detour` 的种子 42 首组试验暴露出制动末段采样间隔过大的问题。简化后，移除全部静态障碍、恢复原始净距，仅将终点航向从 0° 改为 8.366° 即可复现。制动末段车速已经降至约 0.040 m/s，旧实现仍前进近 0.5 m 才停车，造成相邻两帧相差 25.17 s。根据剩余制动距离截短末段后，同一配置的最大采样间隔降至 1.00 s，保持原来 2 s 的验收上限。

```sh
python3 - <<'PY'
from workbench.core import PRESETS, run_case
cfg = dict(PRESETS["detour"], goal=[196, 0, 8.366], obstacles=[])
run = run_case(cfg, "arrived")
print(run["passed"], [c for c in run["checks"] if c["name"] == "采样连续"])
PY
```

[规划器回归测试](../tests/test_freeplan.py)保留了这次反例。以上结果来自离线运动学仿真，无法替代制动台架或现场验证。

## 可选的本机模型辅助

```sh
python3 -m workbench.triage --run results/replayed.json --model YOUR_LOCAL_MODEL
```

仅当指定 `--model` 且记录来源为 `simulation` 时，程序才请求本机 `http://127.0.0.1:11434/api/chat`，需事先准备兼容的本地聊天模型。默认路径无网络请求。输入只包含终态枚举、数值指标、障碍与事件计数，不传入名称、自由文本、坐标或原始帧。

模型从限定选项中选择待证假设、复核动作和下一条试验。程序生成候选配置并校验取值范围，拒绝额外字段、自由文本和未知选项。模型不能生成验收数据、修改通过条件或执行命令。复核建议后，可将 `candidate` 对象另存为场景配置。接口异常时保留本地规则诊断并返回错误，不冒充模型已给出结果。

[自动化测试](../tests/test_explore.py)覆盖随机序列、预算、非单调区间、反例复测、文件防覆盖和模拟模型响应。模型选择是否有助于定位根因，仍需用实际部署的模型人工评估。
