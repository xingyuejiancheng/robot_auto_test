# 机场无杆牵引 · RWY 09

[A12 机坪连续作业](apron-demo/README.md)提供带建筑、邻位客机、地勤和封路改道的物理场景、相机原图与交互回放。

[Gazebo 连续抱轮、转弯、动态避障与释放验收](stand-gazebo/README.md)使用新的 `airport stand` 入口。下文最初的 `airport` 批次保留分阶段模型。

从虚构的关闭跑道牵引飞机到 A12 或 B07。先在独立 Gazebo 台架验证对准、合拢与举升，再以双前轮离地 0.18 m 的锁定车组启动导航。到位停稳后在台架上验收释放。各阶段分别仿真。车组依赖仿真双天线 RTK 固定解与真北航向。所有尺寸、质量与阈值均为测试假设，禁止用于真实飞机操作或安全定限。

[分层架构、数据流和 MPPI 公式](airport-architecture.md)

## 准备和运行

在仓库根目录执行，使用 Docker Compose 和 Python 3.10+。离线源码包已经包含 inputs，可跳过第一组命令。GitHub 版本从配套仓库校验并复制客机低模，使用独立工作目录以保留已有检出。

```sh
git clone https://github.com/xingyuejiancheng/aircraft_angle_detection.git ../airport-perception
git -C ../airport-perception switch --detach 2c7f29449ae6a601058954827e7759fef3a9b212a2cc598a90f0ab47ef14657a
python3 -m simulation.airport.assets ../airport-perception
```

[输入清单](../simulation/airport/inputs.json)固定 19 个分材质 OBJ 的 Git 对象 ID。客机外观来自配套项目转换的 [tevy CC0 模型](https://github.com/xingyuejiancheng/aircraft_angle_detection/blob/main/visualization/apron/assets/airliner/README.md)。车体、抱轮机构和铰接均在本仓库生成，无需旧的有杆车网格。

```sh
python3 -m simulation.airport.assets
docker compose -f simulation/compose.yaml build nav
docker compose -f simulation/compose.yaml run --rm nav airport
docker compose -f simulation/compose.yaml run --rm nav airport crossing load
```

镜像基于 Jazzy + Harmonic。启动后关闭外部网络。已有带编译工具、OpenCV、Gazebo 和 Nav2 的旧版开发镜像时，可用 `docker compose -f simulation/offline.yaml run --rm nav airport` 挂载新版源码。启动器检测到镜像控制器与源码不一致会在临时目录重建插件。直接在已安装依赖的 Jazzy 容器中可执行 `bash simulation/run.sh airport`。保证同一 ROS_DOMAIN_ID 内只有一个机场任务。

## 七组回归

[飞机推出与双向作业](pushback.md)提供另外十组回归。仅运行下表用 `airport`，仅运行新场景用 `airport pushback`，合并运行用 `airport all`。

| 参数 | 预期终态 | 验收 |
|---|---|---|
| arrival | ARRIVED | A12，Nav2 返回成功，停稳 |
| crossing | ARRIVED | B07，双人同时被相机确认至少三帧，实测停车，逐人清空后到位 |
| closed | BLOCKED | 规划阶段拒绝出发，不启动控制器 |
| angle | ANGLE | 测试阈值 5° / 10°，先预警后锁停 |
| load | LOAD | 测试阈值 8 / 20 kN，分段加速，关节水平合力先预警后锁停 |
| rtk_loss | RTK | 第 8 s 将 GGA 质量从 4 切到 5，撤销定位，锁停且无新行驶指令 |
| blind | SENSOR | 第 8 s 起在适配器输出端丢弃相机帧，须触发制动 |

- 后轴目标 (160, ±32) m，前轮目标 (158.36, ±32) m。Nav2 后轴目标容差 0.17 m。停稳验收要求前轮与后轴误差各小于 0.4 m，飞机航向误差小于 1.5°。实测分段扫掠间距下界须为正，此为保守的二维近似。
- 常规预警和报警分别为 15° / 32° 与 36 / 72 kN。预警限速 1.45 m/s，低于预警值的 88% 解除。报警锁停至新任务。力传感器水平合力不代表结构应力、疲劳寿命或适航限值。
- 在 results/airport.随机串 中打开 index.html。WebGL 可切换抱轮近景和整机视角，俯视可查看碰撞包络。识别按钮定位一帧带框的 Gazebo RGB 快照，随附 scan.json 保存同一时刻距离数据。三维展示按位姿重建，轮胎转动与行人动作简化。打开某个场景目录的 airport.sdf 只能查看初始布置。
- 每个批次写入 JUnit、summary.json、原始 run.json 和各进程日志，失败或超时返回非零。常规 GitHub CI 运行几何、保护和 MPPI 测试。完整场景回归在仿真容器运行。

## 交互回放与排查

每批完成后用浏览器打开 `results/airport.随机串/index.html`。报告内嵌数据、模型与脚本，可离线使用。页面展示已记录的任务，拖动或变速只影响播放。浏览器缺少 WebGL 时自动使用俯视图。

1. 先看批次对比。点场景名切换。验收通过表示结果符合测试预期，包括故障场景按要求锁停。运行或校验失败的日志名显示在顶部。封路没有行驶帧，展开候选路线可看筛除时的几何间距，筛除也可能由偏角条件触发。
2. 选双人横穿，点“开始让行”或“让行停稳”。对比 Nav2 指令、保护后目标、轮速计和仿真实测速度。检查待放行 ID 从两个减为一个时车辆是否仍保持停车。目标速度作用于下一段，实测速度来自刚结束的 0.2 s 区间。
3. 切换三维规划线、全机、抱轮近景或俯视包络。俯视图蓝色短线按跟踪速度外推 1 s。点“查看相机识别帧”可对照保存的一帧 RGB 和激光俯视图。扫描和图像时间差不超过 15 ms，空白处表示没有有效回波。相机确认数按识别候选统计，批次双人同帧数按真值匹配统计。
4. 拖动曲线或进度条，点击事件定位预警、锁停、峰值、最小间距和终态。用左右键逐帧，焦点在页面空白处时按空格播放或暂停。角度和载荷虚线是该任务的测试阈值。RTK 失效后误差曲线留空。
5. 导出当前场景 CSV 逐帧分析。时间为任务秒，位置为机场局部坐标，航向从局部 X 轴逆时针计，转向指令为单轨模型目标，左右前轮角取自 Gazebo 转向关节。原始记录中 `target` 为保护后的速度目标（m/s），`sweep` 为从该帧起一个仿真段的保守间距下界（m）、部件、障碍物。未推进的末帧没有该值。发生扫掠冲突或超时时，若末次推进后没有新控制采样，报告单列段末后轴位置，原始记录用 `endPose` 和 `endTime` 保存终点。地勤模型每 0.2 s 更新位置，扫掠计算在两次位置间做线性插值。负下界提示可能重叠，不能据此认定发生了物理接触。

保留完整批次目录时，可在项目根目录运行以下命令为旧记录生成 `review.html`，不覆盖原始报告。旧数据缺少的字段显示为破折号或空列。此命令仅重新展示已有判定，不会重新执行验收。

```sh
python3 -m simulation.airport.presentation.report results/airport.随机串
# Docker 输出目录只读时指定可写文件
python3 -m simulation.airport.presentation.report results/airport.随机串 --output review.html
```

## 定位、报文复算与接收机检查

在仓库根目录将下方目录换成本次批次路径。第一条命令会逐帧重算定位并检查制动和抱轮记录。第二条输出时间、后轴东向坐标、北向坐标与弧度航向。将 arrival 改为 rtk_loss 时，单独的解算命令应在第一条浮点解处以非零状态退出，整批验收则要求该停车场景通过。

```sh
batch=results/airport.随机串
python3 -m simulation.airport.application.verify "$batch"
python3 -m simulation.airport.application.rtk_check "$batch/arrival/rtk.jsonl" --origin 31 118 --arm 2.8 0.15
```

rtk.jsonl 每行包含原始 gga、hdt 及同一单调时基上的 stamp、heading_stamp 和 now，单位为秒。仿真先稳定 0.5 秒，再从任务时间 0 开始记录。每个控制周期有两对报文，第一对用于扫描投影，第二对用于导航。无效后锁存并停止消费。run.json 的 pose 是验收真值，fix 是解算值。起步定位无效直接终止，不发送动作。

在 Linux 上可只读检查已配置好串口参数、连续交替输出 GGA 和 HDT 的接收机。请将设备、WGS84 测量原点、天线相对后轴的前向和左向偏移以及航向修正替换为实测值。下列数字仅供仿真核对。也可用 - 从实时管道读入。录制文件使用上方带时戳的 JSONL 模式，不能将历史 NMEA 文件高速送入实时模式。

```sh
python3 -m simulation.airport.application.rtk_check --live /dev/ttyUSB0 --origin 31 118 --arm 2.8 0.15 --heading-bias 0
```

实时模式按主机接收时刻配对，启动等候最多两秒，之后超过 300 ms 无报文或报文失配即停止。程序不写串口、不提供差分改正服务、不发布 TF 或驾驶指令。接收机须自行获取改正数。HDT 无定向质量位，接入车辆之前还需验证基线固定状态、真实时间同步与独立停车链路。

## 重训相机分类器

以下步骤仅重训仿真地勤分类器。另一路 OpenCV HOG 使用自带行人 SVM。在配置好 ROS 2 和 Gazebo 的容器内执行。原始样本是一组着橙色反光背心的地勤人员和一组设备箱，在不同距离和方位各生成 96 帧。每四帧留出一帧，余下 144 帧拟合分类器。验证只覆盖同一仿真资产的不同位置，不能外推到真实行人。

```sh
for split in workers bins fit; do
  python3 -m simulation.airport.application.train "$split" results/learning
done
```

训练输出写到 results/learning/worker.json。经复核后再替换 algorithms/worker.json。部署权重随仓库提供，无需运行训练命令。

## 自定义机位运动学仿真

在根目录执行 `bash simulation/run.sh airport route simulation/airport/routes.json`。
仅依赖 Python。可复制 JSON 修改场景名和坐标，使用 `--out 目录` 指定结果位置。
start、target 均为后轴中心 [x 米, y 米, 逆时针航向弧度]，初始车机对齐。
apron 选择原场景地图，也可省略并指定 obstacles 数组，每项为
[名称, 中心 x, 中心 y, 长, 宽]，轴对齐。无地图时为空场。
events 在指定离散 step 插入持续障碍 add 或设置人员占用布尔量 person。
每步推进一个路径采样间隔或等待一次。expected 默认 ARRIVED。
输出每例 JSON，含各版车组状态和地图、目标、实际 trace（步号、动作、状态、速度指令、可选扫掠间距）。
状态依次为后轴、抱轮机构、前轮的 x、y、航向。到达须后轴及前轮误差均小于
0.4 米，车机航向误差均小于 1.5°，输出零速。

先试前向五次曲线，再搜索带符号的直线和弯道。弯道用铰接角渐变反解转向，
用两条直线的投影求长度，负长度表示倒车。初始航向差不再限制整个搜索。
长距离倒车遇阻还会尝试侧向中继点。各版 distances 与 states 相邻状态对一一对应。
换向时 trace 先记录零速 SHIFT，随后同一步执行新方向。搜索角度、侧移和绕行长度
有限，耗尽返回 BLOCKED，不能证明无解。地图边界需要显式建模。
仅使用理想运动学和瞬时停车，人员为外部占用信号，载荷设为零。
未模拟感知延迟、跟踪误差、制动动力学或定位故障。原 Gazebo 任务保持独立。

pedestrian 另用原 Crossing 逻辑输入外部 tracks（编号、x、y），仅适用沿 +X
直行且人员从南向北穿越目标中心线的测绘场景。丢帧保持停车，确认离开才恢复。

### 双向用例与闭环接口

```sh
bash simulation/run.sh airport route simulation/airport/signed_routes.json
python3 -m unittest discover -s tests -p 'test_airport*.py' -v
# 仅在已准备好资产和 Jazzy / Gazebo 的环境使用
bash simulation/run.sh airport auto_offset
```

auto_offset 单独运行，不改变原 all 批次。由 (100,0,0) 到 (100,15,0)，
使用自动规划生成 MPPI 分段输入，独立目标由 AUTO_TARGET 给出。
Gazebo 仅接入这一个静态任务。动态道路更新目前只在 route 中执行。
test_mppi_feedback 在理想固定步长运动学上用 MPPI 反馈转向，
不包含 Gazebo 轮胎打滑、RTK 或换向停稳过程。路线测试和控制器测试的
速度、步长模型不同，不能将两者作为物理仿真结果。

## 单世界接近、抱轮、推出、释放与撤离

在仓库根目录用独立 Python 环境运行，无需 ROS 或飞机网格。此入口只运行民用仿真。

```sh
python3 -m venv .venv-cycle
. .venv-cycle/bin/activate
python3 -m pip install -r simulation/airport/cycle.txt
bash simulation/run.sh airport cycle --out results/nominal
bash simulation/run.sh airport cycle --gap 4 --distance 6 --out results/short
python3 -m unittest discover -s tests -p 'test_airport*.py' -v
# 以下两项预期非零退出，分别在合拢和释放时阻止后续动作
bash simulation/run.sh airport cycle --fault jam --out results/jam
bash simulation/run.sh airport cycle --fault stuck --out results/stuck
```

打开输出目录的 index.html 可离线播放。model.xml 是初始物理模型，run.json
以 10 Hz 及阶段切换时刻记录同一 MuJoCo 世界。物理步长 2 ms。q 依次为主轮纵向位移、
飞机俯仰弧度、牵引车纵向位移、举升行程、左右夹爪行程，v 和 force 为对应的
广义速度和外加广义力。nose、cup 是前轮中心和抱轮中心的世界 X，z 是前轮中心高度。
speed 是速度指令。supported 和 grounded 记录前轮与抱轮机构或地面接触的轮名。
默认初始间距 8 m，可选 2–15 m。前轮初始 X=0，推出距离 2–25 m，目标为其负值。

50 吨飞机绕主轮俯仰，14 吨牵引车底盘纵向受力。双侧夹爪从两侧滑入，
每侧两个托块靠接触力举升和推动球形等效轮胎。无焊接切换、位姿重置或飞机驱动力，
飞机主轮仅有阻尼及制动。阶段条件连续满足 0.4 秒才切换。推出检查双轮承托、
离地和对中，落轮后确认卸载，开爪后才能撤离。故障停止驱动并施加制动。
测试阈值不能用于实车。仅模拟平直对中工位，直接读取仿真真值，未建模横向转向、
感知识别、轮胎滚动、液压系统和复杂障碍。独立于 Gazebo 和路径搜索入口。
