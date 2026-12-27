# 从 Gazebo 到实车采集与控制验证

**先在静止车上证明测量可信，再讨论控制。** 本仓库可在 Gazebo 中闭环牵引，可在 ROS 2 Jazzy 中接收真实传感器或回放数据。实车入口只做观测、融合、跟踪、阈值检查与日志记录，无底盘使能、制动、抱轮或导航发布接口。LATCHED 只是一条锁存的诊断记录，无法让真车停车。

[原有七组回归](airport.md) · [车组模型和算法](airport-architecture.md) · [参数模板](../simulation/airport/config/) · [输入转换](../simulation/airport/adapters/sensors.py)

## 1. 哪些代码复用

```mermaid
flowchart LR
    G[sim.launch.py] --> S[Gazebo / 模拟 RTK]
    R[real.launch.py] --> D[现场驱动或 rosbag]
    D --> A[Sensors 校验、单位转换、时间配对]
    S --> F[Frame]
    A --> F
    F --> C[Cycle.step]
    C --> P[投影、跟踪、载荷和偏角保护]
    P --> O[实车只读诊断 JSONL]
    P -->|有任务和控制器时| N[Nav2 规划与 MPPI]
    N --> B[保护限速和锁停]
    B --> W[阿克曼轮级分配]
    W --> S
```

| 位置 | 责任 | 变更示例 |
|---|---|---|
| [algorithms](../simulation/airport/algorithms/) | Python 几何、RTK、感知、保护、轮速分配和 C++ 车组预测。不依赖 ROS、Gazebo 通信 | 换投影模型、改载荷代价、验证轮速公式 |
| [application/cycle.py](../simulation/airport/application/cycle.py) | 一帧测量进入同一个 Cycle，应用决定是否调用 Controller。输出保存原始 command 和经保护的 target | 新控制器实现 control 接口。独立测试故障状态下禁止请求新命令 |
| [application/mission.py](../simulation/airport/application/mission.py) | 仿真业务流程、路线、台架、故障注入、真值评分和报告 | 增加仿真工况。真值不会进入 Frame |
| [application/shadow.py](../simulation/airport/application/shadow.py) | 实车只读任务。没有场地图、目标和控制器，避免把虚拟机场的静态剔除规则或横穿规则套在现场 | 采集标定数据、检查错帧和超限 |
| [adapters](../simulation/airport/adapters/) | 设备消息、Gazebo Transport、Nav2 生命周期和插件 | 换雷达优先改驱动、标定或转换器 |
| [launch](../simulation/airport/launch/) | 组装进程与配置，按文件路径启动，保留旧命令 | 一台车一份实测配置和只含传感器的驱动入口 |

Frame 含当前和扫描时刻的后轴位姿、扫描、RGB、时间、角度、力和速度。实时侧先用同一个 Receiver 校验报文，再取最接近扫描时间的有效位姿。图像和扫描均只消费一次。若力传感器输出原始计数，先在驱动侧标定量程并转换成牛顿。控制器接收后轴 (x, y, yaw)、机身相对车体的角度 rad、速度 m/s、预测占用点，返回速度 m/s、等效前轮角 rad 和到位标志。真实执行器未来只能消费经保护的目标，并另做底盘互锁。

## 2. 保留仿真基线

先按[准备步骤](airport.md#准备和运行)校验配套仓库的模型并构建镜像。命令均从项目根目录执行。ROS 原生运行需要与 [Dockerfile](../simulation/Dockerfile) 相同的 Jazzy、Harmonic 和编译依赖。

```bash
docker compose -f simulation/compose.yaml run --rm nav airport closed rtk_loss
# 在装好上述依赖的 Jazzy 环境中
source /opt/ros/jazzy/setup.bash
ros2 launch simulation/airport/launch/sim.launch.py case:=crossing
cp simulation/airport/config/sim.json /tmp/trial.json
# 修改一个参数，再用同一场景复测
ros2 launch simulation/airport/launch/sim.launch.py case:=crossing profile:=/tmp/trial.json
```

case 可取七个场景名或 all。自动验收继续用 `bash examples/gazebo.sh airport --profile /tmp/trial.json` 检查退出码。每个场景保存 profile.json，启动导航后另存 nav2.yaml。run.json 的 command 是 Nav2 速度，target 是执行前限速结果，v 是真值位移差分。angle 和 load 两组故意降低应用报警值，故障阈值以 run.json 的 limits 为准。保持 MPPI 正常阈值才能测到独立保护。

## 3. 实车接入流程

在与执行器隔离的传感器网络或测试域运行。只读入口需要 ROS 2 Jazzy、rclpy、标准消息包、python3-numpy、python3-opencv 和 ros2launch，无需 Gazebo、Nav2、客机模型或 Node.js。录包与播放另需 ros-jazzy-ros2bag 和 ros-jazzy-rosbag2-storage-default-plugins。原来的仿真 Compose 关闭网络，无法直接发现车外的驱动。

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p results
cp simulation/airport/config/real.example.json results/tug01.json
# 先填完实测值，再单独检查。空值、错平台、非有限值、阈值倒置均会拒绝
python3 -c 'from simulation.airport.application.profile import load; load("results/tug01.json", "real")'
ros2 launch simulation/airport/launch/real.launch.py \
  profile:="$PWD/results/tug01.json" output:="$PWD/results/session01.jsonl"
```

驱动已启动时省略 drivers。需同时启动驱动时，在上面的命令追加 `drivers:=/绝对路径/sensors.launch.py`。这是由现场提供的 Python launch，可在其中加载相机内参、去畸变、硬件网络配置、厂商 RTK 转换、力传感器和 CAN **接收**节点。外部 launch 能启动任意进程，接入前检查它没有底盘控制或使能节点。配置在启动时加载，修改后需重新启动。输出文件必须是新路径，首行保存当次配置。results 已被 Git 忽略。

### 接口约定

以牵引车后轴中心为 base_link，x 向前、y 向左、z 向上。局部地图 x 向东、y 向北。所有消息使用同一 ROS 时间域的**采样时间**。话题名在 topics 中修改，frame_id 在 frames 中声明。订阅使用 SensorDataQoS。用 `ros2 topic info -v /scan` 和 `ros2 topic hz /scan` 核对类型、QoS 和频率。

| 默认话题 | 消息 | 适配要求 |
|---|---|---|
| /tug/rtk_pair | std_msgs/msg/String | 每条 JSON 包含 gga、hdt 两个带校验和的完整 NMEA 字符串、stamp 和 heading_stamp 两个 ROS 秒数、布尔 heading_fixed。厂商转换器须从同一历元的双天线定向解状态产生该标志。GGA 固定解本身无法证明航向有效 |
| /scan | sensor_msgs/msg/LaserScan | 水平二维扫描，距离 m，角 rad。三维点云先做去畸变、姿态补偿和截面提取，或另写三维感知适配器 |
| /camera/image_rect_color | sensor_msgs/msg/Image | rgb8 或 bgr8，允许行填充。已去畸变，分辨率和投影内参相符 |
| /wheel/odom | nav_msgs/msg/Odometry | 读取 child_frame_id 和 twist.twist.linear.x，后轴纵向 m/s，乘 speed_scale。位姿仍来自 RTK |
| /joint_states | sensor_msgs/msg/JointState | 必须有 joint_name，位置 rad。偏角 = joint_sign × degrees(读数 − joint_zero_rad)，定义为车体航向减机身航向 |
| /tug/wrench | geometry_msgs/msg/WrenchStamped | 夹具水平 x/y 力 N。各轴扣除零偏，取合力除以 1000，记录两次配对间收到的峰值 kN |
| 可选 /tug/perception/estimate | tug_interfaces/msg/WheelEstimate | 安装并 source 配套包后设置 topics.wheel_estimate。仅对照新鲜 VALID 的 angle_deg 和时戳，不替代编码器。空字符串关闭 |

RTK 驱动已有串口流时可复用 [paired](../simulation/airport/adapters/rtk.py) 和 [接收机检查](airport.md#定位报文复算与接收机检查)。原串口工具使用本机单调时间，只适合独立检查。多设备同步需要接收机时间对齐到 ROS 时基。转换器从 paired 结果取两句和两时间戳，加上厂商质量位，不能把缺失状态默认为 true。

```python
# 在现场 RTK 驱动内，同一历元的两句和定向质量都到齐后
from std_msgs.msg import String
import json

payload = dict(gga=gga, hdt=hdt, stamp=gga_ros_s, heading_stamp=hdt_ros_s,
               heading_fixed=baseline_status == vendor_fixed_status)
publisher.publish(String(data=json.dumps(payload, allow_nan=False)))
```

接入后先看 WAITING 的 waiting_for，数据配齐后进入 OBSERVING。首组等待超过 5 秒、已运行时断流、过期、未来或乱序时戳、定向异常、角度或力超限均会锁存 LATCHED。故障后仍可采集诊断，排除原因后新建会话。扫描与图像按最近时间配对，pose_skew 限制扫描与定位的时间差。过期或无匹配的输入不会变成一帧新的观测。

## 4. 录包、调参、复测

```bash
ros2 bag record -o results/standstill /tug/rtk_pair /scan /camera/image_rect_color \
  /wheel/odom /joint_states /tug/wrench
# 回放时先停现场驱动，在隔离域内分别启动以下两条命令
ros2 launch simulation/airport/launch/real.launch.py replay:=true \
  profile:="$PWD/results/tug01.json" output:="$PWD/results/replay01.jsonl"
ros2 bag play results/standstill --clock 200
# 结束采集后比较
python3 -m simulation.airport.application.metrics results/session01.jsonl results/replay01.jsonl
```

replay 使用 /clock，和 drivers 互斥。回放开始前等待订阅就绪。仅回放采集的传感器话题。时间检查不会因回放放宽，/clock 停止时诊断定时器也停止。保留原始包和现场测量记录，每次只改一组参数，在相同片段上对比配对数、首个锁存原因、各路年龄和同步差的中位数、P99、最大值。统计只涵盖配对帧，需对照原包消息数判断丢帧，不能仅看 P99。

| 顺序 | 参数与测量 | 判据与处理 |
|---|---|---|
| 1 时间 | 对齐 PPS/PTP 与设备时钟。timing 全为秒，state_age 管 RTK、速度、关节和力，image_age 管相机和扫描，pair_skew 管图像与扫描 | 先看固定偏差和长尾。允许的时间误差乘最大运行速度得到空间误差，另计转动和制动延迟。超预算优先修授时、传输或算力 |
| 2 定位 | survey.lat/lon 用测量原点，forward/left 是后轴到主天线的米数，heading_bias 为度，yaw = 90° − HDT + 修正 | 在多个已知朝向、直线和转弯处比较后轴误差。随朝向旋转的残差优先查杆臂。现有局部解算范围 300 m |
| 3 感知 | laser 和 camera 的 x、y 用米，yaw 用弧度，camera.height 是离地高度。fx、fy、cx、cy 用矫正后的像素内参 | 近、中、远及视野两侧放置标靶检查投影。模型仅支持水平相机和水平扫描。存在明显俯仰、滚转或坡度时先换为完整三维外参投影。worker.json 是合成数据模型，实拍需独立标注和评估漏检 |
| 4 车体与夹具 | 直行已知距离标轮速比例，中心及左右已知角标 joint_zero_rad 和符号，卸载后标两轴力零点，再用标准加载校验 | 分别检查静态漂移、滞回、饱和、采样带宽及通信丢峰。轮轴法线和车体铰接角需用机构运动关系换算 |
| 5 保护 | angles_deg、loads_kn 均为 [预警, 锁停]，依据机型、夹具和认证边界。speed、warning_speed 单位 m/s，braking 为可保证的减速度幅值 m/s²，latency 为端到端延迟秒 | 只读记录 over_limit 与 v²/(2a) + abs(v) × latency。仿真 Guard 另加 0.3 m 并检查扫掠。估算无法替代满载、低附着、坡道的实测停车距离 |
| 6 控制 | 仿真 control.tonnes 为被牵引质量 t，steering_rate 为 rad/s，acceleration 为 m/s²，temperature 为 MPPI 权重温度 | 用实测转向和加减速响应先校动力学，再对比跟踪误差、偏角、载荷峰值及控制抖动。插件读取启动参数，仿真执行器斜率独立。改预测参数不会自动改变 Gazebo 质量和伺服响应 |

## 5. 真正下发运动前仍缺什么

1. **换地图与车组。** 当前 [规划器](../simulation/airport/adapters/planner.cpp) 只接受虚拟机场的起点与两处目标。把现场测绘的中心线、禁区和停车姿态，以及车组轴距、轮距、夹持点、主轮距、翼尖和尾翼包络作为同版本输入，同时替换 Python 预检、C++ 规划控制与 TF。用现场实测轨迹验证扫掠。只改经纬度原点不会改变机场几何。
2. **隔离验证控制。** 先在无执行器的独立 ROS 域用记录位姿和新场地图运行 Nav2，保留 Controller 接口。将原始 /cmd_vel 重映射到内部候选话题。现有 Navigation.control 会阻塞等待，实车改成异步接收并校验命令时间、序号和状态反馈，保护与底盘看门狗独立调度。
3. **增加底盘适配器。** 由厂家接口决定发送等效转角和速度，还是用 [wheel_targets](../simulation/airport/algorithms/vehicle.py) 分配左右轮。厂家在 VCU 内已做分配时只转换一次。标清轮角与方向盘角、符号、比例、限幅、反馈超时和制动确认。接收使能、模式、急停、夹具闭锁、举升到位与载荷反馈，任一条件失效撤销使能并由独立安全链制动。零速度命令不能证明车辆停稳。
4. **按风险逐级验收。** 录包离线、静止车只读、硬件在环、封闭空载、替代载荷、获准后的机型专项试验。每阶段注入断网、定位失锁、相机遮挡、执行器拒绝、急停和夹持异常。原有 Gazebo 台架与牵引世界分离，无法证明真实夹持可靠性。

## 6. 无硬件回归

```bash
python3 -m unittest discover -s tests
g++ -O2 -std=c++17 simulation/controller/test.cpp -o /tmp/test_mppi
/tmp/test_mppi
# 在无外部连接且无其他节点的 Jazzy 测试域运行，脚本会发布六路合成传感器
ROS_DOMAIN_ID=118 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONPATH="$PWD:$PYTHONPATH" python3 tests/ros_airport_smoke.py
```

最后一项通过真实 ROS 话题和 real.launch.py 检查订阅、只读状态和断流锁存。追加 `--replay` 可用合成 /clock 单独检查回放时间域。测试使用合成标定，禁止将其作为车辆参数。

## 7. 后续选型参考

- [Nav2 Jazzy 的 bringup_launch.py](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/launch/bringup_launch.py) 将时钟、参数文件与子 launch 组合。这里 Gazebo 仍采用同步步进，Nav2 使用墙钟，只有回放观察器订阅 /clock。将来改异步仿真时，需要一起切换 TF、传感器、导航和超时使用的时钟。
- [ros2_control Jazzy 的硬件切换示例](https://github.com/ros-controls/ros2_control_demos/blob/jazzy/example_2/bringup/launch/diffbot.launch.py) 展示了如何从 launch 选择模拟硬件。该示例车型为差速车，可借用硬件选择方式。牵引车若暴露两个独立驱动轮和两个独立转向关节，可评估 [Ackermann Steering Controller](https://github.com/ros-controls/ros2_controllers/blob/jazzy/ackermann_steering_controller/doc/userdoc.rst)，用同一批曲率和实测轮速对照本仓库的 wheel_targets。厂商只接受整车指令时优先保留 VCU 的闭环控制。
