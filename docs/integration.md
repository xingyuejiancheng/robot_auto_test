# 设备接入

请在仓库根目录执行。测试前确认独占设备和 Topic，外部模式不负责重置设备。示例假设设备处于 IDLE。失败即停止下发步骤，不能保证设备停止运动。真实设备需要独立的安全联锁、超时保护和人工急停。

## MQTT

准备仅本机可达的 broker，例如在装有 Mosquitto 的主机上执行 `mosquitto -p 1883`。在虚拟环境中安装 `python3 -m pip install paho-mqtt==2.1.0`，确保运行 Node 的终端也激活了该环境。

1. 在第一个终端执行 `python3 transport.py --device examples/mqtt.json`，等待 ready。使用自己的设备时跳过这一步。
2. 在第二个终端执行以下命令。

```sh
dir=$(node run.mjs external scenarios/lifecycle.json examples/mqtt.json)
node verify-report.mjs "$dir" external scenarios/lifecycle.json examples/mqtt.json
```

编辑 [mqtt.json](../examples/mqtt.json) 设置 host、port、qos、tls、commandTopic 和 responseTopic。远程连接建议启用 tls 并使用系统信任的证书。通过环境变量 MQTT_USER 和 MQTT_PASSWORD 传递凭据，勿写入 JSON。模拟器不处理保留消息。断线期间不自动重发控制命令，超时后请人工确认设备状态。

## ROS 2

在两个终端加载 Jazzy 环境 `source /opt/ros/jazzy/setup.bash`。把上述 MQTT 示例的配置替换为 [ros2.json](../examples/ros2.json)。rosDomainId 应匹配现有网络，Topic 使用绝对路径，类型为 std_msgs/msg/String，深度 10，可靠传输。可配置 startupMs，默认 20000。

两个协议的业务消息示例：

```json
{"requestId":"由运行器生成","command":"start","route":"demo-loop"}
```
```json
{"requestId":"原样返回收到的标识","command":"start","status":"accepted","state":"RUNNING"}
```

回执必须原样返回请求 ID。一个命令有多个状态更新时，可在后续步骤用 status 查询状态。外部设备只需实现所选场景的命令。请保留 JSON 字段的数值类型。

## Nav2 与 Gazebo（实验性）

在装有 ROS 2 Jazzy、Nav2、nav2_bringup、Gazebo Harmonic 和对应 TurtleBot3 仿真资源的 Ubuntu 24.04 上运行。先确认本机 nav2_bringup 提供 tb3_simulation_launch.py 及默认地图。只在没有真实设备接入的独立 DDS 网络运行。

```sh
source /opt/ros/jazzy/setup.bash
bash examples/gazebo.sh
```

脚本尝试启动仿真、初始化 AMCL、执行 [导航场景](../scenarios/navigation.json)，日志见 gazebo.log。不同发行版的启动参数和地图可能不同。若已有定位就绪的仿真环境，可直接调整 [目标配置](../examples/nav2.json) 的 action、frame、baseFrame、rosDomainId 和 useSimTime，并将场景坐标改为地图中的可达空闲点。x、y 使用米，yaw 使用弧度。

```sh
dir=$(node run.mjs external scenarios/navigation.json examples/nav2.json)
node verify-report.mjs "$dir" external scenarios/navigation.json examples/nav2.json
```

验收要求为动作 SUCCEEDED、墙钟耗时不超过 85 秒、最新 map 到 base_link 的 TF 平面位置误差不超过 0.25 米。动作已接受后若等待结果超时，客户端尝试取消，无法保证取消成功。定位未知、TF 缺失、目标拒绝和超时均应检查详情。该示例未验证轨迹安全、定位真值或碰撞次数。
