# 从 A12 廊桥机位推出至 B15 交接点

![Gazebo 机坪观察相机在作业开始时拍摄的原图](gazebo-0000.0.png)

[视觉接近](approach.png) · [前轮对准](aligned.png) · [地勤横穿](worker.png) · [相机与激光记录](worker.json) · [任务请求](request.json) · [逐帧数据和两次规划](run.json.gz) · [测量结果](metrics.json) · [运行日志](server.log)

这是一个虚构的民航机场。航站楼、廊桥、塔台、机库、四架邻位客机、摆渡车、配餐车、行李拖车和灯杆等在地图上占用 23 个固定区域。规划器与 DART 共用它们的矩形边界。道面标线、窗户和远景仅供观察。地勤与封路设施按事件移动，其他停放车辆静止。牵引车和飞机从接近到撤离始终在同一个 Gazebo 世界中，保留原有质量、接触模型和停车保护。

## 看什么

下图按时间顺序展示基于 Gazebo 记录重建的 15 个镜头，左上角为接近机位，右下角为释放后撤离。

![A12 机坪三维回放分镜](views.jpg)

| 仿真时刻 | 记录中的动作 |
| --- | --- |
| 0.5 至 25.7 秒 | 从 6 m 外自主接近，识别前轮标记，合拢夹爪并举升。推出时前轮最小离地高度为 17.87 cm。 |
| 28.3 至 51.5 秒 | 地勤横穿触发停车。共 148 帧有视觉命中，110 帧在等待时停稳。人员通过后，车组继续执行原路线。 |
| 57.9 至 59.9 秒 | 道路持续封闭。车组制动，从停稳位置重新规划。初始路线与封闭区相交，替换路线先前行再倒车。 |
| 77.7 至 168.3 秒 | 转弯绕行并按原目标停稳。全程最小扫掠间距下界为 3.47 m，出现在机身与 A12 廊桥之间。与封闭区的最小下界为 3.68 m。 |
| 168.5 至 203.3 秒 | 放下前轮，松开夹爪，自主撤离。停稳后托架与飞机前轮相距 7.97 m。 |

在任务开始前指定牵引车后轴中心目标为 (-95, -35) m，目标航向为 45°。两条路径和实际到位状态分别与请求比较。后轴位置误差为 1.24 cm，飞机航向误差为 0.147°。对同一封闭区域，旧路径的扫掠间距下界为 -3.13 m，新路径为 3.74 m。上述间距为二维包络保守估计。仿真步长为 5 ms，每 200 ms 留存一帧，共 1,015 帧。规划期间物理时钟暂停。

本次仅在新机场运行上述一项完整任务。其他任务的历史数据见[连续作业验收](../stand-gazebo/README.md)。视觉识别使用模拟定位板、地勤着装特征和激光观测。真实机场测绘、复杂天气、真实交通、硬实时计算和实车控制均未验证。

## 复现仿真

在仓库根目录按[准备步骤](../airport.md#准备和运行)校验配套仓库的 tevy CC0 客机模型。物理仿真与停放客机使用 LOD2 外观。配套仓库版本为 `2c7f29449ae6a601058954827e7759fef3a9b212a2cc598a90f0ab47ef14657a`。本次物理运行使用 `feature/stand-replan` 的 `848692d7c1b704ea8ee8151e04ca1f95e17f6cafc7c819df2474c1a199b3f204`，在已准备好的 Ubuntu 24.04 容器中使用 Gazebo Harmonic 8.16、DART 插件 7.9 和 Ogre2 插件 8.3，采用 CPU 软件渲染。

```sh
python3 -m simulation.airport.assets ../airport-perception
bash simulation/run.sh airport stand --apron --target -95 -35 45 --crossing \
  --closure -58 10 3 3 --out results/apron1
```

输出路径需未被占用。可参照[容器说明](../stand-gazebo/README.md#复现)准备运行环境，启动时将含已校验模型的仓库挂载至 `/project`。本次未从零复测镜像构建。执行下列命令可以不启动物理引擎，直接复核本目录的原始记录、时间连续性、接触状态、扫掠间距、相机样本及[世界文件和网格的 SHA-256](world.json)。未准备模型时，重建世界的测试会跳过。

```sh
python3 -m unittest discover -s tests -p test_airport_apron.py -v
```

## 生成离线回放和短片

以下命令使用本目录已经验收的记录，生成单文件 HTML 和约 58 秒的变速短片。回放使用 NumPy，短片还需要 Pillow、ModernGL 5.12.0、glcontext、Mesa EGL、带 libx264 的 FFmpeg 以及 Noto Sans CJK、DejaVu Sans Mono 字体。可在单独的 Python 环境中安装依赖。去掉 `--detail` 使用已校验的 LOD2 模型。添加该参数会校验配套项目的 LOD0 网格并用于活动客机的回放。

```sh
python3 -m pip install numpy pillow moderngl==5.12.0 glcontext
mkdir -p results
detail=../airport-perception/visualization/apron/assets/airliner
python3 -m simulation.airport.presentation.field_replay docs/apron-demo \
  results/A12-Airport-3D.html --detail "$detail"
python3 -m simulation.airport.presentation.field_movie docs/apron-demo \
  results/A12-Gazebo.mp4 --detail "$detail" --width 1280 --fps 24
```

下载 HTML 后用支持 WebGL 2 的新版浏览器打开，点击「播放」，可拖动旋转、滚轮缩放、切换倍速或跳到指定阶段。选择「高空俯视」和「重规划」可对照红色虚线和青色实线。选择「固定相机」可查看约每 5 秒一张的 41 张 Gazebo 原图。相机朝向 A12，车组后半程会驶出画面，整机跟随视角可以持续观察。

三维视角和短片根据记录的飞机、牵引车、前轮及机构位姿插值重建。车身细节、行人步态、封路外观、光照和远景为展示效果。观察镜头不参与控制。短片分镜针对本次 A12 任务和时间轴设计，其他目标可使用通用的 `simulation.airport.presentation.stand_report`。

## 本次复核

- [主机测试日志](tests-host.log)中 63 项有 62 项通过，1 项因主机缺少 OpenCV 跳过。在装有 OpenCV 的仿真容器中[补跑归档测试](tests-gazebo.log)，9 项全部通过，包含跳过的相机和激光验证。两份日志有重叠。
- [浏览器记录](tests-viewer.log)覆盖 Chromium 软件 WebGL 2 下的播放、暂停、抱轮特写、人员让行、机尾、俯视、重规划与固定相机切换，以及 390 px 宽度下的页面布局。移动端使用浏览器调整窗口验证。
