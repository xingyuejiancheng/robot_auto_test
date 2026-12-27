# 机器人回归架构调研

| 工具 | 官方资料展示的能力 | 对本项目的启发 |
| --- | --- | --- |
| ROS 2 launch_testing | 启动多个节点运行集成测试，隔离 ROS Domain，输出标准测试结果。[ROS 2 文档](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Testing/Integration.html) | ROS 节点生命周期、消息交换与域隔离可以由专门的测试环境负责。上层统一选择车型资产和归集证据。 |
| Gazebo TestFixture | 启动和推进仿真，在迭代阶段读取实体状态进行断言。[Gazebo TestFixture](https://gazebosim.org/api/sim/10/test_fixture.html) | 物理和轨迹验证适合加入 Gazebo 环境适配器。当前底盘与机场任务已单独运行 Gazebo 物理仿真。 |
| Robot Framework | 通过资源文件和测试库共享关键字与其他测试能力。[Robot Framework User Guide](https://robotframework.org/robotframework/latest/RobotFrameworkUserGuide.html) | 表达与实现分离已有成熟先例。项目重点放在车型版本选择、环境分组及报告关联。 |
| GitHub Actions | 用矩阵将作业分配给独立 runner，按作业生成和汇总产物。[矩阵文档](https://docs.github.com/en/actions/using-jobs/using-a-matrix-for-your-jobs) | 用现成的任务执行平台展示跨 runner 调度，并保留每组和全局报告。 |

项目选择的切面是多车型发布回归。计划选择车型和版本，调度层按环境派发工作，组内多个用例使用同一环境会话，汇总按源码提交和资产摘要校验证据。项目使用合成资产，无需依赖真实车型配置。
