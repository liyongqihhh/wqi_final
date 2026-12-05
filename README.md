# 校园空地协同物流配送仿真系统

这是一个面向校园末端配送的本科毕业设计。项目在同一套校园数字孪生场景中支持 **纯 UAV、纯 UGV 和 UAV–UGV 协同**三种配送方式，用于观察多楼栋订单、动态避障、车载停靠和充电对配送过程的影响。

系统基于 **Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11、RViz2、Nav2 和 PX4 v1.16 SITL**，提供 PyQt5 桌面控制台和 ROS 2 Action 接口。

![Gazebo 中的校园数字孪生 v2，包含中央环路、水池和外围功能区](wqi_final/docs/images/campus-v2.jpg)

## 配送方式

| 模式 | 执行流程 |
| --- | --- |
| UAV–UGV 协同 | UAV 从总站车 UGV-00 起飞，在区域车上停靠并交接货物。区域车完成地面运输，UAV 执行楼层投递，任务可配置送达后返航。 |
| 纯 UAV | UAV 独立执行楼栋及楼层配送，任务清单受单次总载荷限制。 |
| 纯 UGV | 地面车沿可通行道路完成建筑门前配送，可用于同一地图下的地面对照实验。 |

## 功能

- **校园数字孪生。** 中央环路连接教学科研区、学生生活区、餐饮体育区及西南物流中心，环路内设有水池。总站与三个配送区共配置四辆 UGV。Gazebo 路面、Nav2 占据地图和禁行图层使用同一套区域坐标。
- **空地动态避障。** 地面生成圆柱碰撞体行人，空中生成无人机障碍。支持五档密度及无障碍对照，最高档为 18 个地面和 15 个空中障碍。随机种子可固定，同一场景可切换有界连续随机运动和固定路线。
- **物理停靠与能量约束。** UAV 由 PX4 SITL 执行飞行控制，停靠确认后才允许车载充电。协同模式对 UAV 电池和四辆 UGV 各自的驱动、充电电池分别计账，支持任务前预算检查和途中余量保护。
- **订单与状态监控。** 桌面控制台可设置目的楼栋、楼层、件数、单件重量、障碍密度和初始电量，显示车辆状态、任务进度及充电功率，并保存本轮日志。

## 首次安装

在 Ubuntu 22.04 上准备 ROS 2 Humble、Gazebo Classic 11 和已初始化的 `rosdep` 后执行以下命令。仓库使用 Git 子模块固定 PX4、`px4_msgs` 和 Micro XRCE-DDS Agent 的版本。

```bash
git clone --recurse-submodules https://github.com/liyongqihhh/wqi_final.git ~/design_final
cd ~/design_final/wqi_final/simulation_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src ../third_party/px4_msgs --ignore-src -r -y
bash ./setup_px4_backend.sh --install-system-deps
bash ./build_workspace.sh
source ./setup_workspace.bash
```

项目已包含 Gazebo 场景、网格和导航地图。修改 Blender 资产后，可通过 `bash ./scripts/rebuild_campus_visuals.sh` 重新生成。已有普通克隆可在 Git 仓库根目录补齐子模块 `git submodule update --init --recursive`。[固定源码与构建说明](wqi_final/third_party/README.md) · [场景资产复现](wqi_final/docs/campus_visual_environment.md)

## 运行仿真

### 桌面控制台

```bash
cd ~/design_final/wqi_final/simulation_ws
source ./setup_workspace.bash
ros2 run campus_regional_delivery delivery_dashboard
```

选定模式和订单参数，点击 **启动场景**。等到 **场景就绪** 后点击 **发送配送任务**。Gazebo 与 RViz 可分别开启。任务结束后可通过 **打开本轮日志** 找到启动配置、仿真日志和配送结果。

要在 Gazebo 中观察激光雷达扫描，在「仿真场景」里同时勾选 **Gazebo** 和 **显示激光雷达射线**，再点击 **启动场景**。射线默认关闭，设置在下一次启动场景时生效。

### 命令行协同配送示例

在第一个终端启动 Gazebo、RViz 和协同配送节点。该示例使用快速档、能量约束及最高档随机障碍。

```bash
cd ~/design_final/wqi_final/simulation_ws
source ./setup_workspace.bash
ros2 launch campus_regional_delivery regional_campus.launch.py \
  delivery_mode:=cooperative execution_profile:=fast_test gui:=true rviz:=true \
  enable_energy_constraints:=true enable_dynamic_obstacles:=true \
  obstacle_density:=extreme obstacle_motion:=random obstacle_seed:=42
```

等第一个终端显示 `Regional task server ready` 后，在第二个终端提交实验楼 3 楼和宿舍 2 号楼 8 楼订单，每件 0.30 kg，送达后返航。

```bash
cd ~/design_final/wqi_final/simulation_ws
source ./setup_workspace.bash
ros2 action send_goal /regional_delivery/execute_mission \
  cooperative_delivery_interfaces/action/ExecuteCooperativeDelivery \
  '{targets: [laboratory, dormitory_2], target_floors: [3, 8], payload_masses_kg: [0.30, 0.30], return_home: true}' \
  --feedback
```

`targets`、`target_floors` 和 `payload_masses_kg` 按相同顺序逐件对应。以最终结果的 `success: true` 和 `completed_targets: 2` 判断本例是否完成。运行档、障碍种子和订单参数可用于构造对照实验。[完整启动与日志归档流程](wqi_final/simulation_ws/MANUAL_TEST_GUIDE.md)

## 代码目录与职责

以下按 ROS 2 工作空间的实际目录列出 16 个功能包及其主要文件。四车校园从 `campus_regional_delivery/launch/regional_campus.launch.py` 启动，独立 UAV 仿真从 `uav_bringup/launch/uav_sim.launch.py` 启动。[浏览源码目录](wqi_final/simulation_ws/src)

```text
wqi_final/simulation_ws/
└── src/
    ├── campus_regional_delivery/                            # 四车校园、桌面控制台与协同调度
    │   ├── launch/
    │   │   ├── regional_campus.launch.py                    # 装配场景、Nav2、PX4 和任务节点
    │   │   └── regional_ugv_navigation.launch.py            # 单辆 UGV 的 RViz 标点导航
    │   ├── config/
    │   │   ├── campus_regions.yaml                          # 分区、道路、停靠位和楼栋坐标
    │   │   └── regional_energy.yaml                         # 初始电量、储备和充电策略
    │   ├── assets/                                          # Gazebo 场景、模型和 Nav2 栅格地图
    │   └── campus_regional_delivery/
    │       ├── dashboard.py                                 # PyQt5 控制台界面
    │       ├── dashboard_config.py                          # 将订单和场景选项转为请求及启动参数
    │       ├── dashboard_session.py                         # 启停场景、提交任务并收集遥测和日志
    │       ├── mission_manager.py                           # 分派载具，执行交接、投递和返航
    │       ├── layout.py                                    # 读取地图布局，按区域和载荷拆分订单
    │       ├── fleet.py                                     # 配置各车命名空间和 Nav2 参数
    │       ├── solo_flight.py                               # 生成纯 UAV 配送的航点图
    │       ├── dynamic_scenario.py                          # 配置障碍密度、路线和随机活动范围
    │       ├── energy_mission.py                            # 检查任务准入、出发余量和充电等待
    │       ├── energy_manager.py                            # 接收遥测与停靠状态，发布电量
    │       └── energy_model.py                              # 结算九块电池和检查能量收支
    ├── campus_dynamic_obstacles/
    │   ├── campus_dynamic_obstacles/
    │   │   └── scenario.py                                  # 解析障碍配置，按密度和种子选取障碍
    │   ├── scripts/
    │   │   └── dynamic_obstacle_spawner                     # 在 Gazebo 生成障碍及其碰撞体
    │   └── src/
    │       └── dynamic_obstacle_plugin.cpp                  # 控制障碍的固定路线和有界随机运动
    ├── ugvcar_description/                                  # 地面车模型、传感器和仿真地图资源
    │   └── urdf/
    │       └── ugvcar/
    │           └── ugvcar.urdf.xacro                        # 组装底盘、车轮、激光雷达和驱动插件
    ├── ugvcar_navigation2/
    │   ├── config/
    │   │   └── nav2_params.yaml                             # 规划器、控制器、代价地图和碰撞监控
    │   ├── scripts/
    │   │   └── dynamic_obstacle_predictor.py                # 从激光扫描跟踪运动障碍
    │   ├── src/
    │   │   ├── dstar_lite.cpp                               # D* Lite 栅格增量搜索
    │   │   ├── dstar_lite_planner.cpp                       # 将 D* Lite 接入 Nav2 全局规划器
    │   │   ├── prediction_layer.cpp                         # 将短时预测写入代价地图
    │   │   └── predictive_collision_critic.cpp              # 按预测碰撞时间给 DWB 候选轨迹评分
    │   └── behavior_trees/
    │       └── navigate_to_pose_dynamic_replanning.xml      # 编排动态重规划与恢复
    ├── ugvcar_navigation2_interfaces/
    │   └── msg/
    │       └── DynamicObstacleArray.msg                     # 发布跟踪到的动态障碍列表
    ├── ugvcar_application/
    │   └── ugvcar_application/
    │       └── delivery_task_manager.py                     # 单车的地面配送任务入口
    ├── uav_description/
    │   ├── urdf/
    │   │   └── uav.urdf.xacro                               # 无人机及传感器的 ROS 模型
    │   └── scripts/
    │       └── prepare_px4_model.py                         # 为 PX4 Iris 仿真模型安装项目传感器
    ├── uav_bringup/
    │   └── launch/
    │       └── uav_sim.launch.py                            # 独立 UAV 仿真启动入口
    ├── uav_px4_bringup/
    │   └── launch/
    │       └── px4_sitl.launch.py                           # 启动 PX4 SITL 和 DDS 通信
    ├── uav_navigation/
    │   └── uav_navigation/
    │       └── waypoint_navigator.py                        # 搜索航点序列并计算配送楼层高度
    ├── uav_control/
    │   ├── config/
    │   │   └── battery_model.yaml                           # 旋翼、载荷及 UAV 电池模型参数
    │   └── uav_control/
    │       ├── flight_action_server.py                      # 执行起飞、飞行和降落动作
    │       ├── local_cloud_guard.py                         # 在局部体素图上搜索并校验避障航段
    │       ├── px4_offboard_controller.py                   # 向 PX4 发送 Offboard 设定值
    │       └── battery_model.py                             # 计算飞行功率并积分电池能量
    ├── uav_application/
    │   └── uav_application/
    │       └── delivery_mission_manager.py                  # 编排纯 UAV 的楼栋投递和返航
    ├── uav_interfaces/
    │   ├── action/                                          # 配送和飞往指定位置的 Action 定义
    │   └── srv/                                             # 能量预检、承载车选择等服务定义
    ├── cooperative_delivery/
    │   ├── cooperative_delivery/
    │   │   ├── ugv_energy_model.py                          # 地面行驶和车载供电模型
    │   │   └── relay_mission_manager.py                     # 双车接力任务的兼容入口
    │   └── src/
    │       └── ugv_uav_docking_plugin.cpp                   # Gazebo 中的物理停靠锁定与解锁
    ├── cooperative_delivery_interfaces/
    │   └── action/
    │       └── ExecuteCooperativeDelivery.action            # 协同订单的请求、反馈及完成结果
    └── delivery_evaluation/
        └── delivery_evaluation/
            ├── experiment_runner.py                         # 批量运行配置好的实验
            ├── metrics_collector.py                         # 采集路径、时间和能耗指标
            └── report_generator.py                          # 将实验结果整理成报告
```

## 能耗与充电模型

**UAV** 的水平推进功率基于 Zeng 等人的旋翼模型，包含桨叶型阻功率、诱导功率和机身寄生阻力功率。代码引入 Dai 等人的动态推重比修正，让水平速度与加速度影响诱导功率。垂直推进参考 Gong 等人的多旋翼模型，根据垂直速度、加速度和阻力估计推力。项目按下式叠加水平功率和垂直功率，扣除重复计入的悬停功率，再加入机载设备负载。[Zeng 等](https://arxiv.org/abs/1804.02238) · [Dai 等](https://arxiv.org/abs/2202.08486) · [Gong 等](https://arxiv.org/abs/2209.04128) · [UAV 模型代码](wqi_final/simulation_ws/src/uav_control/uav_control/battery_model.py)

```math
\begin{aligned}
P_h &= P_0\left(1+\frac{3V^2}{U_{\mathrm{tip}}^2}\right)
  + P_i\kappa\sqrt{\sqrt{\kappa^2+\frac{V^4}{4v_0^4}}-\frac{V^2}{2v_0^2}}
  + \tfrac12\rho d_0 s A V^3 \\
T &= \max\!\left(0.05mg,\,mg+ma_z+\tfrac12\rho S_z v_z|v_z|\right) \\
P_v &= P_0 + (1+k)\frac{T}{2}
      \left(v_z+\sqrt{v_z^2+\frac{2T}{\rho A}}\right)
\end{aligned}
```

这里 $V$ 和 $v_z$ 分别为水平速度和垂直速度，$a_z$ 为垂直加速度，$A$ 为总旋翼盘面积，$m$ 为含载荷的飞行总质量，$\kappa$ 为动态推重比。$P_0$ 与 $P_i$ 分别为悬停的桨叶型阻功率与诱导功率，$P_{\mathrm{hover}}=P_0+P_i$，$v_0$ 为悬停诱导速度。

```math
P_{\mathrm{UAV}} =
\frac{\max(0.2 P_{\mathrm{hover}},\,P_h+P_v-P_{\mathrm{hover}})+P_{\mathrm{aux}}}
     {\eta_{\mathrm{discharge}}}
```

其中 $P_h$、$P_v$ 分别为水平和垂直推进功率，$P_{\mathrm{aux}}$ 包含计算机、雷达、相机和通信负载。载荷进入飞行总质量计算。

**UGV** 采用平地行驶功率模型，计算滚动阻力、空气阻力、正向加速所需功率，以及待机、线速度和转向损耗。质量 $m$ 包含车体与货物，载机时还包含 UAV 及机上货物。$v$ 和 $\omega$ 分别是线速度和角速度，$a_\parallel$ 是沿行驶方向的加速度。[UGV 模型代码](wqi_final/simulation_ws/src/cooperative_delivery/cooperative_delivery/ugv_energy_model.py)

```math
P_{\mathrm{drive}} =
P_{\mathrm{idle}} + k_v|v| + k_\omega|\omega|
+ \frac{C_{\mathrm{rr}}mg|v| + \tfrac12\rho C_{\mathrm{DA}}|v|^3
       + \max(0,\,ma_\parallel|v|)}
       {\eta_{\mathrm{drive}}}
```

**九电池结算。** 协同模式分别跟踪 UAV 电池和四辆 UGV 各自的驱动、充电电池。每步按仿真时间积分，耗电量为 $P\Delta t/3600$，其中功率以 W 计，时间以秒计，结果为 Wh。实际停靠锁定后，供电车按传输效率结算充电输入功率和转换器待机耗电，UAV 侧按充电效率和停靠待机功率结算净入电。充电受目标电量和供电车储备限制。比较同一个任务窗口的净能耗时，取该窗口开始与结束时的全部电池能量总和之差。[完整公式与数值核对](wqi_final/docs/energy_random_verification.md) · [九电池结算代码](wqi_final/simulation_ws/src/campus_regional_delivery/campus_regional_delivery/energy_model.py)

## 路径规划与避障

### UGV 地面导航

- **静态对照。** Nav2 使用 SmacPlanner2D 在二维代价地图上生成路径，由 Regulated Pure Pursuit 跟踪。道路禁行掩膜限定可通行区域。[Nav2 参数](wqi_final/simulation_ws/src/ugvcar_navigation2/config/nav2_params.yaml)
- **动态全局规划。** 启用动态障碍后使用 **D\* Lite**。规划器复用已计算的栅格代价，在观测或地图更新时增量修复路径。代价地图结合占据图、道路约束、实时激光和短时动态占用。[D\* Lite 论文](https://idm-lab.org/bib/abstracts/Koen02e.html) · [全局规划实现](wqi_final/simulation_ws/src/ugvcar_navigation2/src/dstar_lite_planner.cpp)
- **动态局部避障。** 激光点簇用于估计障碍位置、速度和半径。DWB 采样可执行的线速度和角速度，以预测碰撞时间（TTC）、净空和路径推进情况评价候选轨迹。项目借鉴 Missura 与 Bennewitz 的预测式 DWA，并用运动圆近似障碍。近场减速和停车由独立的 Collision Monitor 处理。[预测式 DWA 论文](https://hrl.uni-bonn.de/papers/icra19missura.pdf) · [碰撞评分实现](wqi_final/simulation_ws/src/ugvcar_navigation2/src/predictive_collision_critic.cpp)

### UAV 空中导航

- **航线规划。** 协同运输沿总站与区域停靠点之间经过净空校验的走廊飞行。纯 UAV 模式把楼栋配送点和建筑外侧绕行点连接成航点图，根据膨胀后的建筑轮廓筛选可用边，再用 **Dijkstra** 选取航点序列。[航点图生成](wqi_final/simulation_ws/src/campus_regional_delivery/campus_regional_delivery/solo_flight.py) · [航点搜索](wqi_final/simulation_ws/src/uav_navigation/uav_navigation/waypoint_navigator.py)
- **三维局部避障。** 启用动态避障后，处理机载 3D 雷达点云，在局部 26 邻接体素图上用 SciPy 的 **Dijkstra** 搜索，结合 KD-tree 检查净空。航段经过简化和逐段校验后，才转成 PX4 Offboard 设定值。找不到安全航段时请求悬停，等新观测后再规划。[点云与体素搜索实现](wqi_final/simulation_ws/src/uav_control/uav_control/local_cloud_guard.py) · [空地动态避障说明](wqi_final/docs/regional_dynamic_obstacles.md)

## 验证与日志

在 `simulation_ws` 中运行 `bash ./test_workspace.sh` 可执行工作空间测试。此前全工作区回归汇总 1,060 项，0 错误、0 失败、46 项跳过。校园 v2 的验收记录包含最高难度、能量约束开启条件下的完整协同配送样例。

构建、安装和运行产物默认存放在仓库同级的 `design_final_artifacts/`，可通过 `WQI_BUILD_ROOT` 指定位置。实验日志默认写入该目录下的 `experiment_results/`。

验证范围为软件在环仿真。配送用到仿真定位信息，能耗按模型计算。实验记录适用于对应的软件版本、订单、随机种子与运行档。

[校园场景与验收](wqi_final/docs/campus_visual_environment.md) · [运行性能与回归](wqi_final/docs/runtime_performance.md) · [能量模型与随机障碍验证](wqi_final/docs/energy_random_verification.md)
