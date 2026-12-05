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

## 工作空间与验证

| 位置 | 内容 |
| --- | --- |
| [campus_regional_delivery](wqi_final/simulation_ws/src/campus_regional_delivery) | 分区场景、协同任务管理、能量约束和桌面控制台 |
| [campus_dynamic_obstacles](wqi_final/simulation_ws/src/campus_dynamic_obstacles) | 空地动态障碍生成、路线与连续随机运动插件 |
| [ugvcar_navigation2](wqi_final/simulation_ws/src/ugvcar_navigation2) | UGV 导航、代价地图、动态重规划与预测式局部控制 |
| [uav_px4_bringup](wqi_final/simulation_ws/src/uav_px4_bringup) · [uav_control](wqi_final/simulation_ws/src/uav_control) | PX4 SITL 与 ROS 2 Offboard、飞行控制、停靠及电池模型 |
| [docs](wqi_final/docs) | 场景坐标审计、系统设计与实验记录 |

在 `simulation_ws` 中运行 `bash ./test_workspace.sh` 可执行工作空间测试。此前全工作区回归汇总 1,060 项，0 错误、0 失败、46 项跳过。校园 v2 的验收记录包含最高难度、能量约束开启条件下的完整协同配送样例。

构建、安装和运行产物默认存放在仓库同级的 `design_final_artifacts/`，可通过 `WQI_BUILD_ROOT` 指定位置。实验日志默认写入该目录下的 `experiment_results/`。

验证范围为软件在环仿真。配送用到仿真定位信息，能耗按模型计算。实验记录适用于对应的软件版本、订单、随机种子与运行档。

[校园场景与验收](wqi_final/docs/campus_visual_environment.md) · [运行性能与回归](wqi_final/docs/runtime_performance.md) · [能量模型与随机障碍验证](wqi_final/docs/energy_random_verification.md)
