# 校园数字孪生 v2

校园场景以原 World、区域配置和 Nav2 栅格为依据。原世界可通过
`campus_visual_version:=original` 启动，常规和快速仿真默认使用 v2。ROS 2 构建和生产日志
沿用外部工作区配置。原始模型位姿、配送点、地图原点、分辨率、UAV 走廊和停靠位均沿用原值。
[坐标审计](campus_environment_audit.md) · [资产清单](../simulation_ws/src/campus_regional_delivery/assets/campus_asset_manifest.yaml)

## 资源生成和安装

从 `simulation_ws` 执行。Blender 3.0.1 负责模型、COLLADA 和建筑预览，系统 Python 负责审计及 World 装配。
该入口默认从工作区读取保留的教学楼 v2 文件，初次从个人归档恢复时可传入
`--teaching-source /path/to/teaching_building`。

```bash
bash scripts/rebuild_campus_visuals.sh
bash build_workspace.sh --packages-select campus_dynamic_obstacles campus_regional_delivery
source ./setup_workspace.bash
ros2 launch campus_regional_delivery regional_campus.launch.py campus_visual_version:=v2
```

加上 `execution_profile:=fast_test` 使用 250 Hz 物理配置和 10 FPS Gazebo 人工观察窗口上限。
需要旧场景外观时使用 `campus_visual_version:=original`，两种场景共享当前导航地图。
单车验收可使用 `regional_ugv_navigation.launch.py vehicle:=ugv_02 rviz:=true`。
手动发布配送任务参见[手动测试流程](../simulation_ws/MANUAL_TEST_GUIDE.md)。

实验楼 3 楼整单验收使用以下参数。在另一终端加载同一个工作空间，待场景就绪后发单。

```bash
ros2 launch campus_regional_delivery regional_campus.launch.py \
  campus_visual_version:=v2 execution_profile:=fast_test \
  enable_dynamic_obstacles:=true obstacle_density:=extreme obstacle_motion:=random obstacle_seed:=42 \
  enable_energy_constraints:=true gui:=false rviz:=false
```

```bash
source ./setup_workspace.bash
ros2 action send_goal /regional_delivery/execute_mission \
  cooperative_delivery_interfaces/action/ExecuteCooperativeDelivery \
  '{targets: [laboratory], target_floors: [3], payload_masses_kg: [0.30], return_home: true}' --feedback
```

Gazebo 模型通过 `model://` 使用安装目录中的 DAE，统一启动会把模型目录加入
`GAZEBO_MODEL_PATH`。快速 World 在外部构建目录生成时继续使用同一模型搜索目录。
直接打开源 World 时，给 Gazebo 设置 `GAZEBO_MODEL_PATH="$PWD/src/campus_regional_delivery/assets/meshes"`。
每栋建筑的 Blend、DAE 和 PNG 在 `assets/meshes/<building_id>/` 下，运行时安装仅包含仿真资源。
材质随网格导出，玻璃为减少渲染开销使用有色不透明材质。[资产来源](../simulation_ws/src/campus_regional_delivery/assets/ASSET_CREDITS.md)

## 建筑与网格

长、宽、高取自原物理尺寸。部分立面和屋顶装饰伸出碰撞轮廓，所有重新生成的视觉范围
均记录在资产清单。教学楼的庭院开放，三盒碰撞体保留原物理外包络。其他十栋使用原 Box。
树木只使用树干碰撞，新增电缆和立杆在原道路及飞行走廊之外，使用独立 Box 和 Cylinder。

| 建筑 | 尺寸（m） | 配置楼层 | 三角面 |
|---|---|---:|---:|
| 教学楼 | 26 × 16 × 25.6 | 8 | 317,740（快速档 88,966） |
| 图书馆 | 18 × 14 × 22.4 | 7 | 3,836 |
| 实验楼 | 24 × 16 × 28.8 | 9 | 6,683 |
| 创新中心 | 20 × 14 × 19.2 | 6 | 3,506 |
| 宿舍1栋 | 14 × 10 × 32 | 10 | 6,814 |
| 宿舍2栋 | 14 × 10 × 35.2 | 11 | 7,511 |
| 宿舍3栋 | 14 × 10 × 38.4 | 12 | 9,045 |
| 宿舍4栋 | 14 × 10 × 41.6 | 13 | 8,663 |
| 食堂 | 22 × 14 × 16 | 5 | 3,378 |
| 体育馆 | 24 × 16 × 9.6 | 3 | 2,876 |
| 中央物流中心 | 24 × 12 × 12.8 | 4 | 3,894 |

教学科研区入口以学生生活区入口为参照，沿中央环路的中轴镜像接入。两处入口的接入段均为
6 m 宽并与环路上侧直道成 45°，教学科研区支路随即接入区内南侧道路。Gazebo 路面、占据栅格和
Nav2 禁行图层由同一个区域配置生成。车道边线在弯道和交汇处收口，全图保留平面车道线、
停车线及装卸标记。中央环路内设有 51.5 × 23.5 m 的圆角水池。
场景以共享 DAE 实例放置树、灯、座椅、分类桶、标牌和专用设施。体育区有小型室外球场，
食堂设外摆，物流中心有卷帘门、货架、停靠线和 UAV 平台标识。

## 动态障碍物

保留原区域、密度、随机种子、预测话题、运动插件和接触监控。所有地面动态障碍物均使用
行人外观和半径 0.35 m、高 1.60 m 的圆柱碰撞体，支持固定路线和有界随机运动。四旋翼和
六旋翼障碍使用球形碰撞体。鸟群在西南校区上方循环，仅用于画面。

## 分阶段验证

以下记录来自单车道调整和车辆障碍替换之前的 v2 建模与配送验收。

- Blender 3.0.1 导出 36 套 Gazebo 资产，保存 11 栋建筑的 Blend 和预览。
- 在独立目录以总入口重新生成 36 套模型和 11 张建筑预览。网格目录记录的范围、面数和材质与交付版一致，重新生成的 World 与资产清单逐字节一致。
- Gazebo Classic 11.10.2 独立加载通过 SDF 验证。将两个半径 0.16 m 的试验球从 29 m 高度分别释放到教学楼侧翼和庭院。侧翼球心停在 25.76 m，庭院球心停在 0.16 m。
- 单 UGV 在快速档从分区 B 停靠位驶至 (42, 18)，Action 成功，最终误差 0.303 m。另一次标准档启用 RViz，地图显示为 900 × 800，最终导航误差 0.274 m。
- 33 个最高难度障碍均完成生成。独立探针使用 UGV 和 UAV 原生激光配置，连续采样行人、巴士和空中无人机。采样期间三者位移分别约 1.55、1.98、3.14 m。首次探针的可定位返波帧分别为 403/403、396/402 和 400/400。
- 最高难度的直接 Nav2 长目标 (67, 40) 首次在 250 秒观察窗内未完成，停车位置约 (57.85, 21.75)。日志出现短暂全局无路和后续重新规划。
- 同一最高难度的短目标 (42, 18) 也超过 250 秒观察窗。在 (36.37, 17.62) 附近记录到与行人的一对物理接触，以及起点栅格暂不可用。独立传感器探针和导航日志已存档。
- 原场景使用相同种子和短目标，在 56.90 秒完成，误差 0.312 m。对照发现行人的柱形碰撞代理增加了偏航运动。新版恢复行人原有的平移控制，减少转动接触面产生的侧向推挤。车辆和无人机保留独立的航向控制。
- 恢复行人平移控制后，同一短目标在 177.80 秒完成，误差约 0.30 m，记录到 0 对物理接触。此时同一订单仍慢于原场景的一次对照，随机会遇时序会影响等待时间。
- 最终版再次使用诊断目标 (67, 40) 施加长路线压力测试。450 秒内无成功终态，结束时离目标 2.52 m，记录到 1 对巴士接触。目标位于行人活动范围内，D* Lite 报告目标附近无可通行单元 136 次。该点用于检验占用时的停等行为，日志目录为 `final_dynamic_long/`。
- 同等难度与种子下，使用宿舍 2 号楼正式配送位姿 (72, 38, −1.570796) 的单车长路线成功。Action 状态为 4，耗时 206.30 秒，到达误差 0.239 m。记录到 5 个动态障碍会遇，其中与巴士发生 1 对接触。该轮未记录目标栅格无法通行。日志目录为 `final_delivery_b_navigation/`。
- 恢复行人平移控制后，用最终版重新执行完整协同验收。条件为 v2 快速档、种子 42、最高难度 33 个连续随机动态障碍、能量约束和返航。实验楼 3 楼的一件 0.30 kg 货物成功送达，Action 状态为 4。发单至任务结束耗时 781.84 秒。全过程包括 PX4 起飞、A 区落车、交接、地面末端导航、楼层投递、再次落车和总站停靠，记录到 0 对动态障碍物接触。机载原始点云和实际避障话题均检出 6 架动态无人机。
- 最终工作空间测试记录 1,059 项，0 错误、0 失败、30 跳过。

### 标准档独立场景性能

RTX 2050 4 GiB，NVIDIA PRIME 进程级渲染环境。最终截图所用的独立校园场景，采样 FPS 中位数 44.9，RTF 中位数 0.99。GPU 显存抽样为 332 MiB，利用率 34%。Gazebo 服务端和客户端 RSS 分别约 309 MiB、669 MiB，进程 CPU 分别为 17% 和 98%（一个逻辑核为 100%）。屏幕上的 Gazebo 只加载校园世界。同一机器上还有导航验收的后台活动。

最终完整协同任务使用无界面快速档。启动后采样 20 秒，RTF 中位数 0.86，Gazebo 服务端 RSS 约 1.57 GiB、CPU 约 132%。GPU 显存抽样为 22 MiB。以上数值为记录时段的观测。

原始建模、Gazebo、传感器和导航日志位于外部构建目录的 `campus_visual_v2_20261205_005340_ulhHVz/`。

## 文件清单

| 路径（相对 simulation_ws，文档除外） | 内容 |
|---|---|
| `scripts/rebuild_campus_visuals.sh` | 审计、Blender 批量导出和 World 装配入口 |
| `src/campus_regional_delivery/assets/blender_scripts/` | 坐标审计、网格与材质、建筑、道路及设施、交通模型、导出与 Gazebo 装配 |
| `src/campus_regional_delivery/assets/campus_asset_manifest.yaml` | 建筑坐标、原始资源哈希、模型范围和碰撞体 |
| `src/campus_regional_delivery/assets/campus_mesh_catalog.json` | 36 套模型的三角面数、边界、材质与 DAE |
| `src/campus_regional_delivery/assets/campus_regional_visual_v2.world` | v2 校园世界 |
| `src/campus_regional_delivery/assets/meshes/` | 36 套 Gazebo 模型及 11 栋建筑的 Blend 与预览 |
| `src/campus_regional_delivery/assets/ASSET_CREDITS.md` | 来源及授权记录 |
| `src/campus_regional_delivery/campus_regional_delivery/campus_visuals.py` | 世界版本、交通类别、车体尺寸和鸟群配置 |
| `src/campus_regional_delivery/campus_regional_delivery/runtime_profile.py` | 快速档加载同一教学楼的简化网格 |
| `src/campus_regional_delivery/launch/regional_campus.launch.py` | 分区仿真统一世界选择和资源路径 |
| `src/campus_regional_delivery/launch/regional_ugv_navigation.launch.py` | 单车入口传递世界版本 |
| `src/campus_regional_delivery/CMakeLists.txt` | 运行资源安装和回归测试注册 |
| `src/campus_regional_delivery/test/test_campus_visuals.py` | 地图不变量、模型加载和道路范围测试 |
| `src/campus_dynamic_obstacles/campus_dynamic_obstacles/scenario.py` | 交通模型字段解析与校验 |
| `src/campus_dynamic_obstacles/scripts/dynamic_obstacle_spawner` | 可见网格、实体代理、接触传感器与清单 |
| `src/campus_dynamic_obstacles/src/dynamic_obstacle_plugin.cpp` | 可选循环路线与转向 |
| `MANUAL_TEST_GUIDE.md`、`docs/campus_environment_audit.md`、`docs/campus_visual_environment.md` | 启动入口、坐标审计与验收报告 |
