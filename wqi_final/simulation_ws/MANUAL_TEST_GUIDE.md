# 校园配送手动测试流程

适用于本地 `simulation_ws`、ROS 2 Humble、Gazebo Classic、PX4 SITL。
示例：实验楼三楼、宿舍 2 号楼八楼，每件 0.30 kg，最高密度连续随机障碍、能量约束开启、完成后返航。

分区仿真默认加载校园数字孪生 v2。启动命令可附加
`campus_visual_version:=original` 回到原始场景。标准档和快速档使用同一套坐标与导航地图。
[模型复现与验收](../docs/campus_visual_environment.md)

工作空间只需在终端一编译一次。终端二加载同一份成果，不要在仿真运行时再次编译。
启动 Gazebo/RViz 只创建场景，不会自动提交配送任务。
下面命令均使用 Bash；每个代码块按顺序执行。编译失败时先解决错误，不继续启动。

## 一、终端一：准备日志目录并编译

VS Code 菜单“终端 → 新建终端”，或按 Ctrl+` 打开集成终端。
开始前先结束旧任务和旧仿真，避免 Gazebo 11345、PX4 4560、DDS Agent 8888 端口冲突。

```bash
cd /home/wqi/design_final/wqi_final/simulation_ws
source ./workspace_paths.bash

# 每次新测试执行这一段，生成独立目录。
export RUN_ID="$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)_lab3_dorm2_8_extreme"
export RUN_DIR="$WQI_EXPERIMENT_RESULTS_DIR/$RUN_ID"
mkdir -p "$RUN_DIR"
printf '%s\n' "$RUN_DIR" > "$WQI_EXPERIMENT_RESULTS_DIR/current_manual_run.txt"

# 保存启动时的源码版本与本地修改。
git rev-parse HEAD > "$RUN_DIR/source_commit.txt"
git status --short > "$RUN_DIR/source_status.txt"
git diff > "$RUN_DIR/source_changes.patch"

# 正确传递管道前方程序的失败状态，并保存编译输出。
set -o pipefail
bash ./build_workspace.sh --executor sequential 2>&1 | tee "$RUN_DIR/build.log"
```

看到编译汇总且没有失败包后再继续。

`build_workspace.sh` 使用仓库自己的外部编译目录；默认成果在
`/home/wqi/design_final_artifacts/build`、`install`、`log`。
`--executor sequential` 表示按包顺序编译，减少同时编译的资源占用。
同一代码没有变化时，下一次运行可以省略编译；C++ 改动必须重新编译。
如果仅更新特定包及其依赖，可在未启动仿真时使用：

```bash
bash ./build_workspace.sh --packages-up-to campus_regional_delivery campus_dynamic_obstacles --executor sequential
```

## 二、终端一：加载并打开 Gazebo、RViz

```bash
source ./setup_workspace.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export ROS_LOG_DIR="$RUN_DIR/ros_logs"

# 修正之前遇到的 VS Code Snap / GNOME 主题路径冲突。
export GSETTINGS_SCHEMA_DIR=/usr/share/glib-2.0/schemas
export XDG_DATA_DIRS=/usr/local/share:/usr/share:/var/lib/snapd/desktop
unset GTK_PATH

# 本机 AMD 核显 + NVIDIA RTX 2050：让本次启动使用 NVIDIA 独显。
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER DRAW_USE_LLVM MESA_LOADER_DRIVER_OVERRIDE DRI_PRIME
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export QT_QPA_PLATFORM=xcb

# 先核对输出中的 OpenGL renderer string 包含 NVIDIA GeForce RTX 2050。
glxinfo -B

ros2 launch campus_regional_delivery regional_campus.launch.py \
  gui:=true \
  rviz:=true \
  rviz_render_driver:=hardware \
  vehicle:=all \
  delivery_mode:=cooperative \
  enable_energy_constraints:=true \
  enable_dynamic_obstacles:=true \
  obstacle_density:=extreme \
  obstacle_seed:=42 \
  obstacle_motion:=random \
  2>&1 | tee "$RUN_DIR/simulation.log"
```

此命令保持前台运行；保留终端一，另开终端二发任务。
它会启动 Gazebo、RViz、四车 Nav2、PX4、能量节点及动态障碍。
RViz 默认显示 UGV-01 全局代价地图；其他三车可在 Displays 中切换，建议一次只打开一张全局地图。

本机独显为 NVIDIA RTX 2050，已验证 NVIDIA PRIME OpenGL 可用。
`__NV_PRIME_RENDER_OFFLOAD=1` 启用独显渲染卸载，`__GLX_VENDOR_LIBRARY_NAME=nvidia`
选择 NVIDIA GLX；两者会被 Gazebo 服务端、Gazebo 窗口和 RViz 继承。
`QT_QPA_PLATFORM=xcb` 让 Qt 窗口在当前 Wayland 桌面上使用 XWayland/X11 路径。
`rviz_render_driver:=hardware` 不再向 RViz 注入软件驱动设置，显卡选择由上述环境决定。
启动文件省略此参数时仍默认 softpipe；软件回退可使用 softpipe 或 llvmpipe。
这些环境变量只影响从当前终端启动的程序，已运行的窗口需重启才能切换。

启动后可在另一个终端查看 `nvidia-smi`，确认 gzserver/gzclient/rviz2 的 GPU 进程信息。
AMD 仍负责桌面或显示输出不代表应用没有使用独显。
独显加速渲染和相关传感器图像计算，不等于将物理仿真、Nav2 和全部 ROS 节点计算搬到 GPU。
仅修改 launch 参数文件时，本工作空间使用 symlink-install，当前安装会直接读取源文件，通常无需重编译。
如果 `--show-args` 未列出 hardware，应先在未运行仿真时重新编译 campus_regional_delivery。

参考：[NVIDIA PRIME Render Offload](https://download.nvidia.com/XFree86/Linux-x86_64/550.135/README/primerenderoffload.html)。

## 三、终端二：加载同一工作空间

VS Code 菜单“终端 → 新建终端”，或点击终端面板的加号。

```bash
cd /home/wqi/design_final/wqi_final/simulation_ws
source ./setup_workspace.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export RUN_DIR="$(cat "$WQI_EXPERIMENT_RESULTS_DIR/current_manual_run.txt")"
export ROS_LOG_DIR="$RUN_DIR/ros_logs"
set -o pipefail

printf '本轮日志目录：%s\n' "$RUN_DIR"
```

不需要再次编译。`source` 修改当前终端环境，因此每个新终端都要加载；不能用
`bash ./setup_workspace.bash` 代替。两个终端的 ROS_DOMAIN_ID 和 RMW_IMPLEMENTATION 必须一致。

## 四、终端二：检查就绪

等待终端一出现 `Regional task server ready`，再依次执行：

```bash
ros2 topic echo /dynamic_obstacles/manifest std_msgs/msg/String \
  --once --qos-durability transient_local \
  | tee "$RUN_DIR/obstacle_manifest.txt"

ros2 topic echo /regional_delivery/energy_status std_msgs/msg/String \
  --once --qos-durability transient_local \
  | tee "$RUN_DIR/initial_energy.txt"

ros2 topic echo /uav/px4/connected std_msgs/msg/Bool \
  --once --qos-durability transient_local \
  | tee "$RUN_DIR/initial_px4_connection.txt"

ros2 topic echo /uav/px4/battery_bridge_status std_msgs/msg/String \
  --once --qos-durability transient_local \
  | tee "$RUN_DIR/initial_battery_bridge.txt"
```

最高档应满足：

- 障碍 manifest：`requested=33`、`spawned=33`、`failures=[]`，路线为 `bounded_random`。
- 能量：`ready=true`、`energy_balance_ok=true`。
- PX4 连接：`data: true`。
- 电池桥：`SYNCED:paper_energy_model`。

未就绪时先等待，再重复对应检查，不要盲目反复发任务。
`--once` 收到一条消息就退出；`--qos-durability transient_local` 用于接收节点保留的最近状态。

## 五、终端二：提交配送任务

```bash
GOAL="{targets: ['laboratory', 'dormitory_2'], target_floors: [3, 8], payload_masses_kg: [0.30, 0.30], return_home: true}"
printf '%s\n' "$GOAL" | tee "$RUN_DIR/mission_goal.yaml"

ros2 action send_goal \
  /regional_delivery/execute_mission \
  cooperative_delivery_interfaces/action/ExecuteCooperativeDelivery \
  "$GOAL" \
  --feedback \
  2>&1 | tee "$RUN_DIR/mission.log"
```

这是 Action 请求。`Goal accepted` 表示任务已被接受；后续反馈进入
`UGV_PARKING`、`UAV_TAKEOFF`、`UAV_TRANSPORT` 等执行阶段，才说明开始执行。
终端二随后持续记录反馈和最终结果。保留两个终端，测试会自行继续。
不要重复执行 send_goal 给仍在运行的同一场景重复发单。

最终 `success: true` 才是整单成功；此例应有 `completed_targets: 2`。
`success: false` 时保留日志中的 message。仅出现 `Goal accepted` 不代表配送成功。

## 六、如何修改命令

启动结构：`ros2 launch 包名 启动文件 参数名:=参数值`。

| 启动参数 | 含义及可选值 |
| --- | --- |
| `gui:=true` | 打开 Gazebo 观察窗口；`false` 时仍运行物理仿真 |
| `rviz:=true` | 打开 RViz；`false` 关闭该观察窗口 |
| `rviz_render_driver:=hardware` | 继承终端中的 GPU 设置；可选 hardware、softpipe、llvmpipe |
| `vehicle:=all` | 四车；当前九电池能量约束要求四车齐全 |
| `delivery_mode:=cooperative` | 当前空地协同模式 |
| `enable_energy_constraints:=true` | 启用能量预算、充电与余量约束 |
| `enable_dynamic_obstacles:=true` | 生成动态障碍 |
| `obstacle_density:=extreme` | 最高档；其他值见下表 |
| `obstacle_seed:=42` | 场景随机种子；改变整数后重启可换一组随机输入 |
| `obstacle_motion:=random` | 连续随机运动；`route` 为固定路线对照 |
| `visualize_sensor_rays:=true` | 可追加到 launch 命令，显示传感器射线；默认 false |
| `rviz_config:=/绝对路径/文件.rviz` | 可追加以使用自己的 RViz 配置 |

| 障碍密度 | 地面 | 空中 |
| --- | ---: | ---: |
| `none` | 0 | 0 |
| `low` | 6 | 3 |
| `medium` | 9 | 6 |
| `high` | 12 | 9 |
| `very_high` | 15 | 12 |
| `extreme` | 18 | 15 |

固定种子控制伪随机输入，不保证不同运行时序下整场物理轨迹完全相同。
改变启动参数需先关闭旧仿真，再重新启动。

任务结构：`ros2 action send_goal 动作名称 接口类型 "YAML请求" --feedback`。

| 请求字段 | 含义 |
| --- | --- |
| `targets` | 目的地标识数组；不是中文显示名称 |
| `target_floors` | 与 targets 一一对应的楼层数组 |
| `payload_masses_kg` | 与 targets 一一对应的载荷质量数组，单位 kg |
| `return_home` | `true` 为完成后返回中央总站 |

例如增加图书馆二楼、0.20 kg：

```bash
GOAL="{targets: ['laboratory', 'dormitory_2', 'library'], target_floors: [3, 8, 2], payload_masses_kg: [0.30, 0.30, 0.20], return_home: true}"
```

修改 GOAL 后重新执行保存请求和 send_goal 的命令；在新的、初始状态正确的场景中执行。
三个数组按索引绑定；增加目的地时要同时增加对应楼层和载荷。
系统按区域分组和容量分批，因此数组绑定关系不代表全局实际访问顺序。

当前最多 10 个目标，每件载荷不超过 1 kg；显式楼层必须为正整数且不超过楼栋层数。
如果整单均在楼门口地面交付，用 `target_floors: []`，不要写显式 `[0, 0]`。

可用目的地：

| 中文名称 | targets 值 |
| --- | --- |
| 教学楼 | `teaching_building` |
| 图书馆 | `library` |
| 实验楼 | `laboratory` |
| 创新中心 | `innovation_center` |
| 宿舍 1～4 号楼 | `dormitory_1`、`dormitory_2`、`dormitory_3`、`dormitory_4` |
| 食堂 | `cafeteria` |
| 体育馆 | `gymnasium` |

完整本地参数和接口可查看：

```bash
ros2 launch campus_regional_delivery regional_campus.launch.py --show-args
ros2 interface show cooperative_delivery_interfaces/action/ExecuteCooperativeDelivery
```

## 七、结束测试

正常结束：等待终端二返回最终结果，再在终端一按 Ctrl+C 关闭仿真。
等待所有子进程退出后再归档，不要在日志仍写入时压缩。

提前结束：为了保留终端二的最终结果记录，另开一个临时终端，执行：

```bash
cd /home/wqi/design_final/wqi_final/simulation_ws
source ./setup_workspace.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export RUN_DIR="$(cat "$WQI_EXPERIMENT_RESULTS_DIR/current_manual_run.txt")"
export ROS_LOG_DIR="$RUN_DIR/ros_logs"

ros2 service call \
  /regional_delivery/execute_mission/_action/cancel_goal \
  action_msgs/srv/CancelGoal \
  "{}" \
  2>&1 | tee "$RUN_DIR/cancel_request.log"
```

空请求会取消该配送 Action 服务上的全部活动目标。`return_code: 0` 仅表示取消已接受，
并不表示回收已结束。等待终端二返回最终结果，并检查无人机状态：

```bash
ros2 topic echo /uav/state std_msgs/msg/Int8 \
  --once --qos-durability transient_local
```

`data: 0` 为飞控报告落地；若还需要确认停靠，另读：

```bash
ros2 topic echo /uav/docked_carrier std_msgs/msg/String \
  --once --qos-durability transient_local
```

之后在终端一按 Ctrl+C 关闭仿真。
如果故障导致回收始终不能结束，可以按停止指令关闭纯仿真，但须保留异常并记录
“人工终止、着陆未确认”，不要记录成配送成功或已验证回收。
在终端二直接按 Ctrl+C 只是停止当前命令/客户端，不能当作服务端任务已取消。

## 八、终端二：完整归档日志

确保终端一仿真已退出，终端二的 send_goal 已返回；若未返回，先 Ctrl+C 结束客户端。

```bash
cd /home/wqi/design_final/wqi_final/simulation_ws
source ./setup_workspace.bash
export RUN_DIR="$(cat "$WQI_EXPERIMENT_RESULTS_DIR/current_manual_run.txt")"
```

下面从本轮启动日志提取运行配置目录和 PX4 飞行日志路径，复制到本轮目录。
整段复制，最后单独一行的 PY 也要复制：

```bash
python3 - <<'PY'
from pathlib import Path
import os
import re
import shutil

run = Path(os.environ['RUN_DIR'])
text = (run / 'simulation.log').read_text(errors='replace')
build_root = Path(os.environ['WQI_BUILD_ROOT'])

# 复制本轮实际生成的 RViz、Nav2 等配置，支持构建根目录覆盖。
pattern = re.escape(str(build_root / 'generated_models')) + r'/regional_campus_[a-zA-Z0-9_]+'
for value in sorted(set(re.findall(pattern, text))):
    source = Path(value)
    if source.is_dir():
        shutil.copytree(source, run / 'generated_configuration' / source.name,
                        dirs_exist_ok=True)
        print('已保存配置：', source.name)

# PX4 每次解锁可能产生一个独立 .ulg；复制日志中提到的全部文件。
rootfs = Path(os.environ.get('PX4_AUTOPILOT_DIR',
    str(build_root / 'px4/PX4-Autopilot'))) / 'build/px4_sitl_default/rootfs'
for value in sorted(set(re.findall(
        r'\./log/\d{4}-\d{2}-\d{2}/\d{2}_\d{2}_\d{2}\.ulg', text))):
    source = rootfs / value
    if source.is_file():
        target = run / 'px4_logs' / Path(value).relative_to('log')
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
        print('已保存飞行日志：', target.name)
    else:
        print('未找到飞行日志，保留原始引用：', source)
PY
```

再压缩并生成校验文件：

```bash
mkdir -p "$WQI_EXPERIMENT_RESULTS_DIR/archives"
ARCHIVE="$WQI_EXPERIMENT_RESULTS_DIR/archives/$(basename "$RUN_DIR").tar.gz"

tar -czf "$ARCHIVE" \
  -C "$(dirname "$RUN_DIR")" \
  "$(basename "$RUN_DIR")"

sha256sum "$ARCHIVE" > "$ARCHIVE.sha256"
ls -lh "$ARCHIVE" "$ARCHIVE.sha256"
```

保留原始目录和压缩包。实验目录默认是仓库外的 `~/design_final_artifacts/experiment_results/`，
也可在加载工作空间前设置 `WQI_EXPERIMENT_RESULTS_DIR`。
未解锁的测试可能没有 PX4 .ulg；simulation.log、mission.log 和 ros_logs 仍应保留。
下次新测试从第一步创建新的 RUN_ID/RUN_DIR；不要把多轮日志写入同一目录。

## 九、Bash 命令结构速查

| 写法 | 作用 |
| --- | --- |
| `cd 路径` | 切换当前目录 |
| `source 文件` | 把环境设置加载到当前终端 |
| `export 名称=值` | 给之后启动的程序传递环境变量 |
| `"$RUN_DIR"` | 使用变量；双引号防止路径被空格拆分 |
| `$(命令)` | 使用命令输出，例如日期或当前日志目录 |
| 行末 `\` | 把多行连接成同一条命令；反斜杠后不要再加空格 |
| `参数:=值` | ROS launch 参数赋值 |
| `{字段: 值}` | ROS 消息/Action 请求的 YAML；冒号后保留空格 |
| `2>&1` | 把错误输出并入正常输出 |
| `| tee 文件` | 在终端显示输出，同时写入文件 |
| `set -o pipefail` | 使前方程序失败能反映到整条管道状态 |
| `tar -czf 包.tar.gz` | 创建 gzip 压缩归档；`-C` 指定打包起始目录 |

不要在这些命令前加 sudo；当前用户应使用自己的 ROS 环境和图形会话。
本说明仅整理手动操作，不代表已经启动了一轮新测试。
