# RoboMaster 2027 3V3 官方二维 + 三维场地地图说明 (`rmul2027` 分支)

本分支在 `v2-lab-avoid`（实验室纯雷达绕障 + 180° 串口对齐 + 可视化工具）基础上，直接从 **RoboMaster 官网开源资料中心** 下载了 **RMUL 2027 3V3 官方三维场地模型 `RMUL2027_3V3_V1.0.0.stp`**，并完成标准 ROS 2 二维栅格地图 + 三维点云地图转换与代码适配。

> 官方来源：`https://bbs.robomaster.com/wiki/20204847/2319406`（基于 RMUC & RMUL 2027 规则手册 V1.0.0；若后续规则更新或现场道具微调，以最新规则手册和比赛现场为准）。

## 1. 新增地图文件一览 (`src/cod_navigation/src/cod_bringup/maps/`)

| 文件 | 格式与规格 | 说明 |
|---|---|---|
| `RMUL2027_3V3_V1.0.0.stp` | STEP ISO-10303-21 (1.99 MB) | 官方原版 2027 3V3 场地 CAD 三维模型 |
| `rmul2027.pgm` + `rmul2027.yaml` | 2D 栅格图 `252×172` px，`0.05 m/格` | 精确无重影的标准 ROS 2 OccupancyGrid（Nav2 `map_server` 直接加载） |
| `rmul2027.pcd` | 3D 点云图 Binary PCL v0.7，`76,197` 点（5 cm 体素，893 KB） | 与 2D 图**完全共坐标系**的官方 3D 表面点云（供 RViz2 叠加显示与后续 `small_gicp`/ICP 三维重定位） |
| `rmul2027_2d_preview.png` / `rmul2027_3d_preview.png` | 预览图 | 带坐标网格的 2D 栅格预览与 3D 透视高度预览 |

## 2. 统一坐标系约定（2D 与 3D 严格对齐）

- **原点 `(0.0, 0.0, 0.0)`**：精确位于 `12.0 m × 8.0 m` 赛场正中心地面（ROS 标准右手 Z-UP 坐标系）；
- **有效场内范围**：`X ∈ [-6.0, +6.0] m`（含外围挡 `[-6.3, +6.3]`），`Y ∈ [-4.0, +4.0] m`（含外围挡 `[-4.3, +4.3]`），`Z ∈ [0.0, +0.42] m`；
- **红蓝方对称**：红蓝方只需将坐标做 `(x, y) -> (-x, -y)` 中心对称（绕 Z 轴转 180°）即可复用同一套地图；
- **2027 场地结构核对**：
  - 对称两块 `20 cm` 垂直台阶高地（`X ∈ [-3.5,-1.5], Y ∈ [-1.0,+3.0]` 与 `X ∈ [+1.5,+3.5], Y ∈ [-3.0,+1.0]`）+ 内侧 `40 cm` 挡板 + 顶/底部 `27 cm` 连接挡板；
  - 对角两处 `40 cm` 角落设施（`[-6.0,-5.2] × [+3.5,+4.0]` 与 `[+5.2,+6.0] × [-4.0,-3.5]`，旧版 `rmul2026.pgm` 中缺失）。

## 3. 快速使用方式

### 场景 A：日常实验室实车绕障测试（无静态地图）
```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
ros2 launch cod_bringup lab_avoid_launch.py enable_chassis:=true
```

### 场景 B：2027 赛场模式（同时加载 2D 栅格图 + 3D 点云图）
```bash
# 先编译更新后的 cod_bringup
source /home/kanin/cod26/setup_env.sh
cd /home/kanin/cod26
colcon build --packages-select cod_bringup cod_serial_ul26 --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source /home/kanin/cod26/setup_env.sh

# 启动 2027 赛场导航栈（红方左下启动区示例：init_x=-5.0, init_y=-3.0）
# 离线在 RViz2 看图/模拟点目标时保持 enable_chassis:=false；真车上赛场改为 enable_chassis:=true
ros2 launch cod_bringup rmul2027_arena_launch.py enable_chassis:=false init_x:=-5.0 init_y:=-3.0 init_yaw:=0.0

# 打开 2027 2D+3D 联合视图
rviz2 -d /home/kanin/cod26/tools/rmul2027_arena.rviz
```
