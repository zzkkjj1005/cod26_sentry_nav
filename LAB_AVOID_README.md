# cod26_sentry_nav — v2 实验室实时避障版 (`v2-lab-avoid`)

> 说明：`main` 分支保留了 **v1 赛场导航版**（含静态赛场地图参数），本分支 `v2-lab-avoid` 在 `main` 基础上新增了 **无地图纯雷达 3D 实时绕障、底盘串口安全桥接（含 180° 坐标系对齐）和实时可视化工具**，不会覆盖 `main`。

## 本分支新增 / 修改内容

1. **底盘串口安全桥接与 180° 坐标系对齐**
   - `src/cod_navigation/src/ros2_simple_serial/src/cod_serial.cpp`
     - 修复 `angular.z` 字段读取、常驻打开 `/dev/chassis` 并支持自动重连
     - 每次发送带 `#` 同步头（`#vel=vx,vy,wz#`），防止底盘 STM32 串口状态机卡死
     - `0.40 s` 看门狗超时自动下发 `#vel=0,0,0##stop=1#` 急停
     - 内置线速度/角速度限幅与死区保护
     - 新增 `lidar_yaw_offset_deg` 参数（默认 `180.0`，适配 **Mid-360s 线缆口朝车头** 的安装方式；若以后线缆口朝车尾改为 `0.0`）
2. **实验室纯雷达实时绕障启动与参数**
   - `src/cod_navigation/src/cod_bringup/launch/lab_avoid_launch.py`
   - `src/cod_navigation/src/cod_bringup/params/lab_avoid_params.yaml`
     - 去除静态赛场图，local / global costmap 全部使用 3D STVL 实时点云体素层 + 膨胀层
     - 3 Hz 全局实时重规划 + 15 Hz 局部点云避障 + 25 Hz MPPI 轨迹优化
     - 已调优为“无障优先走直线、2.6 m 内遇障实时侧移绕过并回中线”（实测 4 m 绕障 `16.2 s` 到点、终点横向误差 `4.1 cm`）
3. **测试与可视化工具 (`tools/`)**
   - `tools/send_lab_goal.py`：一键发送车头前方目标点（带实时重规划监控与反方向自动急停保护）
   - `tools/nav_web_viewer.py`：局域网浏览器 2D 实时点云/里程计可视化（端口 `8090`）
   - `tools/live_lidar.rviz`：RViz2 实时 3D 点云 + 局部代价地图 + 绿色规划路径视图（无静态场地图）
   - `tools/chassis_obstacle_stop_test.py`：底盘低速直行遇障急停/移开恢复测试脚本
   - `tools/72-chassis-rm.rules`：底盘 C 板固定 `/dev/chassis` udev 规则（避免与 `/dev/gimbal` 冲突）

## 快速运行步骤（机载电脑）

```bash
# 1. 编译更新的包
source /home/kanin/cod26/setup_env.sh
cd /home/kanin/cod26
colcon build --packages-select cod_serial_ul26 cod_bringup --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source /home/kanin/cod26/setup_env.sh

# 2. 启动 Mid-360s 雷达驱动
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# 3. 启动实验室实时绕障导航栈（含底盘串口驱动）
ros2 launch cod_bringup lab_avoid_launch.py enable_chassis:=true

# 4. 可视化（任选其一）
rviz2 -d /home/kanin/cod26/tools/live_lidar.rviz
# 或浏览器访问 http://<机载电脑IP>:8090
python3 /home/kanin/cod26/tools/nav_web_viewer.py

# 5. 发送前方 4 米实时绕障目标
python3 /home/kanin/cod26/tools/send_lab_goal.py --dist 4.0 --timeout 55.0 --chassis-yaw-offset 180.0
```
