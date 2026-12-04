# 實車 2D 建圖（ROS 2 Humble / Ubuntu 20.04）

本流程只執行 SLAM 建圖，不啟動 `u_corridor_patrol` 巡檢 FSM。容器內 workspace 是 `/workspace/5floor_newproject/u-corridor-patrol`。

## 來源與建置

Focal 的 apt source 沒有 `ros-humble-slam-toolbox` 或 `ros-humble-nav2-map-server`。`slam_toolbox.repos` 記錄官方 Humble 分支來源：SLAM Toolbox、Navigation2、bond_core。SLAM Toolbox 的 Karto SDK 和 Ceres solver 隨原始碼一起建置，不需另外找獨立 repository。Navigation2 只需要 `nav2_common`、`nav2_msgs`、`nav2_util`、`nav2_map_server`；`bond_core` 提供 `bond`、`bondcpp`、`smclib`。不要混用 Jammy deb。

在新 workspace 可用 `vcs import src --input slam_toolbox.repos` 取得來源，並在 `src/navigation2` 執行 `git sparse-checkout init --cone`、`git sparse-checkout set nav2_common nav2_msgs nav2_util nav2_map_server`，避免 colcon 掃描無關的 Nav2 套件。外部 checkout 由 `.gitignore` 排除，版本來源由 `.repos` 記錄。

容器的 Focal 系統相依：`libsuitesparse-dev`、`libceres-dev`、`libtbb-dev`、`libgraphicsmagick++1-dev`、`graphicsmagick-libmagick-dev-compat`。確認相依後，在容器內逐行執行：

```bash
cd /workspace/5floor_newproject/u-corridor-patrol
source /opt/ros/humble/install/setup.bash
colcon build --symlink-install --packages-up-to wheeltec_uart_bridge u_corridor_patrol slam_toolbox
source install/setup.bash
```

## 建圖前

URDF 的 `laser_joint` 設為 `xyz="0 0 0.38" rpy="0 0 0"`。這是模型外參，必須量測實車雷射相對 `base_link` 的位置和方向後核對；尚未量測時不可視為已校正。建圖時只允許 bridge 發布 `odom → base_link`、robot_state_publisher 發布 `base_link → laser_link`、slam_toolbox 發布 `map → odom`。不要同時執行 Gazebo 或其他 odom / 靜態 TF publisher。

三個終端都先進入容器，然後各自執行 `source /opt/ros/humble/install/setup.bash` 和 `source /workspace/5floor_newproject/u-corridor-patrol/install/setup.bash`。

**A：確認已在跑的雷射 driver。** `ros2 topic info /x10/scan -v` 應只有一個 publisher；再用 `ros2 topic hz /x10/scan` 確認持續更新。不啟動第二個 LiDAR driver。

**B：啟動唯一 bridge。** 先核對 `/dev/ttyACM0` 確為底盤串口，並確認沒有現成 bridge 節點：

```bash
ros2 node list
ros2 run wheeltec_uart_bridge wheeltec_uart_bridge_node --ros-args --params-file /workspace/5floor_newproject/u-corridor-patrol/install/wheeltec_uart_bridge/share/wheeltec_uart_bridge/config/real_robot.yaml
```

**C：啟動建圖。**

```bash
ros2 launch u_corridor_patrol slam_mapping.launch.py
```

可在 A 終端檢查：

```bash
ros2 topic hz /x10/scan
ros2 topic hz /odom
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link laser_link
```

在地圖有內容後儲存（產生 `map_new_environment.yaml` 與影像）：

```bash
ros2 run nav2_map_server map_saver_cli -f /workspace/5floor_newproject/u-corridor-patrol/map_new_environment --ros-args -p map_subscribe_transient_local:=true
```

僅在安全場地手動低速移動；建圖期間不啟動巡檢 FSM。結束時先停止速度來源並確認車輛已停，再 Ctrl-C 停止 SLAM 與 bridge。
