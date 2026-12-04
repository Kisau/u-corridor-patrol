# 2D SLAM 建圖：專案狀態與操作手冊

本文件用於**建立新環境的 2D 地圖**。建圖時不執行 `u_corridor_patrol` 的ㄇ字巡檢 FSM，也不自動發布移動速度。

## 1. 目前專案狀態

以下是 **2026-12-04 17:21（台灣時間）** 在 `robot-dev` 容器內確認的狀態；容器或節點重啟後，請重新執行第 3 節的檢查。

| 項目 | 目前狀態 |
| --- | --- |
| 容器與系統 | `robot-dev` 正在執行；Ubuntu 20.04 Focal、arm64、ROS 2 Humble |
| 工作目錄 | 主機 `/home/yu/ros2_ws/5floor_newproject/u-corridor-patrol`；容器 `/workspace/5floor_newproject/u-corridor-patrol` |
| 建置 | `colcon build --symlink-install --packages-up-to wheeltec_uart_bridge u_corridor_patrol slam_toolbox` 已成功；`slam_toolbox` 與 `map_saver_cli` 可用 |
| 雷射 | `/x10/lslidar_driver_node` 正在發布 `/x10/scan`，約 12 Hz，`frame_id=laser_link`；只有一個雷射 publisher |
| 底盤 | `/wheeltec_uart_bridge` 已連接 `/dev/ttyACM0`，發布 `/odom` 約 20 Hz；只有一個 odom publisher |
| 建圖 | `/slam_toolbox` 與 `/robot_state_publisher` 正在執行；`/map` 約 1 Hz，解析度 0.05 m，已有空閒與障礙格 |
| 速度與巡檢 | `/cmd_vel` 目前沒有 publisher；巡檢 FSM 沒有啟動 |

目前地圖只證明**靜止狀態的雷射、odom、TF 與 SLAM 資料鏈正常**。尚未經移動、閉環與實測外參驗證，不能把它當作完整或已校正的地圖。

專案中的主要檔案：

- `src/wheeltec_uart_bridge/config/real_robot.yaml`：真實串口、速度上限與 odom TF 設定。
- `src/u_corridor_patrol/urdf/four_wheel_diff_bs_robot.urdf`：四輪底盤與 `laser_link` 模型。
- `src/u_corridor_patrol/config/slam_toolbox.yaml`：建圖參數，使用 `/x10/scan`、`map`、`odom`、`base_link`。
- `src/u_corridor_patrol/launch/slam_mapping.launch.py`：只啟動 robot_state_publisher 與 SLAM Toolbox online async mapping。
- `slam_toolbox.repos`：官方 Humble 來源（SLAM Toolbox、Navigation2、bond_core）。Focal 沒有相應 Humble apt 套件，因此使用原始碼；不要改用 Jammy apt source 或 Jammy deb。
- `slam_live_map.html`：本機瀏覽器的即時地圖頁，使用現有 rosbridge 的 `localhost:9090`。

TF 應只有以下三段來源：

```text
map ── slam_toolbox ──> odom ── wheeltec_uart_bridge ──> base_link
                                                       │
                                                       └── robot_state_publisher（固定）──> laser_link
```

URDF 的雷射外參是模型值 `xyz="0 0 0.38" rpy="0 0 0"`。建圖品質取決於它與實車安裝位置、方向是否一致；尚未實測核對，**不可視為已校正**。建圖時不要另啟 Gazebo 或其他相同 TF 的發布者。

## 2. 現在要看地圖

在目前這台主機開啟 [slam_live_map.html](slam_live_map.html)，或在主機終端執行：

```bash
firefox file:///home/yu/ros2_ws/5floor_newproject/u-corridor-patrol/slam_live_map.html
```

頁面顯示即時 `/map`：白色為空閒、黑色為障礙、灰色為未知。它需要 `/slam_toolbox` 和 `localhost:9090` 的 rosbridge 都在運作。`slam_map_preview.png` 只是先前擷取的**靜態**預覽，不會更新。容器有 RViz2，但目前沒有連上圖形顯示；瀏覽器頁面是這台主機現成的即時檢視方式。

若頁面顯示無法連線，先用 `ros2 node list` 確認是否已有 `/rosbridge_websocket`。只有它確實沒有執行時，才在新的容器終端啟動其獨立安裝環境：

```bash
source /opt/ros/humble/install/setup.bash
source /workspace/install_humble_rosbridge/local_setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090 address:=127.0.0.1
```

地圖資料在 ROS topic `/map`，不是未經儲存就會自動產生的圖片檔。建圖完成後請依第 5 節存檔。

## 3. 每次開始建圖

**先檢查是否已在執行。** 目前雷射、bridge、SLAM 都已啟動，不要再啟動第二份。新開終端時先進入容器並載入環境：

```bash
docker exec -it robot-dev bash
source /opt/ros/humble/install/setup.bash
source /workspace/5floor_newproject/u-corridor-patrol/install/setup.bash
ros2 node list
```

若 `/x10/lslidar_driver_node`、`/wheeltec_uart_bridge`、`/slam_toolbox`、`/robot_state_publisher` 都在，直接跳到第 4 節檢查。若缺少節點，依下列順序分別在**不同終端**啟動。每個終端先執行上面兩個 `source` 指令。

### A. 雷射 driver

```bash
ros2 topic info /x10/scan -v
ros2 topic hz /x10/scan
```

`/x10/scan` 已有一個 publisher 且持續更新時，**不要啟動第二個 driver**。只有在 driver 確實沒有執行時，才在新終端載入其獨立環境並啟動：

```bash
source /opt/ros/humble/install/setup.bash
source /workspace/install_humble_lidar/local_setup.bash
ros2 launch lslidar_driver lslidar_m10p_launch.py
```

### B. 底盤 bridge

啟動前確認 `/dev/ttyACM0` 是底盤串口、現場急停可用，而且沒有既有 `/wheeltec_uart_bridge` 或非預期的 `/cmd_vel` publisher。bridge 在沒有新速度命令時送零速度；若已有速度來源，啟動後可能立即接收命令。

```bash
ls -l /dev/ttyACM0
ros2 node list
ros2 topic info /cmd_vel -v
ros2 run wheeltec_uart_bridge wheeltec_uart_bridge_node --ros-args --params-file /workspace/5floor_newproject/u-corridor-patrol/install/wheeltec_uart_bridge/share/wheeltec_uart_bridge/config/real_robot.yaml
```

bridge 日誌應顯示 `Connected to /dev/ttyACM0`。只保留一個 bridge。

### C. SLAM 建圖

確認沒有現成 `/slam_toolbox` 和 `/robot_state_publisher` 後執行：

```bash
ros2 launch u_corridor_patrol slam_mapping.launch.py
```

此 launch 使用真實時間（`use_sim_time=false`），不啟動巡檢 FSM。若只需要建圖，不要執行 `corridor_patrol`，也不要呼叫巡檢 arm service。

### 即時檢查

以下指令可在另一個已載入專案環境的容器終端**逐條**執行；`topic hz` 與 `tf2_echo` 需按 Ctrl-C 才會結束。

```bash
ros2 topic info /x10/scan -v
ros2 topic hz /x10/scan
ros2 topic info /odom -v
ros2 topic hz /odom
ros2 topic echo /map --once --field info --qos-durability transient_local
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link laser_link
ros2 topic info /cmd_vel -v
```

預期 `/x10/scan` 與 `/odom` 各只有一個 publisher，`/map` 由 SLAM 發布。`base_link → laser_link` 應為固定 TF，顯示模型高度 0.38 m。若沒有 `/map`，先檢查雷射、odom 與三段 TF；靜止時地圖輪廓不會持續擴展。

## 4. 實際建圖

先核對雷射外參、底盤 odom、場地與急停。只在安全場地使用**已驗證的手動速度來源**低速移動，觀察即時地圖是否隨路線擴展、牆線是否連續、往返時是否能對齊。建圖期間不要啟動巡檢 FSM。若牆線重影、地圖跳動、TF 中斷或車輛行為異常，先停車再檢查。

SLAM 初次讀到雷射時可能顯示最小量測距離警告：目前設定值低於雷射回報的下限時，SLAM Toolbox 會自動夾到掃描的 `range_min`。這個警告本身不表示地圖建立失敗；仍需看 `/map` 與實際建圖品質。

## 5. 儲存與停止

地圖建好、車已停穩後，**先存圖，再停止 SLAM**。在已載入專案環境的容器終端執行：

```bash
ros2 run nav2_map_server map_saver_cli -f /workspace/5floor_newproject/u-corridor-patrol/map_new_environment --ros-args -p map_subscribe_transient_local:=true
```

成功後，主機專案根目錄會出現 `map_new_environment.yaml` 與對應的地圖影像；確認檔案存在且可讀。這是當次儲存的地圖，與即時 `/map` 不同。若要保留多個版本，改用不同的 `-f` 前綴。

結束順序：停止手動速度來源 → 確認車輛已停 → 儲存地圖 → Ctrl-C 停止 SLAM 終端 → Ctrl-C 停止 bridge 終端。雷射 driver 若為其他工作共用，依現場流程決定是否停止。若程序不是由你目前的終端啟動，可先用 `docker exec robot-dev ps -eo pid,args` 找出**確切**的 SLAM launch 與 bridge PID，再用 `docker exec robot-dev kill -INT <PID>` 依序停止；PID 會隨重啟改變，不要使用舊數字。

## 6. 只有新容器或修改程式時才需要建置

目前 workspace 已建置完成，平常重新建圖只需執行第 3 節。需要重建時在容器內逐行執行：

```bash
cd /workspace/5floor_newproject/u-corridor-patrol
source /opt/ros/humble/install/setup.bash
colcon build --symlink-install --packages-up-to wheeltec_uart_bridge u_corridor_patrol slam_toolbox
source install/setup.bash
```

新 checkout 若沒有 `src/slam_toolbox`、`src/navigation2`、`src/bond_core`，先依 [README_SLAM_MAPPING.md](README_SLAM_MAPPING.md) 與 `slam_toolbox.repos` 取得官方 Humble 來源和 Focal 相依，再建置；不要將 Jammy 套件混入這個 Focal 容器。
