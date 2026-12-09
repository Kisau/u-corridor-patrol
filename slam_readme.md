# 2D SLAM 建圖：專案狀態與操作手冊

本文件用於**建立新環境的 2D 地圖**。建圖時不執行 `u_corridor_patrol` 的ㄇ字巡檢 FSM，也不自動發布移動速度。

## 1. 目前專案狀態

以下是 **2026-12-09（台灣時間）** 在 `robot-dev` 容器內確認的狀態；容器或節點重啟後，請重新執行第 3 節的檢查。

| 項目 | 目前狀態 |
| --- | --- |
| 容器與系統 | `robot-dev` 正在執行；Ubuntu 20.04 Focal、arm64、ROS 2 Humble |
| 工作目錄 | 主機 `/home/yu/ros2_ws/5floor_newproject/u-corridor-patrol`；容器 `/workspace/5floor_newproject/u-corridor-patrol` |
| 建置 | `colcon build --symlink-install --packages-up-to wheeltec_uart_bridge u_corridor_patrol slam_toolbox` 已成功；`slam_toolbox` 與 `map_saver_cli` 可用 |
| 雷射 | `/x10/lslidar_driver_node` 正在發布 `/x10/scan`，約 12 Hz，`frame_id=laser_link`；只有一個雷射 publisher |
| 底盤 | `/wheeltec_uart_bridge` 已連接 `/dev/ttyACM0`，發布 `/odom` 約 20 Hz；只有一個 odom publisher |
| 建圖 | `/slam_toolbox` 與 `/robot_state_publisher` 正在執行；`/map` 解析度 0.05 m，地圖資料可經 rosbridge 讀取 |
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

若頁面顯示無法連線，先在主機檢查 `systemctl status robot-rosbridge.service`，並在容器內確認 `/rosbridge_websocket`。該服務已設定開機啟動；若服務異常，可在主機執行 `sudo systemctl restart robot-rosbridge.service`。不要另外手動啟動第二份 rosbridge。

rosbridge 和建圖節點必須使用相同的 DDS 設定；目前 rosbridge 服務使用 `rmw_fastrtps_cpp`。手動啟動建圖節點的每個終端也要設定：

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

地圖資料在 ROS topic `/map`，不是未經儲存就會自動產生的圖片檔。建圖完成後請依第 5 節存檔。

## 3. 每次開始建圖

**先檢查是否已在執行。** 目前雷射、bridge、SLAM 都已啟動，不要再啟動第二份。新開終端時先進入容器並載入環境：

```bash
docker exec -it robot-dev bash
source /opt/ros/humble/install/setup.bash
source /workspace/5floor_newproject/u-corridor-patrol/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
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

若主機已有 `/dev/ttyACM0`，但容器內沒有，通常是容器早於 USB 串口出現時啟動。先在主機確認 `ls -l /dev/ttyACM0` 的 major/minor 裝置編號；本機 2026-12-09 為 `166, 0`，可用 `docker exec -u root robot-dev mknod /dev/ttyACM0 c 166 0` 補入容器。下次容器重新建立或串口編號改變時，必須重新核對，不能盲用舊編號。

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

新 checkout 若沒有 `src/slam_toolbox`、`src/navigation2`、`src/bond_core`，先用 `vcs import src --input slam_toolbox.repos` 取得 `.repos` 記錄的官方 Humble 分支來源。Navigation2 只需 `nav2_common`、`nav2_msgs`、`nav2_util`、`nav2_map_server`；在 `src/navigation2` 執行 `git sparse-checkout init --cone` 和 `git sparse-checkout set nav2_common nav2_msgs nav2_util nav2_map_server`，避免 colcon 掃描其他 Nav2 套件。`slam_toolbox` 原始碼內含 Karto SDK 和 Ceres solver；`bond_core` 提供 `bond`、`bondcpp`、`smclib`。

這個 Ubuntu 20.04 Focal 容器不應混裝 Jammy 的 ROS deb。曾確認的 Focal 系統相依包括 `libsuitesparse-dev`、`libceres-dev`、`libtbb-dev`、`libgraphicsmagick++1-dev`、`graphicsmagick-libmagick-dev-compat`；新容器仍要依實際 rosdep 和 colcon 錯誤核對，不可假定已安裝。SLAM Toolbox 與 Nav2 map server 在此環境採 Humble 相容原始碼建置。

## 7. 為何開機後節點會消失

ROS 節點是執行中的程序，不會因為專案已建置就自動存在。目前主機的 `pig-pen-patrol.service` 雖為 enabled，但這次開機因 `dev-ttyACM0.device` 相依未就緒而沒有啟動；它的 drop-in 將啟動模式設為 `AUTO`，可能啟動巡檢與速度來源，**建圖時不要用它來恢復節點**。`robot-rosbridge.service` 是另一個獨立服務，只提供瀏覽器連線，不能代替雷射、底盤 bridge 或 SLAM。

每次開機後，先確認容器、主機和容器內的串口，再依第 3 節檢查已有節點並只啟動缺少的部分。啟動後先確認 `/cmd_vel` 沒有非預期的 publisher；建圖期間不要啟動巡檢 FSM。若日後要改成開機自動建圖，應另做一個不啟動巡檢的服務，並處理 USB 串口晚於容器出現的情況。

## 8. Odom、移動建圖與閉環驗證

先在容器終端執行第 3 節的 `source` 與 `export RMW_IMPLEMENTATION=rmw_fastrtps_cpp`。用 `ros2 topic hz /odom` 確認約 20 Hz，並用 `ros2 topic echo /odom --once --field pose.pose` 記錄每次測試前後的位置與四元數；`ros2 run tf2_ros tf2_echo odom base_link` 可直接讀到 yaw 角。`ros2 topic echo /odom --once --field twist.twist` 可核對速度方向。這個 bridge 將控制板回傳的 `vx`、`wz` 積分為 odom，沒有融合 IMU 航向；比較時應使用原始 `/odom`，不要用受 SLAM 修正的 `map` 座標代替。

1. **靜止：**車停穩後觀察 20–30 秒，`twist` 應趨近零，位置及角度不應持續明顯漂移。
2. **直線：**在安全場地用已驗證的手動控制源低速前進已量好的 1 m，停穩後比較 odom 前後位置；再倒退 1 m 回到標記。前進距離可用 `sqrt((x1-x0)^2+(y1-y0)^2)` 計算。檢查正負方向、距離誤差及回到原點的殘差。
3. **原地轉向：**在地面標出起始朝向，低速轉約 90°，停穩後比較實測角度與 `tf2_echo` 的 yaw 變化；再反方向轉回。檢查角度、方向及回正殘差。
4. **短閉合路線：**走一個寬敞、可量測的小矩形或折返路線，回到起點標記。記錄 odom 終點與起點的位置及角度差。odom 本身會累積誤差；若誤差過大，先查輪徑、輪距、控制板回報、輪胎打滑與時間戳。
5. **移動建圖：**在雷射外參與 TF 都確認後，低速走出新區域，觀察即時 `/map` 是否擴展、牆線是否連續、有沒有重影或突然跳動。SLAM 的 scan matching 可能掩蓋 odom 偏差，因此要保留前四步的原始 odom 結果。
6. **閉環與存圖：**沿不同路線返回先前掃過的區域，觀察新舊牆線是否對齊、地圖是否一致；只靠靜止地圖或一次往返不能證明閉環可靠。最後先停車，再依第 5 節儲存地圖並檢查輸出的 YAML 與影像。

如果使用 `/cmd_vel` 做測試，先確認只有預期的一個速度來源；bridge 的速度命令逾時設定為 0.5 秒，單次 `ros2 topic pub --once` 無法維持移動。測試時保持急停可用，先停速度來源、確認車已停，再停止 SLAM 或 bridge。

確認 `ros2 topic info /cmd_vel` 顯示沒有其他 publisher、車前方留有空間後，可在已載入環境的容器終端用下列命令以約 0.05 m/s 前進；**看地面 1 m 標記，到達即按 Ctrl-C**，不要只靠時間估算距離：

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.05}, angular: {z: 0.0}}'
```

接著明確發送零速度，確認車已停穩，再記錄測試後的 `/odom`：

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
ros2 topic echo /odom --once --field pose.pose
```
