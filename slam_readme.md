# 2D SLAM 建圖：專案狀態與操作手冊

本文件用於**建立新環境的 2D 地圖**。建圖時不執行 `u_corridor_patrol` 的ㄇ字巡檢 FSM，也不自動發布移動速度。

專案資料夾已從 `u-corridor-patrol` 改名為 `u-corridor-slam`；以下命令使用新路徑。未來的 Nav2 點圖導航放在相鄰的 `../u-corridor-nav2`，尚未完成。內部 ROS 套件名稱 `u_corridor_patrol` 暫時不變。

## 已存地圖的雷射定位測試（AMCL）

最新測試地圖是專案根目錄的 `map_20261210_065459.yaml` 與同名 `.pgm`。這個流程**載入舊圖並定位**，不繼續建圖、不啟動巡檢 FSM，也不發布 `/cmd_vel`。不要同時執行 `slam_mapping.launch.py`，因為 AMCL 與 SLAM Toolbox 都會發布 `map → odom`。

在**主機終端**執行：

```bash
cd /home/yu/ros2_ws/5floor_newproject/u-corridor-slam
bash start_localization_test.sh start
bash start_localization_test.sh status
```

腳本只在缺少時啟動雷射 driver 與唯一的 `wheeltec_uart_bridge`，接著啟動 `robot_state_publisher`、Map Server 和 AMCL，並將兩個 lifecycle 節點切換到 active。它會檢查沒有建圖 SLAM、巡檢節點或 `/cmd_vel` 發布者。若已有其他程序提供雷射或 bridge，會沿用而不重複啟動。

主機瀏覽器開啟 [localization_live_map.html](localization_live_map.html)，或執行：

```bash
firefox file:///home/yu/ros2_ws/5floor_newproject/u-corridor-slam/localization_live_map.html
```

畫面顯示已載入的 `/map`。請先依**實車當下的位置與車頭朝向**，在地圖上從車子所在格往車頭方向拖曳，送出 AMCL 初始位置。藍色箭頭是 AMCL 估計位置，紅點是以目前 URDF 雷射外參投影的掃描。初始位置未設定前，`/amcl_pose` 和 `map → odom` 不會有有效定位輸出。若不確定車在哪裡，先對照門口、轉角等現場特徵；不要猜位置。

初始位置設定後，先在原地觀察紅點是否大致貼合牆線；再由人在安全場地手動低速移動少量距離，觀察藍色箭頭能否跟隨實車、往返時是否仍貼合。這只能驗證定位的一部分，還不能當作自動導航完成。URDF 中雷射高度與方向仍是模型值，應以實車安裝實測核對。

定位完成時，先停止所有速度來源、現場確認車已停，再在主機執行：

```bash
bash start_localization_test.sh stop
bash start_localization_test.sh status
```

`stop` 只停止這個腳本自行啟動的程序。Map Server 的地圖路徑可在 `localization_test.launch.py` 用 `map:=` 改選其他存圖；預設使用本節所列的最新存圖。

## 0. 從零開始：啟動、建圖、存圖、停止

以下分成**主機終端**和**Docker 容器終端**。每行各自執行；不要在容器裡執行 `docker` 或 `systemctl`。

### 步驟 1：主機確認容器與串口

在主機終端執行：

```bash
docker ps --filter name=robot-dev
ls -l /dev/ttyACM0
```

若 `docker ps` 沒有顯示正在執行的 `robot-dev`，先在主機執行 `docker start robot-dev`。若主機沒有 `/dev/ttyACM0`，先檢查底盤 USB 串口，**不要啟動 bridge 或下速度命令**。容器有時早於 USB 裝置啟動，這種情況請看第 3 節的串口排查。

### 步驟 2：主機啟動建圖資料鏈

仍在主機終端，進專案並執行啟動腳本：

```bash
cd /home/yu/ros2_ws/5floor_newproject/u-corridor-slam
bash start_odom_test.sh start
```

腳本會檢查現有節點，只補啟動缺少的 LiDAR driver、`wheeltec_uart_bridge`、`robot_state_publisher` 和 `slam_toolbox`。它**不發布 `/cmd_vel`、不啟動巡檢 FSM**。成功時應看見 `/x10/scan`、`/odom`、`/map` 各有一個 publisher，`/cmd_vel` 的 publisher 數為 0。若腳本警告 `/x10/scan` 或 `/map` 沒有新資料，先排查感測器與 TF，不要把「節點存在」當成建圖成功。

要用瀏覽器看即時地圖，主機的 `robot-rosbridge.service` 也要在執行。檢查：

```bash
systemctl is-active robot-rosbridge.service
```

只有顯示非 `active` 時，才在主機執行 `sudo systemctl start robot-rosbridge.service`。它是獨立服務，建圖腳本不會重複啟動它。

### 步驟 3：開啟即時地圖

在主機用瀏覽器開啟 [slam_live_map.html](slam_live_map.html)，或執行：

```bash
firefox file:///home/yu/ros2_ws/5floor_newproject/u-corridor-slam/slam_live_map.html
```

這個頁面顯示當次 SLAM 的即時 `/map`。之前存成 `.pgm` 的地圖是靜態檔案，不會隨新 session 更新；若頁面顯示舊畫面，先重新整理頁面。

### 步驟 4：在容器內手動低速建圖

另開一個**主機終端**，逐行進容器並載入相同的 ROS / DDS 環境：

```bash
docker exec -it robot-dev bash
source /opt/ros/humble/install/setup.bash
source /workspace/5floor_newproject/u-corridor-slam/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 topic info /cmd_vel
```

確認沒有其他非預期的速度 publisher、現場急停可用、路徑清空後，才用**唯一的一個**手動速度來源移動。下面是低速前進範例；車會持續走，按 **Ctrl-C** 才停止發布：

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.10}, angular: {z: 0.0}}'
```

車若偏右，可在停止上面的指令後，短暫使用正的 `angular.z` 微量左修正，再停止並觀察實車；不要同時執行兩個 `/cmd_vel` 發布者：

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.10}, angular: {z: 0.02}}'
```

建圖不要求每段走直。觀察地圖是否擴展，沿不同路線返回已掃過區域，看牆線能否對齊。若牆線重影、地圖跳動、TF 中斷或車輛行為異常，先停車再檢查。建圖期間不要啟動巡檢 FSM。

### 步驟 5：先停車，再存圖

在**發布速度的容器終端**按 Ctrl-C，然後送零速度；**現場確認車已停穩**：

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

SLAM 還在執行時，在已載入環境的容器終端存圖。下列命令以時間命名，避免覆蓋舊地圖：

```bash
ros2 run nav2_map_server map_saver_cli -f /workspace/5floor_newproject/u-corridor-slam/map_$(date +%Y%m%d_%H%M%S) --ros-args -p map_subscribe_transient_local:=true
```

看到 `Map saved successfully` 後，主機專案根目錄會有同名的 `.yaml` 與 `.pgm`。可在主機執行 `ls -lh map_*.yaml map_*.pgm`，再用圖片檢視器開啟對應的 `.pgm`；**新啟動 SLAM 不會修改舊的存檔**。

### 步驟 6：主機停止整次建圖 session

速度來源已停止、車已停、地圖已存後，回到**主機終端**：

```bash
cd /home/yu/ros2_ws/5floor_newproject/u-corridor-slam
bash start_odom_test.sh stop
bash start_odom_test.sh status
```

`stop` 會停止**這個腳本自行啟動的** LiDAR driver、bridge 和 SLAM。若腳本啟動前已有其他程序提供某個節點，該節點會保留；依 `status` 結果回到原本的終端或服務停止它，避免誤關其他工作。`robot-rosbridge.service` 是獨立的瀏覽器連線服務，這個 `stop` 不會關閉它；若確定沒有其他程式使用，再由主機執行 `sudo systemctl stop robot-rosbridge.service`。

**下一次重新建圖**直接重做步驟 1–4；新的 SLAM session 從新地圖開始。已存的地圖只有 `.pgm/.yaml`，不會自動載入到新的建圖 session。

## 1. 目前專案狀態

以下是 **2026-12-09 至 2026-12-10（台灣時間）** 在 `robot-dev` 容器內確認過的能力；這不是保證目前節點仍在運行。每次開始都依第 0 節重新檢查。

| 項目 | 已知狀態或限制 |
| --- | --- |
| 容器與系統 | `robot-dev`；Ubuntu 20.04 Focal、arm64、ROS 2 Humble |
| 工作目錄 | 主機 `/home/yu/ros2_ws/5floor_newproject/u-corridor-slam`；容器 `/workspace/5floor_newproject/u-corridor-slam` |
| 建置 | `colcon build --symlink-install --packages-up-to wheeltec_uart_bridge u_corridor_patrol slam_toolbox` 已成功；`slam_toolbox` 與 `map_saver_cli` 可用 |
| 雷射 | 曾確認 `/x10/scan` 約 12 Hz，`frame_id=laser_link` |
| 底盤 | 曾確認 `/wheeltec_uart_bridge` 連接 `/dev/ttyACM0`，發布 `/odom` 約 20 Hz |
| 建圖 | 曾確認 `/map` 解析度 0.05 m，可經 rosbridge 讀取；移動建圖的舊地圖出現過牆線重影 |
| 速度與巡檢 | 建圖腳本不發布 `/cmd_vel`，也不啟動巡檢 FSM |

雷射、odom、TF 與 SLAM 資料鏈已在靜止與低速移動時產生地圖；**牆線重影、閉環品質及雷射實測外參仍未驗證完成**，不能把舊地圖當作完整或已校正的成果。重啟會建立新的即時地圖，但不會自動修正重影原因。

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
firefox file:///home/yu/ros2_ws/5floor_newproject/u-corridor-slam/slam_live_map.html
```

頁面顯示即時 `/map`：白色為空閒、黑色為障礙、灰色為未知。它需要 `/slam_toolbox` 和 `localhost:9090` 的 rosbridge 都在運作。`slam_map_preview.png` 只是先前擷取的**靜態**預覽，不會更新。容器有 RViz2，但目前沒有連上圖形顯示；瀏覽器頁面是這台主機現成的即時檢視方式。

若頁面顯示無法連線，先在主機檢查 `systemctl status robot-rosbridge.service`，並在容器內確認 `/rosbridge_websocket`。該服務已設定開機啟動；若服務異常，可在主機執行 `sudo systemctl restart robot-rosbridge.service`。不要另外手動啟動第二份 rosbridge。

rosbridge 和建圖節點必須使用相同的 DDS 設定；目前 rosbridge 服務使用 `rmw_fastrtps_cpp`。手動啟動建圖節點的每個終端也要設定：

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

地圖資料在 ROS topic `/map`，不是未經儲存就會自動產生的圖片檔。建圖完成後請依第 5 節存檔。

## 3. 每次開始建圖

本節是**不用主機腳本、分開在不同容器終端手動啟動**的參考流程。平常請優先依第 0 節使用 `start_odom_test.sh`。手動啟動前先檢查是否已在執行，不要再啟動第二份。新開終端時先進入容器並載入環境：

```bash
docker exec -it robot-dev bash
source /opt/ros/humble/install/setup.bash
source /workspace/5floor_newproject/u-corridor-slam/install/setup.bash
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
ros2 run wheeltec_uart_bridge wheeltec_uart_bridge_node --ros-args --params-file /workspace/5floor_newproject/u-corridor-slam/install/wheeltec_uart_bridge/share/wheeltec_uart_bridge/config/real_robot.yaml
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
ros2 run nav2_map_server map_saver_cli -f /workspace/5floor_newproject/u-corridor-slam/map_$(date +%Y%m%d_%H%M%S) --ros-args -p map_subscribe_transient_local:=true
```

成功後，主機專案根目錄會出現以執行時間命名的 `.yaml` 與 `.pgm` 地圖影像；確認檔案存在且可讀。這是當次儲存的地圖，與即時 `/map` 不同。

結束順序：停止手動速度來源 → 確認車輛已停 → 儲存地圖 → 停止 SLAM 與 bridge。若依第 0 節使用主機腳本啟動，就執行 `bash start_odom_test.sh stop`；若是手動在不同容器終端啟動，則對各啟動終端按 Ctrl-C。雷射 driver 若為其他工作共用，依現場流程決定是否停止。若程序不是由你目前的終端啟動，可先用 `docker exec robot-dev ps -eo pid,args` 找出**確切**的啟動程序，再依來源停止；PID 會隨重啟改變，不要使用舊數字。

## 6. 只有新容器或修改程式時才需要建置

目前 workspace 已建置完成，平常重新建圖只需執行第 0 節。需要重建時在容器內逐行執行：

```bash
cd /workspace/5floor_newproject/u-corridor-slam
source /opt/ros/humble/install/setup.bash
colcon build --symlink-install --packages-up-to wheeltec_uart_bridge u_corridor_patrol slam_toolbox
source install/setup.bash
```

新 checkout 若沒有 `src/slam_toolbox`、`src/navigation2`、`src/bond_core`，先用 `vcs import src --input slam_toolbox.repos` 取得 `.repos` 記錄的官方 Humble 分支來源。Navigation2 只需 `nav2_common`、`nav2_msgs`、`nav2_util`、`nav2_map_server`；在 `src/navigation2` 執行 `git sparse-checkout init --cone` 和 `git sparse-checkout set nav2_common nav2_msgs nav2_util nav2_map_server`，避免 colcon 掃描其他 Nav2 套件。`slam_toolbox` 原始碼內含 Karto SDK 和 Ceres solver；`bond_core` 提供 `bond`、`bondcpp`、`smclib`。

這個 Ubuntu 20.04 Focal 容器不應混裝 Jammy 的 ROS deb。曾確認的 Focal 系統相依包括 `libsuitesparse-dev`、`libceres-dev`、`libtbb-dev`、`libgraphicsmagick++1-dev`、`graphicsmagick-libmagick-dev-compat`；新容器仍要依實際 rosdep 和 colcon 錯誤核對，不可假定已安裝。SLAM Toolbox 與 Nav2 map server 在此環境採 Humble 相容原始碼建置。

## 7. 為何開機後節點會消失

ROS 節點是執行中的程序，不會因為專案已建置就自動存在。主機的 `pig-pen-patrol.service` 曾因開機時 `dev-ttyACM0.device` 尚未就緒而啟動失敗；它的 drop-in 將啟動模式設為 `AUTO`，可能啟動巡檢與速度來源，**建圖時不要用它來恢復節點**。其 enabled/active 狀態可能隨系統設定改變，每次啟動前以實際 `systemctl` 結果為準。`robot-rosbridge.service` 是另一個獨立服務，只提供瀏覽器連線，不能代替雷射、底盤 bridge 或 SLAM。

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
