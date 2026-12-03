# 實機 ㄇ 字形巡邏 workspace

此 workspace 現在分為兩個 ROS 2 套件：

- `wheeltec_uart_bridge`：將 `/cmd_vel` 送給 STM32，讀取其回傳封包並發布 `/odom`、`/imu/data_raw`、`/battery_state`。
- `u_corridor_patrol`：訂閱 `/scan` 與 `/odom`，用走廊牆面匹配修正里程計，在操作員明確呼叫 arm service 後才執行 A→B→C→D→C→B→A。

巡邏節點啟動時保持 disarmed，持續送零速度。程式不能代替實體急停，也無法在電腦、USB 或串口失效時向 STM32 傳送停止命令；STM32 必須另有通訊 watchdog。

## 部署前必須確認

1. 在現場量測中心線的兩側長度、頂端長度和淨寬，更新 `src/u_corridor_patrol/config/patrol.yaml`。目前 23 m、22 m、2.4 m 是模擬值，不能假設等於現場。
2. 確認 LiDAR topic 是 `sensor_msgs/msg/LaserScan`，更新 `scan_topic` 與 `scan_frame`（範例值 `lidar_link` 只是佔位設定）。確認量測角度、`range_min/max`、更新頻率及 `frame_id`。
3. 測量 LiDAR 相對 `base_link` 的平面位置與偏航，更新 `scan_x/y/yaw`。當 frame 不是 `base_link` 時，必須提供實際外參；若 scanner frame 已是 base_link，三個外參應保持零。
4. 核對 STM32 UART 回傳封包確實為程式所用的 24-byte 格式、checksum、欄位順序及換算比例。未取得對應韌體/協議文件並實測前，不可把積分 odom 當成已驗證定位。
5. 確認 `/odom` 只有一個發布者，`odom -> base_link` TF 只有一個發布者。確認車放在 A 點、車頭朝 B，沒有其他 `/cmd_vel` publisher。
6. 確認實體急停可觸及，並測過 STM32 通訊逾時會停止馬達。先架高車輪完成方向、低速、timeout、Ctrl-C、拔線與重連驗收。

## ARM64 / ROS 2 Humble 建置

只在實機 Xavier/ARM64 的 ROS 2 Humble 環境內建置，不要複製其他架構的 `build/`、`install/`。

```bash
source /opt/ros/humble/install/setup.bash  # 若實際路徑是 setup.bash，改用 /opt/ros/humble/setup.bash
cd /workspace
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to wheeltec_uart_bridge u_corridor_patrol
source install/setup.bash
```

確保 Docker 有映射固定串口裝置（建議 udev symlink）及雷達網路；容器需使用與雷達 driver 相同的 ROS domain/RMW 設定。不要同時啟動原廠底盤節點或第二個串口 bridge。

## 首次啟動順序

先在終端 A 啟動 bridge；它啟動時只送零速度，並以設定檔把速度限制在 0.08 m/s、角速度 0.20 rad/s：

```bash
source /opt/ros/humble/install/setup.bash
source /workspace/install/setup.bash
ros2 run wheeltec_uart_bridge wheeltec_uart_bridge_node --ros-args \
  --params-file /workspace/src/wheeltec_uart_bridge/config/real_robot.yaml
```

先從雷達 driver 啟動實際 LiDAR，檢查：

```bash
ros2 topic type /scan
ros2 topic hz /scan
ros2 topic echo /scan --once
ros2 topic hz /odom
ros2 topic info /cmd_vel
```

再於終端 B 啟動巡邏節點。啟動不會開始巡邏：

```bash
source /opt/ros/humble/install/setup.bash
source /workspace/install/setup.bash
ros2 run u_corridor_patrol corridor_patrol --ros-args \
  --params-file /workspace/src/u_corridor_patrol/config/patrol.yaml
```

先確認 `/u_corridor/status`、`/odom`、`/scan` 都合理。預設 `start_acknowledgement` 是 `UNVERIFIED`，所以 arm 會被拒絕。完成場地與外參量測，確認車輛停在 A 點並朝 B、場地清空、急停可用、無其他速度 publisher 後，把設定改成 `AT_A_FACING_B`、重啟巡邏節點，再明確 arm：

```bash
ros2 service call /u_corridor/arm std_srvs/srv/Trigger {}
```

軟體停止請求：

```bash
ros2 service call /u_corridor/stop std_srvs/srv/Trigger {}
```

Ctrl-C 停止巡邏節點也會連續發布零速度。任何 LiDAR/odom 過期、牆面定位失敗、跨軌、停不下來或無進度都會 disarm 並要求人工重新 arm。出現 fail-stop 後先用實體急停並檢查原因，不要反覆重新 arm。

## 限制與實地驗收

- 目前巡邏只支援平坦、固定、近似矩形的走廊，不能處理人、動物、門、臨時障礙或地面落差；現有 scan 避障只作近距離 fail-stop，不是完整動態避障規劃。
- Wall matcher 使用已知尺寸的走廊地圖，不是 SLAM；尺寸或雷達安裝外參不準可能定位失敗或產生錯誤位置。
- bridge 的 odom 由底盤回報速度積分而來，會漂移。必須在不同路段、轉角和往返後量測實際誤差。
- 0.08 m/s 是保守 commissioning 值，不代表已在你的底盤/場地驗證安全；橋接端與 STM32 韌體的上限應不高於經現場核定的值。
- 本 workspace 變更沒有實際連接雷達、STM32、馬達或 Xavier。正式無人值守前，需由操作者完成硬體方向、停車距離、看門狗、感測器失效、重連、低速短程與完整往返驗收。
