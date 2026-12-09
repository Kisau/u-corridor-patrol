# u-corridor-patrol

WheelTec 四輪差速底盤的 ROS 2 Humble 專案。目前的主要用途是**在新環境建立 2D 地圖**；ㄇ字形巡檢 FSM 仍需現場參數和實車驗證，不屬於建圖啟動流程。

## 專案目前能做什麼

| 功能 | 套件或檔案 | 狀態 |
| --- | --- | --- |
| 底盤串口、速度命令與里程計 | `wheeltec_uart_bridge` | 使用 `/dev/ttyACM0`；發布 `/odom`、`/imu/data_raw`、`/battery_state`，接收 `/cmd_vel` |
| 2D 建圖 | `u_corridor_patrol` 的 `slam_mapping.launch.py`、`slam_toolbox` | 已建置並驗證靜止時的雷射、odom、TF、`/map` 資料鏈；移動建圖和閉環尚待驗證 |
| ㄇ字形巡檢 | `u_corridor_patrol` 的 `corridor_patrol` | 路線尺寸和雷射外參仍需實測；建圖時不啟動 |

**2026-12-09 實機觀察：**`/x10/scan` 約 12 Hz，`/odom` 約 20 Hz；`/map` 可經 rosbridge 顯示。這是當時的觀察，不代表重新開機後節點仍在，也不代表 odom 或地圖已完成校正。

## 環境與檔案

- 主機專案：`/home/yu/ros2_ws/5floor_newproject/u-corridor-patrol`
- Docker 容器：`robot-dev`；容器內專案：`/workspace/5floor_newproject/u-corridor-patrol`
- 系統：Ubuntu 20.04 Focal、arm64；ROS 2 Humble：`/opt/ros/humble/install`
- 雷射：`/x10/scan`，`sensor_msgs/msg/LaserScan`，`laser_link`
- 底盤：`src/wheeltec_uart_bridge/config/real_robot.yaml`
- SLAM：`src/u_corridor_patrol/config/slam_toolbox.yaml`
- 四輪底盤與雷射模型：`src/u_corridor_patrol/urdf/four_wheel_diff_bs_robot.urdf`
- 即時地圖頁：[slam_live_map.html](slam_live_map.html)
- 建圖啟動、檢查、驗證、存圖及原始碼建置：[slam_readme.md](slam_readme.md)

TF 預期由三個來源各自發布：`slam_toolbox` 的 `map → odom`、`wheeltec_uart_bridge` 的 `odom → base_link`、`robot_state_publisher` 的固定 `base_link → laser_link`。雷射外參目前是 URDF 模型值，尚未與實車量測核對。

## 每次使用前

先確認 Docker 容器和串口存在，再進容器檢查節點；不要直接啟動第二份雷射或 bridge：

```bash
docker ps --filter name=robot-dev
ls -l /dev/ttyACM0
docker exec -it robot-dev bash
source /opt/ros/humble/install/setup.bash
source /workspace/5floor_newproject/u-corridor-patrol/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 node list
ros2 topic info /cmd_vel
```

建圖需要 `/x10/lslidar_driver_node`、`/wheeltec_uart_bridge`、`/robot_state_publisher`、`/slam_toolbox`。若缺少節點，依 [SLAM 操作手冊](slam_readme.md#3-每次開始建圖)只啟動缺少的部分。`/cmd_vel` 若已有非預期的 publisher，先查明來源。

目前 `pig-pen-patrol.service` 的啟動模式設為 `AUTO`，可能啟動巡檢及速度來源；**建圖時不要用它啟動專案**。`robot-rosbridge.service` 只負責瀏覽器連線。開機時 USB 串口較晚出現，曾造成巡檢服務因裝置相依而未啟動；詳見操作手冊的開機排查。

## 巡檢功能的界線

`src/u_corridor_patrol/config/patrol.yaml` 目前含模擬路線尺寸（側邊 23 m、頂邊 22 m、寬 2.4 m），且 `start_acknowledgement` 已設為 `AT_A_FACING_B`。這些值**不能當作現場已驗證設定**。在測量路線、核對雷射外參、校驗 odom 和測試實體急停及控制板通訊逾時之前，不要 arm 巡檢。若要進行巡檢驗收，應先另行確認設定和操作程序；建圖時保持 FSM 關閉。

底盤 bridge 假設控制板使用特定的 24-byte 回報封包，並積分回報的速度生成 odom；協議、方向與換算比例仍須對照韌體和實測。軟體停止命令不能取代實體急停與控制板通訊 watchdog。
