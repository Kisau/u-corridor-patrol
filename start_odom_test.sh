#!/usr/bin/env bash
# 在主機執行：啟動建圖資料鏈，並提供 odom 測試流程。不發布移動命令。
set -euo pipefail

CONTAINER=robot-dev
WORKSPACE=/workspace/5floor_newproject/u-corridor-slam
ROS_SETUP=/opt/ros/humble/install/setup.bash
PROJECT_SETUP="$WORKSPACE/install/setup.bash"
SERIAL=/dev/ttyACM0
LIDAR_PID=/tmp/u_corridor_test_lidar.pid
BRIDGE_PID=/tmp/u_corridor_test_bridge.pid
SLAM_PID=/tmp/u_corridor_test_slam.pid

require_container() {
    if [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null || true)" != true ]]; then
        echo "容器 $CONTAINER 未執行；請先確認 Docker 與容器。" >&2
        exit 1
    fi
}

ros() {
    docker exec "$CONTAINER" bash -lc \
        "source '$ROS_SETUP'; source '$PROJECT_SETUP'; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp; $1"
}

nodes() {
    ros 'ros2 node list --no-daemon --spin-time 5'
}

has_node() {
    local list=$1 name=$2
    [[ $'\n'"$list"$'\n' == *$'\n'"$name"$'\n'* ]]
}

wait_node() {
    local name=$1 list
    for ((attempt = 0; attempt < 3; attempt++)); do
        list=$(nodes)
        if has_node "$list" "$name"; then return 0; fi
        sleep 2
    done
    echo "節點 $name 未啟動；請查看容器內 /tmp/u_corridor_test_*.log" >&2
    return 1
}

check_serial() {
    if [[ ! -c "$SERIAL" ]]; then
        echo "主機沒有 $SERIAL；先確認底盤串口與接線。" >&2
        exit 1
    fi
    if ! docker exec "$CONTAINER" test -c "$SERIAL"; then
        echo "主機有 $SERIAL，但容器內沒有。先核對主機裝置編號：" >&2
        echo "  ls -l $SERIAL" >&2
        echo "再依實際 major/minor 補入容器，或以裝置映射重建容器；不要盲用舊編號。" >&2
        exit 1
    fi
    local host_device container_device
    host_device=$(stat -c '%t:%T' "$SERIAL")
    container_device=$(docker exec "$CONTAINER" stat -c '%t:%T' "$SERIAL")
    if [[ "$host_device" != "$container_device" ]]; then
        echo "主機與容器的 $SERIAL 裝置編號不同：$host_device / $container_device" >&2
        exit 1
    fi
}

start_lidar() {
    docker exec -d "$CONTAINER" bash -lc '
        source /opt/ros/humble/install/setup.bash
        source /workspace/install_humble_lidar/local_setup.bash
        export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        echo "$$" > /tmp/u_corridor_test_lidar.pid
        exec ros2 launch lslidar_driver lslidar_m10p_launch.py > /tmp/u_corridor_test_lidar.log 2>&1
    '
    wait_node /x10/lslidar_driver_node
}

start_bridge() {
    docker exec -d "$CONTAINER" bash -lc '
        source /opt/ros/humble/install/setup.bash
        source /workspace/5floor_newproject/u-corridor-slam/install/setup.bash
        export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        echo "$$" > /tmp/u_corridor_test_bridge.pid
        exec ros2 run wheeltec_uart_bridge wheeltec_uart_bridge_node --ros-args --params-file /workspace/5floor_newproject/u-corridor-slam/install/wheeltec_uart_bridge/share/wheeltec_uart_bridge/config/real_robot.yaml > /tmp/u_corridor_test_bridge.log 2>&1
    '
    wait_node /wheeltec_uart_bridge
    if ! docker exec "$CONTAINER" bash -lc 'grep -q "Connected to /dev/ttyACM0" /tmp/u_corridor_test_bridge.log'; then
        echo "bridge 節點存在，但尚未確認連上串口：" >&2
        docker exec "$CONTAINER" tail -20 /tmp/u_corridor_test_bridge.log >&2
        return 1
    fi
}

start_slam() {
    docker exec -d "$CONTAINER" bash -lc '
        source /opt/ros/humble/install/setup.bash
        source /workspace/5floor_newproject/u-corridor-slam/install/setup.bash
        export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        echo "$$" > /tmp/u_corridor_test_slam.pid
        exec ros2 launch u_corridor_patrol slam_mapping.launch.py > /tmp/u_corridor_test_slam.log 2>&1
    '
    wait_node /slam_toolbox
    wait_node /robot_state_publisher
}

cmd_vel_publishers() {
    local info
    info=$(ros 'ros2 topic info /cmd_vel' 2>/dev/null || true)
    if [[ $info =~ Publisher[[:space:]]count:[[:space:]]([0-9]+) ]]; then
        echo "${BASH_REMATCH[1]}"
    else
        echo 0
    fi
}

start() {
    require_container
    check_serial
    if systemctl is-active --quiet pig-pen-patrol.service; then
        echo "pig-pen-patrol.service 正在執行；它可能啟動巡檢，請先確認並停止該服務。" >&2
        exit 1
    fi
    local list
    list=$(nodes)
    if has_node "$list" /u_corridor_patrol || [[ "$list" == *corridor_patrol* ]]; then
        echo "偵測到巡檢節點；停止巡檢後再開始 odom 建圖測試。" >&2
        exit 1
    fi
    if (( $(cmd_vel_publishers) > 0 )); then
        echo "/cmd_vel 已有速度發布者；先停止它，確認車已停。" >&2
        exit 1
    fi

    if ! has_node "$list" /x10/lslidar_driver_node; then
        echo "啟動 LiDAR driver..."
        start_lidar
    else
        echo "LiDAR driver 已存在，沿用。"
    fi
    if ! ros 'timeout 10 ros2 topic echo /x10/scan --once --field header' >/dev/null 2>&1; then
        echo "警告：LiDAR 節點存在，但 /x10/scan 沒有新資料；可測 odom，暫不能驗證建圖。" >&2
    fi
    if ! has_node "$list" /wheeltec_uart_bridge; then
        echo "啟動唯一的底盤 bridge..."
        start_bridge
    else
        echo "底盤 bridge 已存在，沿用。"
    fi
    if ! ros 'timeout 10 ros2 topic echo /odom --once --field twist.twist' >/dev/null 2>&1; then
        echo "底盤 bridge 存在，但 /odom 沒有新資料；請檢查串口與 bridge 日誌。" >&2
        exit 1
    fi
    if ! has_node "$list" /slam_toolbox && ! has_node "$list" /robot_state_publisher; then
        echo "啟動 SLAM 和 robot_state_publisher..."
        start_slam
    elif has_node "$list" /slam_toolbox && has_node "$list" /robot_state_publisher; then
        echo "SLAM 與 robot_state_publisher 已存在，沿用。"
    else
        echo "SLAM 或 robot_state_publisher 只啟動了一部分；請先查明，避免重複 TF。" >&2
        exit 1
    fi
    echo "odom 已可測試；腳本沒有送 /cmd_vel，也沒有啟動巡檢。"
    if ! ros 'timeout 12 ros2 topic echo /map --once --field info --qos-durability transient_local' >/dev/null 2>&1; then
        echo "警告：尚未取得 /map；請查雷射、TF 與 SLAM 日誌。" >&2
    fi
    status
}

status() {
    require_container
    echo "目前 ROS 節點："
    nodes
    echo "Topic 發布者："
    for topic in /x10/scan /odom /map /cmd_vel; do
        echo "$topic"
        ros "ros2 topic info $topic" 2>/dev/null || true
    done
    echo "日誌：容器內 /tmp/u_corridor_test_{lidar,bridge,slam}.log"
}

stop_managed() {
    local file=$1 expected=$2
    docker exec "$CONTAINER" bash -lc '
        file=$1
        expected=$2
        [[ -f "$file" ]] || exit 0
        pid=$(cat "$file")
        if [[ "$pid" =~ ^[0-9]+$ ]]; then
            args=$(ps -p "$pid" -o args= 2>/dev/null || true)
            if [[ "$args" == *"$expected"* ]]; then
                pgid=$(ps -p "$pid" -o pgid= | tr -d " ")
                if [[ "$pgid" != "$pid" ]]; then
                    echo "程序 $pid 的 process group 不符合預期；未停止 $expected" >&2
                    exit 1
                fi
                kill -INT -- "-$pid"
            fi
        fi
        rm -f "$file"
    ' bash "$file" "$expected"
}

stop() {
    require_container
    if (( $(cmd_vel_publishers) > 0 )); then
        echo "/cmd_vel 仍有發布者；先停止速度來源、確認車已停，再執行 stop。" >&2
        exit 1
    fi
    echo "請先確認車已停；僅停止此腳本啟動的程序。"
    stop_managed "$SLAM_PID" 'ros2 launch u_corridor_patrol slam_mapping.launch.py'
    stop_managed "$BRIDGE_PID" 'ros2 run wheeltec_uart_bridge wheeltec_uart_bridge_node'
    stop_managed "$LIDAR_PID" 'ros2 launch lslidar_driver lslidar_m10p_launch.py'
    echo "已送停止訊號；請用 status 核對節點狀態。"
}

guide() {
    cat <<'EOF'
在主機執行：
  bash start_odom_test.sh start
  bash start_odom_test.sh status
  bash start_odom_test.sh guide
  bash start_odom_test.sh stop     # 先停止速度來源，確認車已停

測試 odom（在新終端逐行執行）：
  docker exec -it robot-dev bash
  source /opt/ros/humble/install/setup.bash
  source /workspace/5floor_newproject/u-corridor-slam/install/setup.bash
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  ros2 topic hz /odom            # 確認約 20 Hz，Ctrl-C 結束
  ros2 topic info /cmd_vel       # 移動前確認沒有別的速度來源
  ros2 topic echo /odom --once --field pose.pose  # 記錄起點

在空曠安全場地、急停可用時，對準地上量好的 1 m 標記，以低速測試：
  ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.05}, angular: {z: 0.0}}'
  # 到標記立即 Ctrl-C；不要以時間當作精確距離。
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
  ros2 topic echo /odom --once --field pose.pose  # 停穩後記錄終點

用 sqrt((x1-x0)^2 + (y1-y0)^2) 算 odom 距離；再與實測 1 m 比較。
接著倒退回原點、原地轉約 90° 並轉回，分別記錄位置與 yaw。
若 0.05 m/s 時輪子不動，先架高車輪檢查馬達使能、急停和
正在發布命令時的 /cmd_vel、/odom 速度，不要直接提高地面測試速度。
odom 準度測試使用 odom → base_link；SLAM 的 map → odom 會修正地圖座標。
建圖時不要啟動巡檢 FSM；停止時先停止速度來源並確認車已停。
EOF
}

case "${1:-guide}" in
    start) start ;;
    status) status ;;
    stop) stop ;;
    guide|help|-h|--help) guide ;;
    *) echo "用法：bash start_odom_test.sh {start|status|stop|guide}" >&2; exit 2 ;;
esac
