#!/usr/bin/env bash
# Host-side launcher for static-map laser localization. Never publishes /cmd_vel.
set -euo pipefail

CONTAINER=robot-dev
WORKSPACE=/workspace/5floor_newproject/u-corridor-slam
MAP="$WORKSPACE/map_20261210_065459.yaml"
SERIAL=/dev/ttyACM0
LIDAR_PID=/tmp/u_corridor_localization_lidar.pid
BRIDGE_PID=/tmp/u_corridor_localization_bridge.pid
LOCALIZATION_PID=/tmp/u_corridor_localization.pid

ros() {
    docker exec "$CONTAINER" bash -lc \
        "source /opt/ros/humble/install/setup.bash; source '$WORKSPACE/install/setup.bash'; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp; $1"
}

nodes() {
    ros 'ros2 node list --no-daemon --spin-time 3'
}

has_node() {
    [[ $'\n'"$1"$'\n' == *$'\n'"$2"$'\n'* ]]
}

wait_node() {
    local name=$1 list
    for ((i=0; i<10; i++)); do
        list=$(nodes)
        if has_node "$list" "$name"; then return 0; fi
        sleep 1
    done
    echo "找不到 $name；請查容器內 /tmp/u_corridor_localization*.log" >&2
    return 1
}

start() {
    if [[ $(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null || true) != true ]]; then
        echo "容器 $CONTAINER 未運行" >&2
        exit 1
    fi
    docker exec "$CONTAINER" test -r "$MAP"
    if systemctl is-active --quiet pig-pen-patrol.service; then
        echo "pig-pen-patrol.service 正在執行，先停止巡檢服務" >&2
        exit 1
    fi

    local list cmd_info
    list=$(nodes)
    if has_node "$list" /slam_toolbox || has_node "$list" /u_corridor_patrol; then
        echo "建圖 SLAM 或巡檢節點正在運行；先停止它以避免重複 map→odom TF" >&2
        exit 1
    fi
    cmd_info=$(ros 'ros2 topic info /cmd_vel' 2>/dev/null || true)
    if [[ $cmd_info =~ Publisher[[:space:]]count:[[:space:]]([1-9][0-9]*) ]]; then
        echo "/cmd_vel 有速度發布者；先停車並停止該發布者" >&2
        exit 1
    fi
    if has_node "$list" /map_server || has_node "$list" /amcl || has_node "$list" /robot_state_publisher; then
        echo "已有定位或 robot_state_publisher 節點；先確認來源，避免重複" >&2
        exit 1
    fi

    if ! has_node "$list" /x10/lslidar_driver_node; then
        docker exec -d "$CONTAINER" bash -lc '
            source /opt/ros/humble/install/setup.bash
            source /workspace/install_humble_lidar/local_setup.bash
            export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
            echo "$$" > /tmp/u_corridor_localization_lidar.pid
            exec ros2 launch lslidar_driver lslidar_m10p_launch.py > /tmp/u_corridor_localization_lidar.log 2>&1
        '
        wait_node /x10/lslidar_driver_node
    fi
    if ! ros 'timeout 12 ros2 topic echo /x10/scan --once --field header' >/dev/null 2>&1; then
        echo "雷射沒有新資料，停止定位啟動" >&2
        exit 1
    fi

    if ! has_node "$list" /wheeltec_uart_bridge; then
        if [[ ! -c $SERIAL ]] || ! docker exec "$CONTAINER" test -c "$SERIAL"; then
            echo "主機或容器內找不到底盤串口 $SERIAL" >&2
            exit 1
        fi
        if [[ $(stat -c '%t:%T' "$SERIAL") != $(docker exec "$CONTAINER" stat -c '%t:%T' "$SERIAL") ]]; then
            echo "主機與容器的串口裝置編號不同" >&2
            exit 1
        fi
        docker exec -d "$CONTAINER" bash -lc '
            source /opt/ros/humble/install/setup.bash
            source /workspace/5floor_newproject/u-corridor-slam/install/setup.bash
            export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
            echo "$$" > /tmp/u_corridor_localization_bridge.pid
            exec ros2 run wheeltec_uart_bridge wheeltec_uart_bridge_node --ros-args --params-file /workspace/5floor_newproject/u-corridor-slam/install/wheeltec_uart_bridge/share/wheeltec_uart_bridge/config/real_robot.yaml > /tmp/u_corridor_localization_bridge.log 2>&1
        '
        wait_node /wheeltec_uart_bridge
    fi
    if ! ros 'timeout 12 ros2 topic echo /odom --once --field header' >/dev/null 2>&1; then
        echo "odom 沒有新資料，停止定位啟動" >&2
        exit 1
    fi

    docker exec -d "$CONTAINER" bash -lc '
        source /opt/ros/humble/install/setup.bash
        source /workspace/5floor_newproject/u-corridor-slam/install/setup.bash
        export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        echo "$$" > /tmp/u_corridor_localization.pid
        exec ros2 launch u_corridor_patrol localization_test.launch.py > /tmp/u_corridor_localization.log 2>&1
    '
    wait_node /map_server
    wait_node /amcl
    wait_node /robot_state_publisher
    ros 'ros2 lifecycle set /map_server configure'
    ros 'ros2 lifecycle set /map_server activate'
    ros 'ros2 lifecycle set /amcl configure'
    ros 'ros2 lifecycle set /amcl activate'
    ros 'timeout 35 ros2 topic echo /map --once --field info --qos-reliability reliable --qos-durability transient_local' >/dev/null
    echo "舊圖已載入；AMCL 等待你在地圖上指定車子的初始位置與方向。腳本沒有發送 /cmd_vel。"
    status
}

status() {
    echo 'ROS 節點：'
    nodes
    for topic in /map /x10/scan /odom /amcl_pose /cmd_vel; do
        echo "$topic"
        ros "ros2 topic info $topic" 2>/dev/null || true
    done
    echo '日誌：容器內 /tmp/u_corridor_localization*.log'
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
    local cmd_info
    cmd_info=$(ros 'ros2 topic info /cmd_vel' 2>/dev/null || true)
    if [[ $cmd_info =~ Publisher[[:space:]]count:[[:space:]]([1-9][0-9]*) ]]; then
        echo "先停止 /cmd_vel 發布者並確認車已停，再停止定位" >&2
        exit 1
    fi
    echo '請先在現場確認車已停。'
    stop_managed "$LOCALIZATION_PID" 'ros2 launch u_corridor_patrol localization_test.launch.py'
    stop_managed "$BRIDGE_PID" 'ros2 run wheeltec_uart_bridge wheeltec_uart_bridge_node'
    stop_managed "$LIDAR_PID" 'ros2 launch lslidar_driver lslidar_m10p_launch.py'
    echo '已停止此腳本啟動的程序。'
}

case "${1:-}" in
    start) start ;;
    status) status ;;
    stop) stop ;;
    *) echo "用法：bash start_localization_test.sh {start|status|stop}" >&2; exit 2 ;;
esac
