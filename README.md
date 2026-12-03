# u-corridor-patrol

ROS 2 Humble workspace for a WheelTec differential-drive robot running a measured U-corridor patrol route.

## Packages

- `wheeltec_uart_bridge`: WheelTec STM32 UART command and feedback bridge. Publishes `/odom`, `/imu/data_raw`, and `/battery_state` from controller feedback.
- `u_corridor_patrol`: Operator-armed U-route FSM with LiDAR wall matching and fail-stop checks.

See [README_REAL_ROBOT.md](README_REAL_ROBOT.md) for ARM64 deployment, hardware calibration, startup, and field validation instructions.

The patrol node starts disarmed. The example route dimensions and LiDAR settings must be measured and configured for the actual site before arming. Software stop behavior does not replace a physical emergency stop or the STM32 communication watchdog.
