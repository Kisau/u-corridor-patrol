"""Forward ROS Twist commands to a WheelTec STM32 UART controller."""

import fcntl
import math
import os
import re
import threading
import time
import struct

import serial
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, BatteryState
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped


FRAME_HEADER = 0x7B
FRAME_FOOTER = 0x7D
INT16_MAX = 32767
FEEDBACK_LENGTH = 24


def build_packet(linear_x, linear_y, angular_z):
    """Encode SI velocity values into the WheelTec 11-byte frame."""
    values = (linear_x, linear_y, angular_z)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('velocity values must be finite')

    fields = [int(linear_x * 1000), int(linear_y * 1000),
              int(angular_z * 1000)]
    packet = bytearray([FRAME_HEADER, 0, 0])
    for value in fields:
        if value < -32768 or value > INT16_MAX:
            raise ValueError('scaled velocity is outside the int16 range')
        packet.extend(value.to_bytes(2, byteorder='big', signed=True))

    checksum = 0
    for value in packet:
        checksum ^= value
    packet.extend((checksum, FRAME_FOOTER))
    return bytes(packet)


def parse_feedback(frame):
    """Validate and decode one 24-byte WheelTec feedback frame."""
    if len(frame) != FEEDBACK_LENGTH or frame[0] != FRAME_HEADER or frame[23] != FRAME_FOOTER:
        raise ValueError('invalid feedback frame boundaries or length')
    checksum = 0
    for value in frame[:22]:
        checksum ^= value
    if checksum != frame[22]:
        raise ValueError('feedback checksum mismatch')
    values = struct.unpack('>10h', frame[2:22])
    return {'enabled': frame[1] == 0, 'vx': values[0] / 1000.0,
            'vy': values[1] / 1000.0, 'wz': values[2] / 1000.0,
            'accel': tuple(v / 1672.0 for v in values[3:6]),
            'gyro': tuple(v / 3753.0 for v in values[6:9]),
            'voltage': values[9] / 1000.0}


class WheelTecUartBridge(Node):
    """Transmit the most recent safe velocity at a fixed rate."""

    def __init__(self):
        super().__init__('wheeltec_uart_bridge')
        self.declare_parameter('port', '/dev/wheeltec_controller')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('command_timeout', 0.5)
        self.declare_parameter('transmit_rate', 20.0)
        self.declare_parameter('reconnect_interval', 1.0)
        self.declare_parameter('max_linear_x', 0.30)
        self.declare_parameter('max_linear_y', 0.0)
        self.declare_parameter('max_angular_z', 0.60)
        self.declare_parameter('reject_linear_y', True)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('holonomic', False)

        self.port = str(self.get_parameter('port').value)
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.command_timeout = float(
            self.get_parameter('command_timeout').value)
        self.transmit_rate = float(self.get_parameter('transmit_rate').value)
        self.reconnect_interval = float(
            self.get_parameter('reconnect_interval').value)
        self.max_linear_x = float(self.get_parameter('max_linear_x').value)
        self.max_linear_y = float(self.get_parameter('max_linear_y').value)
        self.max_angular_z = float(
            self.get_parameter('max_angular_z').value)
        self.reject_linear_y = bool(
            self.get_parameter('reject_linear_y').value)
        self.cmd_vel_topic = str(
            self.get_parameter('cmd_vel_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.holonomic = bool(self.get_parameter('holonomic').value)
        self._validate_parameters()

        self._state_lock = threading.Lock()
        self._port_lock = None
        self._serial = None
        self._armed = False
        self._command = (0.0, 0.0, 0.0)
        self._last_command_time = 0.0
        self._timeout_logged = False
        self._next_reconnect = 0.0
        self._rx_buffer = bytearray()
        self._x = self._y = self._yaw = 0.0
        self._last_feedback_time = None
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self._acquire_port_lock()
        self._try_connect()

        self.subscription = self.create_subscription(
            Twist, self.cmd_vel_topic, self._on_cmd_vel, 10)
        self.timer = self.create_timer(
            1.0 / self.transmit_rate, self._transmit_tick)
        self.get_logger().info(
            f'UART bridge ready: {self.port} at {self.baudrate} baud; '
            f'waiting for a fresh command on {self.cmd_vel_topic}')

    def _validate_parameters(self):
        """Reject values that would make timing or packet encoding unsafe."""
        if not self.port:
            raise ValueError('port must not be empty')
        if self.baudrate <= 0:
            raise ValueError('baudrate must be positive')
        for name, value in (
                ('command_timeout', self.command_timeout),
                ('transmit_rate', self.transmit_rate),
                ('reconnect_interval', self.reconnect_interval)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        for name, value in (
                ('max_linear_x', self.max_linear_x),
                ('max_linear_y', self.max_linear_y),
                ('max_angular_z', self.max_angular_z)):
            if not math.isfinite(value) or value < 0 or value > 32.767:
                raise ValueError(f'{name} must be between 0 and 32.767')

    def _acquire_port_lock(self):
        """Prevent a second bridge instance from owning the same UART."""
        safe_name = re.sub(r'[^A-Za-z0-9_.-]', '_', self.port)
        lock_path = f'/tmp/wheeltec_uart_bridge_{safe_name}.lock'
        self._port_lock = open(lock_path, 'w', encoding='utf-8')
        try:
            fcntl.flock(self._port_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            self._port_lock.close()
            self._port_lock = None
            raise RuntimeError(
                f'another bridge already owns port {self.port}') from error

    def _try_connect(self):
        """Open the UART and require a fresh command after every connection."""
        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.1,
                write_timeout=0.2,
                exclusive=True)
            self._armed = False
            self._command = (0.0, 0.0, 0.0)
            self._timeout_logged = False
            self.get_logger().info(f'Connected to {self.port}')
        except (serial.SerialException, OSError) as error:
            self._serial = None
            self._armed = False
            self._command = (0.0, 0.0, 0.0)
            self._next_reconnect = time.monotonic() + self.reconnect_interval
            self.get_logger().warning(
                f'Cannot open {self.port}: {error}; retrying')

    def _on_cmd_vel(self, message):
        """Clamp valid commands and refresh the command watchdog."""
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(value) for value in values):
            with self._state_lock:
                self._armed = False
                self._command = (0.0, 0.0, 0.0)
            self.get_logger().warning('Ignoring non-finite /cmd_vel')
            return

        linear_x = self._clamp(message.linear.x, self.max_linear_x)
        angular_z = self._clamp(message.angular.z, self.max_angular_z)
        if self.reject_linear_y:
            if abs(message.linear.y) > 1e-9:
                self.get_logger().warning(
                    'Ignoring linear.y for this differential-drive base')
            linear_y = 0.0
        else:
            linear_y = self._clamp(message.linear.y, self.max_linear_y)

        with self._state_lock:
            self._command = (linear_x, linear_y, angular_z)
            self._last_command_time = time.monotonic()
            self._armed = True
            self._timeout_logged = False

    @staticmethod
    def _clamp(value, limit):
        return max(-limit, min(limit, value))

    def _transmit_tick(self):
        """Transmit one frame; this timer is the only regular UART writer."""
        now = time.monotonic()
        if self._serial is None:
            if now >= self._next_reconnect:
                self._try_connect()
            return

        with self._state_lock:
            if (self._armed and
                    now - self._last_command_time > self.command_timeout):
                self._armed = False
                self._command = (0.0, 0.0, 0.0)
                if not self._timeout_logged:
                    self.get_logger().warning(
                        'Command timeout; transmitting zero velocity')
                    self._timeout_logged = True
            command = self._command if self._armed else (0.0, 0.0, 0.0)

        try:
            self._serial.write(build_packet(*command))
            self._read_feedback()
        except (serial.SerialException, OSError, ValueError) as error:
            self.get_logger().error(f'UART write failed: {error}; reconnecting')
            self._close_serial()
            self._armed = False
            self._command = (0.0, 0.0, 0.0)
            self._next_reconnect = now + self.reconnect_interval

    def _read_feedback(self):
        """Read, frame, validate, and publish controller feedback."""
        waiting = self._serial.in_waiting
        if waiting:
            self._rx_buffer.extend(self._serial.read(waiting))
        while len(self._rx_buffer) >= FEEDBACK_LENGTH:
            try:
                start = self._rx_buffer.index(FRAME_HEADER)
            except ValueError:
                self._rx_buffer.clear()
                return
            if start:
                del self._rx_buffer[:start]
            if len(self._rx_buffer) < FEEDBACK_LENGTH:
                return
            candidate = bytes(self._rx_buffer[:FEEDBACK_LENGTH])
            try:
                state = parse_feedback(candidate)
            except ValueError:
                del self._rx_buffer[0]
                continue
            del self._rx_buffer[:FEEDBACK_LENGTH]
            self._publish_feedback(state)

    def _publish_feedback(self, state):
        now = self.get_clock().now()
        stamp = now.to_msg()
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'base_link'
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = state['accel']
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = state['gyro']
        imu.orientation_covariance[0] = -1.0
        self.imu_pub.publish(imu)

        battery = BatteryState()
        battery.header.stamp = stamp
        battery.voltage = float(state['voltage'])
        self.battery_pub.publish(battery)

        if self._last_feedback_time is None:
            dt = 0.0
        else:
            dt = (now.nanoseconds - self._last_feedback_time) / 1e9
            if dt < 0.0 or dt > 1.0:
                dt = 0.0
        self._last_feedback_time = now.nanoseconds
        vx, vy, wz = state['vx'], state['vy'], state['wz']
        if not self.holonomic:
            vy = 0.0
        mid_yaw = self._yaw + wz * dt * 0.5
        self._x += (vx * math.cos(mid_yaw) - vy * math.sin(mid_yaw)) * dt
        self._y += (vx * math.sin(mid_yaw) + vy * math.cos(mid_yaw)) * dt
        self._yaw = math.atan2(math.sin(self._yaw + wz * dt), math.cos(self._yaw + wz * dt))

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation.z = math.sin(self._yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self._yaw / 2.0)
        odom.twist.twist.linear.x = state['vx']
        odom.twist.twist.linear.y = state['vy']
        odom.twist.twist.angular.z = state['wz']
        self.odom_pub.publish(odom)
        if self.tf_broadcaster:
            transform = TransformStamped()
            transform.header = odom.header
            transform.child_frame_id = 'base_link'
            transform.transform.translation.x = self._x
            transform.transform.translation.y = self._y
            transform.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(transform)

    def _close_serial(self):
        if self._serial is not None:
            try:
                self._serial.close()
            except (serial.SerialException, OSError):
                pass
            self._serial = None

    def destroy_node(self):
        """Attempt a final stop frame, then release the UART and lock."""
        if self._serial is not None:
            try:
                self._serial.write(build_packet(0.0, 0.0, 0.0))
                self._serial.flush()
            except (serial.SerialException, OSError, ValueError) as error:
                self.get_logger().error(f'Could not send shutdown stop: {error}')
            self._close_serial()
        if self._port_lock is not None:
            fcntl.flock(self._port_lock.fileno(), fcntl.LOCK_UN)
            self._port_lock.close()
            self._port_lock = None
        super().destroy_node()


def main(args=None):
    """Run the UART bridge node."""
    rclpy.init(args=args)
    node = None
    try:
        node = WheelTecUartBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError, ValueError) as error:
        if not isinstance(error, KeyboardInterrupt):
            print(f'wheeltec_uart_bridge: {error}', flush=True)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
