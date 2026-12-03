"""Operator-armed corridor patrol node with fail-stop sensor handling."""
import json
import math
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .u_corridor_fsm import UCorridorFSM, wrap
from .wall_localizer import WallLocalizer


class CorridorPatrolNode(Node):
    """Read real sensors and control the U-route only after explicit arming."""

    def __init__(self):
        super().__init__('u_corridor_patrol')
        defaults = {
            'scan_topic': '/scan', 'odom_topic': '/odom',
            'cmd_vel_topic': '/cmd_vel', 'status_topic': '/u_corridor/status',
            'base_frame': 'base_link', 'odom_frame': 'odom',
            'scan_frame': 'lidar_link',
            'scan_x': 0.0, 'scan_y': 0.0,
            'scan_yaw': 0.0, 'side_length': 23.0, 'top_length': 22.0,
            'corridor_width': 2.4, 'speed': 0.08,
            'max_angular_speed': 0.20, 'control_rate': 10.0,
            'sensor_timeout': 0.50,
            'require_exclusive_cmd_vel': True, 'arm_service': '/u_corridor/arm',
            'stop_service': '/u_corridor/stop',
            'start_acknowledgement': 'UNVERIFIED'}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in defaults}
        if (not math.isfinite(self.p['speed']) or self.p['speed'] <= 0 or
                self.p['speed'] > 0.20):
            raise ValueError('speed must be in (0, 0.20] m/s during commissioning')
        if (not math.isfinite(self.p['max_angular_speed']) or
                self.p['max_angular_speed'] <= 0 or
                self.p['max_angular_speed'] > 0.20):
            raise ValueError('max_angular_speed must be in (0, 0.20] rad/s')
        if (not math.isfinite(self.p['control_rate']) or
                not math.isfinite(self.p['sensor_timeout']) or
                self.p['control_rate'] <= 0 or self.p['sensor_timeout'] <= 0):
            raise ValueError('control_rate and sensor_timeout must be positive')
        if not all(math.isfinite(float(self.p[name])) for name in
                   ('scan_x', 'scan_y', 'scan_yaw')):
            raise ValueError('LiDAR extrinsics must be finite')
        if (not all(math.isfinite(float(self.p[name])) and self.p[name] > 0
                    for name in ('side_length', 'top_length', 'corridor_width')) or
                self.p['corridor_width'] < 1.0):
            raise ValueError('route dimensions must be finite and measured')

        self.fsm = None
        self.localizer = None
        self.latest_scan = None
        self.latest_odom = None
        self.scan_time = 0.0
        self.odom_time = 0.0
        self.last_scan_stamp = None
        self.last_odom_stamp = None
        self.last_command = (0.0, 0.0)
        self.armed = False
        self.disarm_reason = 'NOT_ARMED'
        self.cmd_pub = self.create_publisher(Twist, self.p['cmd_vel_topic'], 10)
        self.status_pub = self.create_publisher(String, self.p['status_topic'], 10)
        self.create_subscription(LaserScan, self.p['scan_topic'], self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, self.p['odom_topic'], self._on_odom,
                                 qos_profile_sensor_data)
        self.arm_srv = self.create_service(Trigger, self.p['arm_service'], self._arm)
        self.stop_srv = self.create_service(Trigger, self.p['stop_service'], self._stop)
        self.timer = self.create_timer(1.0 / self.p['control_rate'], self._tick)
        self.get_logger().warning(
            'DISARMED. Verify route dimensions, LiDAR frame/extrinsics, STM32 stop watchdog, '
            'hardware E-stop, and physical start pose before calling the arm service.')

    def _on_scan(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.p['scan_frame']:
            self.latest_scan = None
            self.scan_time = time.monotonic()
            self.get_logger().error(
                f'Scan frame {msg.header.frame_id!r} differs from configured '
                f'scan_frame {self.p["scan_frame"]!r}.')
            return
        if (msg.header.frame_id == self.p['base_frame'] and
                abs(self.p['scan_x']) + abs(self.p['scan_y']) +
                abs(self.p['scan_yaw']) > 1e-9):
            self.latest_scan = None
            self.scan_time = time.monotonic()
            self.get_logger().error(
                'Scan is already in base_frame; set scan_x, scan_y, scan_yaw to zero.')
            return
        points = []
        c, s = math.cos(self.p['scan_yaw']), math.sin(self.p['scan_yaw'])
        for i, distance in enumerate(msg.ranges):
            if not math.isfinite(distance) or not msg.range_min <= distance <= msg.range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            lx, ly = distance * math.cos(angle), distance * math.sin(angle)
            points.append((self.p['scan_x'] + c * lx - s * ly,
                           self.p['scan_y'] + s * lx + c * ly))
        self.latest_scan = points
        self.scan_time = time.monotonic()
        self.scan_stamp = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self.scan_frame = msg.header.frame_id

    def _on_odom(self, msg):
        if (msg.header.frame_id != self.p['odom_frame'] or
                msg.child_frame_id != self.p['base_frame']):
            self.latest_odom = None
            self.odom_time = time.monotonic()
            self.get_logger().error(
                f'Odometry frames must be {self.p["odom_frame"]!r} -> '
                f'{self.p["base_frame"]!r}; got {msg.header.frame_id!r} -> '
                f'{msg.child_frame_id!r}.')
            return
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        pos = msg.pose.pose.position
        self.latest_odom = ((pos.x, pos.y, yaw),
                            (msg.twist.twist.linear.x, msg.twist.twist.angular.z),
                            msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self.odom_time = time.monotonic()

    def _arm(self, _request, response):
        if self.armed:
            response.success, response.message = True, 'Already armed.'
            return response
        if self.p['start_acknowledgement'] != 'AT_A_FACING_B':
            response.success = False
            response.message = 'Set start_acknowledgement to AT_A_FACING_B after field verification.'
            return response
        reason = self._sensor_fault()
        if reason:
            response.success, response.message = False, f'Cannot arm: {reason}'
            return response
        if self.p['require_exclusive_cmd_vel']:
            publishers = self.get_publishers_info_by_topic(self.p['cmd_vel_topic'])
            others = [item.node_name for item in publishers if item.node_name != self.get_name()]
            if others:
                response.success = False
                response.message = f'Other velocity publishers are active: {others}'
                return response
        # The localizer establishes its A-relative origin on its first update.
        self.localizer = WallLocalizer(self.p['side_length'], self.p['top_length'],
                                       self.p['corridor_width'])
        self.fsm = UCorridorFSM(self.p['side_length'], self.p['top_length'],
                                self.p['speed'], self.p['max_angular_speed'])
        self.armed = True
        self.disarm_reason = ''
        response.success = True
        response.message = 'Armed at A. Patrol begins; call stop service or Ctrl-C to stop.'
        self.get_logger().warning(response.message)
        return response

    def _stop(self, _request, response):
        self.armed = False
        self.disarm_reason = 'OPERATOR_STOP'
        self._publish_zero()
        response.success, response.message = True, 'Disarmed and zero velocity published.'
        self.get_logger().warning(response.message)
        return response

    def _sensor_fault(self):
        now = time.monotonic()
        if self.latest_scan is None or now - self.scan_time > self.p['sensor_timeout']:
            return 'LaserScan missing, invalid, or stale'
        if self.latest_odom is None or now - self.odom_time > self.p['sensor_timeout']:
            return 'Odometry missing or stale'
        if self.latest_odom[2] <= 0.0:
            return 'Odometry timestamp must be valid and nonzero'
        if len(self.latest_scan) < 100:
            return f'only {len(self.latest_scan)} valid scan points'
        if not self.p['scan_frame'] or self.scan_frame != self.p['scan_frame']:
            return 'LiDAR scan frame is not configured or does not match'
        return ''

    def _tick(self):
        if not self.armed:
            self._publish_zero()
            self.status_pub.publish(String(data=json.dumps(
                {'state': 'DISARMED', 'reason': self.disarm_reason})))
            return
        fault = self._sensor_fault()
        if fault:
            self._fail_stop(f'SENSOR_FAULT: {fault}')
            return
        pose, measured, stamp = self.latest_odom
        if stamp == self.last_odom_stamp:
            msg = Twist()
            msg.linear.x, msg.angular.z = self.last_command
            self.cmd_pub.publish(msg)
            return
        self.last_odom_stamp = stamp
        if self.p['require_exclusive_cmd_vel']:
            publishers = self.get_publishers_info_by_topic(self.p['cmd_vel_topic'])
            others = [item.node_name for item in publishers if item.node_name != self.get_name()]
            if others:
                self._fail_stop(f'OTHER_CMD_VEL_PUBLISHERS: {others}')
                return
        self.localizer.predict(pose)
        scan_stamp = self.scan_stamp
        if scan_stamp != self.last_scan_stamp:
            if not self.localizer.correct(self.latest_scan):
                self._fail_stop('WALL_LOCALIZATION_LOST')
                return
            self.last_scan_stamp = scan_stamp
        if abs(stamp - scan_stamp) > 0.5:
            self._fail_stop('SENSOR_STAMP_MISMATCH')
            return
        command = self.fsm.step(self.localizer.pose, measured,
                                self.latest_scan, stamp)
        if self.fsm.state in ('FAILED', 'DONE'):
            self._fail_stop(f'{self.fsm.state}: {self.fsm.reason}')
            return
        msg = Twist()
        msg.linear.x, msg.angular.z = command
        self.last_command = command
        self.cmd_pub.publish(msg)
        report = {'pose': self.localizer.pose, 'raw_odom': pose,
                  'localization': self.localizer.quality,
                  'command': command, **self.fsm.status()}
        self.status_pub.publish(String(data=json.dumps(report)))

    def _fail_stop(self, reason):
        self.armed = False
        self.disarm_reason = reason
        self._publish_zero()
        self.get_logger().error(f'FAIL-STOP: {reason}; operator re-arm required.')
        self.status_pub.publish(String(data=json.dumps(
            {'state': 'DISARMED', 'reason': reason})))

    def _publish_zero(self):
        self.cmd_pub.publish(Twist())

    def destroy_node(self):
        self.armed = False
        for _ in range(5):
            self._publish_zero()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = CorridorPatrolNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ValueError) as error:
        if not isinstance(error, KeyboardInterrupt):
            print(f'u_corridor_patrol: {error}', flush=True)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
