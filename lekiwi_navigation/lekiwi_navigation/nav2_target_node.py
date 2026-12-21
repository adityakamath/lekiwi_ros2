#!/usr/bin/env python3
"""Editable planar target with explicit SetBool submission to Nav2."""

import math
import signal

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from lekiwi_control.estop_watch import ESTOP_REFUSAL, EstopWatch
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_services_default, QoSProfile, ReliabilityPolicy
from rclpy.service_introspection import ServiceIntrospectionState
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from service_msgs.msg import ServiceEventInfo
from std_msgs.msg import String
from std_srvs.srv import SetBool, SetBool_Event
import tf2_ros
from visualization_msgs.msg import Marker

IDLE_NS = 200_000_000  # repeat period while nothing moves


class Nav2TargetNode(Node):
    """Attach to the base in teleop; edit a map-fixed target in navigation mode."""

    def __init__(self):
        super().__init__('nav2_target_node')
        self._estop = EstopWatch(self)
        defaults = {
            'map_frame': 'map',
            'base_frame': 'base_footprint',
            'target_frame': 'nav2_target',
            'teleop_topic': 'cmd_vel_teleop',
            'mode_service': 'twist_switch',
            'publish_rate': 30.0,
            'command_timeout': 0.2,
            'max_dt': 0.1,
            'marker_scale': 0.05,
            'translation_scale': 2.0,
            'rotation_scale': 2.0,
            'marker_color': [0.0, 1.0, 0.4, 0.9],
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self._params = {name: self.get_parameter(name).value for name in defaults}
        for name in ('publish_rate', 'command_timeout', 'max_dt', 'marker_scale'):
            value = self._params[name]
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        for name in ('translation_scale', 'rotation_scale'):
            if not math.isfinite(self._params[name]) or self._params[name] < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        color = self._params['marker_color']
        if len(color) != 4 or any(not math.isfinite(v) or not 0 <= v <= 1 for v in color):
            raise ValueError('marker_color must contain four RGBA values in [0, 1]')
        frames = [self._params[n] for n in ('map_frame', 'base_frame', 'target_frame')]
        if any(not f or f.startswith('/') for f in frames) or len(set(frames)) != 3:
            raise ValueError('Frames must be nonempty, distinct, and have no leading slash')
        self._mode = None
        self._pose = None
        self._pending = {}
        self._command = None
        self._last_update = None
        self._status = None
        self._sent = None  # (frame, x, y, yaw) last published
        self._sent_at = 0
        self._driven_at = -IDLE_NS  # last moving teleop command
        self._buffer = tf2_ros.Buffer()
        self._listener = None  # created only while the map pose is being seeded
        self._broadcaster = tf2_ros.TransformBroadcaster(self)
        retained = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._pose_pub = self.create_publisher(PoseStamped, 'nav2_target_pose', retained)
        self._status_pub = self.create_publisher(String, 'nav2_target_status', retained)
        self._goal_status_pub = self.create_publisher(String, 'nav2_target_goal_status', retained)
        self._goal_input_status_pub = self.create_publisher(
            String, 'nav2_target_goal_input_status', retained
        )
        self._submitted_pub = self.create_publisher(
            PoseStamped, 'nav2_target_submitted_pose', retained
        )
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._goal_token = None
        self._goal_handle = None
        self._goal_unknown = False
        self._send_service = self.create_service(SetBool, 'nav2_send_goal', self._send_goal)
        # One-shot event: do not replay old submissions to late-joining audio nodes.
        self._send_service.configure_introspection(
            self.get_clock(), qos_profile_services_default, ServiceIntrospectionState.CONTENTS
        )
        self._publish_goal_status('idle')
        self._marker_pub = self.create_publisher(Marker, 'nav2_target_marker', 1)
        event_qos = QoSProfile(
            depth=32,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            liveliness_lease_duration=Duration(seconds=1),
        )
        self.create_subscription(
            SetBool_Event,
            self._params['mode_service'] + '/_service_event',
            self._on_mode_event,
            event_qos,
            event_callbacks=SubscriptionEventCallbacks(liveliness=self._on_liveliness),
        )
        self.create_subscription(TwistStamped, self._params['teleop_topic'], self._on_twist, 1)
        self.create_subscription(PoseStamped, 'nav2_target_goal_input', self._on_external_goal, 10)
        self.create_timer(1.0 / self._params['publish_rate'], self._tick)

    def _publish_goal_status(self, state, detail=''):
        text = state if not detail else f'{state}: {detail}'
        self._goal_status_pub.publish(String(data=text))
        self.get_logger().info(f'Nav2 target goal: {text}')

    def _send_goal(self, request, response):
        """Acknowledge submission promptly; acceptance/result are asynchronous."""
        if not request.data:
            if self._goal_unknown:
                # The operator must inspect Nav2 before acknowledging an unknown outcome.
                # The token invalidates any late callbacks from the old submission.
                self._goal_token = None
                self._goal_handle = None
                self._goal_unknown = False
                self._publish_goal_status('idle', 'unknown outcome cleared by operator')
                response.success = True
                response.message = 'Cleared unknown goal state after operator inspection.'
                return response
            response.success = True
            response.message = 'No-op (set data: true to send the target).'
            return response
        if self._pose is None:
            response.success = False
            response.message = 'Target is not initialized in the map frame.'
            return response
        accepted, message = self._submit_goal_pose(*self._pose)
        response.success = accepted
        response.message = message
        return response

    def _on_external_goal(self, msg):
        """Adopt and submit a one-shot user-selected pose expressed in the map frame."""
        if msg.header.frame_id != self._params['map_frame']:
            self._publish_goal_input_status(
                'rejected', f"pose frame must be '{self._params['map_frame']}'"
            )
            return
        position = msg.pose.position
        orientation = msg.pose.orientation
        values = (
            position.x,
            position.y,
            position.z,
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        )
        if not all(math.isfinite(value) for value in values):
            self._publish_goal_input_status('rejected', 'pose contains nonfinite values')
            return
        norm = math.sqrt(
            sum(
                value * value
                for value in (orientation.x, orientation.y, orientation.z, orientation.w)
            )
        )
        if norm < 1e-9:
            self._publish_goal_input_status('rejected', 'orientation quaternion is zero')
            return
        qx, qy, qz, qw = (
            orientation.x / norm,
            orientation.y / norm,
            orientation.z / norm,
            orientation.w / norm,
        )
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        accepted, message = self._submit_goal_pose(position.x, position.y, yaw)
        self._publish_goal_input_status('submitted' if accepted else 'rejected', message)

    def _publish_goal_input_status(self, state, detail=''):
        text = state if not detail else f'{state}: {detail}'
        self._goal_input_status_pub.publish(String(data=text))

    def _submit_goal_pose(self, x, y, yaw):
        """Send one map pose through Nav2 and make it the visible target draft."""
        if self._estop.active:  # for the service and for a goal from outside alike
            self.get_logger().warning(f'Goal not sent: {ESTOP_REFUSAL}')
            return False, ESTOP_REFUSAL
        if self._mode is not True:
            return False, 'Nav2 mode must be confirmed before sending a goal.'
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            return False, 'Target pose contains nonfinite values.'
        if self._goal_token is not None:
            return False, 'A goal is pending, active, or its outcome is unknown.'
        if not self._nav_client.server_is_ready():
            return False, 'NavigateToPose action server is unavailable.'

        self._pose = [x, y, yaw]
        self._command = None
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self._params['map_frame']
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        # Reserve the slot before any asynchronous operation. Mode changes and draft
        # edits deliberately leave this action state and its independent snapshot alone.
        token = object()
        self._goal_token = token
        self._goal_unknown = False
        self._publish_goal_status('sending')
        try:
            future = self._nav_client.send_goal_async(goal)
        except Exception as exc:
            # Do not assume a transport exception proves the robot received nothing.
            self._mark_goal_unknown(str(exc))
            return False, 'Submission outcome unknown; inspect Nav2 before retrying.'
        self._submitted_pub.publish(goal.pose)
        future.add_done_callback(lambda done: self._on_goal_response(token, done))
        return True, 'Submission started; monitor nav2_target_goal_status for acceptance/result.'

    def _mark_goal_unknown(self, detail):
        self._goal_unknown = True
        self._publish_goal_status('unknown', detail)

    def _on_goal_response(self, token, future):
        if token is not self._goal_token:
            return
        try:
            handle = future.result()
            if not handle.accepted:
                self._goal_token = None
                self._publish_goal_status('rejected')
                return
            self._goal_handle = handle
            self._publish_goal_status('active')
            result = handle.get_result_async()
            result.add_done_callback(lambda done: self._on_goal_result(token, done))
        except Exception as exc:
            self._mark_goal_unknown(str(exc))

    def _on_goal_result(self, token, future):
        if token is not self._goal_token:
            return
        try:
            result = future.result()
            states = {
                GoalStatus.STATUS_SUCCEEDED: 'succeeded',
                GoalStatus.STATUS_ABORTED: 'failed',
                GoalStatus.STATUS_CANCELED: 'canceled',
            }
            if result.status not in states:
                self._mark_goal_unknown(f'action status {result.status}')
                return
            detail = getattr(result.result, 'error_msg', '')
            error_code = getattr(result.result, 'error_code', 0)
            if error_code:
                detail = f'error_code={error_code}; {detail}'
            self._goal_handle = None
            self._goal_token = None
            self._publish_goal_status(states[result.status], detail)
        except Exception as exc:
            self._mark_goal_unknown(str(exc))

    def _on_liveliness(self, event):
        if event.alive_count == 0:
            self._pending.clear()
            self._set_mode(None)

    def _set_mode(self, mode):
        if mode == self._mode:
            return
        self._mode = mode
        self._pose = None
        self._command = None
        self._last_update = None

    def _on_mode_event(self, msg):
        key = (bytes(msg.info.client_gid), msg.info.sequence_number)
        if msg.info.event_type == ServiceEventInfo.REQUEST_RECEIVED and msg.request:
            self._pending[key] = msg.request[0].data
            if len(self._pending) > 32:
                self._pending.pop(next(iter(self._pending)))
        elif msg.info.event_type == ServiceEventInfo.RESPONSE_SENT:
            mode = self._pending.pop(key, None)
            if mode is not None and msg.response and msg.response[0].success:
                self._set_mode(mode)

    def _on_twist(self, msg):
        if msg.twist.linear.x or msg.twist.linear.y or msg.twist.angular.z:
            self._driven_at = self.get_clock().now().nanoseconds
        if self._mode is not True or self._pose is None:
            return
        values = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z)
        if not all(math.isfinite(v) for v in values):
            self._command = None
            return
        # This input is a target-control vector, regardless of its original base_link header.
        now = self.get_clock().now().nanoseconds
        # Account for the held command before replacing it, including stop messages.
        self._advance_command(now)
        self._command = (now, values)

    def _advance_command(self, now):
        """Integrate held input once, up to a timer tick or command change."""
        previous = self._last_update
        self._last_update = now
        if self._command is None or previous is None:
            return
        received, (vx, vy, wz) = self._command
        age = (now - received) * 1e-9
        dt = (now - previous) * 1e-9
        if not (0 <= age <= self._params['command_timeout'] and 0 <= dt <= self._params['max_dt']):
            self._command = None
            return
        # Coincident callbacks must retain the command for the next interval.
        if dt == 0:
            return
        x, y, yaw = self._pose
        scale = self._params['translation_scale']
        x += (math.cos(yaw) * vx - math.sin(yaw) * vy) * dt * scale
        y += (math.sin(yaw) * vx + math.cos(yaw) * vy) * dt * scale
        yaw += wz * dt * self._params['rotation_scale']
        self._pose = [x, y, math.atan2(math.sin(yaw), math.cos(yaw))]

    def _publish_status(self, value):
        if value != self._status:
            self._status = value
            self._status_pub.publish(String(data=value))
            self.get_logger().info(value)

    def _tick(self):
        now = self.get_clock().now()
        self._advance_command(now.nanoseconds)
        if self._mode is True and self._pose is None:
            if self._listener is None:
                self._buffer.clear()  # drop transforms left from an earlier listener
                self._listener = tf2_ros.TransformListener(self._buffer, self)
            try:
                # The attached target is identity in base_frame: this is the one-time
                # attachment-to-map conversion, not continuous robot tracking.
                tf = self._buffer.lookup_transform(
                    self._params['map_frame'], self._params['base_frame'], Time()
                )
            except tf2_ros.TransformException:
                self._publish_status('waiting_for_map_transform')
                return
            self._listener.unregister()
            self._listener = None
            q = tf.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self._pose = [tf.transform.translation.x, tf.transform.translation.y, yaw]
            self._command = None
        attached = self._mode is not True
        pose = PoseStamped()
        pose.header.stamp = now.to_msg()
        pose.header.frame_id = self._params['base_frame' if attached else 'map_frame']
        x, y, yaw = (0.0, 0.0, 0.0) if attached else self._pose
        status = (
            'waiting_for_mode'
            if self._mode is None
            else ('teleop_attached' if attached else 'editing')
        )
        # Full rate while the target or the robot moves; otherwise a slow repeat saves CPU.
        sent = (pose.header.frame_id, x, y, yaw)
        idle = now.nanoseconds - self._driven_at >= IDLE_NS
        if idle and sent == self._sent and 0 <= now.nanoseconds - self._sent_at < IDLE_NS:
            self._publish_status(status)
            return
        self._sent, self._sent_at = sent, now.nanoseconds
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        tf = TransformStamped()
        tf.header = pose.header
        tf.child_frame_id = self._params['target_frame']
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation = pose.pose.orientation
        self._broadcaster.sendTransform(tf)
        self._pose_pub.publish(pose)
        marker = Marker()
        marker.header.stamp = now.to_msg()
        marker.header.frame_id = self._params['target_frame']
        marker.ns, marker.id = 'nav2_target', 0
        marker.type, marker.action = Marker.SPHERE, Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.frame_locked = True
        marker.scale.x = marker.scale.y = marker.scale.z = self._params['marker_scale']
        color = self._params['marker_color']
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.lifetime = Duration(
            seconds=max(3.0 / self._params['publish_rate'], 3e-9 * IDLE_NS)
        ).to_msg()
        self._marker_pub.publish(marker)
        self._publish_status(status)


def main(args=None):
    # Ctrl+C and SIGTERM only set a flag: rclpy's own handlers can segfault while a node is
    # destroyed.
    stop = []
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Nav2TargetNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stop and rclpy.ok():
            executor.spin_once(timeout_sec=0.5)
    finally:
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, signal.SIG_IGN)  # ros2 launch repeats Ctrl+C; finish cleanup
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
