"""One controller connection boundary. Startup publishes feedback without writes."""
from ipaddress import IPv4Address
from threading import Lock, Thread
from time import monotonic

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from anyplug_interfaces.action import AuboMove
from anyplug_interfaces.msg import AuboState
from anyplug_interfaces.srv import AuboCommand, AuboForceHybrid, AuboSetSpeed

from . import engine, force_hybrid, telemetry
from .protocol import MOVES, SERVICES, from_wire, require
import json


class AuboDriver(Node):
    def __init__(self, address=None, controls=None):
        super().__init__('aubo_driver')
        configured_address = self.declare_parameter('address', '192.168.10.101').value
        configured_controls = self.declare_parameter('controls', False).value
        rate = float(self.declare_parameter('feedback_rate', 4.).value)
        self.address = str(IPv4Address(address or configured_address))
        self.controls = bool(configured_controls if controls is None else controls)
        require(.5 <= rate <= 50., 'feedback_rate must be in [0.5, 50] Hz')
        self.gate = Lock()
        self.poll_gate = Lock()
        self.busy = False
        self.goal_handle = None
        self.active = None
        self.stop_pending = False
        self.last_warning = 0.
        self.group = ReentrantCallbackGroup()
        self.joints = self.create_publisher(JointState, '/anyplug/aubo/joint_states', 5)
        self.typed_state = self.create_publisher(AuboState, '/anyplug/aubo/robot_state', 5)
        self.compat_state = self.create_publisher(String, telemetry.TOPIC, 5)
        self.create_timer(1. / rate, self.poll, callback_group=self.group)
        for action, endpoint in SERVICES.items():
            service_type = AuboSetSpeed if action == "Set speed" else AuboCommand
            def callback(request, response, action=action):
                return self.maintenance(request, response, action)
            self.create_service(service_type, '/anyplug/aubo/' + endpoint, callback,
                                callback_group=self.group)
        self.create_service(Trigger, '/anyplug/aubo/stop', self.stop,
                            callback_group=self.group)
        self.create_service(AuboForceHybrid, '/anyplug/aubo/force_hybrid', self.force_hybrid_cb,
                            callback_group=self.group)
        self.create_service(Trigger, '/anyplug/aubo/zero_force_sensor', self.zero_force_sensor_cb,
                            callback_group=self.group)
        self.motion = ActionServer(self, AuboMove, '/anyplug/aubo/move', self.execute,
                                   goal_callback=self.goal, cancel_callback=self.cancel,
                                   handle_accepted_callback=self.accepted,
                                   callback_group=self.group)
        self.get_logger().info(f'AUBO ROS2 driver at {self.address}; controls={self.controls}')

    def poll(self):
        if not self.poll_gate.acquire(blocking=False):
            return
        try:
            data = telemetry.sample(self.address)
            stamp = self.get_clock().now().to_msg()
            joints = JointState()
            joints.header.stamp = stamp
            joints.header.frame_id = 'base_link'
            joints.name = list(telemetry.JOINT_NAMES)
            joints.position = [float(v) for v in data['position']]
            joints.velocity = [float(v) for v in data['velocity']]
            self.joints.publish(joints)
            state = AuboState()
            state.header = joints.header
            for key in ('address', 'model', 'variant', 'simulation', 'mode', 'safety', 'handguide', 'speed_fraction', 'operational_mode'):
                setattr(state, key, data[key])
            for key in ('position', 'velocity', 'tcp'):
                setattr(state, key, [float(v) for v in data[key]])
            state.has_tcp_force_sensor = bool(data.get('has_tcp_force_sensor', False))
            state.tcp_force_sensor = str(data.get('tcp_force_sensor') or '')
            tcp_force = data.get('tcp_force')
            state.tcp_force = ([float(v) for v in tcp_force]
                               if state.has_tcp_force_sensor and isinstance(tcp_force, list) and len(tcp_force) == 6
                               else [0.0] * 6)
            with self.gate:
                state.command_busy = self.busy
            self.typed_state.publish(state)
            self.compat_state.publish(String(data=json.dumps(data, allow_nan=False)))
        except Exception as exc:
            if monotonic() - self.last_warning > 5.:
                self.last_warning = monotonic()
                self.get_logger().warning(f'Feedback unavailable: {exc}')
        finally:
            self.poll_gate.release()

    def request(self, message, action):
        require(self.controls, 'Driver commands disabled (controls=false)')
        require(message.address == self.address, 'Wrong controller address')
        sent_ns = message.issued_at.sec * 1_000_000_000 + message.issued_at.nanosec
        age = (self.get_clock().now().nanoseconds - sent_ns) / 1e9
        require(0. <= age < 3., 'Expired command. Send a fresh request.')
        return from_wire(message, action)

    def reserve(self):
        with self.gate:
            if self.busy:
                return False
            self.busy = True
            self.stop_pending = False
            return True

    def activate(self, command):
        with self.gate:
            self.active = command
            pending = self.stop_pending
        if pending:
            command.stop()

    def accepted(self, goal_handle):
        with self.gate:
            self.goal_handle = goal_handle
        goal_handle.execute()

    def release(self):
        with self.gate:
            self.active = None
            self.goal_handle = None
            self.busy = False
            self.stop_pending = False

    def power_on(self, request, response):
        return self.maintenance(request, response, 'Power on')

    def enable(self, request, response):
        return self.maintenance(request, response, 'Enable')

    def maintenance(self, message, response, action):
        command = None
        reserved = False
        try:
            req = self.request(message, action)
            reserved = self.reserve()
            require(reserved, 'AUBO command already active')
            command = engine.SingleCommand(req)
            self.activate(command)
            response.message = command.run()
            response.success = True
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        finally:
            response.dispatched = bool(command and command.sent.is_set())
            if reserved:
                self.release()
        return response

    def goal(self, message):
        try:
            require(message.motion_type in MOVES, 'Expected MoveJ or MoveL')
            self.request(message, message.motion_type)
            require(self.reserve(), 'AUBO command already active')
        except Exception as exc:
            self.get_logger().warning(f'Motion rejected: {exc}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def stop_active(self):
        with self.gate:
            command = self.active
            require(self.busy, 'No driver-owned motion is active')
            require(command is None or command.req.action in (*MOVES, 'ForceHybrid'),
                    'Power/enable transition active. Check pendant.')
            self.stop_pending = True
        if command is not None:
            return command.stop()
        return 'Pending motion cancelled before dispatch'

    def force_hybrid_cb(self, request, response):
        reserved = False
        try:
            require(self.controls, 'Driver commands disabled (controls=false)')
            spec = force_hybrid.from_ros_request(self.address, request)
            reserved = self.reserve()
            require(reserved, 'AUBO command already active')
            command = force_hybrid.ForceHybridCommand(spec)
            self.activate(command)
            outcome = command.run()
            response.success = bool(outcome.success)
            response.message = str(outcome.message)
            response.stop_reason = str(outcome.stop_reason)
            response.completed_segments = int(outcome.completed_segments)
            response.final_tcp_pose = [float(v) for v in outcome.final_tcp_pose]
            response.final_tcp_force = [float(v) for v in outcome.final_tcp_force]
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            response.stop_reason = 'error'
            response.completed_segments = 0
            response.final_tcp_pose = [0.0] * 6
            response.final_tcp_force = [0.0] * 6
        finally:
            if reserved:
                self.release()
        return response

    def zero_force_sensor_cb(self, request, response):
        reserved = False
        try:
            require(self.controls, 'Driver commands disabled (controls=false)')
            reserved = self.reserve()
            require(reserved, 'AUBO command already active')
            avg = force_hybrid.zero_tcp_force_sensor(self.address)
            response.success = True
            response.message = 'Force sensor zeroed: [' + ', '.join(f'{v:.3f}' for v in avg) + ']'
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        finally:
            if reserved:
                self.release()
        return response

    def stop(self, request, response):
        try:
            response.message = self.stop_active()
            response.success = True
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    def cancel(self, goal_handle):
        try:
            with self.gate:
                require(self.goal_handle is goal_handle, 'This goal is no longer active')
                self.stop_pending = True
                command = self.active
                if command is not None:
                    command.cancel.set()
            if command is not None:
                def request_stop():
                    try:
                        command.stop()
                    except Exception as exc:
                        self.get_logger().error(f'Stop failed: {exc}')
                Thread(target=request_stop, daemon=True).start()
            return CancelResponse.ACCEPT
        except Exception as exc:
            self.get_logger().error(f'Cancellation rejected: {exc}')
            return CancelResponse.REJECT

    def execute(self, goal_handle):
        result = AuboMove.Result()
        command = None
        try:
            # Requests that waited for an executor thread also expire before dispatch.
            req = self.request(goal_handle.request, goal_handle.request.motion_type)
            def feedback(phase, data):
                values = AuboMove.Feedback()
                values.phase = phase
                values.position = list(data['position'] if data else req.joints)
                values.tcp = list(data['tcp'] if data else req.tcp)
                goal_handle.publish_feedback(values)
            command = engine.SingleCommand(req, feedback)
            self.activate(command)
            if goal_handle.is_cancel_requested:
                command.stop()
            result.message = command.run()
            if command.cancel.is_set():
                require(command.stopped.wait(8.), 'Stop completion unknown')
                require(command.stop_error is None, command.stop_error or 'Stop failed')
            result.success = not command.cancel.is_set()
            if command.cancel.is_set() and goal_handle.is_cancel_requested:
                goal_handle.canceled()
            elif result.success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
        except Exception as exc:
            result.success = False
            result.message = str(exc)
            if (command and command.cancel.is_set() and command.stopped.is_set()
                    and command.stop_error is None and goal_handle.is_cancel_requested):
                goal_handle.canceled()
            else:
                goal_handle.abort()
        finally:
            result.dispatched = bool(command and command.sent.is_set())
            self.release()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = AuboDriver()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.motion.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
