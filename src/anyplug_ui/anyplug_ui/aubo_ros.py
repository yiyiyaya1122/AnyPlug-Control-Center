"""ROS2 client for AUBO. The Qt thread only creates requests and receives signals."""
from threading import Event, Lock, Thread
from uuid import uuid4
from time import monotonic

from aubo_driver.protocol import MOVES, SERVICES, check_target, require, to_wire


class RosCommand:
    def __init__(self, req):
        self.req = req
        self.sent = Event()
        self.cancel = Event()
        self.done = Event()
        self.ready = Event()
        self.lock = Lock()
        self.goal = None
        self.node = None
        self.outcome = ''
        self.feedback = None
        self.last_feedback = monotonic()
        self.on_feedback = lambda feedback: None
        self.stop_finished = Event()
        self.stop_finished.set()

    def wait(self, future, timeout):
        event = Event()
        future.add_done_callback(lambda _: event.set())
        require(event.wait(timeout), 'ROS2 response timeout. Check driver and pendant.')
        return future.result()

    def wait_motion_result(self, future):
        completed = Event()
        future.add_done_callback(lambda _: completed.set())
        while not completed.wait(.5):
            timeout = 15. if self.cancel.is_set() else 6.
            require(monotonic()-self.last_feedback < timeout,
                    "ROS2 motion feedback timed out. Check driver and pendant.")
        return future.result()

    def run(self):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.context import Context
        from rclpy.executors import MultiThreadedExecutor
        from anyplug_interfaces.action import AuboMove
        from anyplug_interfaces.srv import AuboCommand, AuboSetSpeed
        from action_msgs.msg import GoalStatus

        check_target(self.req)
        context = Context()
        rclpy.init(args=[], context=context)
        node = rclpy.create_node('aubo_ui_request_' + uuid4().hex[:12], context=context)
        self.node = node
        executor = MultiThreadedExecutor(num_threads=2, context=context)
        executor.add_node(node)
        thread = Thread(target=executor.spin, daemon=True)
        thread.start()
        try:
            if self.req.action in MOVES:
                client = ActionClient(node, AuboMove, '/anyplug/aubo/move')
                require(client.wait_for_server(timeout_sec=2.), 'AUBO ROS2 action unavailable')
                require(not self.cancel.is_set(), 'Cancelled before send')
                msg = to_wire(self.req, AuboMove.Goal(), node.get_clock().now().to_msg())
                self.sent.set()
                def on_feedback(message):
                    self.last_feedback = monotonic()
                    self.feedback = message.feedback
                    self.on_feedback(message.feedback)
                goal = self.wait(client.send_goal_async(msg, feedback_callback=on_feedback), 5.)
                require(goal.accepted, 'AUBO driver rejected motion. Check state and driver log.')
                self.last_feedback = monotonic()
                self.goal = goal
                self.ready.set()
                pending = goal.get_result_async()
                reply = self.wait_motion_result(pending)
                self.outcome = reply.result.message
                if reply.status == GoalStatus.STATUS_CANCELED:
                    return self.outcome
                require(reply.result.success, reply.result.message)
                return self.outcome
            endpoint = SERVICES[self.req.action]
            service_type = AuboSetSpeed if self.req.action == "Set speed" else AuboCommand
            client = node.create_client(service_type, '/anyplug/aubo/' + endpoint)
            require(client.wait_for_service(timeout_sec=2.), 'AUBO ROS2 service unavailable')
            msg = to_wire(self.req, service_type.Request(), node.get_clock().now().to_msg())
            self.sent.set()
            reply = self.wait(client.call_async(msg), 25.)
            require(reply.success, reply.message)
            return reply.message
        finally:
            self.ready.set()
            self.done.set()
            self.stop_finished.wait(12.)
            executor.shutdown(timeout_sec=3.)
            thread.join(3.)
            node.destroy_node()
            context.try_shutdown()

    def stop(self):
        self.stop_finished.clear()
        try:
            return self._stop()
        finally:
            self.stop_finished.set()

    def _stop(self):
        require(self.req.action in MOVES, 'No manual move')
        with self.lock:
            self.cancel.set()
        require(self.ready.wait(8.), 'Motion acceptance unknown. Use driver stop or pendant.')
        goal = self.goal
        if goal is None:
            require(self.done.wait(3.), 'Request state unknown. Check the driver.')
            return 'Cancelled before motion acceptance'
        if self.done.is_set():
            return self.outcome or 'Request already finished'
        reply = self.wait(goal.cancel_goal_async(), 10.)
        require(bool(reply.goals_canceling) or self.done.is_set(),
                'Cancellation not accepted. Use driver stop or pendant.')
        require(self.done.wait(12.), 'Stop completion unknown. Check the pendant.')
        return self.outcome or 'Stop completed'
