"""Unified DPI motion controller node living inside AnyPlug Control Center.

Accepts target poses from any perception provider via SocketTargetObservation
(either camera optical frame or robot base frame), resolves hand-eye and TCP
locally from AnyPlug-Control-Center calibration storage, and owns robot motion.
"""
from __future__ import annotations

import argparse
from dataclasses import replace
from pathlib import Path
import os
import re
import signal
from time import monotonic

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from std_msgs.msg import String

from anyplug_interfaces.action import ExecuteDpiStep as Step, DpiStartMove as Move, ExecuteDpiStage as Stage
from anyplug_interfaces.msg import DpiStatus, IbvsFeatureObservation, SocketTargetObservation

from .calibration_store import (
    BaseTargetSample,
    StationCalibration,
    resolve_station_calibration,
    resolve_target_to_base,
)
from .control_laws import (
    AxisVelocityEstimator,
    GroundPinInsertion,
    InsertionConfig,
    StationaryGate,
    TargetObservation,
)
from .dobot_adapter import DobotAdapter, StartPoseMove
from .ibvs_controller import IbvsFeatureSample, feature_msg_to_sample
from .live_session import LiveSession
from .socket_follow_adapter import BaseXPlaneFallback, parse_socket_follow_observation
from .vision_diagnostics import VisionDiagnostics


class SimulationModel:
    """Built-in simulation so AnyPlug-Control-Center can run SIM trees standalone."""

    def __init__(self):
        self.tool = np.eye(4, dtype=float)
        self.tool[:3, 3] = [0.245, -0.005, 0.20]
        self.tip = np.array([0.10, 0.0, 0.0], dtype=float)
        cfg = InsertionConfig(stop_at="preapproach")
        self.control = GroundPinInsertion(cfg, self.tool, self.tip)
        self.time = 0.0
        self.stage = 1

    def advance(self, stage: int):
        c = self.control
        if stage != self.stage + 1 or not self.ready:
            raise ValueError("Invalid DPI handoff")
        c.cfg = replace(c.cfg, stop_at="pin_entry" if stage == 2 else "insert")
        c.cfg.validate()
        c.depth_since = None
        c.depth_reached = False
        c.transition("pbvs_approach" if stage == 2 else "inserting", self.time)
        self.stage = stage

    @property
    def ready(self) -> bool:
        return self.control.stage == ("preapproach_hold" if self.stage == 1 else "inserted_following")

    def prepare(self, stage: int):
        while self.stage < stage:
            for _ in range(1200):
                self.step()
                if self.ready:
                    break
            self.advance(self.stage + 1)

    def step(self) -> dict:
        self.time += 0.04
        c = self.control
        speed = 0.0015
        socket = np.array([0.42, speed * self.time, 0.20], dtype=float)
        tip = self.tool[:3, 3] + self.tip
        obs = TargetObservation(self.time, socket, tip, plane_rms_m=0.0, entry_source="pair_checked", entry_check_m=0.0)
        c.observe(obs, speed)
        if c.stage == "idle":
            c.start(self.time, self.tool)
        status = c.step(self.time, 0.04, self.tool)
        if c.stage == "aborted":
            raise ValueError(c.reason)
        if status.get("command") is not None:
            self.tool = status["command"]
        return status


class DpiControlNode(LiveSession, Node):
    """Decoupled DPI motion controller subscribing to pluggable SocketTargetObservation."""

    def __init__(self, *, simulation: bool = True, supports_s2: bool = False, supports_s3: bool = False,
                 calibration: StationCalibration | None = None,
                 target_topic: str = "/anyplug/perception/socket_target",
                 mode_topic: str = "/anyplug/perception/mode",
                 observation_topic: str = "",
                 observation_point: str = "P1",
                 ibvs_topic: str = "",
                 adapter: DobotAdapter | None = None):
        super().__init__("dpi_controller" if simulation else "anyplug_dpi_live_controller")
        self.simulation = bool(simulation)
        self.supports_s2 = bool(supports_s2 or supports_s3)
        self.supports_s3 = bool(supports_s3)
        self.max_stage = 3 if self.supports_s3 else (2 if self.supports_s2 else 1)
        self.calibration = calibration
        self.adapter = None if simulation else (adapter if adapter is not None else DobotAdapter(self))
        self.start_pose = None if self.adapter is None else StartPoseMove(self.adapter)

        self.session = ""
        self.stage = 0
        self.reserved = False
        self.preparing = False
        self.completed = ""
        self.operation = ""
        self.handoff_until = 0.
        self.session_started = 0.
        self.current_goal = None
        self.future: Future | None = None
        self.model: SimulationModel | None = None
        self.insertion: GroundPinInsertion | None = None
        self.stopping: tuple[float, bool, str] | None = None
        self.fault = False
        self.heartbeat = 0.0
        self.started = 0.0
        self.running = False
        self.last_tick = monotonic()

        self.history = AxisVelocityEstimator(window_s=0.50, min_samples=3)
        self.gate = StationaryGate()
        self.latest_target: BaseTargetSample | None = None
        self.latest_ibvs: IbvsFeatureSample | None = None
        self.ibvs = None
        self.ibvs_offset_yz = np.zeros(2, dtype=float)
        self.plane_fallback = BaseXPlaneFallback()
        self.vision = VisionDiagnostics()
        self.s2_entry_start = None

        path = "/dpi/" if simulation else "/dpi/live/"
        self.status = DpiStatus(simulation=simulation, state="IDLE")
        self.status_pub = self.create_publisher(DpiStatus, path + "status", 5)
        self.mode_pub = self.create_publisher(String, mode_topic, 5)
        self.create_subscription(String, path + "heartbeat", self._on_heartbeat, 1)
        self.observation_topic = str(observation_topic or "").strip()
        self.observation_point = str(observation_point or "P1").strip()
        self.ibvs_topic = str(ibvs_topic or "").strip()
        self._obs_ctx = None
        self._obs_node = None
        self._obs_executor = None
        if not simulation:
            if self.observation_topic:
                self.create_subscription(
                    String, self.observation_topic, self._on_socket_follow_observation, qos_profile_sensor_data
                )
                if os.environ.get("ROS_LOCALHOST_ONLY", "0") == "1":
                    self._init_lan_observation_listener()
            else:
                self.create_subscription(SocketTargetObservation, target_topic, self._on_target, 10)
            if self.ibvs_topic:
                self.create_subscription(
                    IbvsFeatureObservation, self.ibvs_topic, self._on_ibvs_feature, qos_profile_sensor_data
                )
        self.stage_server = ActionServer(
            self, Stage if simulation else Step, path + ("execute_stage" if simulation else "execute_step"), self._execute,
            goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.move_server = None
        if not simulation:
            self.move_server = ActionServer(
                self, Move, path + "start_move", self._execute,
                goal_callback=lambda req: self.accept(req, prepare=True),
                cancel_callback=lambda _: CancelResponse.ACCEPT,
            )
        self.create_timer(0.04, self.tick)

    def _init_lan_observation_listener(self):
        prev = os.environ.get("ROS_LOCALHOST_ONLY")
        os.environ["ROS_LOCALHOST_ONLY"] = "0"
        try:
            ctx = rclpy.Context()
            rclpy.init(context=ctx, signal_handler_options=SignalHandlerOptions.NO)
            obs_node = Node("anyplug_dpi_obs_listener", context=ctx)
            obs_node.create_subscription(
                String, self.observation_topic, self._on_socket_follow_observation, qos_profile_sensor_data
            )
            obs_exec = rclpy.executors.SingleThreadedExecutor(context=ctx)
            obs_exec.add_node(obs_node)
            self._obs_ctx = ctx
            self._obs_node = obs_node
            self._obs_executor = obs_exec
        finally:
            if prev is None:
                os.environ.pop("ROS_LOCALHOST_ONLY", None)
            else:
                os.environ["ROS_LOCALHOST_ONLY"] = prev

    def spin_extra(self):
        if self._obs_executor is not None:
            for _ in range(8):
                self._obs_executor.spin_once(timeout_sec=0.0)

    def shutdown_extra(self):
        if self._obs_executor is not None:
            self._obs_executor.shutdown()
            self._obs_executor = None
        if self._obs_node is not None:
            self._obs_node.destroy_node()
            self._obs_node = None
        if self._obs_ctx is not None:
            self._obs_ctx.try_shutdown()
            self._obs_ctx = None

    def _publish_mode(self, mode: str):
        self.mode_pub.publish(String(data=mode))

    def _on_ibvs_feature(self, msg: IbvsFeatureObservation):
        self.latest_ibvs = feature_msg_to_sample(msg)

    def _ibvs_flange_camera(self) -> np.ndarray:
        if self.plane_fallback.handeye_run:
            cal = self.plane_fallback._get_calibration(
                self.plane_fallback.handeye_run, self.plane_fallback.handeye_method
            )
            if cal is not None:
                return cal[0]
        return self.calibration.T_flange_camera

    def _on_heartbeat(self, msg: String):
        if msg.data == self.session:
            self.heartbeat = monotonic()

    def _on_target(self, msg: SocketTargetObservation):
        if self.calibration is None or self.adapter is None:
            return
        stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.operation == "WaitSocketVisible" and not self.running:
            return
        try:
            sample = resolve_target_to_base(msg, self.adapter.buffer, self.calibration)
        except ValueError as exc:
            self.vision.record(stamp_ns, self.adapter.now_s(), exc)
            return
        if self.operation == "WaitSocketVisible" and sample.stamp_s <= self.observation_after:
            return
        self.vision.record(stamp_ns, self.adapter.now_s())
        self.latest_target = sample
        self.history.update(sample.stamp_s, sample.target_base)

    def _allow_plane_fallback(self) -> bool:
        if self.insertion is None:
            return False
        if self.current_goal is None:
            return self.completed not in ("ShallowInsertion", "FullInsertion") or self.stage == 3
        return self.operation in (
            "DynamicFollow",
            "PBVSApproach",
            "AcquireNearLock",
            "FineAlignment",
            "WaitSocketStationary",
            "ShallowInsertion",
            "FullInsertion",
        )

    def _on_socket_follow_observation(self, msg: String):
        if self.calibration is None or self.adapter is None:
            return
        if self.operation == "WaitSocketVisible" and not self.running:
            return
        now = self.adapter.now_s()
        try:
            stamp_ns, sample, used_fallback = self.plane_fallback.parse_with_fallback(
                msg.data,
                target_point=self.observation_point,
                allow_preview=True,
                feedback_buffer=self.adapter.buffer,
                allow_fallback=self._allow_plane_fallback(),
            )
        except ValueError as exc:
            self.vision.record(int(now * 1e9), now, exc)
            return
        if self.operation == "WaitSocketVisible" and sample.stamp_s <= self.observation_after:
            return
        self.vision.record(stamp_ns, now, fallback=used_fallback)
        self.latest_target = sample
        self.history.update(sample.stamp_s, sample.target_base)

    def _velocity_base(self) -> np.ndarray | None:
        vel = self.history.velocity()
        if vel is not None:
            return vel
        if self.latest_target is not None and self.latest_target.has_velocity:
            return self.latest_target.velocity_base
        return None

    def target_problem(self, max_age_s=0.25):
        if self.latest_target is None or self.adapter is None:
            return "NO_OBSERVATION: no valid socket pose"
        age = self.adapter.now_s() - self.latest_target.stamp_s
        if not np.isfinite(age) or age < -0.01:
            return f"INVALID_TIMESTAMP: observation age {age*1000:.1f} ms"
        if age > max_age_s:
            return f"OBSERVATION_TIMEOUT: age {age*1000:.1f} ms exceeds {max_age_s*1000:.0f} ms"
        if self._velocity_base() is None:
            return (f"VELOCITY_UNAVAILABLE: need {self.history.min_samples} distinct samples "
                    f"spanning at least 40 ms or a supplied velocity")
        return ""

    def _has_fresh_target(self, max_age_s=0.25):
        return not self.target_problem(max_age_s)

    def accept(self, req, prepare: bool = False) -> GoalResponse:
        if self.reserved or self.fault or not re.fullmatch("[0-9a-f]{32}", req.session_id):
            return GoalResponse.REJECT
        if self.stopping:
            return GoalResponse.REJECT
        if not self.simulation:
            if not self.accepts_live(req, prepare):
                return GoalResponse.REJECT
        else:
            if (not req.simulation or req.stage not in (1, 2, 3)
                    or req.final_stage != (req.standalone or req.stage == 3)):
                return GoalResponse.REJECT
            if self.session:
                if req.standalone or req.session_id != self.session or req.stage != self.stage + 1:
                    return GoalResponse.REJECT
            elif not req.standalone and req.stage != 1:
                return GoalResponse.REJECT
        self.preparing = prepare
        self.reserved = True
        return GoalResponse.ACCEPT

    def action_type(self):
        return Move if self.preparing else Stage if self.simulation else Step

    async def _execute(self, handle):
        req = handle.request
        self.operation = (("MoveL" if req.motion == "move_l" else "MoveJ") if self.preparing
                          else getattr(req, "operation", ""))
        self.current_goal = handle
        self.future = Future()
        self.session, self.stage = req.session_id, req.stage
        self.started = monotonic()
        if self.operation == "StartDpiSession":
            self.session_started = self.started
            self.vision = VisionDiagnostics()
        self.running = False
        self.status = DpiStatus(
            simulation=self.simulation,
            session_id=self.session,
            stage=self.stage,
            state="WAITING_FOR_OWNER",
            active=True,
            gap_mm=float("nan"),
            lateral_error_mm=float("nan"),
        )
        result = await self.future
        if handle.is_cancel_requested:
            if self.session:
                self.abort_handoff("canceled during handoff")
            result.success = False
            handle.canceled()
        elif result.success:
            handle.succeed()
        else:
            handle.abort()
        self.current_goal = None
        self.preparing = False
        self.reserved = False
        return result

    def release(self, ok, reason):
        self.status.detail = reason
        self.status.active = False
        self.status.state = "DONE" if ok else "FAILED"
        self.session = self.completed = ""
        self.model = self.insertion = None
        self.heartbeat = self.handoff_until = 0.
        if not self.simulation:
            self._publish_mode("idle")

    def abort_handoff(self, reason):
        if self.insertion is not None:
            self.stopping = (monotonic(), False, reason)
            self.status.state = "STOPPING"
            self.adapter.stop()
        else:
            self.release(False, reason)

    def finish(self, ok: bool, reason: str):
        self.stopping = None
        if self.current_goal is None or self.future.done():
            self.release(False, reason)
            return
        closing = (self.current_goal.request.final_stage if self.simulation
                   else self.operation == "EndDpiSession")
        if not ok or closing:
            self.release(ok, reason)
        else:
            self.completed = self.operation
            self.handoff_until = monotonic() + 1.
            self.status.detail = reason
        self.future.set_result(self.action_type().Result(
            success=ok, message=reason, physical_success_verified=False))

    def stop(self, ok: bool, reason: str):
        if not self.simulation and (self.insertion is not None or
                                    (self.preparing and self.start_pose.moving)):
            self.stopping = (monotonic(), ok, reason)
            self.status.state = "STOPPING"
            self.adapter.stop()
        else:
            self.finish(ok, reason)

    def _metrics(self, data: dict):
        self.status.state = str(data.get("stage", self.status.state))
        self.status.lateral_error_mm = 1000.0 * float(data.get("lateral_norm_m", float("nan")))
        self.status.gap_mm = 1000.0 * float(data.get("gap_m", float("nan")))

        if not self.simulation:
            self.vision.last_gap = self.status.gap_mm
            self.vision.last_lateral = self.status.lateral_error_mm

    def update(self):
        now = monotonic()
        dt = float(np.clip(now - self.last_tick, 0.005, 0.10))
        self.last_tick = now

        if self.stopping:
            since, ok, reason = self.stopping
            if self.adapter.stopped():
                self.adapter.ever_commanded = False
                self.finish(ok, reason + " / stopped")
            elif now - since > 1.5:
                self.fault = True
                self.finish(False, reason + " / stop unconfirmed; check robot")
            return

        if self.current_goal is None:
            if not self.simulation and self.session and not self.reserved:
                if now > self.handoff_until or now - self.heartbeat > 1.:
                    self.abort_handoff("live step handoff timed out")
                elif (self.insertion is not None
                      and self.completed != ("FullInsertion" if self.stage == 3 else "ShallowInsertion")
                      and now - self.heartbeat <= 0.15):
                    self.servo_tick(now, dt, "handoff")
            if self.model and not self.reserved:
                if now - self.heartbeat > 1.0:
                    self.model = None
                    self.session = ""
                    self.status.active = False
                    self.status.state = "HANDOFF_TIMEOUT"
                else:
                    self._metrics(self.model.step())
            return

        if self.future.done():
            return
        if self.current_goal.is_cancel_requested:
            return self.stop(False, "canceled")
        if not self.simulation and now - self.session_started > 155.0:
            return self.stop(False, "session timeout")
        if now - self.started > 90.0:
            return self.stop(False, "stage timeout")
        if now - self.heartbeat > 1.0:
            if not self.running and now - self.started < 1.0:
                return
            return self.stop(False, "task heartbeat lost")

        if not self.simulation:
            return self.live_tick(now, dt)
        if not self.running:
            if self.model is None:
                self.model = SimulationModel()
                self.model.prepare(self.stage)
            else:
                self.model.advance(self.stage)
            self.running = True
        data = self.model.step()
        self._metrics(data)
        if self.model.ready:
            self.finish(True, data["stage"] + " / simulation only, physical success unverified")

    def tick(self):
        try:
            self.update()
        except Exception as exc:
            reason = str(exc)
            if not self.simulation and self.session and not self.stopping:
                reason += "\n" + self.vision.describe(self)
            self.get_logger().error(reason)
            if self.stopping:
                self.fault = True
                self.finish(False, "stop unconfirmed: " + str(exc))
            elif self.current_goal is None:
                self.abort_handoff(reason)
            else:
                self.stop(False, reason)
        if not self.simulation and self.session and not self.stopping and self.running:
            self.status.detail = self.vision.describe(self)
            now = monotonic()
            if now - self.vision.last_log >= 1. or self.operation != self.vision.last_op:
                self.vision.last_log, self.vision.last_op = now, self.operation
                self.get_logger().info(self.status.detail.replace("\n", " | "))
        self.status.header.stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(self.status)
        if self.current_goal and not self.future.done():
            fb_cls = self.action_type().Feedback
            self.current_goal.publish_feedback(fb_cls(status=self.status))


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--simulation", action="store_true", help="Run simulation controller on /dpi/*")
    mode.add_argument("--mode", choices=["s1", "s2", "s3"], help="Run live hardware controller (s1, s2, or s3) on /dpi/live/*")
    parser.add_argument("--handeye", type=Path, help="Path to accepted handeye_result.json (defaults to latest in ~/.ros/anyplug/calibration)")
    parser.add_argument("--tip-mm", nargs=3, type=float, help="Ground-pin TCP offset in flange frame (mm)")
    parser.add_argument("--tcp-profile", type=Path, help="Saved TCP profile JSON under ~/.ros/anyplug/tcp/")
    parser.add_argument("--target-topic", default="/anyplug/perception/socket_target")
    parser.add_argument("--mode-topic", default="/anyplug/perception/mode")
    parser.add_argument("--observation-topic", default="", help="External socket_follow.observation.v2 JSON topic (e.g. /socket_follow/preview/observation)")
    parser.add_argument("--observation-point", default="P1", choices=["P1", "P2", "P3", "center"], help="Target point in observation.v2 (P1=PE hole, center=3-hole centroid)")
    parser.add_argument("--ibvs-topic", default="", help="Optional 2D IBVS feature topic (e.g. /anyplug/perception/ibvs_feature) for FineAlignment micro-adjustment")
    args, _ = parser.parse_known_args(argv)
    if not args.simulation and args.mode is None:
        args.simulation = True
    return args


def main(argv=None):
    args = parse_args(argv)
    calibration = None
    if not args.simulation:
        calibration = resolve_station_calibration(args.handeye, args.tip_mm, args.tcp_profile)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    exiting = False

    def request_exit(*_):
        nonlocal exiting
        exiting = True

    signal.signal(signal.SIGINT, request_exit)
    signal.signal(signal.SIGTERM, request_exit)

    node = DpiControlNode(
        simulation=args.simulation,
        supports_s2=(args.mode in ("s2", "s3")),
        supports_s3=(args.mode == "s3"),
        calibration=calibration,
        target_topic=args.target_topic,
        mode_topic=args.mode_topic,
        observation_topic=args.observation_topic,
        observation_point=args.observation_point,
        ibvs_topic=args.ibvs_topic,
    )
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not exiting:
            node.spin_extra()
            executor.spin_once(timeout_sec=0.02)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.adapter is not None and node.adapter.ever_commanded:
            node.adapter.stop()
            deadline = monotonic() + 1.5
            while node.adapter.stop_future and not node.adapter.stop_future.done() and monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
        node.shutdown_extra()
        node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
