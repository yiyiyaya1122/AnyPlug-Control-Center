"""Unified DPI motion controller node living inside AnyPlug Control Center.

Accepts target poses from any perception provider via SocketTargetObservation
(either camera optical frame or robot base frame), resolves hand-eye and TCP
locally from AnyPlug-Control-Center calibration storage, and owns robot motion.
"""
from __future__ import annotations

import argparse
from dataclasses import replace
from pathlib import Path
import re
import signal
from time import monotonic

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from std_msgs.msg import String

from anyplug_interfaces.action import DpiMoveL as Move, ExecuteDpiStage as Stage
from anyplug_interfaces.msg import DpiStatus, SocketTargetObservation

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
from .dobot_adapter import DobotAdapter, StartPoseMove, at_pose, parse_move_request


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


class DpiControlNode(Node):
    """Decoupled DPI motion controller subscribing to pluggable SocketTargetObservation."""

    def __init__(self, *, simulation: bool = True, supports_s2: bool = False,
                 calibration: StationCalibration | None = None,
                 target_topic: str = "/anyplug/perception/socket_target",
                 mode_topic: str = "/anyplug/perception/mode",
                 adapter: DobotAdapter | None = None):
        super().__init__("dpi_controller" if simulation else "anyplug_dpi_live_controller")
        self.simulation = bool(simulation)
        self.supports_s2 = bool(supports_s2)
        self.calibration = calibration
        self.adapter = None if simulation else (adapter if adapter is not None else DobotAdapter(self))
        self.start_pose = None if self.adapter is None else StartPoseMove(self.adapter)

        self.session = ""
        self.stage = 0
        self.reserved = False
        self.preparing = False
        self.prepared: tuple[str, int, float] | None = None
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

        self.history = AxisVelocityEstimator(window_s=0.30, min_samples=3)
        self.gate = StationaryGate()
        self.latest_target: BaseTargetSample | None = None
        self.target_status = "waiting_for_target"
        self.s2_handoff_done = False
        self.s2_acquire_since: float | None = None
        self.s2_entry_start: np.ndarray | None = None
        self.s2_waiting_line = False

        path = "/dpi/" if simulation else "/dpi/live/"
        self.status = DpiStatus(simulation=simulation, state="IDLE")
        self.status_pub = self.create_publisher(DpiStatus, path + "status", 5)
        self.mode_pub = self.create_publisher(String, mode_topic, 5)
        self.create_subscription(String, path + "heartbeat", self._on_heartbeat, 1)
        if not simulation:
            self.create_subscription(SocketTargetObservation, target_topic, self._on_target, 10)
        self.stage_server = ActionServer(
            self, Stage, path + "execute_stage", self._execute,
            goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.move_server = None
        if not simulation:
            self.move_server = ActionServer(
                self, Move, path + "move_l", self._execute,
                goal_callback=lambda req: self.accept(req, prepare=True),
                cancel_callback=lambda _: CancelResponse.ACCEPT,
            )
        self.create_timer(0.04, self.tick)

    def _publish_mode(self, mode: str):
        self.mode_pub.publish(String(data=mode))

    def _on_heartbeat(self, msg: String):
        if msg.data == self.session:
            self.heartbeat = monotonic()

    def _on_target(self, msg: SocketTargetObservation):
        if self.calibration is None or self.adapter is None:
            return
        try:
            sample = resolve_target_to_base(msg, self.adapter.buffer, self.calibration)
        except ValueError as exc:
            self.target_status = str(exc)
            return
        self.latest_target = sample
        self.target_status = "observed"
        self.history.update(sample.stamp_s, sample.target_base)

    def _velocity_base(self) -> np.ndarray | None:
        vel = self.history.velocity()
        if vel is not None:
            return vel
        if self.latest_target is not None and self.latest_target.has_velocity:
            return self.latest_target.velocity_base
        return None

    def _has_fresh_target(self, max_age_s: float = 0.25) -> bool:
        if self.latest_target is None or self.adapter is None:
            return False
        age = self.adapter.now_s() - self.latest_target.stamp_s
        return -0.01 <= age <= max_age_s and self._velocity_base() is not None

    def accept(self, req, prepare: bool = False) -> GoalResponse:
        if self.reserved or self.fault or not re.fullmatch("[0-9a-f]{32}", req.session_id):
            return GoalResponse.REJECT
        if prepare:
            if self.simulation or self.session:
                return GoalResponse.REJECT
            allowed = (1, 2) if self.supports_s2 else (1,)
            if req.stage not in allowed:
                return GoalResponse.REJECT
            try:
                parse_move_request(req)
            except (TypeError, ValueError):
                return GoalResponse.REJECT
            self.prepared = None
            self.preparing = True
            self.reserved = True
            return GoalResponse.ACCEPT
        if (req.simulation != self.simulation
                or req.stage not in (1, 2, 3)
                or req.final_stage != (req.standalone or req.stage == 3)):
            return GoalResponse.REJECT
        if not self.simulation:
            allowed = (1, 2) if self.supports_s2 else (1,)
            if not req.standalone or req.stage not in allowed:
                return GoalResponse.REJECT
            if (not self.prepared or self.prepared[:2] != (req.session_id, req.stage)
                    or monotonic() - self.prepared[2] > 4.0):
                return GoalResponse.REJECT
            self.prepared = None
        else:
            if self.session:
                if req.standalone or req.session_id != self.session or req.stage != self.stage + 1:
                    return GoalResponse.REJECT
            elif not req.standalone and req.stage != 1:
                return GoalResponse.REJECT
        self.preparing = False
        self.reserved = True
        return GoalResponse.ACCEPT

    async def _execute(self, handle):
        req = handle.request
        self.current_goal = handle
        self.future = Future()
        self.session, self.stage = req.session_id, req.stage
        self.started = monotonic()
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
            self.prepared = None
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

    def finish(self, ok: bool, reason: str):
        closing = not ok or self.preparing or getattr(self.current_goal.request, "final_stage", True)
        self.status.detail = reason
        if closing:
            self.status.active = False
            self.status.state = "DONE" if ok else "FAILED"
            self.session = ""
            self.model = None
            self.insertion = None
            self.heartbeat = 0.0
            if not self.simulation and not self.preparing:
                self._publish_mode("idle")
        self.stopping = None
        result_cls = Move.Result if self.preparing else Stage.Result
        self.future.set_result(result_cls(success=ok, message=reason, physical_success_verified=False))

    def stop(self, ok: bool, reason: str):
        if not self.simulation and self.running and (not self.preparing or self.start_pose.moving):
            self.stopping = (monotonic(), ok, reason)
            self.status.state = "STOPPING"
            self.adapter.stop()
        else:
            self.finish(ok, reason)

    def _start_live_insertion(self, now: float):
        actual, mode = self.adapter.latest_arm()
        if mode != 5 or not at_pose(self.start_pose.target, actual):
            raise ValueError("Start pose changed before tracking")
        if not self._has_fresh_target(0.25):
            raise ValueError(f"Waiting for valid target observation ({self.target_status})")
        cfg = InsertionConfig(stop_at="preapproach")
        self.insertion = GroundPinInsertion(cfg, actual, self.calibration.tip_in_tool_m)
        vel = self._velocity_base()
        tip_base = (actual @ np.r_[self.calibration.tip_in_tool_m, 1.0])[:3]
        obs = TargetObservation(
            stamp=self.latest_target.stamp_s,
            socket_base=self.latest_target.target_base,
            tip_base=tip_base,
            plane_rms_m=self.latest_target.plane_rms_m,
            entry_source=self.latest_target.source,
            entry_check_m=self.latest_target.consistency_error_m,
        )
        self.insertion.observe(obs, float(vel[1]))
        self.insertion.start(self.adapter.now_s(), actual)
        self.gate.reset()
        self.s2_handoff_done = False
        self.s2_acquire_since = None
        self.s2_entry_start = None
        self.s2_waiting_line = False
        self._publish_mode("coarse")

    def _step_live_insertion(self, now_mono: float, dt: float) -> dict:
        actual, mode = self.adapter.latest_arm()
        if self.adapter.conflicting or mode not in (5, 7):
            raise ValueError("Arm unavailable or conflicting task active")
        now_ros = self.adapter.now_s()
        if self.latest_target is None or not -0.01 <= now_ros - self.latest_target.stamp_s <= self.insertion.cfg.max_observation_age_s:
            raise ValueError("Target observation expired")
        vel = self._velocity_base()
        if vel is None or not np.isfinite(vel).all():
            raise ValueError("Missing base velocity estimate")
        tip_base = (actual @ np.r_[self.calibration.tip_in_tool_m, 1.0])[:3]
        t = self.latest_target
        obs = TargetObservation(
            stamp=t.stamp_s,
            socket_base=t.target_base,
            tip_base=tip_base,
            plane_rms_m=t.plane_rms_m,
            entry_source=t.source,
            entry_check_m=t.consistency_error_m,
        )
        self.insertion.observe(obs, float(vel[1]))

        permitted = True
        if self.stage == 2:
            if self.insertion.stage == "preapproach_hold" and not self.s2_handoff_done:
                if self.s2_acquire_since is None:
                    self.s2_acquire_since = now_mono
                    self._publish_mode("near_lock")
                if now_mono - self.s2_acquire_since > 3.0:
                    raise ValueError("S2 could not establish near-field geometry")
                error = t.target_base - tip_base
                consistency_ok = t.consistency_error_m is None or t.consistency_error_m <= 0.0008
                source_ok = t.source in ("pair_checked", "external_pose", "direct_hole")
                if source_ok and 0.010 <= error[0] <= 0.020 and float(np.linalg.norm(error[1:])) <= 0.003 and consistency_ok:
                    self.insertion.cfg = replace(self.insertion.cfg, stop_at="pin_entry", pin_entry_depth_m=0.0015)
                    self.insertion.cfg.validate()
                    self.insertion.entry_frames = 0
                    self.insertion.entry_frame = None
                    self.insertion.depth_reached = False
                    self.insertion.depth_since = None
                    self.insertion.command[0, 3] = actual[0, 3]
                    self.insertion.velocity[0] = 0.0
                    self.insertion.transition("pbvs_approach", now_ros)
                    self.s2_entry_start = actual[:3, 3].copy()
                    self.s2_handoff_done = True
                else:
                    data = self.insertion.step(now_ros, dt, actual)
                    if data.get("command") is not None:
                        self.adapter.send_servop(data["command"])
                    data["stage"] = "s2_checking_slot_geometry"
                    return data
            if self.s2_handoff_done:
                if self.s2_entry_start is not None and actual[0, 3] - self.s2_entry_start[0] > 0.023:
                    raise ValueError("S2 axial travel exceeded")
                permitted = self.gate.permit(t.stamp_s, t.target_base, vel)
                gap = float(t.target_base[0] - tip_base[0])
                self.s2_waiting_line = self.insertion.stage == "pbvs_approach" and gap <= 0.0035 and not permitted

        data = self.insertion.step(now_ros, dt, actual, entry_permitted=permitted)
        if self.insertion.stage == "aborted":
            raise ValueError(self.insertion.reason)
        if self.stage == 2 and self.insertion.stage == "inserting" and self.gate.locked is None:
            self.gate.locked = t.target_base.copy()
            self.s2_waiting_line = False
        if data.get("command") is not None:
            self.adapter.send_servop(data["command"])
        if self.stage == 2 and self.s2_waiting_line:
            data["stage"] = "s2_waiting_for_stationary_socket"
        return data

    def _metrics(self, data: dict):
        self.status.state = str(data.get("stage", self.status.state))
        self.status.lateral_error_mm = 1000.0 * float(data.get("lateral_norm_m", float("nan")))
        self.status.gap_mm = 1000.0 * float(data.get("gap_m", float("nan")))

    def update(self):
        now = monotonic()
        dt = float(np.clip(now - self.last_tick, 0.005, 0.10))
        self.last_tick = now

        if self.stopping:
            since, ok, reason = self.stopping
            if self.adapter.stopped():
                self.finish(ok, reason + " / stopped")
            elif now - since > 1.5:
                self.fault = True
                self.finish(False, reason + " / stop unconfirmed; check robot")
            return

        if self.current_goal is None:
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
        if now - self.started > 90.0:
            return self.stop(False, "stage timeout")
        if now - self.heartbeat > 1.0:
            if not self.running and now - self.started < 1.0:
                return
            return self.stop(False, "task heartbeat lost")

        if self.preparing:
            if not self.running:
                self._publish_mode("coarse")
                self.history.reset()
                self.latest_target = None
                self.start_pose.reset(now, self.current_goal.request)
                self.running = True
            try:
                state = self.start_pose.tick(now, self._has_fresh_target(0.25))
                self.status.state = state
            finally:
                self.running = self.start_pose.moving
            if state == "start_ready":
                self.prepared = (self.session, self.stage, now)
                return self.finish(True, "start pose reached")
            self.running = True
            return

        if not self.running:
            if not self.simulation:
                self._start_live_insertion(now)
            elif self.model is None:
                self.model = SimulationModel()
                self.model.prepare(self.stage)
            else:
                self.model.advance(self.stage)
            self.running = True

        data = self.model.step() if self.simulation else self._step_live_insertion(now, dt)
        self._metrics(data)
        if not self.simulation:
            if self.stage == 2 and data["stage"] == "inserted_following" and data.get("geometric_depth_reached"):
                self.stop(True, "S2 shallow depth reached (geometry only); PE engaged, line must stay stopped")
            elif self.stage == 1 and data["stage"] == "preapproach_hold":
                self.stop(True, "S1 preapproach reached")
        elif self.model.ready:
            self.finish(True, data["stage"] + " / simulation only, physical success unverified")

    def tick(self):
        try:
            self.update()
        except Exception as exc:
            self.get_logger().error(str(exc))
            if self.current_goal is None:
                self.session = ""
                self.model = None
                self.status.active = False
                self.status.state = "FAILED"
                self.status.detail = str(exc)
            elif self.stopping:
                self.fault = True
                self.finish(False, "stop unconfirmed: " + str(exc))
            elif not self.simulation and not self.running:
                self.finish(False, str(exc))
            else:
                self.stop(False, str(exc))
        self.status.header.stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(self.status)
        if self.current_goal and not self.future.done():
            fb_cls = Move.Feedback if self.preparing else Stage.Feedback
            self.current_goal.publish_feedback(fb_cls(status=self.status))


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--simulation", action="store_true", help="Run simulation controller on /dpi/*")
    mode.add_argument("--mode", choices=["s1", "s2"], help="Run live hardware controller (s1 or s2) on /dpi/live/*")
    parser.add_argument("--handeye", type=Path, help="Path to accepted handeye_result.json (defaults to latest in ~/.ros/anyplug/calibration)")
    parser.add_argument("--tip-mm", nargs=3, type=float, help="Ground-pin TCP offset in flange frame (mm)")
    parser.add_argument("--tcp-profile", type=Path, help="Saved TCP profile JSON under ~/.ros/anyplug/tcp/")
    parser.add_argument("--target-topic", default="/anyplug/perception/socket_target")
    parser.add_argument("--mode-topic", default="/anyplug/perception/mode")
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
        supports_s2=(args.mode == "s2"),
        calibration=calibration,
        target_topic=args.target_topic,
        mode_topic=args.mode_topic,
    )
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not exiting:
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.adapter is not None and node.adapter.ever_commanded:
            node.adapter.stop()
            deadline = monotonic() + 1.5
            while node.adapter.stop_future and not node.adapter.stop_future.done() and monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
        node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
