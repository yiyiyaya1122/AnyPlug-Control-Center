"""Live DPI primitives. The tree selects operations, the controller guards motion."""
from dataclasses import replace
from math import isfinite
from time import monotonic

import numpy as np

from .control_laws import GroundPinInsertion, InsertionConfig, TargetObservation
from .dobot_adapter import parse_move_request
from .ibvs_controller import IbvsConfig, IbvsController


# Per-operation envelopes. Unexpected parameters must remain zero.
LIMITS = {
    "StartDpiSession": {},
    "WaitSocketVisible": {"duration_s": (0.25, 30)},
    "DynamicFollow": {"duration_s": (0.25, 20), "speed_mm_s": (1, 60)},
    "PBVSApproach": {"gap_mm": (12, 18), "speed_mm_s": (1, 20)},
    "AcquireNearLock": {},
    "FineAlignment": {"gap_mm": (3, 13.0), "speed_mm_s": (1, 20), "tolerance_mm": (0.1, 0.6)},
    "WaitSocketStationary": {},
    "ShallowInsertion": {"depth_mm": (0.5, 1.5), "speed_mm_s": (0.25, 6)},
    "FullInsertion": {"depth_mm": (2.0, 30.0), "speed_mm_s": (0.5, 10.0), "duration_s": (0.2, 5.0)},
    "EndDpiSession": {},
}
FIELDS = {field for limits in LIMITS.values() for field in limits}


def valid_parameters(req):
    if req.operation == "DynamicFollow":
        if req.y_reference not in ("flange", "tip", "initial") or not abs(req.y_offset_mm) <= 120:
            return False
        if req.y_reference == "initial" and req.y_offset_mm != 0:
            return False
    elif req.y_reference or req.y_offset_mm:
        return False
    limits = LIMITS.get(req.operation)
    if limits is None:
        return False
    for field in FIELDS:
        value = getattr(req, field)
        low, high = limits.get(field, (0, 0))
        if not isfinite(value) or not low <= value <= high:
            return False
    return True


class LiveSession:
    """One live owner across action goals, with bounded handoff and explicit stop."""

    def accepts_live(self, req, prepare):
        max_stage = getattr(self, "max_stage", 2 if self.supports_s2 else 1)
        if req.stage not in tuple(range(1, max_stage + 1)):
            return False
        if not prepare and not valid_parameters(req):
            return False
        if not self.session:
            return not prepare and req.operation == "StartDpiSession"
        if (req.session_id != self.session or req.stage != self.stage
                or monotonic() > self.handoff_until or monotonic() - self.heartbeat > 1.0):
            return False
        if prepare:
            try:
                parse_move_request(req)
            except (TypeError, ValueError):
                return False
            return self.completed == "StartDpiSession"
        # Interlocks use completed operations, never an XML-supplied success flag.
        if req.operation == "WaitSocketVisible":
            return self.completed in ("MoveL", "MoveJ")
        previous = {
            "DynamicFollow": "WaitSocketVisible",
            "PBVSApproach": "DynamicFollow",
            "EndDpiSession": ("PBVSApproach" if req.stage == 1 else
                              "ShallowInsertion" if req.stage == 2 else "FullInsertion"),
        }
        if req.stage >= 2:
            previous.update(AcquireNearLock="PBVSApproach", FineAlignment="AcquireNearLock",
                            WaitSocketStationary="FineAlignment", ShallowInsertion="WaitSocketStationary")
        if req.stage == 3:
            previous.update(FullInsertion="ShallowInsertion")
        return previous.get(req.operation) == self.completed

    def begin_step(self, req):
        op = self.operation
        c = self.insertion
        if op == "StartDpiSession":
            self.latest_target = None
            self.ibvs = None
            self.ibvs_offset_yz = np.zeros(2, dtype=float)
            if hasattr(self, "plane_fallback"):
                self.plane_fallback.reset()
            self.history.reset()
            self.gate.reset()
            self.s2_entry_start = None
        elif op == "WaitSocketVisible":
            self.vision.frames.clear()
            self.vision.last_error = None
            self.observation_after = self.adapter.now_s()
            self.latest_target = None
            if hasattr(self, "plane_fallback"):
                self.plane_fallback.reset()
            self.history.reset()
            self._publish_mode("coarse")
        elif op in ("MoveL", "MoveJ"):
            self.start_pose.reset(monotonic(), req)
        elif op == "DynamicFollow":
            actual, mode = self.adapter.latest_arm()
            if mode != 5 or not self.start_pose.reached(actual):
                raise ValueError("Arm left start position")
            problem = self.target_problem()
            if problem:
                raise ValueError(problem)
            cfg = InsertionConfig(stop_at="follow", follow_seconds=req.duration_s,
                                  max_xy_speed_m_s=req.speed_mm_s / 1000)
            self.insertion = GroundPinInsertion(cfg, actual, self.calibration.tip_in_tool_m,
                                                y_reference=req.y_reference, y_offset_mm=req.y_offset_mm)
        elif op == "PBVSApproach":
            c.cfg = replace(c.cfg, stop_at="preapproach", hold_gap_m=req.gap_mm / 1000,
                            approach_speed_m_s=req.speed_mm_s / 1000)
            # Hold the selected Y reference until the tree explicitly starts PBVS.
            actual, _ = self.adapter.latest_arm()
            c.follower.y_offset_m = -float((actual[:3, :3] @ c.tip_in_tool_m)[1])
            c.transition("coarse_approach", self.adapter.now_s())
        elif op == "AcquireNearLock":
            self.near_after = self.adapter.now_s()
            self._publish_mode("near_lock")
        elif op == "FineAlignment":
            actual, _ = self.adapter.latest_arm()
            self.ibvs = None
            self.ibvs_offset_yz = np.zeros(2, dtype=float)
            c.cfg = replace(c.cfg, stop_at="pin_entry", entry_gap_m=req.gap_mm / 1000,
                            approach_speed_m_s=req.speed_mm_s / 1000,
                            fine_tolerance_m=req.tolerance_mm / 1000)
            c.cfg.validate()
            c.command[0, 3] = actual[0, 3]
            c.velocity[0] = 0.
            self.s2_entry_start = actual[:3, 3].copy()
            c.transition("pbvs_approach", self.adapter.now_s())
        elif op == "WaitSocketStationary":
            self.gate.reset()
        elif op == "ShallowInsertion":
            c.cfg = replace(c.cfg, pin_entry_depth_m=req.depth_mm / 1000,
                            insertion_speed_m_s=req.speed_mm_s / 1000)
            c.cfg.validate()
        elif op == "FullInsertion":
            c.cfg = replace(c.cfg, stop_at="insert", insertion_depth_m=req.depth_mm / 1000,
                            insertion_speed_m_s=req.speed_mm_s / 1000,
                            insertion_hold_s=req.duration_s)
            c.cfg.validate()
            c.depth_since = None
            c.depth_reached = False
            c.transition("inserting", self.adapter.now_s())

    def live_tick(self, now, dt):
        op = self.operation
        if not self.running:
            self.begin_step(self.current_goal.request)
            self.running = True
        if op == "StartDpiSession":
            _, mode = self.adapter.latest_arm()
            if mode != 5 or self.adapter.conflicting:
                raise ValueError("Arm must be enabled and idle")
            if not all(client.service_is_ready() for client in (
                    self.adapter.stop_client, self.adapter.servop_client)):
                raise ValueError("ServoP and Stop services required")
            return self.finish(True, "robot ready")
        if op in ("MoveL", "MoveJ"):
            self.status.state = self.start_pose.tick(now)
            if self.status.state == "start_ready":
                self.finish(True, "start pose reached")
            return
        if op == "WaitSocketVisible":
            actual, mode = self.adapter.latest_arm()
            if mode != 5 or self.adapter.conflicting or not self.start_pose.reached(actual):
                raise ValueError("Arm left start position")
            if self._has_fresh_target() and self.latest_target.stamp_s > self.observation_after:
                return self.finish(True, "socket observed at start position")
            self.status.state = "waiting_for_fresh_socket"
            if now - self.started > self.current_goal.request.duration_s:
                raise ValueError("No fresh observation at start: " + self.target_problem())
            return
        if op == "EndDpiSession":
            detail = ("S1 preapproach reached" if self.stage == 1 else
                      "S2 shallow depth reached (geometry only); keep line stopped" if self.stage == 2 else
                      "S3 full insertion depth reached (geometry only); keep line stopped")
            return self.stop(True, detail)

        self.servo_tick(now, dt, op)

    def servo_tick(self, now, dt, op):
        # During a short handoff keep only the current hold. No new phase or
        # entry permission until the next action has been accepted.
        actual, mode = self.adapter.latest_arm()
        if self.adapter.conflicting or mode not in (5, 7):
            raise ValueError("Arm unavailable or conflicting task active")
        c = self.insertion
        if getattr(self.adapter, "frame_source", "") == "wrong_frame":
            raise ValueError("User/Tool frame changed")
        stamp = self.adapter.now_s()
        if op == "FineAlignment" and self.ibvs is not None:
            ibvs_data = self.ibvs.step(stamp, dt, actual, self.latest_ibvs)
            self.status.state = ibvs_data["stage"]
            self.status.lateral_error_mm = float(ibvs_data["error_mm_est"])
            self.vision.last_lateral = self.status.lateral_error_mm
            self.adapter.send_servop(ibvs_data["command"])
            if ibvs_data["aligned"]:
                self.ibvs_offset_yz = ibvs_data["offset_yz_m"].copy()
                c.command = ibvs_data["command"].copy()
                self.ibvs = None
                self.finish(True, f"FineAlignment IBVS complete (err={ibvs_data['error_px_norm']:.2f} px)")
            return
        tip = (actual @ np.r_[self.calibration.tip_in_tool_m, 1.0])[:3]
        inserting_op = op in ("ShallowInsertion", "FullInsertion")
        max_age = c.cfg.max_prediction_s if inserting_op else c.cfg.max_observation_age_s
        problem = self.target_problem(max_age)
        occluded_insert = ((inserting_op or (op == "handoff" and c.stage == "inserted_following"))
                           and self.gate.locked is not None and bool(problem))
        if occluded_insert:
            # Pin tip occludes the socket during final 6 mm -> -1.5 mm entry on a verified stationary socket.
            c.observe(TargetObservation(stamp=stamp, socket_base=self.gate.locked.copy(), tip_base=tip,
                                        plane_rms_m=0.0, entry_source="pair", entry_check_m=0.0), 0.0)
            stationary = True
        else:
            if problem:
                raise ValueError(problem)
            t = self.latest_target
            vel = self._velocity_base()
            if not np.isfinite(vel).all():
                raise ValueError("Invalid target velocity")
            target_adj = t.target_base.copy()
            if op in ("WaitSocketStationary", "ShallowInsertion", "FullInsertion"):
                target_adj[1:3] += self.ibvs_offset_yz
            c.observe(TargetObservation(stamp=t.stamp_s, socket_base=target_adj, tip_base=tip,
                                        plane_rms_m=t.plane_rms_m, entry_source=t.source,
                                        entry_check_m=t.consistency_error_m), float(vel[1]))
            stationary = op in ("WaitSocketStationary", "ShallowInsertion", "FullInsertion") and self.gate.permit(
                t.stamp_s, target_adj, vel)
            if (
                op in ("ShallowInsertion", "FullInsertion")
                and not stationary
                and self.gate.locked is not None
                and len(self.gate.samples) < self.gate.min_samples
                and abs(float(vel[1])) <= self.gate.max_speed_m_s
                and float(np.linalg.norm(target_adj[1:] - self.gate.locked[1:])) <= 0.002
            ):
                stationary = True
        if op == "handoff" and c.stage not in ("following_hold", "preapproach_hold", "pbvs_approach", "inserted_following"):
            raise ValueError("Invalid handoff state")
        if c.stage == "idle":
            c.start(stamp, actual)
        max_axial = 0.055 if self.stage == 3 else 0.023
        if self.s2_entry_start is not None and actual[0, 3] - self.s2_entry_start[0] > max_axial:
            raise ValueError(f"S{self.stage} axial travel exceeded")
        # Fine alignment can never initiate contact, even if the socket is stationary.
        entry_ok = (inserting_op or (op == "handoff" and c.stage == "inserted_following")) and stationary
        data = c.step(stamp, dt, actual, entry_permitted=entry_ok)
        if c.stage == "aborted":
            raise ValueError(c.reason)
        if c.stage == "inserting" and self.gate.locked is None:
            self.gate.locked = target_adj.copy()
        self._metrics(data)
        done = False
        if op == "DynamicFollow":
            done = c.stage == "following_hold"
        elif op == "PBVSApproach":
            done = c.stage == "preapproach_hold"
        elif op == "AcquireNearLock":
            self.status.state = "s2_checking_slot_geometry"
            if now - self.started > 3.:
                raise ValueError("S2 could not establish near-field geometry")
            error = t.target_base - tip
            done = (t.stamp_s > self.near_after and t.source in ("pair_checked", "external_pose", "direct_hole", "rgb_plane_fallback")
                    and .010 <= error[0] <= .020 and np.linalg.norm(error[1:]) <= .003
                    and (t.consistency_error_m is None or t.consistency_error_m <= .0008))
        elif op == "FineAlignment":
            if data.get("entry_ready", False):
                if getattr(self, "ibvs_topic", ""):
                    self._publish_mode("ibvs")
                    self.ibvs = IbvsController(IbvsConfig(), actual, self._ibvs_flange_camera(), stamp)
                    self.status.state = "ibvs_fine_align"
                    done = False
                else:
                    done = True
        elif op == "WaitSocketStationary":
            self.status.state = "s2_waiting_for_stationary_socket"
            done = stationary and data.get("entry_ready", False)
            if done and self.gate.locked is None and self.latest_target is not None:
                locked = self.latest_target.target_base.copy()
                locked[1:3] += self.ibvs_offset_yz
                self.gate.locked = locked
        elif op in ("ShallowInsertion", "FullInsertion"):
            done = c.stage == "inserted_following" and data.get("geometric_depth_reached")
        if data.get("command") is not None:
            self.adapter.send_servop(data["command"])
        if done:
            self.finish(True, op + " complete")
