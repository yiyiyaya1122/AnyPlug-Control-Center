"""Device configurations and subprocess lifecycle, independent of ROS and Qt."""
from dataclasses import dataclass
import json
import os
import re
from pathlib import Path
import signal
import subprocess
from tempfile import NamedTemporaryFile
from time import monotonic

from .registry import MODELS, SLOTS, command, identity, slot, validate
from .gnome_runner import GnomeTerminalProcess
from .tmux_runner import TmuxProcess


FEEDBACK_TIMEOUT = 2.5


@dataclass
class Runtime:
    state: str = "Stopped"
    detail: str = "Driver not running"
    process: subprocess.Popen | TmuxProcess | GnomeTerminalProcess | None = None
    active: dict | None = None
    started: float = 0.
    deadline: float = 0.
    signal_stage: int = 0
    last_frame: float | None = None
    log: Path | None = None
    ever_ready: bool = False
    next_action: str = ""
    next_profile: dict | None = None
    released_at: float | None = None


class Supervisor:
    def __init__(self, path, logs, launcher=command, clock=monotonic, process_runner=None):
        self.path, self.logs = Path(path), Path(logs)
        self.launcher, self.clock = launcher, clock
        self.process_runner = process_runner
        self.runtimes = {name: Runtime() for name in SLOTS}
        self.profiles = {}
        if self.path.is_file():
            config = json.loads(self.path.read_text(encoding="utf-8"))
            self.profiles = {role: validate(role, spec["model"], spec["configuration"])
                             for role, spec in config.items()}
        self.runtimes.update({role: Runtime() for role in self.profiles if role not in self.runtimes})
        self.logs.mkdir(parents=True, exist_ok=True, mode=0o700)

    def save(self, role, model, config):
        profile = validate(role, model, config)
        self.store({role: profile})
        return "Configuration saved. Restart applies pending changes." if self.runtimes[role].process else "Configuration saved"

    def store(self, profiles):
        updated = {**self.profiles, **profiles}
        self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        with NamedTemporaryFile(dir=self.path.parent, mode="w", encoding="utf-8", delete=False) as file:
            staging = Path(file.name)
            try:
                json.dump(updated, file, indent=2)
                file.write("\n")
                file.flush()
                os.fsync(file.fileno())
                os.replace(staging, self.path)
            finally:
                staging.unlink(missing_ok=True)
        self.profiles = updated
        self.runtimes.update({role: Runtime() for role in profiles if role not in self.runtimes})

    def replace(self, profiles):
        previous = self.profiles
        self.profiles = {}
        try:
            self.store(profiles)
        except Exception:
            self.profiles = previous
            raise
        for role in list(self.runtimes):
            if role not in SLOTS and role not in self.profiles and self.runtimes[role].process is None:
                del self.runtimes[role]

    def spawn(self, role, argv):
        filename = self.logs / f"{role}.log"
        if self.process_runner is not None:
            return self.process_runner(role, argv, filename), filename
        with filename.open("w", encoding="utf-8") as log:
            process = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        return process, filename

    def start(self, role, external, profile=None):
        state = self.runtimes[role]
        profile = profile or self.profiles.get(role)
        self.check_start(role, profile, external)
        try:
            process, filename = self.spawn(role, self.launcher(role, profile))
        except (OSError, LookupError) as error:
            state.state, state.detail = "Failed", str(error)
            raise ValueError(str(error)) from error
        state.state, state.detail = "Starting", "Driver process started; awaiting device feedback"
        state.process, state.active, state.log = process, profile, filename
        state.started, state.deadline, state.last_frame = self.clock(), self.clock() + 24., None
        state.ever_ready = False
        state.next_action, state.next_profile = "", None
        return "Driver launch requested"

    def autostart(self, external):
        results = []
        order = {"camera": 0, "tool": 1, "arm": 2}
        for role in sorted(self.profiles, key=lambda name: (order.get(slot(name)[0], 3), name)):
            state = self.runtimes[role]
            if state.process:
                results.append((role, True, "Managed driver already running"))
                continue
            if external.get(role):
                results.append((role, True, "External driver left in place"))
                continue
            try:
                self.start(role, False)
                results.append((role, True, "Driver launch requested"))
            except ValueError as error:
                results.append((role, False, str(error)))
        return results

    def check_start(self, role, profile, external, *, restarting=False):
        if not profile:
            raise ValueError("Save the device configuration before starting")
        state = self.runtimes[role]
        if (state.process or state.state == "Restarting") and not restarting:
            raise ValueError("This device already has a managed driver")
        if external and not restarting:
            raise ValueError("An external driver is publishing for this device")
        key = identity(profile)
        if any(other.process and other.active and identity(other.active) == key
               for name, other in self.runtimes.items() if name != role):
            raise ValueError("Another managed driver already owns this serial number or port")

    @staticmethod
    def send(state, event):
        try:
            os.killpg(state.process.pid, event)
        except ProcessLookupError:
            pass

    def stop(self, role, restart=False, allowed=True):
        state = self.runtimes[role]
        if state.process is None or state.state == "Stopping":
            raise ValueError("No manageable driver, or stop is already in progress")
        if not allowed:
            raise ValueError("Stop blocked: confirm task idle and fresh stationary device feedback")
        profile = self.profiles.get(role) if restart else None
        if restart:
            self.check_start(role, profile, False, restarting=True)
        state.next_action = "restart" if restart else "stopped"
        state.next_profile = profile
        self.request_stop(state, "Restart requested; waiting for old driver to exit" if restart else "Waiting for driver to exit")
        return state.detail

    def disconnected_arm(self, role, feedback):
        state = self.runtimes[role]
        return (slot(role)[0] == "arm" and state.state == "Fault" and state.process is not None
                and (feedback is None or self.clock() - feedback[0] >= FEEDBACK_TIMEOUT))

    def request_stop(self, state, detail):
        state.state, state.detail = "Stopping", detail
        state.deadline, state.signal_stage = self.clock() + 5., 0
        # Tmux panes restart after SIGINT/SIGQUIT, matching the old launcher.
        # A managed stop uses SIGTERM so the restart loop exits.
        self.send(state, signal.SIGTERM if isinstance(state.process, (TmuxProcess, GnomeTerminalProcess)) else signal.SIGINT)

    def monitor(self, role, external, feedback):
        state = self.runtimes[role]
        now = self.clock()
        if state.process is None:
            if state.state == "Restarting":
                if not external:
                    profile = state.next_profile
                    state.state = "Stopped"
                    try:
                        self.start(role, False, profile)
                    except ValueError as error:
                        state.state, state.detail = "Failed", f"Restart failed: {error}"
                elif now >= state.deadline:
                    state.state, state.detail = "Failed", "Restart blocked by a remaining publisher"
                return
            stale_graph = state.released_at is not None and now - state.released_at < 2.
            if external and not stale_graph:
                state.state, state.detail = "External", "Feedback topic has an externally launched driver"
            elif state.state == "External":
                state.state, state.detail = "Stopped", "External publisher disappeared"
            return
        exit_code = state.process.poll()
        if exit_code is not None:
            action, profile, was_stopping = state.next_action, state.next_profile, state.state == "Stopping"
            # Ensure no driver child remains in the supervised process group after launch exits.
            self.send(state, signal.SIGTERM)
            state.process, state.active, state.released_at = None, None, now
            if was_stopping and action == "restart":
                state.state, state.detail = "Restarting", "Waiting for old publisher to disappear"
                state.next_profile, state.deadline = profile, now + 5.
            elif was_stopping and action == "failed":
                state.state, state.detail = "Failed", self.failure_detail(
                    role, "Startup timed out waiting for valid device feedback")
            elif was_stopping:
                state.state, state.detail = "Stopped", "Driver exited"
            else:
                state.state = "Fault" if state.ever_ready else "Failed"
                notice = (f"Driver exited with code {exit_code}" if exit_code else
                          "Driver exited before valid feedback" if not state.ever_ready else "Driver exited")
                state.detail = self.failure_detail(role, notice)
            return
        if state.state == "Stopping":
            if now >= state.deadline:
                event = signal.SIGTERM if state.signal_stage == 0 else signal.SIGKILL
                self.send(state, event)
                state.signal_stage += 1
                state.deadline = now + 3.
            return
        if feedback and feedback[0] >= state.started:
            state.last_frame = feedback[0]
            if feedback[1] and now - feedback[0] < FEEDBACK_TIMEOUT:
                state.ever_ready, state.state, state.detail = True, "Ready", feedback[2]
                return
            if state.ever_ready:
                state.state, state.detail = "Fault", feedback[2] if not feedback[1] else "Device feedback expired"
                return
        if now >= state.deadline and not state.ever_ready:
            state.next_action = "failed"
            self.request_stop(state, "Startup timed out; cleaning up driver")
        elif state.ever_ready:
            state.state, state.detail = "Fault", "Device feedback expired"

    def failure_detail(self, role, fallback):
        log = self.log_tail(role)
        serial = re.findall(r"device with serial number ([A-Za-z0-9._-]+) is not found", log, re.I)
        if serial:
            return f"Camera serial {serial[-1]} not found; see Driver log"
        if re.search(r"permission denied", log, re.I):
            return "Permission denied opening driver or device; see Driver log"
        return f"{fallback}; see Driver log"

    def log_tail(self, role):
        path = self.runtimes[role].log or self.logs / f"{role}.log"
        if not path.is_file():
            return "No managed driver log"
        with path.open("rb") as file:
            file.seek(max(0, path.stat().st_size - 4000))
            return file.read(4000).decode(errors="replace").strip()

    def snapshot(self):
        return {
            "models": MODELS,
            "devices": [{
                "id": role, "kind": kind, "label": label, "saved": self.profiles.get(role),
                "active": item.active, "state": item.state, "detail": item.detail,
                "managed": item.process is not None,
                "age_ms": round(1000 * (self.clock() - item.last_frame)) if item.last_frame else None,
            } for role, item in self.runtimes.items() for kind, label in (slot(role),)],
        }
