"""Run managed drivers in individual windows of the workcell tmux session."""
from dataclasses import dataclass
import os
from pathlib import Path
import selectors
import signal
import subprocess
import sys
from time import monotonic, sleep


@dataclass
class TmuxProcess:
    runner: "TmuxRunner"
    pane: str
    pid: int
    returncode: int | None = None

    def poll(self):
        if self.returncode is None:
            status = self.runner.panes().get(self.pane)
            if status is None or status[0] != self.pid:
                self.returncode = -signal.SIGHUP
            elif status[1]:
                self.returncode = status[2]
        return self.returncode


class TmuxRunner:
    def __init__(self, session, environment_script=None):
        self.session = f"={session}"
        self.environment_script = environment_script
        self.windows = {}
        self._panes = {}
        self._checked_at = float("-inf")
        self.tmux("has-session", "-t", self.session)

    @staticmethod
    def tmux(*args, check=True):
        try:
            result = subprocess.run(("tmux", *args), capture_output=True, text=True, timeout=3)
        except subprocess.TimeoutExpired as error:
            raise OSError(f"tmux {args[0]} timed out") from error
        if check and result.returncode:
            raise OSError(result.stderr.strip() or f"tmux {args[0]} failed")
        return result

    def panes(self):
        now = monotonic()
        if now - self._checked_at >= .15:
            try:
                result = self.tmux("list-panes", "-s", "-t", self.session, "-F",
                                   "#{pane_id} #{pane_pid} #{pane_dead} #{pane_dead_status}", check=False)
            except OSError:
                # A temporary tmux failure cannot establish that the driver exited.
                self._checked_at = monotonic()
                return self._panes
            self._panes = {}
            for line in result.stdout.splitlines():
                pane, pid, dead, *exit_status = line.split()
                code = int(exit_status[0]) if exit_status else -signal.SIGHUP
                self._panes[pane] = (int(pid), dead == "1", code)
            self._checked_at = now
        return self._panes

    def find_role_pane(self, role):
        live = dead = None
        result = self.tmux("list-panes", "-s", "-t", self.session, "-F",
                           "#{window_name} #{pane_id} #{pane_dead} #{pane_pid}", check=False)
        for line in result.stdout.splitlines():
            name, pane, is_dead, pid = line.split()
            if name != role:
                continue
            if is_dead != "1":
                return pane, False, int(pid)
            dead = pane
        return dead, True, 0

    def __call__(self, role, argv, logfile):
        pane = self.windows.get(role)
        created = False
        if pane not in self.panes():
            pane, dead, pid = self.find_role_pane(role)
            if pane and not dead:
                self.windows[role] = pane
                return TmuxProcess(self, pane, pid)
            if not pane:
                pane = self.tmux("new-window", "-d", "-P", "-F", "#{pane_id}", "-t", f"{self.session}:",
                                 "-n", role, "sleep", "infinity").stdout.strip()
                created = True
        elif not self.panes()[pane][1]:
            raise OSError(f"Driver window for {role} is still running")

        worker = (sys.executable, str(Path(__file__).resolve()), str(logfile), *argv)
        if self.environment_script:
            worker = ("bash", "-c", 'source "$1" || exit; shift; exec "$@"', "anyplug",
                      self.environment_script, *worker)
        try:
            if created:
                self.tmux("set-option", "-w", "-t", pane, "remain-on-exit", "on")
            respawn_args = ("-k",) if created else ()
            self.tmux("respawn-pane", *respawn_args, "-t", pane, *worker)
        except OSError:
            if created:
                self.tmux("kill-pane", "-t", pane, check=False)
            raise
        self._checked_at = float("-inf")
        self.windows[role] = pane
        pid = self.panes().get(pane, (0,))[0]
        if pid <= 0:
            raise OSError(f"tmux did not report a process for {role}")
        return TmuxProcess(self, pane, pid)


MAX_RESTARTS = 300
RESTART_DELAY = 1.


def driver_environment(argv):
    if tuple(argv[:4]) != ("ros2", "launch", "realsense2_camera", "rs_launch.py"):
        return None
    if os.getenv("FASTRTPS_DEFAULT_PROFILES_FILE") or os.getenv("FASTDDS_DEFAULT_PROFILES_FILE"):
        return None
    # A 640x480 RGB8 frame exceeds the Fast DDS 2.6 default 512 KiB segment.
    profile = Path(__file__).with_name("realsense_fastdds.xml")
    return {**os.environ, "FASTRTPS_DEFAULT_PROFILES_FILE": str(profile)}


def run_driver(logfile, argv):
    # The pane leads a process group. Let the driver receive Ctrl+C / Ctrl+\
    # directly. Those signals restart the driver, matching the old AnyPlug tmux
    # launcher. SIGTERM ends the loop so a managed stop can close the pane.
    stop_requested = False

    def request_stop(*_):
        nonlocal stop_requested
        stop_requested = True

    def keep_running(*_):
        pass

    signal.signal(signal.SIGINT, keep_running)
    signal.signal(signal.SIGQUIT, keep_running)
    signal.signal(signal.SIGTERM, request_stop)

    def write(log, message):
        data = message.encode()
        log.write(data)
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()

    def relay(process, log):
        with process.stdout, selectors.DefaultSelector() as selector:
            selector.register(process.stdout, selectors.EVENT_READ)
            while True:
                if selector.select(timeout=.25):
                    block = os.read(process.stdout.fileno(), 65536)
                    if not block:
                        break
                    log.write(block)
                    sys.stdout.buffer.write(block)
                    sys.stdout.buffer.flush()
                elif process.poll() is not None:
                    break
        result = process.wait()
        return result if result >= 0 else 128 - result

    with open(logfile, "wb", buffering=0) as log:
        result = 1
        for attempt in range(1, MAX_RESTARTS + 1):
            write(log, f"=== Start (attempt {attempt}/{MAX_RESTARTS}) ===\n")
            try:
                process = subprocess.Popen(argv, env=driver_environment(argv), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                           stderr=subprocess.STDOUT)
            except OSError as error:
                write(log, f"Could not start driver: {error}\n")
                result = 127
            else:
                result = relay(process, log)
            if stop_requested:
                return result
            write(log, f"Process exited with code {result}\n")
            if attempt < MAX_RESTARTS:
                write(log, f"Restarting in {RESTART_DELAY:.0f} s...\n")
                deadline = monotonic() + RESTART_DELAY
                while monotonic() < deadline:
                    if stop_requested:
                        return result
                    sleep(min(.1, deadline - monotonic()))
        write(log, f"Reached max restarts ({MAX_RESTARTS}); leaving the window open.\n")
        return result


if __name__ == "__main__":
    sys.exit(run_driver(sys.argv[1], sys.argv[2:]))
