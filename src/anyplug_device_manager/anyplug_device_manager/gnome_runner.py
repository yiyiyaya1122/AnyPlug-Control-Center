"""Run managed drivers in individual gnome-terminal windows (without tmux)."""
from dataclasses import dataclass
import os
from pathlib import Path
import selectors
import signal
import subprocess
import sys
from time import monotonic, sleep
import uuid


@dataclass
class GnomeTerminalProcess:
    pid: int
    exit_file: Path
    pid_file: Path
    returncode: int | None = None

    def _read_exit_code(self):
        if not self.exit_file.is_file():
            return None
        try:
            return int(self.exit_file.read_text(encoding="utf-8").strip())
        except (OSError, ValueError):
            return None

    def poll(self):
        if self.returncode is not None:
            return self.returncode
        code = self._read_exit_code()
        if code is not None:
            self.returncode = code
            return self.returncode
        try:
            os.kill(self.pid, 0)
        except ProcessLookupError:
            code = self._read_exit_code()
            self.returncode = code if code is not None else -signal.SIGHUP
        except PermissionError:
            pass
        return self.returncode


class GnomeTerminalRunner:
    def __init__(self, run_dir, environment_script=None, workspace=None):
        self.run_dir = Path(run_dir)
        self.session_env_file = self.run_dir / "env.sh"
        self.pid_dir = self.run_dir / "pids"
        self.status_dir = self.run_dir / "status"
        self.environment_script = environment_script or ""
        self.workspace = workspace or ""
        self.pid_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.status_dir.mkdir(parents=True, exist_ok=True, mode=0o700)

    def __call__(self, role, argv, logfile):
        run_id = uuid.uuid4().hex[:8]
        ready_file = self.status_dir / f"{role}.{run_id}.pid"
        exit_file = self.status_dir / f"{role}.{run_id}.exit"
        pid_file = self.pid_dir / f"{role}.pid"

        wrapper = (
            'source "$1" || exit 1; shift; '
            'if [[ -n "$1" ]]; then source "$1" || exit 1; fi; shift; '
            'exec "$@"'
        )
        cmd = [
            "gnome-terminal",
            "--window",
            f"--title=AnyPlug: {role}",
        ]
        if self.workspace:
            cmd.append(f"--working-directory={self.workspace}")
        cmd.extend([
            "--",
            "bash",
            "-c",
            wrapper,
            "anyplug",
            str(self.session_env_file),
            str(self.environment_script),
            sys.executable,
            str(Path(__file__).resolve()),
            role,
            str(logfile),
            str(ready_file),
            str(pid_file),
            str(exit_file),
            *argv,
        ])
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        if result.returncode:
            raise OSError(result.stderr.strip() or f"gnome-terminal failed for {role}")

        deadline = monotonic() + 5.0
        pid = 0
        while monotonic() < deadline:
            if ready_file.is_file():
                text = ready_file.read_text(encoding="utf-8").strip()
                if text.isdigit():
                    pid = int(text)
                    break
            sleep(0.05)
        if pid <= 0:
            raise OSError(f"gnome-terminal did not report a process for {role}")
        return GnomeTerminalProcess(pid=pid, exit_file=exit_file, pid_file=pid_file)


MAX_RESTARTS = 300
RESTART_DELAY = 1.0


def _write_text_atomic(path, text):
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_name(f".{target.name}.{os.getpid()}.tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, target)


def run_driver(role, logfile, ready_file, pid_file, exit_file, argv):
    pid_text = f"{os.getpid()}\n"
    _write_text_atomic(pid_file, pid_text)
    _write_text_atomic(ready_file, pid_text)

    restart_loop = os.environ.get("ANYPLUG_RESTART_LOOP", "false").lower() == "true"
    max_attempts = MAX_RESTARTS if restart_loop else 1
    stop_requested = False
    active_child = None

    def request_stop(*_):
        nonlocal stop_requested
        stop_requested = True
        if active_child is not None and active_child.poll() is None:
            try:
                active_child.send_signal(signal.SIGINT)
            except OSError:
                pass

    def handle_int(*_):
        if not restart_loop and active_child is not None and active_child.poll() is None:
            try:
                active_child.send_signal(signal.SIGINT)
            except OSError:
                pass

    signal.signal(signal.SIGINT, handle_int)
    signal.signal(signal.SIGQUIT, handle_int)
    signal.signal(signal.SIGTERM, request_stop)

    sys.stdout.write(f"\033]0;AnyPlug: {role}\007")
    sys.stdout.flush()

    def write(log, message):
        data = message.encode()
        log.write(data)
        sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()

    def relay(process, log):
        with process.stdout, selectors.DefaultSelector() as selector:
            selector.register(process.stdout, selectors.EVENT_READ)
            while True:
                if selector.select(timeout=0.25):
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

    result = 1
    with open(logfile, "wb", buffering=0) as log:
        for attempt in range(1, max_attempts + 1):
            if restart_loop:
                write(log, f"=== Start [{role}] (attempt {attempt}/{max_attempts}) ===\n")
            else:
                write(log, f"=== AnyPlug [{role}] ===\n+ {' '.join(argv)}\n")
            try:
                active_child = subprocess.Popen(
                    argv,
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                )
            except OSError as error:
                write(log, f"Could not start driver: {error}\n")
                result = 127
            else:
                result = relay(active_child, log)
            active_child = None
            if stop_requested:
                _write_text_atomic(exit_file, f"{result}\n")
                return result
            write(log, f"Process exited with code {result}\n")
            if attempt < max_attempts:
                write(log, f"Restarting in {RESTART_DELAY:.0f} s...\n")
                deadline = monotonic() + RESTART_DELAY
                while monotonic() < deadline:
                    if stop_requested:
                        _write_text_atomic(exit_file, f"{result}\n")
                        return result
                    sleep(min(0.1, deadline - monotonic()))

    _write_text_atomic(exit_file, f"{result}\n")
    if stop_requested:
        return result

    sys.stdout.write(
        f"\n[{role}] Process exited with code {result}.\n"
        "Window kept open for logs. Close window or press Ctrl+D to exit.\n"
    )
    sys.stdout.flush()
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    signal.signal(signal.SIGQUIT, signal.SIG_DFL)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    os.execvp("bash", ["bash", "-i"])


if __name__ == "__main__":
    sys.exit(run_driver(sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5], sys.argv[6:]))
