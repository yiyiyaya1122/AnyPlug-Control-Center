#!/usr/bin/env python3
"""Print one driver launch command per line: role, window title, shell command."""
import shlex
import sys

from anyplug_device_manager.machine_profile import load_machine_profile
from anyplug_device_manager.registry import command, slot

TITLES = {
    "arm": "arm",
    "tool": "tool",
    "camera": "camera",
}


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: machine_commands.py MACHINE_YAML")
    profiles, _, skipped = load_machine_profile(sys.argv[1])
    order = {"camera": 0, "tool": 1, "arm": 2}
    for role in sorted(profiles, key=lambda name: (order.get(slot(name)[0], 3), name)):
        kind = slot(role)[0]
        title = role if kind == "camera" else TITLES.get(kind, role)
        argv = " ".join(shlex.quote(part) for part in command(role, profiles[role]))
        print(f"{role}\t{title}\t{argv}")
    for name in skipped:
        print(f"# skipped disabled device: {name}", file=sys.stderr)


if __name__ == "__main__":
    main()
