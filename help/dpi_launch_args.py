"""Resolve a machine-specific DPI profile before creating any tmux panes."""
import sys
from pathlib import Path

import yaml


def resolve(machine, mode):
    profile = machine.with_suffix(".dpi.yaml")
    if mode == "off" or (mode == "auto" and not profile.exists()):
        return []
    cfg = yaml.safe_load(profile.read_text())
    if mode == "auto":
        mode = cfg["mode"]
    if mode == "off":
        return []
    if mode not in ("s1", "s2", "s3"):
        raise ValueError("Expected s1, s2 or 'off' in DPI profile")
    if not yaml.safe_load(machine.read_text()).get("dobot"):
        raise ValueError("Live DPI requires a Dobot machine profile")
    from anyplug_control.calibration_store import resolve_station_calibration
    from anyplug_interfaces.action import DpiStartMove  # Require matching live interfaces.

    handeye = (profile.parent / Path(cfg["handeye"]).expanduser()).resolve(strict=True)
    if "\n" in str(handeye):
        raise ValueError("Invalid handeye path")
    tip = [float(v) for v in cfg["tip_mm"]]
    resolve_station_calibration(handeye, tip)
    args = ["--mode", mode, "--handeye", str(handeye), "--tip-mm", *map(str, tip)]
    obs_topic = cfg.get("observation_topic")
    if obs_topic:
        args.extend(["--observation-topic", str(obs_topic)])
        obs_point = cfg.get("observation_point")
        if obs_point:
            args.extend(["--observation-point", str(obs_point)])
    return args


if __name__ == "__main__":
    try:
        for arg in resolve(Path(sys.argv[1]), sys.argv[2]):
            print(arg)
    except (OSError, ImportError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        sys.exit(f"DPI configuration error: {exc}. Check the machine .dpi.yaml file or use dpi:=off.")
