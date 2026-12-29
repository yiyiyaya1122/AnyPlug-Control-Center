# anyplug_control

Unified motion control, hand-eye/TCP calibration store, and decoupled DPI controller living inside `AnyPlug-Control-Center`.

- **Single source of truth for calibration & TCP**: loads accepted `handeye_result.json` from `~/.ros/anyplug/calibration/` and resolves/saves TCP offsets (`tcp_to_flange_mount`, `~/.ros/anyplug/tcp/*.json`, or `--tip-mm`), plus includes a flange pivot TCP solver.
- **Pluggable perception**: subscribes to `anyplug_interfaces/msg/SocketTargetObservation` on `/anyplug/perception/socket_target` (accepts either **camera optical frame** poses resolved via exposure-time flange interpolation + hand-eye, or **base frame** poses directly from any external vision interface) and publishes `/anyplug/perception/mode` (`idle` / `coarse` / `near_lock`).
- **Hardware control ownership**: serves `/dpi/live/move_l` (`DpiMoveL`), `/dpi/live/execute_stage` (`ExecuteDpiStage`), `/dpi/live/status` (`DpiStatus`), and `/dpi/live/heartbeat`, or `--simulation` on `/dpi/*`.

## Quick Start

```bash
source /opt/ros/humble/setup.bash
source ~/projects/AnyPlug-Control-Center/install/local_setup.bash
export ROS_DOMAIN_ID=0

# Live S1 + S2 controller (consumes /anyplug/perception/socket_target)
ros2 run anyplug_control dpi_control_node --mode s2   --handeye "$HOME/.ros/anyplug/calibration/<run>/handeye_result.json"   --tip-mm -0.61 -16.34 150.53
```

## Standalone task simulation

With this workspace sourced, launch one Task Server with the built-in controller.

```bash
ros2 launch anyplug_tasks task_server.launch.py dpi_sim:=true
```

This starts the local `anyplug_control/dpi_control_node --simulation` on `/dpi/*`. It needs no external perception or simulation repository. The default `dpi_sim:=false` starts only the Task Server. Live tasks require a separate live controller and a compatible observation publisher. Avoid launching a second server for the same action names.
