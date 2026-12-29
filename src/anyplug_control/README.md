# anyplug_control

Unified motion control, hand-eye/TCP calibration store, and decoupled DPI controller living inside `AnyPlug-Control-Center`.

- **Single source of truth for calibration & TCP**: loads accepted `handeye_result.json` from `~/.ros/anyplug/calibration/` and resolves/saves TCP offsets (`tcp_to_flange_mount`, `~/.ros/anyplug/tcp/*.json`, or `--tip-mm`), plus includes a flange pivot TCP solver.
- **Pluggable perception**: subscribes to `anyplug_interfaces/msg/SocketTargetObservation` on `/anyplug/perception/socket_target` (accepts either **camera optical frame** poses resolved via exposure-time flange interpolation + hand-eye, or **base frame** poses directly from any external vision interface) and publishes `/anyplug/perception/mode` (`idle` / `coarse` / `near_lock`).
- **Hardware control ownership**: serves `/dpi/live/start_move` (`DpiStartMove`), `/dpi/live/execute_step` (`ExecuteDpiStep`), `/dpi/live/status` (`DpiStatus`), and `/dpi/live/heartbeat`, or `--simulation` on `/dpi/*`.

## Managed live controller

Run `./help/start.sh auto_start:=false` from the workspace. With tasks and controls enabled, the launcher reads a companion profile next to the resolved machine YAML. For `anyplug.machine.yaml`, create `anyplug.machine.dpi.yaml` with the station's accepted calibration and measured flange-to-pin offset. Example:

```yaml
mode: s1
handeye: ~/.ros/anyplug/calibration/<run>/handeye_result.json
tip_mm: [-0.61, -16.34, 150.53]
```

Omit the profile to skip DPI by default. Override with `dpi:=s1`, `dpi:=s2` (includes S1), or `dpi:=off`. The launcher checks for existing local live controller processes across domains. Do not start a second controller manually. Start perception separately. The controller waits for task goals and does not automatically restart after a fault. Inspect `./help/start.sh status` and the `dpi_live` pane. End the task and confirm the arm is stationary before `./help/start.sh stop`.

## Standalone controller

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

## Live observation diagnostics

Tasks → Execution and /dpi/live/status (detail) show the step, observation age, valid/received unique exposure timestamps during the last 300 ms of receipt time, Base Y velocity, estimator sample count and span, last computed axial tip gap and lateral error, and the most recent rejected observation with its age. The estimator uses exposure time and may retain older samples during a dropout. The last gap is a historical measurement, not an extrapolation. The controller logs step changes, one sample per second during motion, and the snapshot on error.

NO_OBSERVATION means no valid pose was acquired. INVALID_TIMESTAMP indicates an invalid or future timestamp. OBSERVATION_TIMEOUT indicates a stale pose (250 ms at acquisition, 400 ms in servo tracking). VELOCITY_UNAVAILABLE indicates a fresh pose with insufficient regression history and no supplied velocity. Zero velocity is valid. These diagnostics do not relax motion interlocks.
