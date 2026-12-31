# AUBO ARCS ROS2 driver

This package owns the AUBO controller connection. It publishes feedback and exposes command services and a motion Action. AnyPlug UI uses ROS2 clients. HTTP JSON-RPC is contained in the driver package.

## Build and launch

From the AnyPlug workspace, source the ROS environment and build the affected packages.

```bash
source help/session_env.sh
colcon build --base-paths src/anyplug_interfaces src/anyplug_drivers/arms/aubo src/anyplug_device_manager src/anyplug_ui --packages-select anyplug_interfaces aubo_driver anyplug_device_manager anyplug_ui
source install/local_setup.bash
ros2 launch aubo_driver aubo.launch.py address:=192.168.10.101 controls:=false
```

The parent vendor-driver directory has a `COLCON_IGNORE` file, so the build command explicitly selects this package path.

Use `controls:=true` to expose active commands. The Device Manager passes the session's `ANYPLUG_AUBO_MANUAL` flag into this launch argument. It starts the driver without issuing power, enable or motion commands. Existing `controls:=false` UI sessions remain telemetry-only. Do not start a second driver for the same controller.

## ROS2 endpoints

| Endpoint | Type | Purpose |
| --- | --- | --- |
| `/anyplug/aubo/joint_states` | `sensor_msgs/msg/JointState` | Joint radians and radians/s |
| `/anyplug/aubo/robot_state` | `anyplug_interfaces/msg/AuboState` | Typed controller identity, mode, safety, joint/TCP state and busy flag |
| `/anyplug/aubo/state` | `std_msgs/msg/String` | Compatibility JSON telemetry for the Device Manager |
| `/anyplug/aubo/power_on` | `anyplug_interfaces/srv/AuboCommand` | Power on, wait for Idle |
| `/anyplug/aubo/enable` | `anyplug_interfaces/srv/AuboCommand` | Release brakes, wait for Running |
| `/anyplug/aubo/disable` | `anyplug_interfaces/srv/AuboCommand` | Lock brakes and confirm Idle |
| `/anyplug/aubo/clear_alarm` | `anyplug_interfaces/srv/AuboCommand` | Recover protective/collision stop after resolving its cause |
| `/anyplug/aubo/start_drag` | `anyplug_interfaces/srv/AuboCommand` | Enter six-axis hand-guiding |
| `/anyplug/aubo/stop_drag` | `anyplug_interfaces/srv/AuboCommand` | Exit hand-guiding |
| `/anyplug/aubo/set_speed` | `anyplug_interfaces/srv/AuboSetSpeed` | Set global speed/acceleration fraction, 0.01–1.0 |
| `/anyplug/aubo/move` | `anyplug_interfaces/action/AuboMove` | MoveJ or MoveL, progress, completion and cancellation |
| `/anyplug/aubo/stop` | `std_srvs/srv/Trigger` | Stop the active driver-owned motion and confirm standstill |
| `/anyplug/aubo/force_hybrid` | `anyplug_interfaces/srv/AuboForceHybrid` | Multi-waypoint admittance force-hybrid motion with per-waypoint wrenches and 6-axis compliance |
| `/anyplug/aubo/zero_force_sensor` | `std_srvs/srv/Trigger` | Zero the TCP force sensor offset before force-control insertion |

Motion targets and reference joints use radians. TCP poses are Base XYZ in metres and RPY Euler angles in radians. Action speed is radians/s for MoveJ, metres/s for MoveL. The UI converts its degrees/s and mm/s at the ROS boundary. Each command includes the controller address, reference joints/TCP and `issued_at` from the ROS clock. Requests older than three seconds are rejected. Use the same clock source as the driver.

The driver serializes commands without a motion queue, checks the configured station identity, fresh pose, manual mode, safety state and active controller limits before dispatch. Current commissioning movement limits are preserved. The runtime program must be stopped before manual motion. Timeout or RPC errors are reported without retransmission. An accepted Action is not proof of dispatch or completion. Inspect the result's `success`, `dispatched` and `message` fields. Cancellation confirms standstill before returning a canceled result. Stop applies to driver-owned motion, while the pendant remains available for controller-wide operations.

Station identity is configured in `~/.config/anyplug-control/aubo-manual.json`, containing `ip`, `interface` and `mac`. It is read by the driver. UI code does not read ARP tables or open controller sockets.

The old `anyplug_device_manager.aubo_readonly` module and executable remain compatibility entry points and use this driver's telemetry implementation. The old UI `aubo_manual` module re-exports the request contract and the ROS client for existing imports.

The Robot card has separate Power on, Enable, Disable, Clear alarm, Start drag, Stop drag and Set global speed controls. Disable uses `lockRobotBrake` and confirms Idle. Clear alarm uses `setUnlockProtectiveStop` only for ProtectiveStop, including collision stop. It does not reset emergency stops or reboot the safety board. Hand-guiding uses `handguideMode` and `exitHandguideMode` for ARCS 0.32. Global speed uses `setSpeedFraction` and confirms `getSpeedFraction`. The percent editor is a draft until Apply, and the current applied value is shown from feedback. All these operations use the existing fresh-reference and single-writer checks.
