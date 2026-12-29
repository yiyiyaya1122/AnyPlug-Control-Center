#!/usr/bin/env bash
set -e

usage() {
    cat <<'EOF'
Usage: ./help/start.sh [start|status|stop|attach|ui-only] [arguments...]

  start    Start the Device Manager, Control Center, task server and enabled hardware in one
           detached tmux session, then return (default). Ctrl-C or Ctrl-\ in a tmux
           window restarts that program. Kill the window to close it.
  status   Show the tmux windows and their process status.
  stop     Request a managed shutdown, then close the session.
  attach   Attach to the session. Ctrl-b d detaches without stopping it.
  ui-only  Reopen a closed Control Center in the running session.

Examples:
  ./help/start.sh
  ./help/start.sh auto_start:=false
  ./help/start.sh tasks:=false
  ./help/start.sh auto_start:=false dpi:=s1
  ./help/start.sh dpi:=s2
  ./help/start.sh dpi:=off

  dpi:=auto (default) reads <machine stem>.dpi.yaml beside the machine YAML.
  Live DPI requires tasks and controls. The dpi_live pane never auto-restarts.
  Perception is launched separately. Starting DPI does not submit a task.
  ./help/start.sh machine_yaml:=$HOME/.ros/plugconfig/anyplug.machine.yaml

Environment:
  ANYPLUG_ROS_SETUP     ROS setup file (default /opt/ros/humble/setup.bash)
  ANYPLUG_LEGACY_SETUP  Optional setup file for drivers from the old workspace
  ANYPLUG_DDS_ENV       Optional DDS environment file
  ANYPLUG_MACHINE_YAML  Machine YAML path (default ~/.ros/plugconfig/anyplug.machine.yaml)
  ANYPLUG_TMUX_SESSION  Session name (default anyplug_control)
  ROS_DOMAIN_ID        Override the domain from the machine YAML
EOF
}

fail() {
    printf 'start.sh: %s\n' "$*" >&2
    exit 1
}

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace_dir="$(dirname -- "$script_dir")"
session="${ANYPLUG_TMUX_SESSION:-anyplug_control}"
target="=$session"
mode=start
case "${1-}" in
    -h|--help) usage; exit 0 ;;
    start|status|stop|attach|ui-only|managed) mode="$1"; shift ;;
    ""|*:=*) ;;
    *) fail "Unknown command '$1'. See --help." ;;
esac
[[ "$mode" == managed ]] && mode=start

session_exists() {
    tmux has-session -t "$target" 2>/dev/null
}

machine_file() {
    local candidate="${1:-$HOME/.ros/plugconfig/anyplug.machine.yaml}"
    if [[ ! -r "$candidate" ]]; then
        fail "Machine YAML not found: $candidate
Copy a template from config/*.example.yaml to ~/.ros/plugconfig/anyplug.machine.yaml,
or set ANYPLUG_MACHINE_YAML / machine_yaml:=/path/to/file."
    fi
    realpath -- "$candidate"
}

load_workspace() {
    source "$script_dir/session_env.sh" || fail "Could not load the ROS workspace"
}

session_variable() {
    case "$1" in
        ANYPLUG_TMUX_SESSION|ANYPLUG_TMUX_TOKEN|ANYPLUG_TMUX_ENV|ANYPLUG_ROS_SETUP|\
        ANYPLUG_ROS_DOMAIN_ID|ANYPLUG_LEGACY_SETUP|ANYPLUG_DDS_ENV|ANYPLUG_CONTROLS|ANYPLUG_MACHINE_YAML|\
        ROS_*|RMW_*|FASTDDS_*|FASTRTPS_*|CYCLONEDDS_*|RCUTILS_*|\
        DISPLAY|WAYLAND_DISPLAY|XAUTHORITY|XDG_RUNTIME_DIR|DBUS_SESSION_BUS_ADDRESS|QT_*) return 0 ;;
        *) return 1 ;;
    esac
}

initialize_pane() {
    local pane="$1"
    shift
    local loop=(bash "$script_dir/pane_loop.sh")
    if [[ "${1-}" == --stop-on-success ]]; then
        loop+=(--stop-on-success)
        shift
    fi
    tmux set-option -w -t "$pane" remain-on-exit on
    tmux respawn-pane -k -t "$pane" -c "$workspace_dir" \
        bash -c 'source "$1" || exit; shift; exec "$@"' anyplug "$script_dir/session_env.sh" \
        "${loop[@]}" "$@"
}

open_ui() {
    local pane
    local ui=(ros2 run anyplug_ui control_center)
    pane="$(tmux list-panes -s -t "$target" -F '#{window_name} #{pane_id} #{pane_dead}' |
        awk '$1 == "control_center" && $3 == 1 {print $2; exit}')"
    if [[ -z "$pane" ]]; then
        if tmux list-windows -t "$target" -F '#{window_name}' | awk '$0 == "control_center" {found=1} END {exit !found}'; then
            printf 'Control Center is already running.\n'
            return
        fi
        pane="$(tmux new-window -d -P -F '#{pane_id}' -t "$target:" -n control_center sleep infinity)"
    fi
    initialize_pane "$pane" "${ui[@]}" "$@"
}

load_session_environment() {
    local entry
    while IFS= read -r entry; do
        if [[ "$entry" == *=* ]] && session_variable "${entry%%=*}"; then
            export "$entry"
        elif [[ "$entry" == -* ]] && session_variable "${entry#-}"; then
            unset "${entry#-}"
        fi
    done < <(tmux show-environment -t "$target")
    [[ -n "${ANYPLUG_TMUX_TOKEN:-}" ]] || fail "This session has no managed shutdown endpoint"
    load_workspace
}

start_all() {
    local machine_yaml="${ANYPLUG_MACHINE_YAML:-}" auto_start=true controls=true tasks=auto dpi=auto
    local state_dir="$HOME/.config/anyplug-control" value argument
    for argument in "$@"; do
        value="${argument#*=}"
        case "$argument" in
            machine_yaml:=*) machine_yaml="$value" ;;
            auto_start:=*) auto_start="${value,,}" ;;
            controls:=*) controls="${value,,}" ;;
            dpi:=*) dpi="${value,,}" ;;
            tasks:=*) tasks="${value,,}" ;;
            state_dir:=*) state_dir="$(realpath -m -- "$value")" ;;
            *) fail "Unknown startup argument '$argument'. See --help." ;;
        esac
    done
    [[ "$auto_start" == true || "$auto_start" == false ]] || fail "auto_start must be true or false"
    [[ "$controls" == true || "$controls" == false ]] || fail "controls must be true or false"
    [[ "$tasks" == auto || "$tasks" == true || "$tasks" == false ]] ||
        fail "tasks must be auto, true or false"
    case "$dpi" in auto|off|s1|s2) ;; *) fail "dpi must be auto, off, s1 or s2" ;; esac
    session_exists && fail "Session $session already exists. Use status or attach."
    machine_yaml="$(machine_file "$machine_yaml")"
    export ANYPLUG_MACHINE_YAML="$machine_yaml"

    # Site-local ROS settings are shared with the independent perception launcher.
    if [[ -r "$HOME/.ros/plugconfig/anyplug.ros.env" ]]; then
        source "$HOME/.ros/plugconfig/anyplug.ros.env"
    fi
    local override_domain="${ROS_DOMAIN_ID:-}" domain variable
    for variable in ANYPLUG_ROS_SETUP ANYPLUG_LEGACY_SETUP ANYPLUG_DDS_ENV; do
        if [[ -n "${!variable:-}" ]]; then
            export "$variable=$(realpath -- "${!variable}")"
        fi
    done
    load_workspace
    domain="$(python3 - "$machine_yaml" <<'PY'
import sys
from anyplug_device_manager.machine_profile import load_machine_profile

try:
    _, domain, _ = load_machine_profile(sys.argv[1])
    if domain is not None and (isinstance(domain, bool) or not str(domain).isdecimal()
                               or not 0 <= int(domain) <= 232):
        raise ValueError(f"Invalid ROS domain: {domain}")
except (OSError, ValueError) as error:
    sys.exit(str(error))
print("" if domain is None else int(domain))
PY
)"
    export ROS_DOMAIN_ID="${override_domain:-${domain:-${ROS_DOMAIN_ID:-0}}}"
    [[ "$ROS_DOMAIN_ID" =~ ^[0-9]{1,3}$ && 10#$ROS_DOMAIN_ID -le 232 ]] || fail "Invalid ROS_DOMAIN_ID: $ROS_DOMAIN_ID"
    export ANYPLUG_ROS_DOMAIN_ID="$ROS_DOMAIN_ID" ANYPLUG_TMUX_SESSION="$session" ANYPLUG_CONTROLS="$controls"
    export ANYPLUG_TMUX_ENV="$script_dir/session_env.sh"
    export ANYPLUG_TMUX_TOKEN="$(cat /proc/sys/kernel/random/uuid)"

    local task_server=()
    if [[ "$tasks" != false && "$controls" == true ]]; then
        if ros2 pkg prefix anyplug_tasks >/dev/null 2>&1; then
            task_server=(ros2 launch anyplug_tasks task_server.launch.py)
        elif [[ "$tasks" == true ]]; then
            fail "anyplug_tasks is required. Build it or use tasks:=false."
        else
            printf 'start.sh: anyplug_tasks is unavailable, skipping the task server.\n' >&2
        fi
    fi

    local dpi_args=() dpi_lines
    if ((${#task_server[@]})) && [[ "$dpi" != off ]]; then
        dpi_lines="$(python3 "$script_dir/dpi_launch_args.py" "$machine_yaml" "$dpi")" || exit 1
        if [[ -n "$dpi_lines" ]]; then
            mapfile -t dpi_args <<< "$dpi_lines"
            [[ -x "$workspace_dir/install/anyplug_control/lib/anyplug_control/dpi_control_node" ]] ||
                fail "Build anyplug_control or use dpi:=off."
            if pgrep -f '(^|[ /])dpi_control_node[[:space:]].*--mode(=|[[:space:]])' >/dev/null; then
                fail "A live DPI controller is already running. Stop it first or use dpi:=off."
            fi
        fi
    elif [[ "$dpi" == s1 || "$dpi" == s2 ]]; then
        fail "Live DPI requires controls and the Task Server."
    fi

    local env_args=() pane entry
    local -A exported=()
    while IFS= read -r variable; do
        if session_variable "$variable"; then
            env_args+=(-e "$variable=${!variable}")
            exported["$variable"]=1
        fi
    done < <(compgen -e)
    pane="$(tmux new-session -d -P -F '#{pane_id}' -s "$session" -n device_manager \
        -c "$workspace_dir" "${env_args[@]}" sleep infinity)"
    # A reused tmux server can still carry ROS or desktop settings from another workcell.
    while IFS= read -r entry; do
        variable="${entry%%=*}"
        if session_variable "$variable" && [[ -z "${exported[$variable]:-}" ]]; then
            tmux set-environment -r -t "$target" "$variable"
        fi
    done < <(tmux show-environment -g)
    tmux set-option -t "$(tmux display-message -p -t "$pane" '#{session_id}')" update-environment ''
    initialize_pane "$pane" ros2 run anyplug_device_manager device_manager --ros-args \
        -p "state_dir:=$state_dir" -p "machine_yaml:=$machine_yaml" -p "auto_start:=$auto_start"
    python3 "$script_dir/session_control.py" ready "$ANYPLUG_TMUX_TOKEN" 12 >/dev/null ||
        fail "Check the device_manager window with help/start.sh attach."
    open_ui
    if ((${#task_server[@]})); then
        pane="$(tmux new-window -d -P -F '#{pane_id}' -t "$target:" -n task_server sleep infinity)"
        initialize_pane "$pane" "${task_server[@]}"
    fi
    if ((${#dpi_args[@]})); then
        # A controller fault must remain visible until an operator intervenes.
        pane="$(tmux new-window -d -P -F '#{pane_id}' -t "$target:" -n dpi_live -c "$workspace_dir" sleep infinity)"
        tmux set-option -w -t "$pane" remain-on-exit on
        tmux respawn-pane -k -t "$pane" -c "$workspace_dir" bash -c \
            'source "$1" || exit; shift; exec "$@"' anyplug "$script_dir/session_env.sh" \
            "$workspace_dir/install/anyplug_control/lib/anyplug_control/dpi_control_node" "${dpi_args[@]}"
        printf 'DPI controller requested (%s). Start perception separately.\n' "${dpi_args[1]}"
    fi
    printf 'tmux session %s started (ROS_DOMAIN_ID=%s). Device readiness is shown in Control Center.\n' \
        "$session" "$ROS_DOMAIN_ID"
    printf 'Machine YAML: %s\n' "$machine_yaml"
    printf 'Attach: %s attach\n' "$script_dir/start.sh"
}

command -v tmux >/dev/null || fail "tmux is required"
case "$mode" in
    start) start_all "$@" ;;
    status)
        session_exists || fail "No running tmux session: $session"
        tmux list-panes -s -t "$target" -F '  #{window_name}  #{?pane_dead,exited (#{pane_dead_status}),running}  #{pane_current_command}'
        ;;
    stop)
        if ! session_exists; then
            printf 'No running tmux session: %s\n' "$session"
            exit 0
        fi
        unset ANYPLUG_TMUX_TOKEN
        load_session_environment
        python3 "$script_dir/session_control.py" stop "$ANYPLUG_TMUX_TOKEN" 20 >/dev/null ||
            fail "Session remains open. Check the device state in Control Center."
        tmux kill-session -t "$target"
        printf 'Stopped %s\n' "$session"
        ;;
    attach)
        session_exists || fail "No running tmux session: $session"
        exec tmux attach -t "$target"
        ;;
    ui-only)
        session_exists || fail "No running tmux session: $session"
        open_ui "$@"
        ;;
esac
