#!/usr/bin/env bash
# Load the same ROS overlays for the launcher, UI, manager and driver windows.

_anyplug_help_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" || return
_anyplug_workspace="$(dirname -- "$_anyplug_help_dir")"
_anyplug_ros_setup="${ANYPLUG_ROS_SETUP:-/opt/ros/humble/setup.bash}"

for _anyplug_setup in "$_anyplug_ros_setup" "${ANYPLUG_LEGACY_SETUP:-}"; do
    [[ -n "$_anyplug_setup" ]] || continue
    if [[ ! -r "$_anyplug_setup" ]]; then
        printf 'AnyPlug setup file not found: %s\n' "$_anyplug_setup" >&2
        return 1
    fi
    source "$_anyplug_setup" || return
done

for _anyplug_overlay in legacy-vendor vendor dobot; do
    _anyplug_setup="$_anyplug_workspace/install/$_anyplug_overlay/local_setup.bash"
    if [[ -r "$_anyplug_setup" ]]; then
        source "$_anyplug_setup" || return
    fi
done

_anyplug_setup="$_anyplug_workspace/install/local_setup.bash"
if [[ ! -r "$_anyplug_setup" ]]; then
    printf 'AnyPlug workspace has not been built: %s\n' "$_anyplug_setup" >&2
    return 1
fi
source "$_anyplug_setup" || return

if [[ -n "${ANYPLUG_DDS_ENV:-}" ]]; then
    if [[ ! -r "$ANYPLUG_DDS_ENV" ]]; then
        printf 'AnyPlug DDS environment file not found: %s\n' "$ANYPLUG_DDS_ENV" >&2
        return 1
    fi
    source "$ANYPLUG_DDS_ENV" || return
fi
if [[ -n "${ANYPLUG_ROS_DOMAIN_ID:-}" ]]; then
    export ROS_DOMAIN_ID="$ANYPLUG_ROS_DOMAIN_ID"
fi
if [[ -z ${DISPLAY:-} ]]; then
    for _anyplug_socket in /tmp/.X11-unix/X*; do
        if [[ -S $_anyplug_socket ]]; then
            export DISPLAY=":${_anyplug_socket##*X}"
            break
        fi
    done
fi
export DISPLAY="${DISPLAY:-:0}"
if [[ -z ${XAUTHORITY:-} && -r ${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/gdm/Xauthority ]]; then
    export XAUTHORITY="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/gdm/Xauthority"
fi
unset _anyplug_help_dir _anyplug_workspace _anyplug_ros_setup _anyplug_setup _anyplug_overlay _anyplug_socket
command -v ros2 >/dev/null
