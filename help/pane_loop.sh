#!/usr/bin/env bash
# Restart a tmux pane command after it exits, matching the old AnyPlug launcher.
# Ctrl+C and Ctrl+\ stop the current process and restart it after 1 second.
# SIGTERM ends the loop so a managed stop or window kill can close the pane.
# Usage: pane_loop.sh [--stop-on-success] command [args...]

stop_on_success=false
if [[ "${1-}" == --stop-on-success ]]; then
    stop_on_success=true
    shift
fi
[[ $# -gt 0 ]] || { printf 'pane_loop.sh: missing command\n' >&2; exit 2; }

max_restarts="${ANYPLUG_MAX_RESTARTS:-300}"
delay="${ANYPLUG_RESTART_DELAY:-1}"
restarts=0
stopping=false
trap ':' INT QUIT
trap 'stopping=true' TERM

while (( restarts < max_restarts )); do
    printf '=== Start (attempt %s/%s) ===\n' "$((restarts + 1))" "$max_restarts"
    "$@"
    code=$?
    if $stopping; then
        exit "$code"
    fi
    if $stop_on_success && [[ "$code" -eq 0 ]]; then
        exit 0
    fi
    restarts=$((restarts + 1))
    printf 'Process exited with code %s\n' "$code"
    if (( restarts < max_restarts )); then
        printf 'Restarting in %s s...\n' "$delay"
        sleep "$delay" || true
        $stopping && exit 0
    fi
done
printf 'Reached max restarts (%s); leaving the window open.\n' "$max_restarts"
exec bash -i
