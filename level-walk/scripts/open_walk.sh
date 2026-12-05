#!/usr/bin/env bash
# Desktop entry for this virtual subject. A second click raises the same window.
set -eo pipefail
source /opt/ros/humble/setup.bash
source "$HOME/lle_walk_ws/install/setup.bash"
export ROS_DOMAIN_ID=43
export IGN_PARTITION=lle_wearer_level_walk
runtime="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
exec 8>"$runtime/lle-wearer-walk.lock"
if ! flock -n 8; then
    wid=$(wmctrl -l | awk '/2026lle - Human level walking/ {print $1;exit}')
    [[ -n "$wid" ]] || exit 0
    active="$runtime/lle-wearer-current-trial"
    # Once this trial has returned to standing, a double click starts from the start line again.
    if [[ -r "$active" ]] && read -r trial < "$active" && [[ -r "$trial/control.csv" ]] &&
       tail -1 "$trial/control.csv" | awk -F, -v duration="${LLE_WALK_DURATION:-18}" 'END{exit !($1+0 >= duration+2)}'; then
        wmctrl -ic "$wid"
        flock -w 20 8 || exit 1
    else
        wmctrl -ia "$wid"
        exit 0
    fi
fi
export LLE_WALK_DESKTOP=1
mkdir -p "$HOME/.local/state/2026lle"
exec >> "$HOME/.local/state/2026lle/level-walk-launch.log" 2>&1
echo "Starting level walking at $(date -Is)"
exec ros2 launch lle_level_walk level_walk.launch.py
