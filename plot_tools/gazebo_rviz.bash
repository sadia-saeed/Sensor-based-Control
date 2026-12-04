#!/usr/bin/env bash
# Dedicated simulation view, including true path and physical force arrow.
set -e
_gazebo_view_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$_gazebo_view_workspace/env.bash"
export ROS_DOMAIN_ID="${1:-87}"
export ROS_LOCALHOST_ONLY=1
if ! [[ "$ROS_DOMAIN_ID" =~ ^[0-9]+$ ]] || (( ROS_DOMAIN_ID < 1 || ROS_DOMAIN_ID > 100 || ROS_DOMAIN_ID == 30 || ROS_DOMAIN_ID == 83 )); then
    echo 'Use the simulation domain (1–100, excluding 30 and 83).' >&2
    exit 2
fi
# A terminal inherited from VS Code Snap may otherwise load incompatible GTK.
if [[ "${GTK_PATH:-}" == *'/snap/'* || "${GIO_MODULE_DIR:-}" == *'/snap/'* ]]; then
    unset GTK_PATH GTK_EXE_PREFIX GTK_MODULES GIO_MODULE_DIR GDK_PIXBUF_MODULEDIR GDK_PIXBUF_MODULE_FILE GTK_IM_MODULE_FILE
    export XDG_DATA_DIRS="${XDG_DATA_DIRS_VSCODE_SNAP_ORIG:-/usr/local/share:/usr/share}"
    export QT_QPA_PLATFORMTHEME=
    export QT_STYLE_OVERRIDE=Fusion
fi
if [[ "${2:-odom}" != odom ]]; then
    echo 'Use the native odom view: gazebo_rviz.bash [domain] [odom].' >&2
    exit 2
fi
_gazebo_view_config=sta_gazebo.rviz
exec rviz2 -d "$_gazebo_view_workspace/plot_tools/$_gazebo_view_config" --ros-args -p use_sim_time:=true
