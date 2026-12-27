#!/usr/bin/env bash
set -e
# ROS setup.bash references unset env vars (e.g. AMENT_TRACE_SETUP_FILES)
set +u
source "/opt/ros/$ROS_DISTRO/setup.bash"
if [ -f /opt/slam_ws/install/setup.bash ]; then
    source /opt/slam_ws/install/setup.bash
fi
if [ -f /opt/nav2_ws/install/setup.bash ]; then
    source /opt/nav2_ws/install/setup.bash
fi
source "$WORKSPACE/install/setup.bash"
set -u

if command -v vglrun &>/dev/null; then
    exec vglrun +v -d /dev/dri/card${GPU_ID:-0} "$@"
else
    exec "$@"
fi
