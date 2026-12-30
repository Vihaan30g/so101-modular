#!/bin/bash
# Load ROS and, once it is built, this repo's workspace. Also used by `docker compose exec ros /entrypoint.sh ...`.
source /opt/ros/jazzy/setup.bash
[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash
export PATH=/workspace/pipeline:$PATH
exec "$@"
