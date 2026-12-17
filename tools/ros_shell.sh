#!/usr/bin/env bash
# Clean ROS 2 sub-shell for the colcon workspace in <repo>/ros2_ws. Nothing global is modified: it runs
# `env -i bash --norc`, so ~/.bashrc, conda and /opt/openrobots are NOT inherited.
#
#   tools/ros_shell.sh                 interactive clean shell (ROS + ros2_ws/install), cwd = ros2_ws/
#   tools/ros_shell.sh -- <command>    run one command in that environment, e.g.
#   tools/ros_shell.sh -- colcon build --packages-select so101_bridge
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$REPO/ros2_ws"                         # colcon workspace (src/ build/ install/ log/)
ROS_DISTRO_NAME="${ROS_DISTRO_NAME:-humble}"
[[ "${1:-}" == "--" ]] && shift
if [[ $# -gt 0 ]]; then CMD=("$@"); else CMD=(bash --norc -i); fi

INIT="$(mktemp)"
{
  echo "rm -f $INIT"                       # the init file deletes itself once read
  echo "source /opt/ros/${ROS_DISTRO_NAME}/setup.bash"
  echo "[[ -f $WS/install/setup.bash ]] && source $WS/install/setup.bash"
  echo "export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-42}"
  echo "cd $WS"
  printf 'exec'; printf ' %q' "${CMD[@]}"; echo
} > "$INIT"

# Keep the DDS you already use: the caller's RMW_IMPLEMENTATION, or Cyclone if installed,
# otherwise ROS' default (FastDDS). Never force one that is not installed.
RMW="${RMW_IMPLEMENTATION:-}"
if [[ -z "$RMW" && -d "/opt/ros/${ROS_DISTRO_NAME}/share/rmw_cyclonedds_cpp" ]]; then RMW=rmw_cyclonedds_cpp; fi
if [[ -n "$RMW" && ! -d "/opt/ros/${ROS_DISTRO_NAME}/share/${RMW}" ]]; then RMW=""; fi
exec env -i HOME="$HOME" USER="${USER:-}" TERM="${TERM:-xterm}" DISPLAY="${DISPLAY:-}" \
  ${RMW:+RMW_IMPLEMENTATION=$RMW} \
  PYTHONNOUSERSITE=1 \
  PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" \
  bash --norc --noprofile "$INIT"
