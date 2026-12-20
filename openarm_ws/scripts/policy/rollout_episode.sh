#!/usr/bin/env bash
# Start a new policy rollout from the verified hands_up pose.
#
#   ./rollout_episode.sh start   # reset to hands_up, verify reference, enable
#   ./rollout_episode.sh reset   # reset to hands_up, stay disabled
#
# The policy node must already be running. Before "start", reset the object and
# scene to the same initial condition as the previous episode.
set -euo pipefail

ACTION="${1:-start}"
case "${ACTION}" in
  start|reset) ;;
  -h|--help)
    echo "用法: $0 [start|reset]"
    exit 0
    ;;
  *)
    echo "未知参数: ${ACTION}（start|reset）" >&2
    exit 2
    ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
REPO_DIR="$(cd "${WS_DIR}/.." && pwd)"

source "${SCRIPT_DIR}/../runtime.sh"
medibot_enter_ros "${REPO_DIR}" /bin/bash "${SCRIPT_DIR}/rollout_episode.sh" "$@"
set +u
source "${REPO_DIR}/source_all.sh"
set -u

exec ros2 service call \
  "/openarm_policy_client/${ACTION}_episode" \
  std_srvs/srv/Trigger
