#!/usr/bin/env bash
# Interactive multi-round rollout loop.
#
#   bash openarm_ws/scripts/policy/multi_rollout.sh --rounds 10 --duration 20
#
# The policy node, server, bringup and cameras must already be running.
# It prompts you to reset the object before each round and asks success [y/N].
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
REPO_DIR="$(cd "${WS_DIR}/.." && pwd)"

_activate_openarm() {
  if [[ "${CONDA_DEFAULT_ENV:-}" == "openarm" ]]; then
    return 0
  fi
  if [[ -f "${REPO_DIR}/openarm_env/bin/activate" ]]; then
    # shellcheck disable=SC1091
    source "${REPO_DIR}/openarm_env/bin/activate"
    return 0
  fi
  local conda_sh=""
  for conda_sh in \
    "${HOME}/miniconda3/etc/profile.d/conda.sh" \
    "${HOME}/anaconda3/etc/profile.d/conda.sh" \
    "/opt/conda/etc/profile.d/conda.sh"; do
    if [[ -f "${conda_sh}" ]]; then
      # shellcheck disable=SC1090
      source "${conda_sh}"
      conda activate openarm
      return $?
    fi
  done
  if command -v conda >/dev/null 2>&1; then
    eval "$(conda shell.bash hook)"
    conda activate openarm
    return $?
  fi
  echo "[ERROR] 请先激活 openarm 环境" >&2
  return 1
}

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${WS_DIR}/install/setup.bash"
set -u

_activate_openarm || exit 1
_PYTHON="${CONDA_PREFIX:-}/bin/python3"
if [[ ! -x "${_PYTHON}" ]]; then
  _PYTHON="$(command -v python3)"
fi

export MEDIBOT_OPENARM_ROOT="${REPO_DIR}"
exec "${_PYTHON}" "${SCRIPT_DIR}/multi_rollout.py" "$@"
