#!/usr/bin/env bash
# Launch the robot-side pi0.5 policy client (joint or EEF route).
#
#   ./launch_policy.sh joint [--server 127.0.0.1:8000] [--dry-run]
#   ./launch_policy.sh eef   [--server 127.0.0.1:8000] [--auto-enable]
#
# The policy server must run separately, e.g.:
#   bash <repo>/deploy/openpi/scripts/serve_local.sh joint 8000
#
# Safety: refuses to start while VR teleoperation or replay is running; the
# policy node publishes only after it has a measured /joint_states sample.
set -euo pipefail

usage() {
  cat <<'EOF'
用法: launch_policy.sh <joint|eef> [选项]

选项:
  --server HOST[:PORT]   策略 server 地址 (默认 127.0.0.1:8000)
  --dry-run              只计算/打日志,不发布策略动作(仍会保持当前姿态)
  --max-joint-vel RAD_S  关节限速(默认取 config,首次闭环建议 0.5)
  --start-pose POSE      hands_up | current(默认取 config: hands_up)
  --shutdown-pose POSE   hands_up | home | none(默认取 config: hands_up)
  --auto-enable          warmup 后自动使能;默认需在终端按 Enter
  --no-bringup           不启动 bringup(假设已有 forward_position 驱动)
  --skip-check           跳过启动前人工确认
  -h, --help             显示帮助
EOF
}

original_args=("$@")
MODE="${1:-}"
if [[ -z "${MODE}" ]]; then usage; exit 2; fi
shift || true
case "${MODE}" in
  joint|eef) ;;
  -h|--help) usage; exit 0 ;;
  *) echo "未知模式: ${MODE}" >&2; usage; exit 2 ;;
esac

SERVER_ARG="127.0.0.1:8000"
DRY_RUN=false
AUTO_ENABLE=false
MAX_JOINT_VEL=""
START_POSE=""
SHUTDOWN_POSE=""
USE_BRINGUP=true
SKIP_CHECK=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --server) SERVER_ARG="${2:?--server needs HOST[:PORT]}"; shift 2 ;;
    --dry-run) DRY_RUN=true; shift ;;
    --max-joint-vel) MAX_JOINT_VEL="${2:?--max-joint-vel needs a value}"; shift 2 ;;
    --start-pose) START_POSE="${2:?--start-pose needs a value}"; shift 2 ;;
    --shutdown-pose) SHUTDOWN_POSE="${2:?--shutdown-pose needs a value}"; shift 2 ;;
    --auto-enable) AUTO_ENABLE=true; shift ;;
    --no-bringup) USE_BRINGUP=false; shift ;;
    --skip-check) SKIP_CHECK=true; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1" >&2; usage; exit 2 ;;
  esac
done

SERVER_HOST="${SERVER_ARG%%:*}"
if [[ "${SERVER_ARG}" == *:* ]]; then
  SERVER_PORT="${SERVER_ARG##*:}"
else
  SERVER_PORT=8000
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
REPO_DIR="$(cd "${WS_DIR}/.." && pwd)"
TELEOP_DIR="${WS_DIR}/scripts/teleop"
INSTALL_SETUP="${WS_DIR}/install/setup.bash"
POLICY_SRC="${WS_DIR}/src/policy/openarm_policy_client"
CONFIG_PATH="${REPO_DIR}/data_collection/config.yaml"
HOME_FLAG="/tmp/rbm-openarm-policy-home-${UID}"
source "${SCRIPT_DIR}/../runtime.sh"
medibot_enter_ros "${REPO_DIR}" /bin/bash "${SCRIPT_DIR}/launch_policy.sh" "${original_args[@]}"

if ! $SKIP_CHECK; then
  cat <<EOF

==========================================
  OpenArm 策略推理 — 启动前请确认
==========================================
  1. 策略 server 已启动:
       bash ${REPO_DIR}/deploy/openpi/scripts/serve_local.sh ${MODE} ${SERVER_PORT}
  2. CAN 已就绪, 机械臂 forward_position 驱动可用 (本脚本会启动 bringup)
  3. 急停可用, 工作空间清空, 手臂附近无人
  4. 当前没有 VR 遥操作 / 回放 / MoveIt 在控制机械臂
  5. 先使用 --dry-run 验证, 再真机闭环
------------------------------------------
EOF
  read -r -p "以上均已完成？按 Enter 继续，Ctrl+C 取消："
fi

# --- environment -----------------------------------------------------------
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
  echo "[ERROR] 请先激活 openarm 环境 (conda activate openarm)" >&2
  return 1
}

set +u
source "${REPO_DIR}/source_all.sh"
set -u

_activate_openarm || exit 1
_PYTHON="$(command -v python3)"

export PYTHONPATH="${POLICY_SRC}:${PYTHONPATH:-}"
export MEDIBOT_OPENARM_ROOT="${REPO_DIR}"

if ! "${_PYTHON}" -c "import openpi_client, placo, rclpy, message_filters, tf2_ros, cv2, openarm_vr_ik_teleop" 2>/dev/null; then
  echo "[ERROR] 当前 Python 缺少依赖 (openpi_client / placo / rclpy / message_filters)." >&2
  echo "  请在 openarm 环境安装 openpi-client:" >&2
  echo "    ${_PYTHON} -m pip install --no-deps -e \\" >&2
  echo "      ${REPO_DIR}/deploy/openpi/openpi/packages/openpi-client" >&2
  echo "  并确认 ${INSTALL_SETUP} 已 source." >&2
  exit 1
fi

# --- exclusivity checks ----------------------------------------------------
if pgrep -f "data_collection/replay[.]py" >/dev/null; then
  echo "[ERROR] 检测到 replay.py 在运行; 请先结束回放。" >&2
  exit 1
fi
if pgrep -f "openarm_vr_ik_teleop[.]ik_teleop_node" >/dev/null; then
  echo "[ERROR] 检测到 VR ik_teleop 在运行; 请先结束 VR 遥操作。" >&2
  exit 1
fi
if pgrep -f "openarm_policy_client[/.]policy_client_node" >/dev/null; then
  echo "[ERROR] 已有策略节点在运行; 请先结束旧实例。" >&2
  exit 1
fi
if $USE_BRINGUP && pgrep -f "openarm[.]bimanual[.]launch[.]py" >/dev/null; then
  echo "[ERROR] 检测到已有 bringup 在运行; 请使用 --no-bringup 复用, 或先关闭。" >&2
  exit 1
fi

if ! (exec 3<>"/dev/tcp/${SERVER_HOST}/${SERVER_PORT}") 2>/dev/null; then
  echo "[WARN] ${SERVER_HOST}:${SERVER_PORT} 当前不可连接; 策略节点会在后台等待 server。" >&2
fi

# --- lifecycle -------------------------------------------------------------
_BRINGUP_PID=""
_GRIPPER_PID=""
_POLICY_PID=""
_EXIT_STATUS=0
POLICY_PID_FILE="/tmp/medibot-openarm-policy-${UID}.pid"
rm -f "${HOME_FLAG}"

cleanup() {
  local status=$?
  trap - SIGINT SIGTERM SIGHUP EXIT
  if [[ -n "${_POLICY_PID:-}" ]] && kill -0 "${_POLICY_PID}" 2>/dev/null; then
    kill -TERM "${_POLICY_PID}" 2>/dev/null || true
    for _ in $(seq 1 100); do
      kill -0 "${_POLICY_PID}" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL "${_POLICY_PID}" 2>/dev/null || true
  fi
  # Even in dry-run, home before stopping bringup: the node holds the measured
  # pose while running, but the arms should not be left de-energized mid-air.
  if [[ ! -f "${HOME_FLAG}" && -n "${_BRINGUP_PID}" ]] \
     && kill -0 "${_BRINGUP_PID}" 2>/dev/null; then
    echo "[INFO] 策略节点未完成回 home; 执行 go_home_arms.sh..."
    bash "${TELEOP_DIR}/go_home_arms.sh" || true
  fi
  kill "${_BRINGUP_PID:-}" "${_GRIPPER_PID:-}" 2>/dev/null || true
  wait "${_BRINGUP_PID:-}" "${_GRIPPER_PID:-}" 2>/dev/null || true
  if [[ -f "${POLICY_PID_FILE}" && "$(<"${POLICY_PID_FILE}")" == "$$" ]]; then
    rm -f "${POLICY_PID_FILE}"
  fi
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

if $USE_BRINGUP; then
  echo "[INFO] 启动 bringup (real, forward_position_controller)..."
  ros2 launch openarm_bringup openarm.bimanual.launch.py \
    arm_type:=v10 use_fake_hardware:=false \
    robot_controller:=forward_position_controller launch_rviz:=false &
  _BRINGUP_PID=$!
  sleep 5
else
  echo "[INFO] --no-bringup: 复用已有驱动。"
fi

if ! pgrep -f 'openarm_vr_ik_teleop\.gripper_cmd_node' >/dev/null; then
  echo "[INFO] 启动 gripper_cmd_node..."
  "${_PYTHON}" -c "from openarm_vr_ik_teleop.gripper_cmd_node import main; main()" &
  _GRIPPER_PID=$!
else
  echo "[INFO] gripper_cmd_node 已在运行, 跳过重复启动。"
fi

echo "[INFO] 启动策略节点: mode=${MODE}, server=${SERVER_HOST}:${SERVER_PORT}, dry_run=${DRY_RUN}, max_joint_vel=${MAX_JOINT_VEL:-config}"
printf '%s\n' "$$" >"${POLICY_PID_FILE}"
_EXTRA_ROS_ARGS=()
if [[ -n "${MAX_JOINT_VEL}" ]]; then
  _EXTRA_ROS_ARGS+=(-p "max_joint_vel_rad_s:=${MAX_JOINT_VEL}")
fi
if [[ -n "${START_POSE}" ]]; then
  _EXTRA_ROS_ARGS+=(-p "start_pose:=${START_POSE}")
fi
if [[ -n "${SHUTDOWN_POSE}" ]]; then
  _EXTRA_ROS_ARGS+=(-p "shutdown_pose:=${SHUTDOWN_POSE}")
fi
"${_PYTHON}" -m openarm_policy_client.policy_client_node --ros-args \
  -p mode:="${MODE}" \
  -p config_path:="${CONFIG_PATH}" \
  -p server_host:="${SERVER_HOST}" \
  -p server_port:="${SERVER_PORT}" \
  -p dry_run:="${DRY_RUN}" \
  -p auto_enable:="${AUTO_ENABLE}" \
  "${_EXTRA_ROS_ARGS[@]}" <&0 &
_POLICY_PID=$!
wait "${_POLICY_PID}" || _EXIT_STATUS=$?
exit "${_EXIT_STATUS}"
