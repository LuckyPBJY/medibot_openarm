#!/usr/bin/env bash

medibot_has_isolated_ros() {
  [[ ! -f /opt/ros/humble/setup.bash && -x "$1/.venv/ros-humble/enter" ]]
}

# Re-enter an executable script in the local Humble environment if it is installed.
medibot_enter_ros() {
  local root="$1"
  shift
  if medibot_has_isolated_ros "$root"; then
    local directory="$root" variable
    local runtime="$root/.venv/ros-humble/enter"
    local -a settings=()
    if [[ "$PWD" == "$root/"* ]]; then
      directory="$PWD"
    fi
    for variable in CMAKE_BUILD_PARALLEL_LEVEL MAKEFLAGS; do
      if [[ -v "$variable" ]]; then
        settings+=("$variable=${!variable}")
      fi
    done
    export MEDIBOT_HOST_SESSION=1 MEDIBOT_DEVICES=1
    if ! unshare --map-root-user --mount /bin/true 2>/dev/null; then
      runtime="$root/.venv/ros-humble/desktop-runtime"
      if [[ "${MEDIBOT_ISOLATE_NETWORK:-0}" == 1 || ! -x "$runtime" ]]; then
        echo "[错误] 当前终端无法创建 ROS 用户命名空间，所需的本地运行环境不可用。" >&2
        exit 1
      fi
    fi
    exec "$runtime" /usr/bin/env "${settings[@]}" \
      /bin/bash -c 'cd "$1" || exit; shift; exec "$@"' bash "$directory" "$@"
  fi
}
