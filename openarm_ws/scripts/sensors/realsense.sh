#!/bin/bash

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
script_path="${script_dir}/$(basename "${BASH_SOURCE[0]}")"
project_dir="$(cd "${script_dir}/../../.." && pwd)"
source "${script_dir}/../runtime.sh"
source "${script_dir}/../terminal.sh"

case "${1:-}" in
  -h|--help)
    echo "用法: $0 [--foreground|--list|--check-backend]"
    exit 0
    ;;
  ""|--foreground|--camera|--launch-camera|--launch-rviz|--list|--check-backend) ;;
  *) echo "未知参数: $1" >&2; exit 2 ;;
esac

if [[ $# -ne 0 ]]; then
  medibot_enter_ros "${project_dir}" /bin/bash "${script_path}" "$@"
  source "${project_dir}/source_all.sh" || exit 1
fi

if [[ $# -eq 0 || "${1:-}" == --foreground ]] &&
   pgrep -f '(^|/)ros2 launch realsense2_camera rs_launch[.]py([[:space:]]|$)' >/dev/null; then
  echo "检测到 RealSense 相机节点已在运行，请先关闭现有相机终端后再启动。" >&2
  exit 1
fi

declare -A CAMS=(
  [camera_l]="260322278361"
  [camera_h]="134222076235"
  [camera_r]="260322276489"
)
CAM_ORDER=(camera_l camera_h camera_r)

# camera_* 是 SDK 选机序列号。可选的 camera_*_usb 仅用于检查设备是否连接。
camera_config="${script_dir}/.env.cameras"
camera_backend=native
if [[ -f "$camera_config" ]]; then
  while IFS= read -r line || [[ -n "$line" ]]; do
    if [[ "$line" =~ ^[[:space:]]*(#|$) ]]; then
      continue
    fi
    if [[ "$line" =~ ^(camera_[lhr](_usb)?)=([0-9]+)$ ]]; then
      CAMS[${BASH_REMATCH[1]}]="${BASH_REMATCH[3]}"
    elif [[ "$line" =~ ^backend=(native|rsusb)$ ]]; then
      camera_backend="${BASH_REMATCH[1]}"
    else
      echo "[错误] ${camera_config} 中有无效项：$line" >&2
      exit 2
    fi
  done <"$camera_config"
fi
if [[ "${CAMS[camera_l]}" == "${CAMS[camera_h]}" ||
      "${CAMS[camera_l]}" == "${CAMS[camera_r]}" ||
      "${CAMS[camera_h]}" == "${CAMS[camera_r]}" ]]; then
  echo "[错误] 三个相机位置须使用不同的序列号。请检查 ${camera_config}。" >&2
  exit 2
fi

if [[ $# -ne 0 && "${1:-}" != --launch-rviz && "$camera_backend" == rsusb ]]; then
  rsusb_lib="${project_dir}/.venv/ros-humble/rsusb/install/lib"
  if [[ ! -r "$rsusb_lib/librealsense2.so.2.59" ]]; then
    echo "[错误] 已配置 RSUSB，但项目内的 librealsense 2.59 库不可用。" >&2
    exit 1
  fi
  export LD_LIBRARY_PATH="$rsusb_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

case "${1:-}" in
  --list) exec ros2 run realsense2_camera list_camera_node ;;
  --check-backend)
    camera_prefix="$(ros2 pkg prefix realsense2_camera)" || exit 1
    for executable in "${camera_prefix}/lib/librealsense2_camera.so" \
      "${camera_prefix}/lib/realsense2_camera/list_camera_node"; do
      libraries="$(ldd -r "$executable" 2>&1)" || exit 1
      resolved_library="$(awk '$1 ~ /^librealsense2\.so/ && $2 == "=>" && $3 ~ /^\// {print $3}' <<<"$libraries")"
      if [[ ! -r "$resolved_library" || "$libraries" == *'not found'* ||
        "$libraries" == *'undefined symbol:'* ||
        ( "$camera_backend" == rsusb && "$resolved_library" != "$rsusb_lib/"* ) ]]; then
        echo "[错误] ${executable##*/} 无法加载配置的 RealSense 后端 ${camera_backend}。" >&2
        exit 1
      fi
      printf '%s (%s) -> %s\n' "$camera_backend" "${executable##*/}" "$resolved_library"
    done
    exit 0
    ;;
esac

declare -A COLOR_PROFILES=(
  [camera_l]="640x480x30"
  [camera_h]="1280x720x30"
  [camera_r]="640x480x30"
)
declare -A COLOR_PROFILE_ARGS=(
  [camera_l]="depth_module.color_profile"
  [camera_h]="rgb_camera.color_profile"
  [camera_r]="depth_module.color_profile"
)

normalize_serial() 
{
  local s="${1//[[:space:]]/}"

  while [[ "$s" == _* ]]; do s="${s#_}"; done
  printf '%s' "$s"
}

serial_is_set() 
{
  local s="$1"
  [[ -n "${s}" && "${s}" != "_" ]]
}

check_rsusb_device()
{
  local cam_name="$1" usb_serial="$2"
  local device serial bus number usb_node
  for device in /sys/bus/usb/devices/*; do
    [[ -r "$device/serial" && -r "$device/busnum" && -r "$device/devnum" ]] || continue
    if ! IFS= read -r serial <"$device/serial" || [[ "$serial" != "$usb_serial" ]]; then
      continue
    fi
    if ! IFS= read -r bus <"$device/busnum" || ! IFS= read -r number <"$device/devnum"; then
      break
    fi
    printf -v usb_node '/dev/bus/usb/%03d/%03d' "$bus" "$number"
    if [[ -c "$usb_node" && -r "$usb_node" && -w "$usb_node" ]]; then
      return 0
    fi
    echo "[错误] ${cam_name} 无法读写 ${usb_node}，请检查 RealSense USB 权限。" >&2
    return 1
  done
  echo "[错误] ${cam_name} 配置的 USB 序列号 ${usb_serial} 未连接。请检查 ${camera_config}。" >&2
  return 1
}

launch_cam()
{
  local cam_name="$1" raw_serial="$2"
  local delay="${3:-0}"
  if [[ ! "$cam_name" =~ ^camera_[lhr]$ || ! "$delay" =~ ^[0-9]+$ ]]; then
    echo "[错误] 无效的相机名称或启动延迟。" >&2
    return 2
  fi
  local color_profile="${COLOR_PROFILES[$cam_name]}"
  local color_profile_arg="${COLOR_PROFILE_ARGS[$cam_name]}"
  local extra_args=()

  if [[ "$cam_name" == "camera_h" ]]; then
    # D435I 独立 RGB：略提亮；自动曝光保持开启。
    extra_args+=("rgb_camera.brightness:=10")
  elif [[ "$cam_name" == "camera_l" || "$cam_name" == "camera_r" ]]; then
    # D405 无独立 RGB。对齐头部：brightness=10，关 AE，曝光/增益按头部画面亮度标定。
    extra_args+=(
      "depth_module.enable_auto_exposure:=false"
      "depth_module.exposure:=10000"
      "depth_module.gain:=32"
      "depth_module.brightness:=10"
    )
  fi

  if ! serial_is_set "$raw_serial"; then
    return 0
  fi

  if [[ "$camera_backend" == rsusb ]]; then
    # Give each SDK instance time to finish probing the USB cameras before the next one starts.
    delay=$((10#$delay * 4))
    local respawn_delay=4
    case "$cam_name" in
      camera_h) respawn_delay=8 ;;
      camera_r) respawn_delay=12 ;;
    esac
    extra_args+=("standalone_color_timeout_s:=5.0" "camera_respawn_delay:=${respawn_delay}.0")
  fi
  if (( 10#$delay > 0 )); then
    sleep "$delay"
  fi

  local digits
  digits="$(normalize_serial "$raw_serial")"
  if [[ ! "$digits" =~ ^[0-9]+$ ]]; then
    echo "[错误] ${cam_name} 的序列号无效：${raw_serial}" >&2
    return 2
  fi
  local usb_serial="${CAMS[${cam_name}_usb]:-}"
  if [[ "$camera_backend" == rsusb && -n "$usb_serial" && "$digits" == "${CAMS[$cam_name]}" ]]; then
    check_rsusb_device "$cam_name" "$usb_serial" || return 1
    export MEDIBOT_REALSENSE_USB_SERIAL="$usb_serial"
  fi
  if [[ "$camera_backend" == native && -n "$usb_serial" &&
    "$digits" == "${CAMS[$cam_name]}" && -d /dev/v4l/by-id ]]; then
    local device_link connected=false
    for device_link in /dev/v4l/by-id/*RealSense*_"$usb_serial"-video-index0; do
      if [[ -c "$device_link" ]]; then
        connected=true
        break
      fi
    done
    if ! $connected; then
      echo "[错误] ${cam_name} 配置的 USB 序列号 ${usb_serial} 未连接。请检查 ${camera_config}。" >&2
      return 1
    fi
  fi
  local sn="_${digits}"

  echo "$cam_name -> serial=$sn"
  exec ros2 launch realsense2_camera rs_launch.py \
  camera_name:=${cam_name} \
  "${color_profile_arg}:=${color_profile}" \
  enable_depth:=false \
  initial_reset:=false \
  "${extra_args[@]}" \
  serial_no:=${sn}
}

launch_rviz()
{
  local delay="${1:-0}"

  if [[ "$delay" =~ ^[0-9]+$ ]] && (( delay > 0 )); then
    sleep "$delay"
  fi

  exec rviz2 -d "${script_dir}/rviz/camera.rviz"
}

if [[ "${1:-}" == "--camera" ]]; then
  if [[ ! "${2:-}" =~ ^camera_[lhr]$ ]]; then
    echo "[错误] 无效的相机名称：${2:-}" >&2
    exit 2
  fi
  launch_cam "$2" "${CAMS[$2]}" "${3:-0}"
  exit $?
fi

if [[ "${1:-}" == "--launch-camera" ]]; then
  (launch_cam "${2:-}" "${3:-}" "${4:-0}")
  status=$?
  if [[ -t 0 ]]; then read -r -p "按 Enter 关闭此终端..." || true; fi
  exit "$status"
fi

if [[ "${1:-}" == "--launch-rviz" ]]; then
  (launch_rviz "${2:-0}")
  status=$?
  if [[ -t 0 ]]; then read -r -p "按 Enter 关闭此终端..." || true; fi
  exit "$status"
fi

terminal_environment=""
delay=0
pids=()
cleanup() {
  if (( ${#pids[@]} )); then
    kill "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
  fi
}
if [[ "${1:-}" == --foreground ]]; then
  trap cleanup EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
else
  if ! medibot_has_isolated_ros "${project_dir}"; then
    source "${project_dir}/source_all.sh" || exit 1
  fi
fi

for cam in "${CAM_ORDER[@]}"; do
  if ! serial_is_set "${CAMS[$cam]}"; then
    continue
  fi
  if [[ "${1:-}" == --foreground ]]; then
    launch_cam "$cam" "${CAMS[$cam]}" "$delay" &
    pids+=("$!")
  else
    tab_environment="$(medibot_open_terminal "$terminal_environment" "$cam" "${project_dir}" \
      /bin/bash "${script_path}" --launch-camera "$cam" "${CAMS[$cam]}" "$delay")" || exit 1
    terminal_environment+="$tab_environment"$'\n'
  fi
  delay=$((delay + 1))
done

if [[ "${1:-}" == --foreground ]]; then
  launch_rviz "$delay" &
  pids+=("$!")
  wait -n "${pids[@]}"
else
  medibot_open_terminal "$terminal_environment" rviz "${project_dir}" \
    /bin/bash "${script_path}" --launch-rviz "$delay" >/dev/null
fi
