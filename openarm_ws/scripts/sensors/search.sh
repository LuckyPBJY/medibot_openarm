#!/usr/bin/env bash

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
script_path="${script_dir}/$(basename "${BASH_SOURCE[0]}")"
project_dir="$(cd "${script_dir}/../../.." && pwd)"
source "${script_dir}/../runtime.sh"
source "${script_dir}/../terminal.sh"

if [[ "${1:-}" == --list ]]; then
  status=0
  "${script_dir}/realsense.sh" --list || status=$?
  if [[ -t 0 ]]; then read -r -p "按 Enter 关闭此终端..." || true; fi
  exit "$status"
fi

if ! medibot_has_isolated_ros "${project_dir}"; then
  source "${project_dir}/source_all.sh" || exit 1
fi
medibot_open_terminal "" realsense "${project_dir}" /bin/bash "${script_path}" --list >/dev/null
