#!/usr/bin/env bash
set -euo pipefail
tuner_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
build_dir="${GRIPPER_TUNER_BUILD_DIR:-$tuner_dir/build}"
cmake -S "$tuner_dir" -B "$build_dir"
cmake --build "$build_dir" --parallel "${GRIPPER_BUILD_JOBS:-2}"
task_session_dir="$tuner_dir/sessions/$(date +%Y%m%d-%H%M%S)-$$"
startup_config="$tuner_dir/config/m2006-id1.conf"
show_preload_notice=true
for argument in "$@"; do
  case "$argument" in
    --help|-h|--list-ports) show_preload_notice=false; break ;;
  esac
done
if [[ "$show_preload_notice" == true ]]; then
  printf '默认调参配置：%s\n' "$startup_config"
  printf '显式 --config 可覆盖待用参数；按流程校验应用后回零，预载不会自动运动或恢复运行零点\n'
fi
exec "$build_dir/gripper_tuner" --config "$startup_config" --startup-config "$startup_config" --session-dir "$task_session_dir" "$@"
