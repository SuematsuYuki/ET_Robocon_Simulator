#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
world_name=basic_2026
start_side=
line_trace=0
while (($#)); do
  case "$1" in
    --left) start_side=L ;;
    --right) start_side=R ;;
    --practice) world_name=validation ;;
    --line-trace) line_trace=1 ;;
    *) break ;;
  esac
  shift
done
if [[ $line_trace == 1 && $world_name == validation ]]; then
  printf '%s\n' 'Line tracing uses the black START line in the 2026 course.' >&2
  exit 2
fi

run_world=$(mktemp "$project_dir/worlds/run-validation.XXXXXX.wbt")
run_settings="${run_world%/*}/.${run_world##*/}"
trap 'rm -f -- "$run_world" "${run_settings%.wbt}.wbproj"' EXIT

if [[ -n $start_side ]]; then
  sed -E "s/^([[:blank:]]*startSide[[:blank:]]+)\"[LR]\"$/\1\"$start_side\"/" \
    "$project_dir/worlds/$world_name.wbt" > "$run_world"
else
  cp -- "$project_dir/worlds/$world_name.wbt" "$run_world"
fi
ET_SIM_LINE_TRACE="$line_trace" QT_SCALE_FACTOR=1.5 "${ET_SIM_WEBOTS:-webots}" --mode=realtime "$@" "$run_world"
