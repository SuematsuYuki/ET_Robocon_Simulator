#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
world_name=basic_2026
start_side=
case "${1-}" in
  --left) start_side=L; shift ;;
  --right) start_side=R; shift ;;
  --practice) world_name=validation; shift ;;
esac

run_world=$(mktemp "$project_dir/worlds/run-validation.XXXXXX.wbt")
run_settings="${run_world%/*}/.${run_world##*/}"
trap 'rm -f -- "$run_world" "${run_settings%.wbt}.wbproj"' EXIT

if [[ -n $start_side ]]; then
  sed -E "s/^([[:blank:]]*startSide[[:blank:]]+)\"[LR]\"$/\1\"$start_side\"/" \
    "$project_dir/worlds/$world_name.wbt" > "$run_world"
else
  cp -- "$project_dir/worlds/$world_name.wbt" "$run_world"
fi
QT_SCALE_FACTOR=1.5 webots --mode=realtime "$@" "$run_world"
