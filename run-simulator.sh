#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
run_world=$(mktemp "$project_dir/worlds/run-validation.XXXXXX.wbt")
run_settings="${run_world%/*}/.${run_world##*/}"
trap 'rm -f -- "$run_world" "${run_settings%.wbt}.wbproj"' EXIT

cp -- "$project_dir/worlds/validation.wbt" "$run_world"
QT_SCALE_FACTOR=1.5 webots --mode=realtime "$@" "$run_world"
