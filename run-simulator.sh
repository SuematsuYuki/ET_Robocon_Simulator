#!/usr/bin/env bash
set -euo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
world_name=basic_2026
start_side=
line_trace=0
sensor_profile=ideal
native_windows=0
detailed_visual=0
battery_percent=
while (($#)); do
  case "$1" in
    --left) start_side=L ;;
    --right) start_side=R ;;
    --practice) world_name=validation ;;
    --line-trace) line_trace=1 ;;
    --sensor-profile=spec) sensor_profile=spec ;;
    --sensor-profile=ideal) sensor_profile=ideal ;;
    --windows) native_windows=1 ;;
    --detailed-visual) detailed_visual=1 ;;
    --battery-percent)
      if [[ -z ${2:-} ]]; then
        printf '%s\n' '--battery-percent requires a value from 0 to 100.' >&2
        exit 2
      fi
      battery_percent=$2
      shift ;;
    --battery-percent=*) battery_percent=${1#*=}
      if [[ -z $battery_percent ]]; then
        printf '%s\n' '--battery-percent requires a value from 0 to 100.' >&2
        exit 2
      fi ;;
    *) break ;;
  esac
  shift
done
if [[ -n $battery_percent ]] && { [[ ! $battery_percent =~ ^[0-9]+([.][0-9]+)?$ ]] ||
  ! LC_ALL=C awk -v percent="$battery_percent" 'BEGIN { exit !(percent <= 100) }'; }; then
  printf '%s\n' '--battery-percent requires a value from 0 to 100.' >&2
  exit 2
fi
if [[ $line_trace == 1 && $world_name == validation ]]; then
  printf '%s\n' 'Line tracing uses the black START line in the 2026 course.' >&2
  exit 2
fi

run_world=$(mktemp "$project_dir/worlds/run-validation.XXXXXX.wbt")
run_settings="${run_world%/*}/.${run_world##*/}"
trap 'rm -f -- "$run_world" "${run_settings%.wbt}.wbproj"' EXIT

world_edits=()
if [[ -n $start_side ]]; then
  world_edits+=(-e "s/^([[:blank:]]*startSide[[:blank:]]+)\"[LR]\"$/\1\"$start_side\"/")
fi
if [[ $sensor_profile == spec ]]; then
  world_edits+=(-e 's/^([[:blank:]]*basicTimeStep[[:blank:]]+)[0-9.]+$/\12/'
    -e 's/SpikeDrive \{/SpikeDrive { sensorSpecifications TRUE/')
fi
if [[ $detailed_visual == 1 ]]; then
  world_edits+=(-e 's/SpikeDrive \{/SpikeDrive { detailedVisual TRUE/')
fi
if [[ -n $battery_percent ]]; then
  world_edits+=(-e "s/SpikeDrive \{/SpikeDrive { batteryPercent $battery_percent/")
fi
if [[ $native_windows == 1 ]]; then
  world_edits+=(-e 's/^([[:blank:]]*FPS[[:blank:]]+)30$/\160/')
fi
sed -E -e '' "${world_edits[@]}" "$project_dir/worlds/$world_name.wbt" > "$run_world"

if [[ $native_windows == 1 ]]; then
  windows_home=${ET_SIM_WINDOWS_WEBOTS_HOME:-'/mnt/c/Program Files/Webots'}
  windows_bin="$windows_home/msys64/ucrt64/bin"
  if ! command -v wslpath >/dev/null || [[ ! -f "$windows_bin/webots.exe" ]]; then
    printf '%s\n' 'Windows Webots was not found. Set ET_SIM_WINDOWS_WEBOTS_HOME to its WSL path.' >&2
    exit 1
  fi
  bash "$project_dir/tools/build-windows-controller.sh" "$windows_home"
  (
    export ET_SIM_LINE_TRACE="$line_trace" QT_SCALE_FACTOR=1 QT_ENABLE_HIGHDPI_SCALING=0
    export WSLENV="${WSLENV:+$WSLENV:}QT_SCALE_FACTOR/w:QT_ENABLE_HIGHDPI_SCALING/w:ET_SIM_LINE_TRACE/w:ET_SIM_QUIT/w:ET_SIM_LOG/pw"
    cd -- "$windows_bin"
    ./webots.exe --mode=realtime "$@" "$(wslpath -m "$run_world")"
  )
  exit
fi

ET_SIM_LINE_TRACE="$line_trace" QT_SCALE_FACTOR=1.5 "${ET_SIM_WEBOTS:-webots}" --mode=realtime "$@" "$run_world"
