#!/usr/bin/env bash
set -euo pipefail

project=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
installation=$1
toolchain="$installation/msys64/ucrt64"
sdk=${SPIKE_RT_ROOT:-"$HOME/etrobo/spike-rt"}
pybricks="$sdk/external/libpybricks/lib"
controller="$project/controllers/basic_drive"

if [[ ! -f "$sdk/drivers/include/spike/pup/motor.h" || ! -f "$pybricks/pbio/include/pbio/servo.h" ]]; then
  printf '%s\n' 'Set SPIKE_RT_ROOT to the SPIKE-RT source tree with its submodules.' >&2
  exit 1
fi

shopt -s nullglob
gcc_directories=("$toolchain"/lib/gcc/x86_64-w64-mingw32/*)
if [[ ! -f "$toolchain/bin/g++.exe" || ${#gcc_directories[@]} != 1 ]]; then
  printf '%s\n' 'The Webots Windows GCC toolchain is missing or ambiguous.' >&2
  exit 1
fi

output=$(mktemp "$controller/windows-build.XXXXXX.exe")
trap 'rm -f -- "$output"' EXIT

arguments=("-B$(wslpath -m "${gcc_directories[0]}")/" "-B$(wslpath -m "$toolchain/bin")/" -std=c++17 -O2)
for include in "$project/controllers/common" "$project/compatibility/spike_rt" \
  "$installation/include/controller/c" "$installation/include/controller/cpp" \
  "$sdk/drivers/include" "$sdk/drivers" "$pybricks/pbio/include" "$pybricks/pbio/platform/prime_hub_spike-rt" \
  "$pybricks/lego" "$sdk/asp3/include" "$sdk/asp3/target/dummy_gcc" "$sdk/asp3/arch/gcc"; do
  arguments+=("-I$(wslpath -w "$include")")
done

for source in controllers/common/{drive,line_trace,spike_robot}.cpp \
  compatibility/spike_rt/webots_runtime.cpp controllers/basic_drive/main.cpp; do
  arguments+=("$(wslpath -w "$project/$source")")
done
arguments+=("$(wslpath -w "$installation/lib/controller/CppController.lib")"
  "$(wslpath -w "$installation/lib/controller/Controller.lib")" -o "$(wslpath -w "$output")")

# GCCが子プロセスを起動するときのDLLパスをWindows側で設定する。
export ET_WIN_GCC_BIN="$(wslpath -w "$toolchain/bin")"
ET_WIN_GCC_ARGUMENTS=$(python3 -c 'import json, sys; print(json.dumps(sys.argv[1:]))' "${arguments[@]}")
export ET_WIN_GCC_ARGUMENTS
export WSLENV="${WSLENV:+$WSLENV:}ET_WIN_GCC_BIN/w:ET_WIN_GCC_ARGUMENTS/w"
(
  cd -- "$toolchain/bin"
  /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe -NoProfile -NonInteractive -Command '
    $env:Path = "$env:ET_WIN_GCC_BIN;$env:ET_WIN_GCC_BIN\cpp;$env:Path"
    $compileArgs = ConvertFrom-Json $env:ET_WIN_GCC_ARGUMENTS
    & "$env:ET_WIN_GCC_BIN\g++.exe" @compileArgs
    exit $LASTEXITCODE
  '
)
mv -f -- "$output" "$controller/basic_drive.exe"
