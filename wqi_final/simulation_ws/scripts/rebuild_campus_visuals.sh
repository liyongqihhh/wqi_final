#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/../workspace_paths.bash"
export PYTHONDONTWRITEBYTECODE=1
campus_package="$WQI_WORKSPACE/src/campus_regional_delivery"
generator="$campus_package/assets/blender_scripts"
export PYTHONPATH="$campus_package${PYTHONPATH:+:$PYTHONPATH}"
report="$WQI_WORKSPACE/../docs/campus_environment_audit.md"
mkdir -p "$WQI_BUILD_ROOT"
run_dir="$(mktemp -d "$WQI_BUILD_ROOT/campus_asset_build_XXXXXX")"
python3 "$generator/audit_layout.py" --report "$report"
env -u LD_LIBRARY_PATH "${BLENDER_BIN:-blender}" -b -t "${BLENDER_THREADS:-4}" --factory-startup --python-exit-code 1 \
  --python "$generator/build_campus_environment.py" -- "$@" > "$run_dir/blender.log" 2>&1
python3 "$generator/build_gazebo_environment.py" | tee "$run_dir/world.log"
printf 'Blender log: %s\n' "$run_dir/blender.log"
