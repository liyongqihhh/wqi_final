#!/usr/bin/env bash
set -eo pipefail
navigation_test_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${navigation_test_workspace}/setup_workspace.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
exec python3 "${navigation_test_workspace}/scripts/run_navigation_regression.py" "$@"
