#!/bin/bash
set -euo pipefail

source_root="${AIRACE_DEPLOY_ROOT:-${AIRACE_SOURCE_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}}"
export PYTHONPATH="$source_root:$source_root/lite2_sim/controllers/sensor_capture${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONUNBUFFERED=1
exec /usr/bin/python3 -m lite2_sim.onboard.runtime_node \
  --config "${AIRACE_CONFIG:-$source_root/host_ui/config.json}" \
  --ledger "${AIRACE_LEDGER:-$source_root/onboard_data/tasks.json}" "$@"