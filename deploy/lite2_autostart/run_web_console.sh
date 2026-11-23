#!/usr/bin/env bash
set -euo pipefail
ROOT="${AIRACE_SOURCE_ROOT:-/opt/airace_clean}"
cd "$ROOT"
export PYTHONPATH="$ROOT:$ROOT/lite2_sim/controllers/sensor_capture${PYTHONPATH:+:$PYTHONPATH}"
export LITE2_WEB_HOST="${LITE2_WEB_HOST:-0.0.0.0}"
export LITE2_WEB_PORT="${LITE2_WEB_PORT:-8720}"
# Static root stays host_ui/web (server.py WEB_DIR).
PYTHON="${LITE2_PYTHON:-$HOME/airace_p6_onboard/venv/bin/python3.10}"
[ -x "$PYTHON" ] || PYTHON=/usr/bin/python3
args=(
  --config "${LITE2_CONFIG:-$ROOT/host_ui/config.json}" \
  --ledger "${LITE2_LEDGER:-$ROOT/onboard_data/tasks.json}" \
  --socket "${LITE2_SOCKET:-/tmp/airace-p6-ingress.sock}" \
  --port "$LITE2_WEB_PORT"
)
if [ -n "${LITE2_CONTROL_SOCKET:-}" ]; then args+=(--control-socket "$LITE2_CONTROL_SOCKET"); fi
if [ -n "${LITE2_MODE:-}" ]; then args+=(--mode "$LITE2_MODE"); fi
exec "$PYTHON" -m lite2_sim.onboard "${args[@]}"
