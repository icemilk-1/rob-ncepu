#!/usr/bin/env bash
set -euo pipefail

source_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
template="$source_root/lite2_sim/config/onboard_shadow_wsl.example.json"
port="${AIRACE_ONBOARD_PORT:-8720}"
python_bin="${AIRACE_ONBOARD_PYTHON:-python3}"

if [[ "$(uname -s)" != "Linux" || ! -r /proc/sys/kernel/osrelease ]]; then
  echo "This launcher requires WSL2 Ubuntu on Linux." >&2
  exit 2
fi
if ! grep -qi microsoft /proc/sys/kernel/osrelease; then
  echo "This launcher is reserved for WSL; no other Linux host was detected." >&2
  exit 2
fi
if [[ ! -f "$template" ]]; then
  echo "Missing shadow config template: $template" >&2
  exit 2
fi
if [[ ! "$port" =~ ^[0-9]+$ ]] || (( port < 1 || port > 65535 )); then
  echo "AIRACE_ONBOARD_PORT must be an integer from 1 to 65535." >&2
  exit 2
fi

data_dir="$(mktemp -d /tmp/airace-onboard-shadow.XXXXXX)"
case "$data_dir" in
  /tmp/airace-onboard-shadow.*) ;;
  *) echo "Refusing unexpected runtime data path: $data_dir" >&2; exit 2 ;;
esac
chmod 700 "$data_dir"
filesystem_type="$(findmnt -T "$data_dir" -n -o FSTYPE)"
if [[ "$filesystem_type" != "ext4" ]]; then
  echo "Refusing runtime data filesystem '$filesystem_type'; WSL ext4 is required." >&2
  exit 2
fi

cleanup() {
  local pid="${runtime_pid:-}"
  if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
    kill -TERM "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  fi
  if [[ -d "$data_dir" && "$data_dir" == /tmp/airace-onboard-shadow.* ]]; then
    rm -f -- "$data_dir/config.json" "$data_dir/tasks.json" \
      "$data_dir/tasks.json.lock" "$data_dir/ingress.sock"
    rmdir -- "$data_dir" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

export PYTHONPATH="$source_root:$source_root/lite2_sim/controllers/sensor_capture${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONUNBUFFERED=1

"$python_bin" -c 'from lite2_sim.onboard.shadow_config import render_shadow_config; print("Shadow config validated; isolated config:", render_shadow_config(__import__("sys").argv[1], __import__("sys").argv[2], int(__import__("sys").argv[3])))' \
  "$template" "$data_dir" "$port"

"$python_bin" -c 'import sys; assert sys.version_info >= (3, 10), sys.version'
"$python_bin" -c 'import fastapi, uvicorn, numpy; print("Runtime imports OK:", fastapi.__version__, uvicorn.__version__, numpy.__version__)'
echo "Shadow HTTP/WS: http://127.0.0.1:$port (WSL localhost forwarding)"
echo "Press Ctrl-C to stop; the Runtime, tick loop, ledger lock, and IPC socket share one process owner."

"$python_bin" -m lite2_sim.onboard \
  --config "$data_dir/config.json" \
  --ledger "$data_dir/tasks.json" \
  --socket "$data_dir/ingress.sock" \
  --port "$port" &
runtime_pid=$!
wait "$runtime_pid"
