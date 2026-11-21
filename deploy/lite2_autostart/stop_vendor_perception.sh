#!/usr/bin/env bash
# Keep the vendor's video-streaming / people-tracking process (run_tracker.py)
# stopped while leaving the app command channel (bridge_server main.py +
# Dispatch.py) alive. Runs as a permanent service; switch it off with
# LITE2_DISABLE_VENDOR_PERCEPTION=0 in /etc/airace/nav.env.
#
# Notes learned on the robot (2026-11-21):
#   * run_tracker.py ignores SIGTERM; SIGKILL (-9) is required.
#   * bridge_server/main.py is the MQTT/UDP/ROS app bridge and must stay alive.
#   * bridge_server restarts run_tracker after it is killed, so this watcher
#     must keep running (Type=simple), not just during boot.
set -uo pipefail

if [ "${LITE2_DISABLE_VENDOR_PERCEPTION:-1}" != "1" ]; then
    echo "LITE2_DISABLE_VENDOR_PERCEPTION is not 1; vendor perception left running"
    exit 0
fi

pattern="python3 -u run_tracker.py"
kills=0

echo "watching for $pattern; app bridge is never touched"
while :; do
    if pgrep -f -- "$pattern" >/dev/null 2>&1; then
        pkill -9 -f -- "$pattern" 2>/dev/null || true
        sleep 1
        if pgrep -f -- "$pattern" >/dev/null 2>&1; then
            echo "still running after SIGKILL: $pattern"
        else
            kills=$((kills + 1))
            echo "stopped: $pattern (total=$kills)"
        fi
    fi
    sleep 2
done