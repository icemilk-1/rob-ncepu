#!/usr/bin/env bash
# Stop and remove the units this project installed. The vendor bridge keeps
# running: only the drop-in added for the onboard control socket is removed.
set -euo pipefail
DEPLOY_USER="${AIRACE_DEPLOY_USER:-ysc}"
USER_HOME=$(getent passwd "$DEPLOY_USER" | cut -d: -f6 || true)
[ -n "${USER_HOME:-}" ] || USER_HOME=/home/ysc

for unit in airace-web-console.service airace-nav-stack.service airace-vendor-perception-off.service; do
    systemctl disable --now "$unit" 2>/dev/null || true
    rm -f "/etc/systemd/system/$unit"
done
for unit in airace-onboard-ingress.service airace-onboard-navigation.service; do
    if [ -f "/etc/systemd/system/$unit" ]; then
        systemctl disable --now "$unit" 2>/dev/null || true
        rm -f "/etc/systemd/system/$unit"
    fi
done
rm -f /etc/systemd/system/airace-vendor-bridge.service.d/onboard-control.conf
if [ -d /etc/systemd/system/airace-vendor-bridge.service.d ] && [ -z "$(ls -A /etc/systemd/system/airace-vendor-bridge.service.d)" ]; then rmdir /etc/systemd/system/airace-vendor-bridge.service.d; fi
rm -f /tmp/airace-p6-ingress.sock
systemctl daemon-reload
echo "rollback done; vendor bridge untouched; $USER_HOME/.local/state/airace kept"