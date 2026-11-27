#!/usr/bin/env bash
# Install the onboard stack: vendor bridge (only if missing) + nav-stack + web
# console. A healthy vendor bridge is never restarted; only a changed drop-in
# triggers one controlled restart. Units render from templates in this directory.
set -euo pipefail

ROOT="${AIRACE_SOURCE_ROOT:-}"
RENDER_DIR=""
DEPLOY_USER="${AIRACE_DEPLOY_USER:-ysc}"
TOKEN_FILE=/etc/airace/web.env
BRIDGE_UNIT=/etc/systemd/system/airace-vendor-bridge.service
DROPIN_DIR=/etc/systemd/system/airace-vendor-bridge.service.d
DROPIN="$DROPIN_DIR/onboard-control.conf"
DEPTH_TOPIC="${AIRACE_ONBOARD_DEPTH_TOPIC:-/camera/aligned_depth_to_color/image_raw}"

usage() {
    echo "Usage: $0 [--deploy-root ROOT] [--user USER] [--render-dir DIR]"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --deploy-root) ROOT="${2:-}"; shift 2 ;;
        --user) DEPLOY_USER="${2:-}"; shift 2 ;;
        --render-dir) RENDER_DIR="${2:?missing render directory}"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

# Align with the checkout the onboard stack was installed from. The vendor
# bridge may live in its own directory, so it is only a last-resort hint.
if [ -z "$ROOT" ]; then
    for unit in airace-nav-stack.service airace-web-console.service; do
        ROOT=$(systemctl cat "$unit" 2>/dev/null \
            | sed -n 's/^Environment=AIRACE_SOURCE_ROOT=//p' | head -n1 || true)
        [ -n "${ROOT:-}" ] && break
    done
fi
[ -n "${ROOT:-}" ] || ROOT=/home/ysc/airace_p6_onboard/source
ROOT="${ROOT%/}"
[ -d "$ROOT/lite2_sim/hardware" ] || { echo "not a deployment root: $ROOT" >&2; exit 2; }
[ -n "$DEPLOY_USER" ] || DEPLOY_USER=$(stat -c %U "$ROOT")
USER_HOME=$(getent passwd "$DEPLOY_USER" | cut -d: -f6 || true)
[ -n "${USER_HOME:-}" ] || USER_HOME=/home/$DEPLOY_USER
CONTROL_SOCKET="$USER_HOME/.local/state/airace/onboard-control.sock"
OWNER_FILE="${AIRACE_CONTROL_OWNER_FILE:-$USER_HOME/.local/state/airace/control_owner.json}"

render() {
    sed -e "s|@DEPLOY_ROOT@|$ROOT|g" \
        -e "s|@DEPLOY_USER@|$DEPLOY_USER|g" \
        -e "s|@DEPLOY_HOME@|$USER_HOME|g" \
        -e "s|@CONTROL_SOCKET@|$CONTROL_SOCKET|g" \
        -e "s|@LITE2_PYTHON@|$VENV|g" "$1"
}

# The onboard runtime needs Python 3.10 with fastapi/uvicorn; ROS Melodic's
# system Python 3.6 stays untouched for the vendor bridge.
VENV="${LITE2_PYTHON:-}"
if [ -n "$VENV" ]; then
    [ -x "$VENV" ] || { echo "LITE2_PYTHON not executable: $VENV" >&2; exit 2; }
fi
if [ -z "$VENV" ]; then
    for candidate in "$USER_HOME/airace_p6_onboard/venv/bin/python3.10" \
                     "$ROOT/.venv-onboard/bin/python3.10" /usr/bin/python3.10 /usr/bin/python3; do
        if [ -x "$candidate" ] && "$candidate" -c 'import fastapi, uvicorn' >/dev/null 2>&1; then
            VENV="$candidate"
            break
        fi
    done
fi
[ -n "$VENV" ] || {
    echo "no python with fastapi/uvicorn found; install lite2_sim/requirements-onboard-lock.txt first" >&2
    exit 2
}

if [ -n "$RENDER_DIR" ]; then
    mkdir -p "$RENDER_DIR"
    render "$ROOT/lite2_sim/hardware/airace-vendor-bridge.service" > "$RENDER_DIR/airace-vendor-bridge.service"
    for unit in airace-nav-stack airace-web-console airace-vendor-perception-off; do
        render "$ROOT/deploy/lite2_autostart/$unit.service" > "$RENDER_DIR/$unit.service"
    done
    exit 0
fi

# Enabling the onboard lease is an explicit handoff from the Host controller.
# Convert only the normal Host state; preserve estop and remote-takeover
# latches across repeat installations.
install -d -m 0700 "$(dirname "$OWNER_FILE")"
chown "$DEPLOY_USER:$DEPLOY_USER" "$(dirname "$OWNER_FILE")"
chmod 0700 "$(dirname "$OWNER_FILE")"
if [ ! -f "$OWNER_FILE" ] || grep -q '"mode"[[:space:]]*:[[:space:]]*"host"' "$OWNER_FILE"; then
    tmp_owner="${OWNER_FILE}.tmp.$$"
    printf '%s\n' '{"mode": "release"}' > "$tmp_owner"
    chown "$DEPLOY_USER:$DEPLOY_USER" "$tmp_owner"
    chmod 0600 "$tmp_owner"
    mv -f "$tmp_owner" "$OWNER_FILE"
    chown "$DEPLOY_USER:$DEPLOY_USER" "$OWNER_FILE"
    chmod 0600 "$OWNER_FILE"
fi

# One random token per robot; keep it across re-installs so the desktop shortcut
# stays valid. systemd reads the file as root before dropping privileges.
install -d -m 0750 /etc/airace
if [ -s "$TOKEN_FILE" ]; then
    echo "web.env already present; token unchanged"
else
    token=$(openssl rand -hex 16 2>/dev/null || head -c 16 /dev/urandom | od -An -tx1 | tr -d ' \n')
    printf 'LITE2_WEB_TOKEN=%s\nLITE2_WEB_ALLOWED_ORIGINS=http://192.168.1.103:8720\n' "$token" > "$TOKEN_FILE"
    chown root:root "$TOKEN_FILE"
    chmod 0600 "$TOKEN_FILE"
    echo "ONBOARD_TOKEN=$token"
fi

install -d /etc/systemd/system
bridge_active=0
systemctl is-active --quiet airace-vendor-bridge.service && bridge_active=1 || true
if [ -f "$BRIDGE_UNIT" ]; then
    echo "vendor bridge already installed (active=$bridge_active); leaving it running"
    systemctl enable airace-vendor-bridge.service >/dev/null 2>&1 || true
else
    render "$ROOT/lite2_sim/hardware/airace-vendor-bridge.service" > "$BRIDGE_UNIT"
    systemctl daemon-reload
    systemctl enable airace-vendor-bridge.service
    systemctl start airace-vendor-bridge.service
    bridge_active=1
    echo "vendor bridge installed and started"
fi

if [ -f "$DROPIN" ] \
        && grep -q "AIRACE_ONBOARD_CONTROL_SOCKET=$CONTROL_SOCKET" "$DROPIN" \
        && grep -q "AIRACE_ONBOARD_DEPTH_TOPIC=$DEPTH_TOPIC" "$DROPIN" \
        && grep -q "AIRACE_OBSTACLE_GATE=0" "$DROPIN" \
        && grep -q "ExecStartPre=-/bin/rm -f $CONTROL_SOCKET" "$DROPIN"; then
    echo "bridge drop-in already current"
else
    install -d -m 0755 "$DROPIN_DIR"
    cat > "$DROPIN" <<EOF
[Service]
Environment=AIRACE_ONBOARD_CONTROL_SOCKET=$CONTROL_SOCKET
Environment=AIRACE_ONBOARD_DEPTH_TOPIC=$DEPTH_TOPIC
Environment=AIRACE_OBSTACLE_GATE=0
ExecStartPre=-/bin/rm -f $CONTROL_SOCKET
EOF
    chmod 0644 "$DROPIN"
    echo "bridge drop-in written (control socket + depth topic + stale-socket cleanup)"
    if [ "$bridge_active" = 1 ]; then
        rm -f "$CONTROL_SOCKET"
        systemctl daemon-reload
        systemctl restart airace-vendor-bridge.service
        echo "vendor bridge restarted once to load the drop-in"
    fi
fi

# Vendor perception (video streaming + people tracking) costs CPU and is not
# part of the onboard navigation path; stop it at boot but keep the app command
# channel (dispatch + bridge_server). Runs as root in its own oneshot unit.
render "$ROOT/deploy/lite2_autostart/airace-vendor-perception-off.service" \
    > /etc/systemd/system/airace-vendor-perception-off.service
chmod +x "$ROOT/deploy/lite2_autostart/stop_vendor_perception.sh"
systemctl daemon-reload
systemctl enable airace-vendor-perception-off.service
systemctl restart --no-block airace-vendor-perception-off.service \
    || echo "WARN: vendor perception unit failed to start"

# The navigation/ingress template units duplicate what nav-stack already owns.
for unit in airace-onboard-ingress.service airace-onboard-navigation.service; do
    if [ -f "/etc/systemd/system/$unit" ]; then
        systemctl disable --now "$unit" >/dev/null 2>&1 || true
        rm -f "/etc/systemd/system/$unit"
        echo "removed duplicate unit: $unit"
    fi
done

render "$ROOT/deploy/lite2_autostart/airace-nav-stack.service" > /etc/systemd/system/airace-nav-stack.service
render "$ROOT/deploy/lite2_autostart/airace-web-console.service" > /etc/systemd/system/airace-web-console.service
chmod +x "$ROOT"/deploy/lite2_autostart/*.sh "$ROOT"/lite2_sim/hardware/*.sh
systemctl daemon-reload
systemctl enable airace-nav-stack.service airace-web-console.service

if ss -lntp 2>/dev/null | grep -q ':8720 '; then
    echo "WARNING: port 8720 already in use before start:" >&2
    ss -lntp 2>/dev/null | grep ':8720 ' >&2 || true
fi
systemctl restart airace-nav-stack.service
systemctl restart airace-web-console.service
for unit in airace-vendor-bridge.service airace-nav-stack.service airace-web-console.service; do
    systemctl is-active --quiet "$unit"
done
systemctl --no-pager --full status airace-vendor-bridge.service airace-nav-stack.service airace-web-console.service airace-vendor-perception-off.service || true