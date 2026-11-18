#!/usr/bin/env bash
# ==============================================================================
# UAV-X DisplayWire: Virtual Display & Remote Access Pipeline Initializer
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
LOGS_DIR="$PROJECT_ROOT/logs"
mkdir -p "$LOGS_DIR"
LOG_FILE="$LOGS_DIR/displaywire.log"

exec > >(tee -a "$LOG_FILE") 2>&1

TARGET_DISPLAY="${1:-${DISPLAY:-:11.0}}"
DISPLAY_NUM="${TARGET_DISPLAY#:}"
DISPLAY_NUM="${DISPLAY_NUM%.*}"

# 1. Display & Authority Configuration
export DISPLAY="$TARGET_DISPLAY"
export XAUTHORITY="/home/azureuser/.Xauthority"
export XDG_RUNTIME_DIR="/run/user/$(id -u)"
mkdir -p "$XDG_RUNTIME_DIR" && chmod 700 "$XDG_RUNTIME_DIR" 2>/dev/null || true
export QT_X11_NO_MITSHM=1
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"

echo "=========================================================="
echo " [$(date -u '+%Y-%m-%dT%H:%M:%SZ')] UAV-X DisplayWire Initializer"
echo " Target Display: $DISPLAY"
echo " XAUTHORITY:    $XAUTHORITY"
echo "=========================================================="

# 2. Ensure XRDP & Xorg display permissions are configured
if [ -f "/etc/X11/Xwrapper.config" ]; then
    if ! grep -q "allowed_users=anybody" /etc/X11/Xwrapper.config; then
        echo "[DisplayWire] Updating /etc/X11/Xwrapper.config to allow non-console X sessions..."
        echo "allowed_users=anybody" | sudo tee /etc/X11/Xwrapper.config >/dev/null 2>&1 || true
    fi
fi

# 3. Ensure XRDP and XRDP session manager services are started
echo "[DisplayWire] Verifying XRDP & remote desktop services..."
sudo systemctl enable --now xrdp xrdp-sesman 2>/dev/null || true
if ! systemctl is-active --quiet xrdp || ! systemctl is-active --quiet xrdp-sesman; then
    echo "[DisplayWire] Restarting XRDP daemon..."
    sudo systemctl restart xrdp xrdp-sesman 2>/dev/null || true
fi

# 4. Check display connectivity
XRDP_STATUS=$(systemctl is-active xrdp 2>/dev/null || echo "inactive")
SESMAN_STATUS=$(systemctl is-active xrdp-sesman 2>/dev/null || echo "inactive")
XRDP_PORT_ACTIVE=$(ss -tulpn 2>/dev/null | grep -q ":3389 " && echo "LISTENING" || echo "NOT LISTENING")

echo "[DisplayWire] XRDP Daemon Status:        $XRDP_STATUS"
echo "[DisplayWire] Session Manager Status:    $SESMAN_STATUS"
echo "[DisplayWire] RDP Port (3389):           $XRDP_PORT_ACTIVE"

if xdpyinfo -display "$DISPLAY" >/dev/null 2>&1; then
    DIMENSIONS=$(xdpyinfo -display "$DISPLAY" | grep "dimensions:" | awk '{print $2}')
    echo "[DisplayWire] Desktop Display ($DISPLAY): ACTIVE ($DIMENSIONS)"
else
    echo "[DisplayWire] Info: Display $DISPLAY not currently initialized or listening."
fi
echo "=========================================================="
