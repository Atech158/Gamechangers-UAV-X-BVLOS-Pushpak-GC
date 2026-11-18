#!/usr/bin/env bash
# ==============================================================================
# UAV-X Diagnostic Report Generator
# Consolidates environment, display, process, network, and error logs into Markdown
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
LOGS_DIR="$PROJECT_ROOT/logs"
REPORT_FILE="$LOGS_DIR/latest_diagnostic_report.md"

mkdir -p "$LOGS_DIR"

ACTIVE_DISPLAY=$(who | grep -o ':[0-9]*' | head -n 1)
export DISPLAY="${DISPLAY:-${ACTIVE_DISPLAY:-:10.0}}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-3.3}"
export QT_X11_NO_MITSHM="${QT_X11_NO_MITSHM:-1}"
export GALLIUM_DRIVER="${GALLIUM_DRIVER:-llvmpipe}"
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH}"
TARGET_DISPLAY="$DISPLAY"

echo "Generating diagnostic report to $REPORT_FILE..."

{
    echo "# UAV-X Simulation Diagnostic Report"
    echo ""
    echo "**Generated At:** \`$TIMESTAMP\`"
    echo ""
    echo "---"
    echo ""
    echo "## 1. Environment & Rendering Variables"
    echo ""
    echo "| Variable | Value |"
    echo "| :--- | :--- |"
    echo "| \`DISPLAY\` | \`${DISPLAY:-<unset>}\` |"
    echo "| \`LIBGL_ALWAYS_SOFTWARE\` | \`${LIBGL_ALWAYS_SOFTWARE:-<unset>}\` |"
    echo "| \`MESA_GL_VERSION_OVERRIDE\` | \`${MESA_GL_VERSION_OVERRIDE:-<unset>}\` |"
    echo "| \`QT_X11_NO_MITSHM\` | \`${QT_X11_NO_MITSHM:-<unset>}\` |"
    echo "| \`LD_LIBRARY_PATH\` | \`${LD_LIBRARY_PATH:-<unset>}\` |"
    echo "| \`GZ_SIM_RESOURCE_PATH\` | \`${GZ_SIM_RESOURCE_PATH:-<unset>}\` |"
    echo "| \`GZ_SIM_SYSTEM_PLUGIN_PATH\` | \`${GZ_SIM_SYSTEM_PLUGIN_PATH:-<unset>}\` |"
    echo ""
    echo "---"
    echo ""
    echo "## 2. X11 & Remote Display Status"
    echo ""
    echo "### X11 Server Check (\`$TARGET_DISPLAY\`)"
    echo "\`\`\`text"
    if xdpyinfo -display "$TARGET_DISPLAY" >/tmp/xdpyinfo_diag.tmp 2>&1; then
        grep -E "dimensions:|resolution:|vendor string:" /tmp/xdpyinfo_diag.tmp || cat /tmp/xdpyinfo_diag.tmp | head -n 10
    else
        echo "FAIL: Cannot connect to X11 display $TARGET_DISPLAY"
        cat /tmp/xdpyinfo_diag.tmp 2>/dev/null || true
    fi
    rm -f /tmp/xdpyinfo_diag.tmp
    echo "\`\`\`"
    echo ""
    echo "### XRDP Services Status"
    echo "\`\`\`text"
    systemctl status xrdp xrdp-sesman --no-pager 2>/dev/null | grep -E "Loaded:|Active:|Main PID:" || echo "XRDP service query failed."
    echo "\`\`\`"
    echo ""
    echo "---"
    echo ""
    echo "## 3. Network & Port Bindings"
    echo ""
    echo "### Listening Ports (XRDP, X11, MAVLink)"
    echo "\`\`\`text"
    ss -tulpn 2>/dev/null | grep -E "3389|6010|1454[0-9]|14550|5004[0-9]" || echo "No matching listening sockets found."
    echo "\`\`\`"
    echo ""
    echo "---"
    echo ""
    echo "## 4. Active Processes"
    echo ""
    echo "### PX4 SITL Processes"
    echo "\`\`\`text"
    pgrep -la px4 || echo "No active px4 processes."
    echo "\`\`\`"
    echo ""
    echo "### Gazebo Sim Processes"
    echo "\`\`\`text"
    pgrep -la gz || echo "No active gz processes."
    echo "\`\`\`"
    echo ""
    echo "---"
    echo ""
    echo "## 5. Log Files & Error Extractions"
    echo ""

    for logfile in "$LOGS_DIR"/*.log; do
        if [ -f "$logfile" ]; then
            BASENAME=$(basename "$logfile")
            LINE_COUNT=$(wc -l < "$logfile" 2>/dev/null || echo 0)
            echo "### \`$BASENAME\` ($LINE_COUNT lines)"
            echo ""
            
            # Extract warnings, errors, and fatal lines
            ERRORS=$(grep -i -E "error|exception|fail|fatal|segfault|undefined symbol" "$logfile" 2>/dev/null || true)
            if [ -n "$ERRORS" ]; then
                echo "**Detected Error / Warning Patterns:**"
                echo "\`\`\`text"
                echo "$ERRORS" | tail -n 25
                echo "\`\`\`"
            else
                echo "_No explicit errors or exceptions found._"
            fi
            
            echo ""
            echo "<details><summary>Tail of $BASENAME (Last 20 lines)</summary>"
            echo ""
            echo "\`\`\`text"
            tail -n 20 "$logfile" 2>/dev/null || echo "<empty>"
            echo "\`\`\`"
            echo "</details>"
            echo ""
        fi
    done

    echo "---"
    echo ""
    echo "## 6. Diagnostic Summary & Health Verdict"
    echo ""
    
    PX4_COUNT=$(pgrep -c px4 2>/dev/null || echo 0)
    GZ_COUNT=$(pgrep -c gz 2>/dev/null || echo 0)
    XRDP_OK=$(systemctl is-active xrdp 2>/dev/null || echo "inactive")
    DISPLAY_OK=$(xdpyinfo -display "$TARGET_DISPLAY" >/dev/null 2>&1 && echo "CONNECTED" || echo "UNAVAILABLE")
    
    echo "- **Display Server ($TARGET_DISPLAY)**: \`$DISPLAY_OK\`"
    echo "- **XRDP Service**: \`$XRDP_OK\`"
    echo "- **PX4 SITL Processes**: \`$PX4_COUNT active\`"
    echo "- **Gazebo Processes**: \`$GZ_COUNT active\`"
    
    if [ "$DISPLAY_OK" = "CONNECTED" ] && [ "$XRDP_OK" = "active" ]; then
        echo "- **Verdict**: Remote display pipeline is healthy."
    else
        echo "- **Verdict**: Display or XRDP service needs attention."
    fi

} > "$REPORT_FILE"

echo "Diagnostic report generated successfully at: $REPORT_FILE"
