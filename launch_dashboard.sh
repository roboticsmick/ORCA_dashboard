#!/usr/bin/env bash
# ORCA Dashboard Launcher
#
# Starts the dashboard in a detached screen session then attaches to it.
# If the session already exists, reattaches without restarting.
#
# Usage:
#   bash launch_dashboard.sh                          # uses config.yaml
#   bash launch_dashboard.sh configs/orca_asv.yaml   # specific config
#
# Controls (once attached):
#   q           Quit dashboard
#   Ctrl+A D    Detach (leave running in background)
#
# Reattach after detach:
#   screen -r orca-dashboard
#   — or —
#   bash launch_dashboard.sh   (safe to re-run, won't duplicate the session)

set -euo pipefail

SESSION="orca-dashboard"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG="${1:-${SCRIPT_DIR}/config.yaml}"

if ! command -v screen &>/dev/null; then
    echo "ERROR: 'screen' not found. Install with: sudo apt install screen"
    exit 1
fi

if ! command -v python3 &>/dev/null; then
    echo "ERROR: python3 not found."
    exit 1
fi

if [ ! -f "${CONFIG}" ]; then
    echo "ERROR: Config file not found: ${CONFIG}"
    echo "Available configs:"
    ls "${SCRIPT_DIR}/configs/"*.yaml 2>/dev/null || echo "  (none found)"
    exit 1
fi

if screen -list 2>/dev/null | grep -q "\.${SESSION}"; then
    echo "Dashboard already running — reattaching..."
else
    echo "Starting ORCA dashboard: ${CONFIG}"
    screen -dmS "${SESSION}" bash -c \
        "python3 '${SCRIPT_DIR}/orca_dashboard.py' --config '${CONFIG}'; \
         echo 'Dashboard exited. Press Enter to close.'; read"
    sleep 0.5
    if ! screen -list 2>/dev/null | grep -q "\.${SESSION}"; then
        echo "ERROR: Dashboard failed to start. Check that ROS2 is sourced:"
        echo "  source /opt/ros/jazzy/setup.bash"
        echo "  source ~/your_ws/install/setup.bash"
        exit 1
    fi
fi

screen -r "${SESSION}"
