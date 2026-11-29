#!/usr/bin/env bash
# Installs systemd autostart units for DEOS Autonomy + Health Watchdog + Web Log Viewer
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Root gerekli: sudo bash $0 [/opt/deos]" >&2
    exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="${1:-$(cd "$SCRIPT_DIR/../.." && pwd)}"

for unit in deos-bringup.service deos-health.service deos-log-viewer.service; do
    sed "s|/opt/deos|${REPO_ROOT}|g" "$REPO_ROOT/ops/systemd/$unit" > "/etc/systemd/system/$unit"
done

systemctl daemon-reload
systemctl enable deos-bringup.service deos-health.service deos-log-viewer.service
echo "[deos] Systemd servisleri kuruldu (REPO_ROOT=$REPO_ROOT)."
