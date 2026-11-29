#!/usr/bin/env bash
# DEOS Host Kernel UDP/RTPS Buffer Tuning for CycloneDDS + PointCloud2 + STM32 UDP Bridge
# Run on Raspberry Pi host:
#   sudo bash ops/scripts/configure_host_sysctl.sh
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Bu script root olarak calistirilmali: sudo bash $0" >&2
    exit 1
fi

CONF=/etc/sysctl.d/60-deos-dds.conf
cat >"$CONF" <<'EOF'
# DEOS CycloneDDS & STM32 UDP Bridge kernel socket buffers
net.core.rmem_max=33554432
net.core.wmem_max=33554432
net.core.rmem_default=4194304
net.core.wmem_default=4194304
# IPv4 fragmentation reassembly budget for large RTPS / LiDAR frames
net.ipv4.ipfrag_high_thresh=134217728
net.ipv4.ipfrag_time=3
EOF

sysctl --system >/dev/null
echo "[deos] $CONF yazildi ve uygulandi:"
sysctl net.core.rmem_max net.core.wmem_max net.ipv4.ipfrag_high_thresh
