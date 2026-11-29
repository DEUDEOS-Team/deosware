#!/usr/bin/env bash
# DEOS Dual-Subnet Ethernet Configurator (Non-Destructive)
# Adds BOTH static IPv4 subnets onto the Raspberry Pi Ethernet interface WITHOUT flushing:
#   1) SICK Multiscan165 LiDAR subnet : 192.168.0.10/24  (LiDAR IP : 192.168.0.1)
#   2) Main STM32 UDP Bridge subnet   : 192.168.1.20/24  (STM32 IP : 192.168.1.10)
#
# Usage:
#   sudo bash ops/scripts/configure_ethernet_networks.sh [eth0] [192.168.0.10] [192.168.1.20]
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Bu script root olarak calistirilmali: sudo bash $0" >&2
    exit 1
fi

IFACE="${1:-eth0}"
PI_LIDAR_IP="${2:-192.168.0.10}"
PI_STM32_IP="${3:-192.168.1.20}"
LIDAR_IP="192.168.0.1"
STM32_IP="192.168.1.10"

echo ">>> DEOS Dual-Subnet Ethernet Yapilandirmasi ($IFACE)"
ip link set "$IFACE" up

add_cidr_if_missing() {
    local cidr="$1"
    if ip -4 addr show dev "$IFACE" | grep -qF "$cidr"; then
        echo "  [OK] $cidr zaten $IFACE uzerinde tanimli"
    else
        ip addr add "$cidr" dev "$IFACE"
        echo "  [+] $cidr $IFACE arayuzune eklendi"
    fi
}

add_cidr_if_missing "${PI_LIDAR_IP}/24"
add_cidr_if_missing "${PI_STM32_IP}/24"

echo ">>> Baglanti Dogrulamasi:"
if ping -c 1 -W 1 "$LIDAR_IP" &>/dev/null; then
    echo "  [OK] SICK Multiscan165 LiDAR ($LIDAR_IP) erisilebilir."
else
    echo "  [WARN] LiDAR ($LIDAR_IP) yanit vermedi (kablo/switch kontrol edin)."
fi

if ping -c 1 -W 1 "$STM32_IP" &>/dev/null; then
    echo "  [OK] Main STM32 VCU ($STM32_IP) erisilebilir."
else
    echo "  [WARN] Main STM32 VCU ($STM32_IP) yanit vermedi (kablo/guc kontrol edin)."
fi
