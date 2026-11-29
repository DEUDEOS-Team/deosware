#!/usr/bin/env bash
# DEOS Pre-Flight Hardware & Workspace Check

LOG_DIR="/ros2_ws/logs/startup"
mkdir -p "$LOG_DIR"
LOG_FILE="$LOG_DIR/$(date +%Y-%m-%d_%H-%M-%S).log"

PASS=0
FAIL=0

log() {
    local level="$1"
    local msg="$2"
    local ts
    ts=$(date '+%Y-%m-%d %H:%M:%S.000')
    printf '%s | %-8s | %s\n' "$ts" "$level" "$msg" | tee -a "$LOG_FILE"
}

check_ok() {
    log "INFO" "OK: $1"
    ((PASS++)) || true
}

check_fail() {
    log "ERROR" "FAIL: $1"
    ((FAIL++)) || true
}

check_warn() {
    log "WARNING" "WARN: $1"
}

log "INFO" "========================================="
log "INFO" "DEOS Autoware Pre-Flight Check"
log "INFO" "Tarih: $(date '+%Y-%m-%d %H:%M:%S %Z')"
log "INFO" "========================================="

if [ -e /dev/hailo0 ]; then
    check_ok "Hailo-8 AI HAT (/dev/hailo0)"
else
    check_fail "Hailo-8 AI HAT bulunamadi (/dev/hailo0 yok)"
fi

if ls /dev/bus/usb 2>/dev/null | grep -q .; then
    check_ok "USB bus erisilebilir (RealSense D415)"
else
    check_fail "USB bus erisilemiyor"
fi

if [ -e /dev/ttyUSB0 ]; then
    check_ok "GNSS alicisi (/dev/ttyUSB0)"
else
    check_warn "GNSS (/dev/ttyUSB0) bulunamadi"
fi

if [ -f /ros2_ws/install/setup.bash ]; then
    check_ok "ROS 2 workspace derlenmis (/ros2_ws/install/setup.bash)"
else
    check_fail "ROS 2 workspace derlenmemis"
fi

LAUNCH_PKG=$(find /ros2_ws/install -name "deos_system.launch.py" 2>/dev/null | head -1)
if [ -n "$LAUNCH_PKG" ]; then
    check_ok "deos_bringup/deos_system.launch.py hazir"
else
    check_fail "deos_system.launch.py bulunamadi"
fi

if [ "${RMW_IMPLEMENTATION:-}" = "rmw_cyclonedds_cpp" ]; then
    check_ok "RMW: rmw_cyclonedds_cpp (CYCLONEDDS_URI=${CYCLONEDDS_URI:-tanimsiz})"
else
    check_warn "RMW=${RMW_IMPLEMENTATION:-varsayilan} — rmw_cyclonedds_cpp olmali!"
fi

if [ -f /ros2_ws/models/detection.hef ]; then
    check_ok "Model mevcut: /ros2_ws/models/detection.hef"
else
    check_warn "detection.hef bulunamadi"
fi

if [ -f /ros2_ws/models/lane_seg.hef ]; then
    check_ok "Model mevcut: /ros2_ws/models/lane_seg.hef"
else
    check_warn "lane_seg.hef bulunamadi"
fi

log "INFO" "-----------------------------------------"
if [ "$FAIL" -eq 0 ]; then
    log "INFO" "SONUC: Tum kritik kontroller gecti ($PASS basarili)"
else
    log "WARNING" "SONUC: $PASS gecti, $FAIL kritik eksik var"
fi
log "INFO" "========================================="
