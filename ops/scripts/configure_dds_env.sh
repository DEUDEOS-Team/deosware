#!/usr/bin/env bash
# DEOS DDS Environment: CycloneDDS + optional Iceoryx shared memory (iox-roudi).
# Usage:
#   source /ros2_ws/ops/scripts/configure_dds_env.sh

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
DEOS_DDS_SHM="${DEOS_DDS_SHM:-0}"
DEOS_DDS_CONFIG_DIR="${DEOS_DDS_CONFIG_DIR:-/ros2_ws/config/dds}"
DEOS_ROUDI_LOG="${DEOS_ROUDI_LOG:-/ros2_ws/logs/roudi.log}"

_deos_dds_log() { printf '[deos-dds] %s\n' "$*"; }

_deos_roudi_running() {
    pgrep -x iox-roudi >/dev/null 2>&1
}

_deos_start_roudi() {
    if _deos_roudi_running; then
        _deos_dds_log "iox-roudi zaten calisiyor"
        return 0
    fi
    if ! command -v iox-roudi >/dev/null 2>&1; then
        _deos_dds_log "WARNING: iox-roudi bulunamadi"
        return 1
    fi
    mkdir -p "$(dirname "$DEOS_ROUDI_LOG")"
    _deos_dds_log "iox-roudi baslatiliyor (config: $DEOS_DDS_CONFIG_DIR/roudi.toml)"
    nohup iox-roudi -c "$DEOS_DDS_CONFIG_DIR/roudi.toml" >"$DEOS_ROUDI_LOG" 2>&1 &
    for _ in $(seq 1 50); do
        if _deos_roudi_running && grep -q "RouDi is ready for clients" "$DEOS_ROUDI_LOG" 2>/dev/null; then
            _deos_dds_log "iox-roudi hazir"
            return 0
        fi
        sleep 0.1
    done
    _deos_dds_log "WARNING: iox-roudi 5 s icinde hazir olmadi, log: $DEOS_ROUDI_LOG"
    return 1
}

if [ "$RMW_IMPLEMENTATION" = "rmw_cyclonedds_cpp" ]; then
    if [ "$DEOS_DDS_SHM" = "1" ] && _deos_start_roudi; then
        export CYCLONEDDS_URI="file://$DEOS_DDS_CONFIG_DIR/cyclonedds_shm.xml"
    else
        [ "$DEOS_DDS_SHM" = "1" ] && _deos_dds_log "WARNING: SHM devre disi, UDP profiline dusuluyor"
        export CYCLONEDDS_URI="file://$DEOS_DDS_CONFIG_DIR/cyclonedds.xml"
    fi
    _deos_dds_log "RMW=$RMW_IMPLEMENTATION CYCLONEDDS_URI=$CYCLONEDDS_URI"
else
    _deos_dds_log "RMW=$RMW_IMPLEMENTATION"
fi
