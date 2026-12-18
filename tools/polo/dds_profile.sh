#!/usr/bin/env bash
# Source only in --network none Polo launchers with private IPC.
case "${SALUS_POLO_DDS:-cyclone}" in
    cyclone)
        polo_dds_args=(-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
            -e CYCLONEDDS_URI=file:///ros2_ws/tools/polo/cyclone_loopback.xml)
        ;;
    udp|udp4m|shm)
        polo_dds_args=(-e RMW_IMPLEMENTATION=rmw_fastrtps_cpp
            -e "FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_ws/tools/polo/fastdds_${SALUS_POLO_DDS}.xml")
        ;;
    *) echo "SALUS_POLO_DDS debe ser cyclone, udp, udp4m o shm" >&2; exit 2 ;;
esac

# Update the disposable world only. Never write the private input profile.
polo_set_trial_speed() {
    local world=$1 factor=${2:-${SALUS_POLO_SPEED:-2}}
    case "$factor" in 1|1.5|2) ;; *) echo "Velocidad de Polo inválida: $factor" >&2; return 2;; esac
    sed -i -E "s@<real_time_factor>[^<]*</real_time_factor>@<real_time_factor>$factor</real_time_factor>@" "$world"
    grep -Fq "<real_time_factor>$factor</real_time_factor>" "$world" || {
        echo "El mundo de Polo no contiene real_time_factor" >&2
        return 1
    }
}
