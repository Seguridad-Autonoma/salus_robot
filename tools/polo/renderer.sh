#!/usr/bin/env bash
# Host-side helper for the isolated x86_64 Polo containers.
polo_probe_nvidia() {
    local image=$1 probe lib version file device vendor render=""
    probe=$(realpath "$(dirname "${BASH_SOURCE[0]}")/egl_probe.cpp") || return 1
    lib=/usr/lib/x86_64-linux-gnu
    vendor=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
    [[ -r $vendor && -r $lib/libEGL_nvidia.so.0 ]] || return 1
    version=$(realpath -e "$lib/libEGL_nvidia.so.0") || return 1
    version=${version##*libEGL_nvidia.so.}
    [[ $version =~ ^[0-9]+(\.[0-9]+)+$ ]] || return 1
    for device in /sys/class/drm/renderD*; do
        if [[ -r $device/device/vendor && $(<"$device/device/vendor") == 0x10de ]]; then
            render=/dev/dri/${device##*/}
            break
        fi
    done
    candidate=(-v "$vendor:$vendor:ro")
    for device in /dev/nvidia0 /dev/nvidiactl /dev/nvidia-modeset "$render"; do
        [[ -c $device ]] || return 1
        candidate+=("--device=$device")
    done
    for file in libEGL_nvidia.so.0 libGLX_nvidia.so.0 libnvidia-{glsi,eglcore,glcore,gpucomp,tls}.so."$version"; do
        [[ -r $lib/$file ]] || return 1
        candidate+=(-v "$(realpath "$lib/$file"):$lib/$file:ro")
    done
    timeout 20 docker run --rm --network none "${candidate[@]}" \
        -e "__EGL_VENDOR_LIBRARY_FILENAMES=$vendor" -v "$probe:/probe.cpp:ro" "$image" \
        bash -ec 'g++ /probe.cpp -o /tmp/check-egl -lEGL -lGL && /tmp/check-egl'
}

polo_select_renderer() {
    local mode=${SALUS_POLO_RENDERER:-auto}
    local -a candidate=()
    case "$mode" in
        auto|nvidia)
            if polo_probe_nvidia "$1"; then
                polo_render_args=("${candidate[@]}" -e SALUS_POLO_RENDERER=nvidia)
                return 0
            fi
            if [[ $mode == nvidia ]]; then
                echo "No se pudo iniciar NVIDIA EGL en la imagen de Polo." >&2
                return 1
            fi ;;
        cpu) ;;
        *) echo "SALUS_POLO_RENDERER debe ser auto, nvidia o cpu." >&2; return 2 ;;
    esac
    echo "Polo usa llvmpipe con dos hilos." >&2
    polo_render_args=(-e SALUS_POLO_RENDERER=cpu -e LIBGL_ALWAYS_SOFTWARE=1 -e LP_NUM_THREADS=2)
}
