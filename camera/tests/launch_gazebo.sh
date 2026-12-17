#!/usr/bin/env bash
# Keep render-backend diagnostics independent of vehicle/sensor settings.
set -euo pipefail
world="${1:?missing SDF path}"
gui="${TT02_GUI:-1}"
mode="${TT02_GZ_RENDER_MODE:-default}"
case "$gui" in 0|1) ;; *) echo 'TT02_GUI must be 0 or 1' >&2;exit 2;; esac
case "$mode" in
  default)
    echo "GAZEBO_RENDER_MODE_REQUESTED default gui=$gui"
    if [[ "$gui" == 0 ]]; then exec gz sim -s -r "$world"; fi
    exec gz sim -r "$world"
    ;;
  egl|egl-nvidia)
    [[ "$gui" == 0 ]] || { echo 'EGL rendering requires TT02_GUI=0' >&2;exit 2; }
    if [[ "$mode" == egl ]]; then
        echo "GAZEBO_RENDER_MODE_REQUESTED egl (vendor auto or inherited)"
        exec env DISPLAY= gz sim -v 4 -s -r --headless-rendering "$world"
    fi
    # Restrict EGL vendor enumeration for this Gazebo subprocess only.
    vendor="${TT02_EGL_VENDOR_JSON:-}"
    if [[ -z "$vendor" ]]; then
        for candidate in /usr/share/glvnd/egl_vendor.d/10_nvidia.json /etc/glvnd/egl_vendor.d/10_nvidia.json; do
            if [[ -r "$candidate" ]]; then vendor="$candidate";break;fi
        done
    fi
    [[ -n "$vendor" && -r "$vendor" ]] && grep -qi 'libEGL_nvidia' "$vendor" || {
        echo 'NVIDIA EGL vendor JSON not found; use TT02_EGL_VENDOR_JSON or TT02_GZ_RENDER_MODE=egl' >&2;exit 2;
    }
    echo "GAZEBO_RENDER_MODE_REQUESTED egl-nvidia vendor=$vendor"
    exec env DISPLAY= "__EGL_VENDOR_LIBRARY_FILENAMES=$vendor" gz sim -v 4 -s -r --headless-rendering "$world"
    ;;
  *) echo 'TT02_GZ_RENDER_MODE must be default, egl or egl-nvidia' >&2;exit 2;;
esac
