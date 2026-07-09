#!/usr/bin/env bash
#
# Launch the barrett-ros2-pkg development container with access to the host's
# X display (and GPU, if available), so GUI tools like rviz2 and
# joint_state_publisher_gui can open windows on your desktop.
#
# >>> Run this ON THE HOST, not inside the container. <<<
#
# Usage:
#   ./docker-run.sh [IMAGE] [-- COMMAND ...]
#
# Examples:
#   ./docker-run.sh                                  # start a shell in the default image
#   ./docker-run.sh barrett-ros2:jazzy               # pick the image explicitly
#   ./docker-run.sh -- ros2 launch wam_sim wam_sim.launch.py dof:=4
#
# Environment overrides:
#   IMAGE      Docker image to run          (default: barrett-ros2:jazzy)
#   CONTAINER  Container name               (default: barrett-ros2)
#   WS_MOUNT   Path for the repo inside the container
#                                           (default: /home/robot/code/barrett-ros2-pkg)
set -euo pipefail

IMAGE="${IMAGE:-barrett-ros2:jazzy}"
CONTAINER="${CONTAINER:-barrett-ros2}"
WS_MOUNT="${WS_MOUNT:-/home/robot/code/barrett-ros2-pkg}"

# Host path to this repo = the directory containing this script.
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# --- Parse args: optional image, then optional "-- COMMAND ..." ---
if [[ "${1:-}" != "" && "${1:-}" != "--" ]]; then
    IMAGE="$1"; shift
fi
[[ "${1:-}" == "--" ]] && shift
CMD=("$@")
[[ ${#CMD[@]} -eq 0 ]] && CMD=(bash)

# --- X11 display access ---
if [[ -z "${DISPLAY:-}" ]]; then
    echo "WARNING: DISPLAY is not set on the host; GUI apps (rviz2) will not open." >&2
fi
# Allow the local container (root) to connect to the host X server.
if command -v xhost >/dev/null 2>&1; then
    xhost +local:root >/dev/null || true
else
    echo "WARNING: 'xhost' not found. Install it with: sudo apt install x11-xserver-utils" >&2
fi

X11_ARGS=(
    -e "DISPLAY=${DISPLAY:-}"
    -e QT_X11_NO_MITSHM=1                       # avoids an rviz2/Qt BadAccess over the shared socket
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw
)
# Forward the X auth cookie if one is in use (needed when xhost alone is not enough).
if [[ -n "${XAUTHORITY:-}" && -f "${XAUTHORITY}" ]]; then
    X11_ARGS+=( -e "XAUTHORITY=${XAUTHORITY}" -v "${XAUTHORITY}:${XAUTHORITY}:ro" )
fi

# --- GPU access (auto-detect) ---
GPU_ARGS=()
if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi >/dev/null 2>&1; then
    echo "GPU: NVIDIA detected -> using --gpus all (requires nvidia-container-toolkit on the host)."
    GPU_ARGS=( --gpus all
               -e NVIDIA_DRIVER_CAPABILITIES=all
               -e NVIDIA_VISIBLE_DEVICES=all )
elif [[ -d /dev/dri ]]; then
    echo "GPU: Intel/AMD detected -> passing through /dev/dri."
    GPU_ARGS=( --device /dev/dri )
else
    echo "GPU: none detected -> rviz2 will use software rendering (LIBGL_ALWAYS_SOFTWARE=1)."
    X11_ARGS+=( -e LIBGL_ALWAYS_SOFTWARE=1 )
fi

# --- Optional hardware passthrough for real WAM / Perception Palm ---
# Uncomment as needed (this container is otherwise sim/GUI only):
HW_ARGS=()
#   CAN bus (WAM/BarrettHand/FTS) and USB (Perception Palm) generally need:
# HW_ARGS+=( --privileged -v /dev:/dev )
#   ...or, more narrowly, pass specific devices, e.g.:
# HW_ARGS+=( --device /dev/pcanusb32 --device /dev/bus/usb )

echo "Image:     $IMAGE"
echo "Container: $CONTAINER"
echo "Mounting:  $REPO_DIR -> $WS_MOUNT"
echo "Command:   ${CMD[*]}"
echo

exec docker run -it --rm \
    --name "$CONTAINER" \
    --network host \
    --ipc host \
    "${X11_ARGS[@]}" \
    "${GPU_ARGS[@]}" \
    "${HW_ARGS[@]}" \
    -v "$REPO_DIR:$WS_MOUNT" \
    -w "$WS_MOUNT" \
    "$IMAGE" \
    "${CMD[@]}"
