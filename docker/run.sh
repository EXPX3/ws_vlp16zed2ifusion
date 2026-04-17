#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
IMAGE_NAME="${IMAGE_NAME:-vlp16zed2ifusion:ubuntu22humble}"
CONTAINER_NAME="${CONTAINER_NAME:-vlp16zed2ifusion}"
RUNTIME_STATE_DIR="${WORKSPACE_ROOT}/runtime_state"
ZED_SETTINGS_DIR="${RUNTIME_STATE_DIR}/zed/settings"
ZED_RESOURCES_DIR="${RUNTIME_STATE_DIR}/zed/resources"
CUDA_CACHE_DIR="${RUNTIME_STATE_DIR}/nvidia/ComputeCache"

if ! docker image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
  "${SCRIPT_DIR}/build.sh"
fi

mkdir -p "${ZED_SETTINGS_DIR}" "${ZED_RESOURCES_DIR}" "${CUDA_CACHE_DIR}"

xhost +local:root >/dev/null 2>&1 || true

docker run --rm -it \
  --name "${CONTAINER_NAME}" \
  --gpus all \
  --net host \
  --ipc host \
  --privileged \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -e NVIDIA_VISIBLE_DEVICES=all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /dev:/dev \
  -v /etc/localtime:/etc/localtime:ro \
  -v /etc/timezone:/etc/timezone:ro \
  -v "${ZED_SETTINGS_DIR}:/usr/local/zed/settings" \
  -v "${ZED_RESOURCES_DIR}:/usr/local/zed/resources" \
  -v "${CUDA_CACHE_DIR}:/root/.nv/ComputeCache" \
  -v "${WORKSPACE_ROOT}/launch:/ros2_ws/launch" \
  -v "${WORKSPACE_ROOT}/src/vlp16zed2ifusion:/ros2_ws/src/vlp16zed2ifusion" \
  "${IMAGE_NAME}" \
  bash
