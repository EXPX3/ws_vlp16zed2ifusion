# VLP16 + ZED 2i Fusion Workspace

This folder currently contains both the ROS 2 fusion launch setup and the standalone Python live-overlay utilities.

## Current Workspace State

- `launch/`: active launch files, including `launch/zed2i_vlp16_fusion.launch.py`
- `src/vlp16zed2ifusion/`: custom fusion package mounted into the running container
- `config/`: local standalone-tool config, currently `config/live_overlay_default.json`
- `runtime_state/`: consolidated host-side persistence area for container runtime data
- `runtime_state/zed/settings/`: persisted copy of `/usr/local/zed/settings`
- `runtime_state/zed/resources/`: persisted copy of `/usr/local/zed/resources`
- `runtime_state/nvidia/ComputeCache/`: persisted copy of `/root/.nv/ComputeCache`
- `docker/`: image build and runtime scripts; `docker/run.sh` is the active container launcher
- `.gitignore`: ignores generated Python bytecode, build artifacts, snapshots, and container runtime state

## Docker Runtime

`docker/run.sh` now mounts these workspace paths into the container:

- `launch/ -> /ros2_ws/launch`
- `src/vlp16zed2ifusion/ -> /ros2_ws/src/vlp16zed2ifusion`
- `runtime_state/zed/settings/ -> /usr/local/zed/settings`
- `runtime_state/zed/resources/ -> /usr/local/zed/resources`
- `runtime_state/nvidia/ComputeCache/ -> /root/.nv/ComputeCache`

This keeps the ZED calibration file, downloaded AI model files, and GPU-specific optimization cache across container restarts, so the SDK does not need to re-download the camera calibration or re-optimize `NEURAL_LIGHT` every time the container starts on the same GPU and SDK version.

## Persistent ZED Files

These directories were copied out of the running container and are now used as the persistent host-side state for the ZED SDK:

- `runtime_state/zed/settings/SN34583567.conf`: camera calibration file for the connected ZED 2i with serial number `34583567`
- `runtime_state/zed/resources/neural_depth_light_5.2.model`: downloaded `NEURAL_LIGHT` depth model file
- `runtime_state/zed/resources/neural_depth_5.3.model`: downloaded additional ZED depth model shipped in the container resources
- `runtime_state/zed/resources/.neural_depth_light_5.2.model_optimized-fbcbl-1-86-13000-101302-6-192-3072-48-100-512-32-0-0e53-512`: GPU-optimized artifact generated for the current machine during first use of `NEURAL_LIGHT`
- `runtime_state/zed/resources/.l101302_timing_cache`: optimization timing cache associated with the model build
- `runtime_state/nvidia/ComputeCache/index` and the hashed subdirectories under `runtime_state/nvidia/ComputeCache/`: CUDA JIT cache generated under `/root/.nv/ComputeCache` while the container was optimizing and loading the model on this GPU

Persistence meaning for each mounted directory:

- `runtime_state/zed/settings/`: prevents the SDK from re-downloading camera calibration on every fresh container start
- `runtime_state/zed/resources/`: preserves the downloaded ZED AI model files and the optimized `NEURAL_LIGHT` build products
- `runtime_state/nvidia/ComputeCache/`: preserves the lower-level CUDA compilation cache that the root-run container writes to `~/.nv/ComputeCache`

This layout is a little easier to manage than three unrelated top-level folders because all container-persisted state now lives under one parent directory. That makes it simpler to back up, move, or delete runtime artifacts later without mixing them with source, launch files, configs, or build outputs.

If the GPU model changes, the ZED SDK version changes, or you switch to a different depth model, the SDK may generate additional files in these directories. That is expected, and the same mounts allow those new artifacts to persist too.

`runtime_state/` is intentionally workspace-local for convenience while developing, but it is ignored by `.gitignore` so it does not get mixed into future commits.

## Run The Container

```bash
cd /media/gvb/ssd24ubuntu/robotspace2/3DRecon/ws_vlp16zed2ifusion
./docker/run.sh
```

Inside the container, the image already contains the rest of the ROS workspace from the last build. The host mounts above let you iterate on the custom launch file and `vlp16zed2ifusion` package while keeping the ZED runtime state persistent.

## Python Overlay Utilities

- `live_vlp16_zed_overlay.py`: standalone live fusion viewer
- `run_live_overlay.sh`: runs the viewer with the configured ZED Python environment
- `run_rotation_tuner.sh`: interactive LiDAR rotation tuning helper

Useful commands:

```bash
cd /media/gvb/ssd24ubuntu/robotspace2/3DRecon/ws_vlp16zed2ifusion
./run_live_overlay.sh
./run_live_overlay.sh --save-first-frame --max-frames 60
./run_live_overlay.sh --config /media/gvb/ssd24ubuntu/robotspace2/3DRecon/ws_vlp16zed2ifusion/config/live_overlay_default.json
./run_rotation_tuner.sh
```

## Extrinsic Default

The default extrinsic in `config/live_overlay_default.json` is based on the current mounting values:

- LiDAR is above the camera by `78 mm`
- ZED is forward of the LiDAR by `45 mm`
- left-right offset is `0 mm`

That becomes the LiDAR origin in the camera optical frame:

- `x = 0.000 m`
- `y = -0.078 m`
- `z = -0.045 m`

The current default applies no extra LiDAR rotation correction:

- `roll = 0 deg`
- `pitch = 0 deg`
- `yaw = 0 deg`

## Notes

- On `2026-04-15`, live packets on UDP `2368` were observed arriving from source IP `192.168.1.201`, so the default config accepts any source IP instead of forcing `192.168.1.106`.
- If the overlay is consistently shifted, the first thing to tune is `extrinsics.lidar_origin_in_camera_m` in the JSON config.
- If a real rotation offset shows up later, tune `extrinsics.lidar_rotation_correction_deg` in the JSON config.
