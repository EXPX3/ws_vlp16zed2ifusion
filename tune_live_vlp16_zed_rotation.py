#!/usr/bin/env python3
"""
Interactive rotation tuner for the live VLP-16 -> ZED projection.

This tool intentionally uses the raw decoded LiDAR scan without the usual
distance/FOV pre-filtering. The user can rotate the projection live until the
overlay matches the camera image, then press Enter to write the chosen
correction back into the JSON config.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from live_vlp16_zed_overlay import (
    DEFAULT_CONFIG_PATH,
    WINDOW_NAME,
    Config,
    LiveLiDARToCamera,
    VLP16Receiver,
    ZEDLeftCamera,
    assign_colors_by_depth,
    base_rotation_camera_from_lidar,
    euler_xyz_deg_to_matrix,
    load_config,
)


WINDOW_NAME_TUNER = f"{WINDOW_NAME} Rotation Tuner"
ARROW_LEFT_CODES = {81, 2424832, 65361}
ARROW_RIGHT_CODES = {83, 2555904, 65363}
ENTER_CODES = {10, 13}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Interactively tune live VLP-16 to ZED rotation alignment.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH, help="Path to the JSON config file.")
    parser.add_argument("--step-deg", type=float, default=1.0, help="Initial rotation step size in degrees.")
    return parser.parse_args()


def save_rotation_correction(config_path: Path, rotation_deg: np.ndarray) -> None:
    data = json.loads(config_path.read_text(encoding="utf-8"))
    data.setdefault("extrinsics", {})
    data["extrinsics"]["lidar_rotation_correction_deg"] = [float(x) for x in rotation_deg.tolist()]
    config_path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def build_projection(config: Config, camera_matrix: np.ndarray, rotation_deg: np.ndarray) -> LiveLiDARToCamera:
    rotation_camera_from_lidar = base_rotation_camera_from_lidar() @ euler_xyz_deg_to_matrix(rotation_deg)
    return LiveLiDARToCamera(
        camera_matrix=camera_matrix,
        rotation_camera_from_lidar=rotation_camera_from_lidar,
        translation_camera_from_lidar=config.lidar_origin_in_camera_m,
    )


def draw_unfiltered_projection(frame: np.ndarray, points_xyz: np.ndarray, projection: LiveLiDARToCamera, dot_radius: int) -> tuple[np.ndarray, int]:
    """
    Project the raw decoded cloud and only discard points that cannot be drawn
    because they end up outside the image or behind the camera.
    """

    pixels = projection.convert_3D_to_2D(points_xyz)
    valid = np.isfinite(pixels[:, 0]) & np.isfinite(pixels[:, 1])
    if not np.any(valid):
        return frame.copy(), 0

    valid_points = points_xyz[valid]
    valid_pixels = pixels[valid]

    height, width = frame.shape[:2]
    in_bounds = (
        (valid_pixels[:, 0] >= 0.0)
        & (valid_pixels[:, 0] < width)
        & (valid_pixels[:, 1] >= 0.0)
        & (valid_pixels[:, 1] < height)
    )
    if not np.any(in_bounds):
        return frame.copy(), 0

    draw_points = valid_points[in_bounds]
    draw_pixels = valid_pixels[in_bounds]
    colors = assign_colors_by_depth(draw_points)

    canvas = frame.copy()
    for (u, v), color in zip(draw_pixels, colors):
        cv2.circle(canvas, (int(round(u)), int(round(v))), dot_radius, tuple(int(x) for x in color.tolist()), -1)
    return canvas, len(draw_pixels)


def draw_tuner_overlay(
    frame: np.ndarray,
    rotation_deg: np.ndarray,
    step_deg: float,
    rendered_count: int,
    packet_source_ip: str,
    packet_count: int,
    last_key_code: int,
) -> None:
    lines = [
        f"Yaw correction deg: {rotation_deg[2]:.2f}",
        f"Step size: {step_deg:.2f} deg",
        f"Rendered points: {rendered_count}",
        f"Lidar source IP: {packet_source_ip or 'waiting'}",
        f"Lidar packets/scan: {packet_count}",
        f"Last key code: {last_key_code}",
        "Left/Right or a/d: yaw -/+",
        "- / =: step down/up",
        "c: reset, Enter: save, q or Esc: quit without saving",
    ]

    y = 26
    for line in lines:
        cv2.putText(frame, line, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, line, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 1, cv2.LINE_AA)
        y += 24


def handle_key(key: int, rotation_deg: np.ndarray, initial_rotation_deg: np.ndarray, step_deg: float) -> tuple[np.ndarray, float, bool, bool]:
    save_requested = False
    quit_requested = False

    if key in ARROW_LEFT_CODES or key in (ord("a"), ord("A")):
        rotation_deg[2] -= step_deg
    elif key in ARROW_RIGHT_CODES or key in (ord("d"), ord("D")):
        rotation_deg[2] += step_deg
    elif key in (ord("-"), ord("_")):
        step_deg = max(0.05, step_deg / 2.0)
    elif key in (ord("="), ord("+")):
        step_deg = min(45.0, step_deg * 2.0)
    elif key in (ord("c"), ord("C")):
        rotation_deg[:] = initial_rotation_deg
    elif key in ENTER_CODES:
        save_requested = True
    elif key in (27, ord("q"), ord("Q")):
        quit_requested = True

    return rotation_deg, step_deg, save_requested, quit_requested


def main() -> None:
    args = parse_args()
    config_path = args.config.resolve()
    config = load_config(config_path)

    camera = ZEDLeftCamera(config.camera_resolution, config.camera_fps)
    lidar = VLP16Receiver(config.udp_port, config.sensor_ip, config.min_points_per_scan)

    initial_rotation_deg = config.lidar_rotation_correction_deg.astype(np.float64).copy()
    rotation_deg = initial_rotation_deg.copy()
    step_deg = float(args.step_deg)
    last_key_code = -1

    try:
        camera.open()
        lidar.start()
        camera_matrix = camera.camera_matrix()

        print("[tuner] starting rotation tuner")
        print(f"[tuner] current config yaw correction deg: {rotation_deg[2]}")
        print("[tuner] controls: left/right or a/d = yaw, -/= step, Enter save")

        cv2.namedWindow(WINDOW_NAME_TUNER, cv2.WINDOW_NORMAL)

        while True:
            frame = camera.grab_frame()
            if frame is None:
                continue

            latest_scan = lidar.get_latest_scan()
            rendered_count = 0
            overlay = frame

            if latest_scan is not None and len(latest_scan.points_xyz) != 0:
                projection = build_projection(config, camera_matrix, rotation_deg)
                overlay, rendered_count = draw_unfiltered_projection(
                    frame,
                    latest_scan.points_xyz,
                    projection,
                    config.dot_radius,
                )
                packet_source_ip = latest_scan.packet_source_ip
                packet_count = latest_scan.packet_count
            else:
                packet_source_ip = ""
                packet_count = 0

            draw_tuner_overlay(overlay, rotation_deg, step_deg, rendered_count, packet_source_ip, packet_count, last_key_code)
            cv2.imshow(WINDOW_NAME_TUNER, overlay)

            key = cv2.waitKeyEx(1)
            if key == -1:
                continue
            last_key_code = key

            rotation_deg, step_deg, save_requested, quit_requested = handle_key(
                key,
                rotation_deg,
                initial_rotation_deg,
                step_deg,
            )

            if save_requested:
                save_rotation_correction(config_path, rotation_deg)
                print(f"[tuner] saved rotation correction [roll, pitch, yaw] deg: {rotation_deg.tolist()} to {config_path}")
                break

            if quit_requested:
                print("[tuner] exit without saving")
                break

    finally:
        lidar.stop()
        camera.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
