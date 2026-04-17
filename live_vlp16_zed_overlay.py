#!/usr/bin/env python3
"""
Live VLP-16 to ZED 2i projection viewer.

The projection/filtering flow mirrors the LiDAR-to-image path used in
YOLO-LiDAR-Fusion, but is adapted here for live sensor streams so we do not
need the dataset-only dependencies from that repo.
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import pyzed.sl as sl


DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent / "config" / "live_overlay_default.json"
VLP16_VERTICAL_ANGLES_DEG = np.array(
    [-15.0, 1.0, -13.0, 3.0, -11.0, 5.0, -9.0, 7.0, -7.0, 9.0, -5.0, 11.0, -3.0, 13.0, -1.0, 15.0],
    dtype=np.float64,
)
VLP16_COS_VERT = np.cos(np.deg2rad(VLP16_VERTICAL_ANGLES_DEG))
VLP16_SIN_VERT = np.sin(np.deg2rad(VLP16_VERTICAL_ANGLES_DEG))
WINDOW_NAME = "ZED 2i + VLP16 Overlay"


@dataclass(frozen=True)
class Config:
    udp_port: int
    sensor_ip: str
    min_points_per_scan: int
    camera_resolution: str
    camera_fps: int
    dot_radius: int
    snapshot_dir: Path
    lidar_origin_in_camera_m: np.ndarray
    lidar_rotation_correction_deg: np.ndarray


@dataclass
class LidarScan:
    points_xyz: np.ndarray
    packet_source_ip: str
    packet_count: int
    completed_at_unix_s: float


class LiveLiDARToCamera:
    """Small live equivalent of the YOLO-LiDAR-Fusion calibration class."""

    def __init__(
        self,
        camera_matrix: np.ndarray,
        rotation_camera_from_lidar: np.ndarray,
        translation_camera_from_lidar: np.ndarray,
    ) -> None:
        self.camera_matrix = camera_matrix.astype(np.float64)
        self.rotation_camera_from_lidar = rotation_camera_from_lidar.astype(np.float64)
        self.translation_camera_from_lidar = translation_camera_from_lidar.astype(np.float64).reshape(1, 3)

    def convert_3D_to_camera_coords(self, pts_3d_velo: np.ndarray) -> np.ndarray:
        return pts_3d_velo @ self.rotation_camera_from_lidar.T + self.translation_camera_from_lidar

    def project_camera_points_to_image(self, pts_3d_camera: np.ndarray) -> np.ndarray:
        pixels = np.full((pts_3d_camera.shape[0], 2), np.nan, dtype=np.float64)
        if len(pts_3d_camera) == 0:
            return pixels

        valid = pts_3d_camera[:, 2] > 1e-6
        if not np.any(valid):
            return pixels

        x = pts_3d_camera[valid, 0] / pts_3d_camera[valid, 2]
        y = pts_3d_camera[valid, 1] / pts_3d_camera[valid, 2]

        pixels[valid, 0] = self.camera_matrix[0, 0] * x + self.camera_matrix[0, 2]
        pixels[valid, 1] = self.camera_matrix[1, 1] * y + self.camera_matrix[1, 2]
        return pixels

    def convert_3D_to_2D(self, pts_3d_velo: np.ndarray, print_info: bool = False) -> np.ndarray:
        del print_info
        pts_3d_camera = self.convert_3D_to_camera_coords(pts_3d_velo)
        return self.project_camera_points_to_image(pts_3d_camera)


class VLP16Receiver:
    def __init__(self, udp_port: int, sensor_ip: str, min_points_per_scan: int) -> None:
        self.udp_port = udp_port
        self.sensor_ip = sensor_ip.strip()
        self.min_points_per_scan = min_points_per_scan
        self._socket: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._latest_scan: Optional[LidarScan] = None
        self._current_points: list[tuple[float, float, float]] = []
        self._current_packet_count = 0
        self._last_azimuth_deg: Optional[float] = None
        self._last_source_ip = ""
        self._reported_source = False

    def start(self) -> None:
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._socket.bind(("0.0.0.0", self.udp_port))
        self._socket.settimeout(0.2)
        self._thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._socket is not None:
            self._socket.close()
            self._socket = None

    def get_latest_scan(self) -> Optional[LidarScan]:
        with self._lock:
            if self._latest_scan is None:
                return None
            return LidarScan(
                points_xyz=self._latest_scan.points_xyz.copy(),
                packet_source_ip=self._latest_scan.packet_source_ip,
                packet_count=self._latest_scan.packet_count,
                completed_at_unix_s=self._latest_scan.completed_at_unix_s,
            )

    def _recv_loop(self) -> None:
        assert self._socket is not None

        while not self._stop_event.is_set():
            try:
                packet, addr = self._socket.recvfrom(1500)
            except socket.timeout:
                continue
            except OSError:
                break

            source_ip = addr[0]
            if self.sensor_ip and source_ip != self.sensor_ip:
                continue

            if not self._reported_source:
                print(f"[lidar] receiving VLP-16 packets on UDP {self.udp_port} from {source_ip}")
                self._reported_source = True

            if len(packet) != 1206:
                continue

            self._current_packet_count += 1
            self._last_source_ip = source_ip

            for azimuth_deg, point_xyz in self._decode_packet(packet):
                if self._last_azimuth_deg is not None and azimuth_deg + 0.1 < self._last_azimuth_deg:
                    self._finalize_current_scan()
                self._current_points.append(point_xyz)
                self._last_azimuth_deg = azimuth_deg

    def _finalize_current_scan(self) -> None:
        if len(self._current_points) >= self.min_points_per_scan:
            points = np.asarray(self._current_points, dtype=np.float32)
            scan = LidarScan(
                points_xyz=points,
                packet_source_ip=self._last_source_ip,
                packet_count=self._current_packet_count,
                completed_at_unix_s=time.time(),
            )
            with self._lock:
                self._latest_scan = scan

        self._current_points = []
        self._current_packet_count = 0
        self._last_azimuth_deg = None

    def _decode_packet(self, packet: bytes) -> list[tuple[float, tuple[float, float, float]]]:
        decoded_points: list[tuple[float, tuple[float, float, float]]] = []
        block_azimuths: list[tuple[int, float]] = []

        for block_idx in range(12):
            offset = block_idx * 100
            if packet[offset : offset + 2] != b"\xff\xee":
                continue
            azimuth_deg = struct.unpack_from("<H", packet, offset + 2)[0] / 100.0
            block_azimuths.append((offset, azimuth_deg))

        for block_idx, (offset, azimuth_deg) in enumerate(block_azimuths):
            next_azimuth_deg = block_azimuths[block_idx + 1][1] if block_idx + 1 < len(block_azimuths) else azimuth_deg
            delta_azimuth_deg = (next_azimuth_deg - azimuth_deg) % 360.0

            # Large deltas typically happen at a wrap; avoid over-interpolating them.
            if delta_azimuth_deg > 5.0:
                delta_azimuth_deg = 0.0

            for firing_idx in range(2):
                firing_azimuth_deg = (azimuth_deg + 0.5 * firing_idx * delta_azimuth_deg) % 360.0
                firing_azimuth_rad = math.radians(firing_azimuth_deg)
                sin_azimuth = math.sin(firing_azimuth_rad)
                cos_azimuth = math.cos(firing_azimuth_rad)

                for laser_idx in range(16):
                    measurement_offset = offset + 4 + (firing_idx * 16 + laser_idx) * 3
                    distance_raw = struct.unpack_from("<H", packet, measurement_offset)[0]
                    if distance_raw == 0:
                        continue

                    distance_m = distance_raw * 0.002
                    xy_distance = distance_m * VLP16_COS_VERT[laser_idx]

                    # This axis convention was verified against the live stream on
                    # 2026-04-15 so the projected cloud lands in the ZED image.
                    x_lidar = -xy_distance * sin_azimuth
                    y_lidar = xy_distance * cos_azimuth
                    z_lidar = distance_m * VLP16_SIN_VERT[laser_idx]
                    decoded_points.append((firing_azimuth_deg, (x_lidar, y_lidar, z_lidar)))

        return decoded_points


class ZEDLeftCamera:
    def __init__(self, resolution_name: str, fps: int) -> None:
        self.resolution_name = resolution_name
        self.fps = fps
        self.camera = sl.Camera()
        self.runtime = sl.RuntimeParameters()
        self.image = sl.Mat()

    def open(self) -> None:
        init = sl.InitParameters()
        init.camera_resolution = parse_zed_resolution(self.resolution_name)
        init.camera_fps = self.fps
        init.depth_mode = sl.DEPTH_MODE.NONE
        init.sdk_verbose = 0

        err = self.camera.open(init)
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"Failed to open ZED camera: {err}")

    def close(self) -> None:
        self.camera.close()

    def grab_frame(self) -> Optional[np.ndarray]:
        if self.camera.grab(self.runtime) != sl.ERROR_CODE.SUCCESS:
            return None

        self.camera.retrieve_image(self.image, sl.VIEW.LEFT)
        frame = self.image.get_data()
        if frame is None:
            return None

        if frame.ndim == 3 and frame.shape[2] == 4:
            return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
        if frame.ndim == 3 and frame.shape[2] == 3:
            return frame.copy()
        raise RuntimeError(f"Unexpected ZED frame shape: {frame.shape}")

    def camera_matrix(self) -> np.ndarray:
        calib = self.camera.get_camera_information().camera_configuration.calibration_parameters.left_cam
        return np.array(
            [
                [calib.fx, 0.0, calib.cx],
                [0.0, calib.fy, calib.cy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )


def parse_zed_resolution(name: str) -> sl.RESOLUTION:
    mapping = {
        "AUTO": sl.RESOLUTION.AUTO,
        "HD2K": sl.RESOLUTION.HD2K,
        "HD1080": sl.RESOLUTION.HD1080,
        "HD720": sl.RESOLUTION.HD720,
        "SVGA": sl.RESOLUTION.SVGA,
        "VGA": sl.RESOLUTION.VGA,
    }
    try:
        return mapping[name.upper()]
    except KeyError as exc:
        valid = ", ".join(sorted(mapping))
        raise ValueError(f"Unsupported ZED resolution {name!r}. Choose one of: {valid}") from exc


def load_config(path: Path) -> Config:
    data = json.loads(path.read_text(encoding="utf-8"))
    return Config(
        udp_port=int(data["lidar"]["udp_port"]),
        sensor_ip=str(data["lidar"].get("sensor_ip", "")),
        min_points_per_scan=int(data["lidar"].get("min_points_per_scan", 4000)),
        camera_resolution=str(data["camera"].get("resolution", "HD720")),
        camera_fps=int(data["camera"].get("fps", 30)),
        dot_radius=int(data["display"].get("dot_radius_px", 1)),
        snapshot_dir=(path.parent.parent / data["display"].get("snapshot_dir", "snapshots")).resolve(),
        lidar_origin_in_camera_m=np.asarray(data["extrinsics"]["lidar_origin_in_camera_m"], dtype=np.float64),
        lidar_rotation_correction_deg=np.asarray(
            data["extrinsics"].get("lidar_rotation_correction_deg", [0.0, 0.0, 0.0]),
            dtype=np.float64,
        ),
    )


def base_rotation_camera_from_lidar() -> np.ndarray:
    # LiDAR frame: x forward, y left, z up, mapped into the camera optical frame:
    # x_lidar -> z_camera
    # y_lidar -> -x_camera
    # z_lidar -> -y_camera
    return np.array(
        [
            [0.0, 1.0, 0.0],
            [0.0, 0.0, -1.0],
            [1.0, 0.0, 0.0],
        ],
        dtype=np.float64,
    )


def euler_xyz_deg_to_matrix(euler_deg: np.ndarray) -> np.ndarray:
    roll, pitch, yaw = np.deg2rad(euler_deg.astype(np.float64))

    cx, sx = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cz, sz = math.cos(yaw), math.sin(yaw)

    rot_x = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]], dtype=np.float64)
    rot_y = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]], dtype=np.float64)
    rot_z = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rot_z @ rot_y @ rot_x


def filter_lidar_points(
    lidar2cam: LiveLiDARToCamera,
    pts_3D: np.ndarray,
    size: tuple[int, int],
    print_info: bool = False,
) -> tuple[np.ndarray, np.ndarray, int]:
    """Project LiDAR points without image-FOV culling."""
    del print_info
    del size

    clip_distance_m = 1.0
    pts_3D = pts_3D[pts_3D[:, 0] > clip_distance_m]
    raw_candidate_count = len(pts_3D)

    if raw_candidate_count == 0:
        return np.empty((0, 3), dtype=np.float32), np.empty((0, 2), dtype=np.float64), 0

    pts_2D = lidar2cam.convert_3D_to_2D(pts_3D)
    valid_projection = np.isfinite(pts_2D[:, 0]) & np.isfinite(pts_2D[:, 1])
    return pts_3D[valid_projection], pts_2D[valid_projection], raw_candidate_count


def assign_colors_by_depth(pts_3D: np.ndarray) -> np.ndarray:
    if len(pts_3D) == 0:
        return np.empty((0, 3), dtype=np.uint8)

    max_depth = float(np.max(pts_3D[:, 0]))
    min_depth = float(np.min(pts_3D[:, 0]))
    if math.isclose(max_depth, min_depth):
        max_depth = min_depth + 1.0

    normalized_depth = (pts_3D[:, 0] - min_depth) / (max_depth - min_depth)
    colors = cv2.applyColorMap((255.0 * (1.0 - normalized_depth)).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO)
    return colors[:, 0, :]


def draw_projected_points(frame: np.ndarray, pts_3D: np.ndarray, pts_2D: np.ndarray, dot_radius: int) -> np.ndarray:
    canvas = frame.copy()
    colors = assign_colors_by_depth(pts_3D)
    for (u, v), color in zip(pts_2D, colors):
        cv2.circle(canvas, (int(round(u)), int(round(v))), dot_radius, tuple(int(x) for x in color.tolist()), -1)
    return canvas


def draw_overlay_text(
    frame: np.ndarray,
    scan: Optional[LidarScan],
    raw_point_count: int,
    projected_point_count: int,
    config: Config,
    accepted_ip: str,
) -> None:
    kept_ratio = 100.0 * projected_point_count / raw_point_count if raw_point_count > 0 else 0.0
    lines = [
        f"LiDAR points after 1 m clip: {raw_point_count}",
        f"Renderable projected points: {projected_point_count} ({kept_ratio:.1f}%)",
        f"Lidar source IP: {scan.packet_source_ip if scan else 'waiting'}",
        f"Lidar packets/scan: {scan.packet_count if scan else 0}",
        f"Lidar origin in camera [x,y,z] m: [{config.lidar_origin_in_camera_m[0]:.3f}, {config.lidar_origin_in_camera_m[1]:.3f}, {config.lidar_origin_in_camera_m[2]:.3f}]",
        f"Lidar rotation correction [roll,pitch,yaw] deg: [{config.lidar_rotation_correction_deg[0]:.1f}, {config.lidar_rotation_correction_deg[1]:.1f}, {config.lidar_rotation_correction_deg[2]:.1f}]",
        f"Accepted lidar IP filter: {accepted_ip or 'any'}",
        "Keys: q or ESC quit, s save snapshot",
    ]

    y = 26
    for line in lines:
        cv2.putText(frame, line, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, line, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 1, cv2.LINE_AA)
        y += 24


def save_snapshot(frame: np.ndarray, snapshot_dir: Path) -> Path:
    snapshot_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    path = snapshot_dir / f"overlay_{stamp}.png"
    cv2.imwrite(str(path), frame)
    return path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Project live VLP-16 packets onto the live ZED 2i left image.")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH, help="Path to the JSON config file.")
    parser.add_argument("--no-window", action="store_true", help="Run without opening a GUI window.")
    parser.add_argument("--max-frames", type=int, default=0, help="Stop after this many displayed frames. 0 means run until quit.")
    parser.add_argument("--save-first-frame", action="store_true", help="Save the first projected frame to the snapshot directory.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config = load_config(args.config.resolve())

    camera = ZEDLeftCamera(config.camera_resolution, config.camera_fps)
    lidar = VLP16Receiver(config.udp_port, config.sensor_ip, config.min_points_per_scan)

    rotation_camera_from_lidar = base_rotation_camera_from_lidar() @ euler_xyz_deg_to_matrix(
        config.lidar_rotation_correction_deg
    )
    frames_processed = 0
    first_frame_saved = False

    try:
        camera.open()
        lidar.start()
        camera_matrix = camera.camera_matrix()
        projection = LiveLiDARToCamera(
            camera_matrix=camera_matrix,
            rotation_camera_from_lidar=rotation_camera_from_lidar,
            translation_camera_from_lidar=config.lidar_origin_in_camera_m,
        )

        print("[zed] left camera matrix:")
        print(camera_matrix)
        print(f"[fusion] lidar origin in camera frame [m]: {config.lidar_origin_in_camera_m.tolist()}")
        print(f"[fusion] lidar rotation correction [roll, pitch, yaw] deg: {config.lidar_rotation_correction_deg.tolist()}")

        if not args.no_window:
            cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)

        while True:
            frame = camera.grab_frame()
            if frame is None:
                continue

            latest_scan = lidar.get_latest_scan()
            raw_point_count = 0
            projected_point_count = 0
            overlay = frame

            if latest_scan is not None and len(latest_scan.points_xyz) != 0:
                pts_3D, pts_2D, raw_point_count = filter_lidar_points(
                    projection,
                    latest_scan.points_xyz,
                    (frame.shape[1], frame.shape[0]),
                )
                projected_point_count = len(pts_2D)
                overlay = draw_projected_points(frame, pts_3D, pts_2D, config.dot_radius)

            draw_overlay_text(overlay, latest_scan, raw_point_count, projected_point_count, config, config.sensor_ip)

            if args.save_first_frame and not first_frame_saved and projected_point_count > 0:
                snapshot_path = save_snapshot(overlay, config.snapshot_dir)
                print(f"[snapshot] saved first projected frame to {snapshot_path}")
                first_frame_saved = True

            if not args.no_window:
                cv2.imshow(WINDOW_NAME, overlay)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    break
                if key == ord("s"):
                    snapshot_path = save_snapshot(overlay, config.snapshot_dir)
                    print(f"[snapshot] saved {snapshot_path}")

            frames_processed += 1
            if args.max_frames > 0 and frames_processed >= args.max_frames:
                break

    finally:
        lidar.stop()
        camera.close()
        if not args.no_window:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
