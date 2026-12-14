#!/usr/bin/env python3
"""Compare Mimosa pre-GTSAM IMU/LiDAR states with GPS and AWSIM ground truth."""

from __future__ import annotations

import argparse
import html
import json
import math
import shutil
import sqlite3
import subprocess
import struct
import sys
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

EXPECTED_TYPE = "mimosa_msgs/msg/FactorGraphState"
IMU_TYPE = "sensor_msgs/msg/Imu"
GPS_TYPE = "sensor_msgs/msg/NavSatFix"
ODOMETRY_TYPE = "nav_msgs/msg/Odometry"
DEFAULT_IMU_TOPIC = "/debug/imu/state"
DEFAULT_RAW_IMU_TOPIC = "/sensing/imu/imu_error"
DEFAULT_LIDAR_TOPIC = "/debug/lidar/state"
DEFAULT_GPS_TOPIC = "/sensing/gnss/nav_sat_fix"
DEFAULT_ODOMETRY_TOPIC = "/mimosa_node/graph/odometry"
DEFAULT_AWSIM_TOPIC = "/awsim/gt/odometry"
MODE_TYPE = "uas_msgs/msg/Mode"
STATUS_TYPE = "uas_msgs/msg/SystemStatus"
DEFAULT_MODE_TOPIC = "/mast/navigation/mode"
DEFAULT_STATUS_TOPIC = "/mast/navigation/status"
DEFAULT_PROFILE = "m113"
MODE_NAMES = {0: "INITIALIZATION", 1: "NAVIGATION", 2: "PATH_PLANNING"}
MODE_COLORS = {0: "#f2c94c", 1: "#56b4e9", 2: "#cc79a7"}
# SensorTypeEnum index -> (name, plot color); -1 marks samples with no status yet.
SENSOR_NAMES = ("IMU", "LiDAR", "Radar")
SENSOR_COLORS = {0: "#1f77b4", 1: "#ff7f0e", 2: "#2ca02c", -1: "#9e9e9e"}
PLOT_MARKER_SIZE = 3
PLOT_LINE_WIDTH = 0.5

go = None
pio = None
make_subplots = None


def git_revision() -> Tuple[str, str]:
    """Return the branch and commit for the checkout that generated the report."""
    for candidate in (Path(__file__).resolve().parent, Path.cwd()):
        try:
            repository = subprocess.run(
                ["git", "rev-parse", "--show-toplevel"],
                cwd=candidate,
                check=True,
                capture_output=True,
                text=True,
            ).stdout.strip()
            commit = subprocess.run(
                ["git", "rev-parse", "HEAD"],
                cwd=repository,
                check=True,
                capture_output=True,
                text=True,
            ).stdout.strip()
            branch_result = subprocess.run(
                ["git", "branch", "--show-current"],
                cwd=repository,
                check=True,
                capture_output=True,
                text=True,
            )
            branch = branch_result.stdout.strip()
            if not branch:
                remote_branches = subprocess.run(
                    [
                        "git",
                        "branch",
                        "--remotes",
                        "--points-at",
                        "HEAD",
                        "--format=%(refname:short)",
                    ],
                    cwd=repository,
                    check=True,
                    capture_output=True,
                    text=True,
                ).stdout.splitlines()
                branch = next(
                    (name for name in remote_branches if not name.endswith("/HEAD")),
                    "detached HEAD",
                )
            return branch, commit
        except (FileNotFoundError, subprocess.CalledProcessError):
            continue
    return "unavailable", "unavailable"


def load_plotly() -> None:
    global go, pio, make_subplots
    try:
        import plotly.graph_objects as plotly_go
        import plotly.io as plotly_io
        from plotly.subplots import make_subplots as plotly_make_subplots
    except ImportError as exc:
        raise SystemExit(
            "Plotly is required. Install the package dependency with rosdep or run "
            "'sudo apt install python3-plotly'."
        ) from exc
    go = plotly_go
    pio = plotly_io
    make_subplots = plotly_make_subplots


@dataclass
class StateSeries:
    time: np.ndarray
    state_index: np.ndarray
    position: np.ndarray
    quaternion: np.ndarray
    rpy_deg: np.ndarray
    velocity: np.ndarray
    accelerometer_bias: np.ndarray
    gyroscope_bias: np.ndarray
    gravity: np.ndarray
    delta_position: np.ndarray
    delta_quaternion: np.ndarray

    def __len__(self) -> int:
        return len(self.time)


@dataclass
class DecodedState:
    timestamp: float
    state_index: int
    position: np.ndarray
    quaternion: np.ndarray
    velocity: np.ndarray
    accelerometer_bias: np.ndarray
    gyroscope_bias: np.ndarray
    gravity: np.ndarray
    delta_position: np.ndarray
    delta_quaternion: np.ndarray


@dataclass
class DecodedGps:
    timestamp: float
    status: int
    latitude: float
    longitude: float
    altitude: float
    covariance: np.ndarray


@dataclass
class DecodedPose:
    timestamp: float
    position: np.ndarray
    quaternion: np.ndarray
    covariance: np.ndarray  # (6, 6): x, y, z, rx, ry, rz in the header frame


@dataclass
class DecodedImu:
    timestamp: float
    quaternion: np.ndarray
    orientation_available: bool
    angular_velocity: np.ndarray
    linear_acceleration: np.ndarray


@dataclass
class GpsSeries:
    time: np.ndarray
    position_enu: np.ndarray
    covariance: np.ndarray

    def __len__(self) -> int:
        return len(self.time)


@dataclass
class PoseSeries:
    time: np.ndarray
    position: np.ndarray
    quaternion: np.ndarray
    rpy_deg: np.ndarray
    covariance: np.ndarray
    # Stamp of the late graph correction that first takes effect at this sample, else NaN.
    correction_stamp: Optional[np.ndarray] = None

    def __len__(self) -> int:
        return len(self.time)


@dataclass
class ImuSeries:
    time: np.ndarray
    quaternion: np.ndarray
    rpy_deg: np.ndarray
    angular_velocity: np.ndarray
    linear_acceleration: np.ndarray

    def __len__(self) -> int:
        return len(self.time)


@dataclass
class ModeSeries:
    time: np.ndarray
    mode: np.ndarray

    def __len__(self) -> int:
        return len(self.time)


@dataclass
class StatusSeries:
    time: np.ndarray
    mode: np.ndarray
    navigation_last_update: np.ndarray
    navigation_last_update_ts: np.ndarray  # absolute seconds, NaN if unset
    sensor_connected: np.ndarray  # (N, 3): IMU, LiDAR, Radar
    sensor_last_time: np.ndarray  # (N, 3): absolute seconds, NaN if never received

    def __len__(self) -> int:
        return len(self.time)


class CdrReader:
    """Minimal CDR decoder for the message types used by this report."""

    def __init__(self, payload: bytes):
        if len(payload) < 4:
            raise ValueError("CDR payload is shorter than its encapsulation header")
        encapsulation = int.from_bytes(payload[:2], byteorder="big")
        if encapsulation not in (0, 1):
            raise ValueError(f"Unsupported CDR encapsulation: 0x{encapsulation:04x}")
        self.payload = payload
        self.endian = "<" if encapsulation == 1 else ">"
        self.offset = 4
        self.alignment_origin = 4

    def align(self, size: int) -> None:
        relative_offset = self.offset - self.alignment_origin
        self.offset += (-relative_offset) % size

    def unpack(self, code: str, size: int):
        self.align(size)
        if self.offset + size > len(self.payload):
            raise ValueError("Unexpected end of CDR payload")
        value = struct.unpack_from(self.endian + code, self.payload, self.offset)[0]
        self.offset += size
        return value

    def int32(self) -> int:
        return self.unpack("i", 4)

    def int8(self) -> int:
        return self.unpack("b", 1)

    def uint8(self) -> int:
        return self.unpack("B", 1)

    def uint16(self) -> int:
        return self.unpack("H", 2)

    def uint32(self) -> int:
        return self.unpack("I", 4)

    def uint64(self) -> int:
        return self.unpack("Q", 8)

    def float64(self) -> float:
        return self.unpack("d", 8)

    def string(self) -> str:
        size = self.uint32()
        if size == 0:
            return ""
        if self.offset + size > len(self.payload):
            raise ValueError("Unexpected end of CDR string")
        raw = self.payload[self.offset : self.offset + size]
        self.offset += size
        if raw.endswith(b"\0"):
            raw = raw[:-1]
        return raw.decode("utf-8")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Read raw IMU measurements, Mimosa pre-optimization IMU/LiDAR states, "
            "optimized odometry, NavSatFix GPS, and AWSIM ground truth from a ROS 2 "
            "bag, then create an interactive Plotly HTML report."
        )
    )
    parser.add_argument("bag", type=Path, help="ROS 2 bag directory, .db3 file, or .mcap file")
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        help="Output HTML path (default: mimosa_report.html inside a bag directory)",
    )
    parser.add_argument(
        "--profile",
        default=DEFAULT_PROFILE,
        help="MIMOSA profile whose config files are copied next to the report",
    )
    parser.add_argument("--imu-topic", default=DEFAULT_IMU_TOPIC)
    parser.add_argument(
        "--raw-imu-topic",
        default=None,
        help=(
            "sensor_msgs/msg/Imu input topic plotted in the report "
            "(default: imu.topic from the profile's hardware_params.yaml)"
        ),
    )
    parser.add_argument("--lidar-topic", default=DEFAULT_LIDAR_TOPIC)
    parser.add_argument("--gps-topic", default=DEFAULT_GPS_TOPIC)
    parser.add_argument("--odometry-topic", default=DEFAULT_ODOMETRY_TOPIC)
    parser.add_argument("--awsim-topic", default=DEFAULT_AWSIM_TOPIC)
    parser.add_argument("--mode-topic", default=DEFAULT_MODE_TOPIC)
    parser.add_argument("--status-topic", default=DEFAULT_STATUS_TOPIC)
    parser.add_argument(
        "--max-time-difference",
        type=float,
        default=0.05,
        help="Maximum IMU/LiDAR/output timestamp difference for orientation errors, in seconds",
    )
    parser.add_argument(
        "--gps-max-time-difference",
        type=float,
        default=0.2,
        help="Maximum state-to-GPS timestamp difference, in seconds",
    )
    parser.add_argument(
        "--gps-alignment",
        choices=("se3", "translation", "none"),
        default="se3",
        help="Position alignment applied to the common Mimosa map frame before GPS comparison",
    )
    parser.add_argument(
        "--plotlyjs",
        choices=("inline", "cdn"),
        default="inline",
        help="Embed Plotly JS for an offline report or load it from the CDN",
    )
    return parser.parse_args()


def quaternion_to_rpy_deg(quaternion: Sequence[float]) -> np.ndarray:
    x, y, z, w = quaternion
    sin_roll = 2.0 * (w * x + y * z)
    cos_roll = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll, cos_roll)

    sin_pitch = float(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    pitch = math.asin(sin_pitch)

    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw, cos_yaw)
    return np.rad2deg([roll, pitch, yaw])


def decode_state(payload: bytes, bag_timestamp_ns: int) -> DecodedState:
    reader = CdrReader(payload)
    seconds = reader.int32()
    nanoseconds = reader.uint32()
    reader.string()  # header.frame_id is not needed for plotting.
    state_index = reader.uint64()
    values = np.asarray([reader.float64() for _ in range(19)])
    # pose_delta was appended to FactorGraphState so reports can still read bags
    # recorded with the original message layout.
    if len(payload) - reader.offset >= 7 * 8:
        delta_values = np.asarray([reader.float64() for _ in range(7)])
        delta_position = delta_values[0:3]
        delta_quaternion = delta_values[3:7]
    else:
        delta_position = np.zeros(3)
        delta_quaternion = np.asarray([0.0, 0.0, 0.0, 1.0])
    timestamp = (
        bag_timestamp_ns * 1e-9
        if seconds == 0 and nanoseconds == 0
        else float(seconds) + float(nanoseconds) * 1e-9
    )
    return DecodedState(
        timestamp=timestamp,
        state_index=state_index,
        position=values[0:3],
        quaternion=values[3:7],
        velocity=values[7:10],
        accelerometer_bias=values[10:13],
        gyroscope_bias=values[13:16],
        gravity=values[16:19],
        delta_position=delta_position,
        delta_quaternion=delta_quaternion,
    )


def decode_gps(payload: bytes, bag_timestamp_ns: int) -> DecodedGps:
    reader = CdrReader(payload)
    seconds = reader.int32()
    nanoseconds = reader.uint32()
    reader.string()  # header.frame_id
    status = reader.int8()
    reader.uint16()  # NavSatStatus.service
    latitude = reader.float64()
    longitude = reader.float64()
    altitude = reader.float64()
    covariance = np.asarray([reader.float64() for _ in range(9)]).reshape(3, 3)
    reader.uint8()  # position_covariance_type
    timestamp = (
        bag_timestamp_ns * 1e-9
        if seconds == 0 and nanoseconds == 0
        else float(seconds) + float(nanoseconds) * 1e-9
    )
    return DecodedGps(
        timestamp=timestamp,
        status=status,
        latitude=latitude,
        longitude=longitude,
        altitude=altitude,
        covariance=covariance,
    )


def decode_odometry(payload: bytes, bag_timestamp_ns: int) -> DecodedPose:
    reader = CdrReader(payload)
    seconds = reader.int32()
    nanoseconds = reader.uint32()
    reader.string()  # header.frame_id
    reader.string()  # child_frame_id
    position = np.asarray([reader.float64() for _ in range(3)])
    quaternion = np.asarray([reader.float64() for _ in range(4)])
    covariance = np.asarray([reader.float64() for _ in range(36)]).reshape(6, 6)
    timestamp = (
        bag_timestamp_ns * 1e-9
        if seconds == 0 and nanoseconds == 0
        else float(seconds) + float(nanoseconds) * 1e-9
    )
    return DecodedPose(timestamp, position, quaternion, covariance)


def _header_timestamp(reader: "CdrReader", bag_timestamp_ns: int) -> float:
    seconds = reader.int32()
    nanoseconds = reader.uint32()
    reader.string()  # header.frame_id
    if seconds == 0 and nanoseconds == 0:
        return bag_timestamp_ns * 1e-9
    return float(seconds) + float(nanoseconds) * 1e-9


def _stamp_or_nan(reader: "CdrReader") -> float:
    """Header stamp, or NaN if unstamped (node clock not yet running on /clock).

    The bag recording time is NOT a valid substitute for these topics: with sim time it
    is on a different clock than the data and would stretch the time axis.
    """
    seconds = reader.int32()
    nanoseconds = reader.uint32()
    reader.string()  # header.frame_id
    if seconds == 0 and nanoseconds == 0:
        return float("nan")
    return float(seconds) + float(nanoseconds) * 1e-9


def decode_mode(payload: bytes, bag_timestamp_ns: int) -> Tuple[float, int]:
    reader = CdrReader(payload)
    timestamp = _stamp_or_nan(reader)
    return timestamp, reader.uint8()


def decode_status(payload: bytes, bag_timestamp_ns: int) -> dict:
    reader = CdrReader(payload)
    timestamp = _stamp_or_nan(reader)

    def read_time() -> float:
        seconds = reader.int32()
        nanoseconds = reader.uint32()
        if seconds == 0 and nanoseconds == 0:
            return float("nan")
        return float(seconds) + float(nanoseconds) * 1e-9

    mode = reader.uint8()
    reader.uint8()  # initialization_status
    read_time()  # initialization_finish_ts
    reader.uint8()  # navigation_status
    navigation_last_update = reader.uint8()
    navigation_last_update_ts = read_time()
    reader.uint8()  # path_planning_status
    connected = []
    last_time = []
    for _ in range(3):  # imu, lidar, radar
        connected.append(reader.uint8() == 1)  # ConnectionStatusEnum.CONNECTED
        last_time.append(read_time())
    return {
        "time": timestamp,
        "mode": mode,
        "navigation_last_update": navigation_last_update,
        "navigation_last_update_ts": navigation_last_update_ts,
        "connected": connected,
        "last_time": last_time,
    }


def records_to_mode_series(
    records: List[Tuple[float, int]], first_valid_time: float = float("nan")
) -> ModeSeries:
    # Unstamped samples (NaN) are placed at the first valid timestamp so they stay visible.
    records = [(first_valid_time if math.isnan(t) else t, m) for t, m in records]
    records = [item for item in records if not math.isnan(item[0])]
    records.sort(key=lambda item: item[0])
    return ModeSeries(
        np.asarray([item[0] for item in records], dtype=float),
        np.asarray([item[1] for item in records], dtype=int),
    )


def records_to_status_series(records: List[dict]) -> StatusSeries:
    records = [item for item in records if not math.isnan(item["time"])]
    records.sort(key=lambda item: item["time"])
    n = len(records)
    return StatusSeries(
        time=np.asarray([item["time"] for item in records], dtype=float),
        mode=np.asarray([item["mode"] for item in records], dtype=int),
        navigation_last_update=np.asarray(
            [item["navigation_last_update"] for item in records], dtype=int
        ),
        navigation_last_update_ts=np.asarray(
            [item["navigation_last_update_ts"] for item in records], dtype=float
        ),
        sensor_connected=np.asarray([item["connected"] for item in records], dtype=bool).reshape(n, 3),
        sensor_last_time=np.asarray([item["last_time"] for item in records], dtype=float).reshape(n, 3),
    )


def status_clock_offset(status: StatusSeries) -> float:
    """Seconds by which the status/mode header stamps (node clock) lead the sensor stamps.

    Each status message carries the stamp of the latest IMU/LiDAR/radar message it saw, so
    header.stamp - sensor_last_ts measures the offset between the node clock and the data
    clock (plus a small processing latency). Returns 0 if it cannot be measured.
    """
    if len(status) == 0:
        return 0.0
    difference = status.time[:, None] - status.sensor_last_time
    difference = difference[np.isfinite(difference)]
    return float(np.median(difference)) if len(difference) else 0.0


def update_source_per_sample(sample_time: np.ndarray, status: StatusSeries) -> np.ndarray:
    """Sensor index (0 IMU, 1 LiDAR, 2 Radar, -1 unknown) behind each navigation sample.

    The status topic reports the source (navigation_last_update) and the stamp of its sensor
    message (navigation_last_update_ts) on every graph correction. A sample whose stamp equals
    the stamp of a LiDAR/radar correction is attributed to that sensor; every other sample is
    IMU propagation. Samples before the first status message are unknown (-1).
    """
    sources = np.full(len(sample_time), -1, dtype=int)
    if len(status) == 0 or len(sample_time) == 0:
        return sources
    sources[sample_time >= status.time[0]] = 0  # IMU propagation by default
    for sensor in (1, 2):  # LiDAR, radar graph corrections
        selected = (status.navigation_last_update == sensor) & ~np.isnan(
            status.navigation_last_update_ts
        )
        stamps = np.unique(status.navigation_last_update_ts[selected])
        if len(stamps) == 0:
            continue
        index = np.searchsorted(stamps, sample_time)
        below = stamps[np.clip(index - 1, 0, len(stamps) - 1)]
        above = stamps[np.clip(index, 0, len(stamps) - 1)]
        nearest = np.minimum(np.abs(sample_time - below), np.abs(sample_time - above))
        sources[nearest < 1.0e-6] = sensor
    return sources


def decode_imu(payload: bytes, bag_timestamp_ns: int) -> DecodedImu:
    reader = CdrReader(payload)
    seconds = reader.int32()
    nanoseconds = reader.uint32()
    reader.string()  # header.frame_id
    quaternion = np.asarray([reader.float64() for _ in range(4)])
    orientation_covariance = np.asarray([reader.float64() for _ in range(9)])
    angular_velocity = np.asarray([reader.float64() for _ in range(3)])
    for _ in range(9):
        reader.float64()  # angular_velocity_covariance
    linear_acceleration = np.asarray([reader.float64() for _ in range(3)])
    for _ in range(9):
        reader.float64()  # linear_acceleration_covariance
    timestamp = (
        bag_timestamp_ns * 1e-9
        if seconds == 0 and nanoseconds == 0
        else float(seconds) + float(nanoseconds) * 1e-9
    )
    orientation_available = (
        orientation_covariance[0] != -1.0
        and np.isfinite(quaternion).all()
        and np.dot(quaternion, quaternion) > 1.0e-12
    )
    return DecodedImu(
        timestamp,
        quaternion,
        orientation_available,
        angular_velocity,
        linear_acceleration,
    )


def empty_series() -> StateSeries:
    return StateSeries(
        time=np.empty(0),
        state_index=np.empty(0, dtype=np.uint64),
        position=np.empty((0, 3)),
        quaternion=np.empty((0, 4)),
        rpy_deg=np.empty((0, 3)),
        velocity=np.empty((0, 3)),
        accelerometer_bias=np.empty((0, 3)),
        gyroscope_bias=np.empty((0, 3)),
        gravity=np.empty((0, 3)),
        delta_position=np.empty((0, 3)),
        delta_quaternion=np.empty((0, 4)),
    )


def records_to_series(records: List[DecodedState]) -> StateSeries:
    if not records:
        return empty_series()

    records.sort(key=lambda item: item.timestamp)
    quaternion_array = np.asarray([item.quaternion for item in records])
    rpy = np.asarray([quaternion_to_rpy_deg(value) for value in quaternion_array])
    # Avoid artificial +/-180 degree jumps while preserving each source independently.
    rpy = np.rad2deg(np.unwrap(np.deg2rad(rpy), axis=0))

    return StateSeries(
        time=np.asarray([item.timestamp for item in records]),
        state_index=np.asarray([item.state_index for item in records], dtype=np.uint64),
        position=np.asarray([item.position for item in records]),
        quaternion=quaternion_array,
        rpy_deg=rpy,
        velocity=np.asarray([item.velocity for item in records]),
        accelerometer_bias=np.asarray([item.accelerometer_bias for item in records]),
        gyroscope_bias=np.asarray([item.gyroscope_bias for item in records]),
        gravity=np.asarray([item.gravity for item in records]),
        delta_position=np.asarray([item.delta_position for item in records]),
        delta_quaternion=np.asarray([item.delta_quaternion for item in records]),
    )


def records_to_pose_series(records: List[DecodedPose]) -> PoseSeries:
    if not records:
        return PoseSeries(
            np.empty(0),
            np.empty((0, 3)),
            np.empty((0, 4)),
            np.empty((0, 3)),
            np.empty((0, 6, 6)),
        )
    records.sort(key=lambda item: item.timestamp)
    quaternions = np.asarray([item.quaternion for item in records])
    rpy = np.asarray([quaternion_to_rpy_deg(value) for value in quaternions])
    rpy = np.rad2deg(np.unwrap(np.deg2rad(rpy), axis=0))
    return PoseSeries(
        time=np.asarray([item.timestamp for item in records]),
        position=np.asarray([item.position for item in records]),
        quaternion=quaternions,
        rpy_deg=rpy,
        covariance=np.asarray([item.covariance for item in records]),
    )


def records_to_realtime_pose_series(records: List[DecodedPose]) -> PoseSeries:
    """Odometry as it was available in real time. records must be in arrival order.

    A LiDAR/radar graph correction is published only after it has been computed, but is
    stamped with the time of its scan, which is older than the IMU-propagated odometry
    already published. Plotted at that stamp it would appear before it actually happened.
    Such late messages are dropped and their stamp is attached to the next in-order
    sample, the first one that includes the correction.
    """
    kept: List[DecodedPose] = []
    correction_stamps: List[float] = []
    latest = -math.inf
    pending = math.nan
    for item in records:
        if item.timestamp <= latest:
            pending = item.timestamp
            continue
        latest = item.timestamp
        kept.append(item)
        correction_stamps.append(pending)
        pending = math.nan
    # kept is already strictly increasing, so the sort below does not reorder it.
    series = records_to_pose_series(kept)
    series.correction_stamp = np.asarray(correction_stamps)
    return series


def records_to_imu_series(records: List[DecodedImu]) -> ImuSeries:
    if not records:
        return ImuSeries(
            np.empty(0),
            np.empty((0, 4)),
            np.empty((0, 3)),
            np.empty((0, 3)),
            np.empty((0, 3)),
        )
    records.sort(key=lambda item: item.timestamp)
    quaternions = np.asarray([item.quaternion for item in records])
    rpy = np.full((len(records), 3), np.nan)
    valid_indices = [
        index for index, item in enumerate(records) if item.orientation_available
    ]
    if valid_indices:
        valid_rpy = np.asarray(
            [
                quaternion_to_rpy_deg(
                    quaternions[index] / np.linalg.norm(quaternions[index])
                )
                for index in valid_indices
            ]
        )
        valid_rpy = np.rad2deg(np.unwrap(np.deg2rad(valid_rpy), axis=0))
        rpy[valid_indices] = valid_rpy
    return ImuSeries(
        time=np.asarray([item.timestamp for item in records]),
        quaternion=quaternions,
        rpy_deg=rpy,
        angular_velocity=np.asarray([item.angular_velocity for item in records]),
        linear_acceleration=np.asarray([item.linear_acceleration for item in records]),
    )


def geodetic_to_ecef(latitude_deg: np.ndarray, longitude_deg: np.ndarray, altitude: np.ndarray) -> np.ndarray:
    """Convert WGS84 latitude, longitude, and ellipsoid altitude to ECEF."""
    semi_major_axis = 6378137.0
    flattening = 1.0 / 298.257223563
    eccentricity_squared = flattening * (2.0 - flattening)
    latitude = np.deg2rad(latitude_deg)
    longitude = np.deg2rad(longitude_deg)
    sin_latitude = np.sin(latitude)
    cos_latitude = np.cos(latitude)
    radius = semi_major_axis / np.sqrt(1.0 - eccentricity_squared * sin_latitude**2)
    return np.column_stack(
        (
            (radius + altitude) * cos_latitude * np.cos(longitude),
            (radius + altitude) * cos_latitude * np.sin(longitude),
            (radius * (1.0 - eccentricity_squared) + altitude) * sin_latitude,
        )
    )


def records_to_gps_series(records: List[DecodedGps]) -> GpsSeries:
    valid = [
        item
        for item in records
        if item.status >= 0
        and np.isfinite([item.latitude, item.longitude, item.altitude]).all()
        and -90.0 <= item.latitude <= 90.0
        and -180.0 <= item.longitude <= 180.0
    ]
    if not valid:
        return GpsSeries(np.empty(0), np.empty((0, 3)), np.empty((0, 3, 3)))
    valid.sort(key=lambda item: item.timestamp)
    latitude = np.asarray([item.latitude for item in valid])
    longitude = np.asarray([item.longitude for item in valid])
    altitude = np.asarray([item.altitude for item in valid])
    ecef = geodetic_to_ecef(latitude, longitude, altitude)

    latitude_origin = math.radians(latitude[0])
    longitude_origin = math.radians(longitude[0])
    sin_latitude, cos_latitude = math.sin(latitude_origin), math.cos(latitude_origin)
    sin_longitude, cos_longitude = math.sin(longitude_origin), math.cos(longitude_origin)
    ecef_to_enu = np.array(
        [
            [-sin_longitude, cos_longitude, 0.0],
            [-sin_latitude * cos_longitude, -sin_latitude * sin_longitude, cos_latitude],
            [cos_latitude * cos_longitude, cos_latitude * sin_longitude, sin_latitude],
        ]
    )
    position_enu = (ecef - ecef[0]) @ ecef_to_enu.T
    return GpsSeries(
        time=np.asarray([item.timestamp for item in valid]),
        position_enu=position_enu,
        covariance=np.asarray([item.covariance for item in valid]),
    )


def bag_storage_paths(bag_path: Path) -> Tuple[str, List[Path]]:
    if not bag_path.exists():
        raise FileNotFoundError(f"ROS 2 bag does not exist: {bag_path}")
    if bag_path.is_file() and bag_path.suffix == ".db3":
        return "sqlite3", [bag_path]
    if bag_path.is_file() and bag_path.suffix == ".mcap":
        return "mcap", [bag_path]
    if bag_path.is_dir():
        databases = sorted(bag_path.glob("*.db3"))
        if databases:
            return "sqlite3", databases
        mcap_files = sorted(bag_path.glob("*.mcap"))
        if mcap_files:
            return "mcap", mcap_files
    raise RuntimeError(f"No ROS 2 .db3 or .mcap files found in: {bag_path}")


def read_sqlite_files(
    databases: Sequence[Path], decoders: Dict[str, object]
) -> Tuple[Dict[str, List[object]], Dict[str, str]]:
    records: Dict[str, List[object]] = {topic: [] for topic in decoders}
    discovered_types: Dict[str, str] = {}

    for database in databases:
        connection = sqlite3.connect(f"file:{database.resolve()}?mode=ro", uri=True)
        try:
            for name, message_type in connection.execute("SELECT name, type FROM topics"):
                discovered_types[name] = message_type

            placeholders = ",".join("?" for _ in decoders)
            query = f"""
                SELECT topics.name, messages.timestamp, messages.data
                FROM messages
                JOIN topics ON topics.id = messages.topic_id
                WHERE topics.name IN ({placeholders})
                ORDER BY messages.timestamp
            """
            for topic, bag_timestamp_ns, payload in connection.execute(query, tuple(decoders)):
                try:
                    records[topic].append(decoders[topic](bytes(payload), bag_timestamp_ns))
                except (UnicodeDecodeError, ValueError, struct.error) as exc:
                    raise RuntimeError(
                        f"Failed to decode {topic} in {database} at {bag_timestamp_ns} ns: {exc}"
                    ) from exc
        except sqlite3.Error as exc:
            raise RuntimeError(f"Failed to read ROS 2 bag database '{database}': {exc}") from exc
        finally:
            connection.close()
    return records, discovered_types


def read_mcap_files(
    mcap_files: Sequence[Path], decoders: Dict[str, object]
) -> Tuple[Dict[str, List[object]], Dict[str, str]]:
    try:
        from mcap.reader import make_reader
    except ImportError as exc:
        raise RuntimeError(
            "Reading MCAP bags requires the standalone 'mcap' Python package. "
            "Install it with: python3 -m pip install mcap"
        ) from exc

    records: Dict[str, List[object]] = {topic: [] for topic in decoders}
    discovered_types: Dict[str, str] = {}
    for mcap_file in mcap_files:
        try:
            with mcap_file.open("rb") as stream:
                reader = make_reader(stream)
                for schema, channel, message in reader.iter_messages(topics=list(decoders)):
                    if schema is None:
                        raise RuntimeError(
                            f"MCAP channel '{channel.topic}' has no message schema"
                        )
                    discovered_types[channel.topic] = schema.name
                    records[channel.topic].append(
                        decoders[channel.topic](bytes(message.data), message.log_time)
                    )
        except RuntimeError:
            raise
        except Exception as exc:
            raise RuntimeError(f"Failed to read MCAP file '{mcap_file}': {exc}") from exc
    return records, discovered_types


def read_bag(
    bag_path: Path,
    imu_topic: str,
    raw_imu_topic: str,
    lidar_topic: str,
    gps_topic: str,
    odometry_topic: str,
    awsim_topic: str,
    mode_topic: str,
    status_topic: str,
) -> Tuple[
    Dict[str, StateSeries], ImuSeries, GpsSeries, PoseSeries, PoseSeries, ModeSeries, StatusSeries
]:
    decoders = {
        imu_topic: decode_state,
        raw_imu_topic: decode_imu,
        lidar_topic: decode_state,
        gps_topic: decode_gps,
        odometry_topic: decode_odometry,
        awsim_topic: decode_odometry,
        mode_topic: decode_mode,
        status_topic: decode_status,
    }
    storage_id, storage_files = bag_storage_paths(bag_path)
    if storage_id == "sqlite3":
        records, discovered_types = read_sqlite_files(storage_files, decoders)
    else:
        records, discovered_types = read_mcap_files(storage_files, decoders)

    missing = [topic for topic in decoders if topic not in discovered_types]
    if missing:
        print(
            "Warning: topic(s) not found; the report will omit their data: "
            + ", ".join(missing),
            file=sys.stderr,
        )

    expected_types = {
        imu_topic: EXPECTED_TYPE,
        raw_imu_topic: IMU_TYPE,
        lidar_topic: EXPECTED_TYPE,
        gps_topic: GPS_TYPE,
        odometry_topic: ODOMETRY_TYPE,
        awsim_topic: ODOMETRY_TYPE,
        mode_topic: MODE_TYPE,
        status_topic: STATUS_TYPE,
    }
    wrong_types = [
        f"{topic}: expected {expected_types[topic]}, found {discovered_types[topic]}"
        for topic in decoders
        if topic in discovered_types
        and discovered_types[topic] != expected_types[topic]
    ]
    if wrong_types:
        raise RuntimeError("Unexpected topic type(s): " + ", ".join(wrong_types))

    valid_times = [
        item["time"] for item in records[status_topic] if not math.isnan(item["time"])
    ] + [t for t, _ in records[mode_topic] if not math.isnan(t)]
    first_valid_time = min(valid_times) if valid_times else float("nan")

    states = {
        imu_topic: records_to_series(records[imu_topic]),
        lidar_topic: records_to_series(records[lidar_topic]),
    }
    return (
        states,
        records_to_imu_series(records[raw_imu_topic]),
        records_to_gps_series(records[gps_topic]),
        records_to_realtime_pose_series(records[odometry_topic]),
        records_to_pose_series(records[awsim_topic]),
        records_to_mode_series(records[mode_topic], first_valid_time),
        records_to_status_series(records[status_topic]),
    )


def nearest_matches(
    reference_time: np.ndarray, query_time: np.ndarray, max_difference: float
) -> Tuple[np.ndarray, np.ndarray]:
    """Return query indices and nearest reference indices within max_difference."""
    if len(reference_time) == 0 or len(query_time) == 0:
        return np.empty(0, dtype=int), np.empty(0, dtype=int)

    right = np.searchsorted(reference_time, query_time, side="left")
    right = np.clip(right, 0, len(reference_time) - 1)
    left = np.clip(right - 1, 0, len(reference_time) - 1)
    use_left = np.abs(query_time - reference_time[left]) <= np.abs(
        reference_time[right] - query_time
    )
    nearest = np.where(use_left, left, right)
    valid = np.abs(query_time - reference_time[nearest]) <= max_difference
    return np.flatnonzero(valid), nearest[valid]


def estimate_position_alignment(
    source: np.ndarray, target: np.ndarray, mode: str
) -> Tuple[np.ndarray, np.ndarray]:
    """Estimate target ~= R * source + t without changing scale."""
    rotation = np.eye(3)
    if len(source) == 0:
        raise RuntimeError("No time-aligned IMU/GPS samples are available for alignment")
    source_center = np.mean(source, axis=0)
    target_center = np.mean(target, axis=0)
    if mode == "se3":
        if len(source) < 3:
            raise RuntimeError("SE(3) GPS alignment requires at least three matched samples")
        left, _, right_transpose = np.linalg.svd(
            (source - source_center).T @ (target - target_center)
        )
        rotation = right_transpose.T @ left.T
        if np.linalg.det(rotation) < 0.0:
            right_transpose[-1, :] *= -1.0
            rotation = right_transpose.T @ left.T
    if mode == "none":
        translation = np.zeros(3)
    else:
        translation = target_center - rotation @ source_center
    return rotation, translation


def transform_positions(
    positions: np.ndarray, rotation: np.ndarray, translation: np.ndarray
) -> np.ndarray:
    return positions @ rotation.T + translation


def zero_at_first_position(positions: np.ndarray) -> np.ndarray:
    """Express a position series relative to its first sample."""
    if len(positions) == 0:
        return positions.copy()
    return positions - positions[0]


def add_sample_markers(figure: go.Figure) -> None:
    """Display every data series with sample markers and a thin solid line."""
    figure.update_traces(
        mode="lines+markers",
        marker={"size": PLOT_MARKER_SIZE},
        line={"width": PLOT_LINE_WIDTH, "dash": "solid"},
    )
    figure.update_yaxes(exponentformat="power")


def output_marker_kwargs(
    output_sources: Optional[np.ndarray],
) -> dict:
    """Per-sample marker colors/hover text for the Mimosa output trace."""
    if output_sources is None or len(output_sources) == 0:
        return {}
    return {
        "marker": {"color": [SENSOR_COLORS[int(value)] for value in output_sources]},
        "customdata": [
            SENSOR_NAMES[int(value)] if value >= 0 else "unknown" for value in output_sources
        ],
        "hovertemplate": "%{y:.4g} (update: %{customdata})<extra>%{fullData.name}</extra>",
    }


def pose_sigmas(series: PoseSeries, rotation: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """1-sigma of position [m] (axes rotated by `rotation`) and of roll/pitch/yaw [deg].

    Samples without a covariance (all zero) are NaN.
    """
    position = np.full((len(series), 3), np.nan)
    orientation = np.full((len(series), 3), np.nan)
    for index, (covariance, rpy) in enumerate(zip(series.covariance, series.rpy_deg)):
        if not np.any(covariance):
            continue
        aligned = rotation @ covariance[:3, :3] @ rotation.T
        position[index] = np.sqrt(np.maximum(np.diag(aligned), 0.0))
        _, pitch, yaw = np.deg2rad(rpy)
        if abs(math.cos(pitch)) < 1.0e-6:
            continue
        # Columns: the fixed-frame rotation axes of the roll, pitch and yaw rates.
        axes = np.array(
            [
                [math.cos(yaw) * math.cos(pitch), -math.sin(yaw), 0.0],
                [math.sin(yaw) * math.cos(pitch), math.cos(yaw), 0.0],
                [-math.sin(pitch), 0.0, 1.0],
            ]
        )
        to_rpy = np.linalg.inv(axes)
        angles = to_rpy @ covariance[3:, 3:] @ to_rpy.T
        orientation[index] = np.rad2deg(np.sqrt(np.maximum(np.diag(angles), 0.0)))
    return position, orientation


def gps_component_figure(
    component: int,
    raw_imu_time: np.ndarray,
    raw_imu_position: np.ndarray,
    imu_time: np.ndarray,
    imu_position: np.ndarray,
    imu_cumulative_position: np.ndarray,
    lidar_time: np.ndarray,
    lidar_position: np.ndarray,
    lidar_cumulative_position: np.ndarray,
    output_time: np.ndarray,
    output_position: np.ndarray,
    gps_time: np.ndarray,
    gps_position: np.ndarray,
    awsim_time: np.ndarray,
    awsim_position: np.ndarray,
    imu_error_time: np.ndarray,
    imu_error: np.ndarray,
    lidar_error_time: np.ndarray,
    lidar_error: np.ndarray,
    output_error_time: np.ndarray,
    output_error: np.ndarray,
    output_gt_error_time: np.ndarray,
    output_gt_error: np.ndarray,
    cumulative_error_time: np.ndarray,
    cumulative_error: np.ndarray,
    imu_cumulative_gt_error_time: np.ndarray,
    imu_cumulative_gt_error: np.ndarray,
    lidar_cumulative_gt_error_time: np.ndarray,
    lidar_cumulative_gt_error: np.ndarray,
    output_sources: Optional[np.ndarray] = None,
    output_error_sources: Optional[np.ndarray] = None,
    output_gt_error_sources: Optional[np.ndarray] = None,
    mode_spans: Optional[List[Tuple[float, float, int]]] = None,
) -> go.Figure:
    axis = ("x", "y", "z")[component]
    figure = make_subplots(
        rows=2,
        cols=1,
        shared_xaxes=True,
        row_heights=[0.68, 0.32],
        vertical_spacing=0.1,
        subplot_titles=(f"Position {axis}", f"Position {axis} errors"),
    )
    figure.add_trace(
        go.Scattergl(
            x=gps_time,
            y=gps_position[:, component],
            name="GPS",
            mode="lines+markers",
            marker={"size": 5},
            visible="legendonly",
        ),
        row=1,
        col=1,
    )
    figure.add_trace(
        go.Scattergl(
            x=awsim_time,
            y=awsim_position[:, component],
            name="AWSIM ground truth",
            mode="lines",
            line={"width": 3, "dash": "dot"},
        ),
        row=1,
        col=1,
    )
    figure.add_trace(
        go.Scattergl(
            x=output_time,
            y=output_position[:, component],
            name="Mimosa output",
            mode="lines",
            line={"width": 3},
            **output_marker_kwargs(output_sources),
        ),
        row=1,
        col=1,
    )
    figure.add_trace(
        go.Scattergl(
            x=output_error_time,
            y=output_error[:, component],
            name="GPS - Mimosa output",
            mode="lines",
            line={"width": 3},
            visible="legendonly",
            **output_marker_kwargs(output_error_sources),
        ),
        row=2,
        col=1,
    )
    figure.add_trace(
        go.Scattergl(
            x=output_gt_error_time,
            y=output_gt_error[:, component],
            name="AWSIM GT - Mimosa output",
            mode="lines",
            line={"width": 3},
            **output_marker_kwargs(output_gt_error_sources),
        ),
        row=2,
        col=1,
    )
    figure.update_yaxes(title_text=f"Relative {axis} [m]", row=1, col=1)
    figure.update_yaxes(title_text="Error [m]", row=2, col=1, zeroline=True)
    figure.update_xaxes(title_text="Time from first sample [s]", row=2, col=1)
    figure.update_traces(legend="legend", row=1, col=1)
    figure.update_traces(legend="legend2", row=2, col=1)
    figure.update_layout(
        title=f"Position {axis}: Mimosa output and AWSIM ground truth",
        height=700,
        hovermode="x unified",
        template="plotly_white",
        legend={
            "title": {"text": "Position"},
            "x": 1.02,
            "xanchor": "left",
            "y": 1.0,
            "yanchor": "top",
        },
        legend2={
            "title": {"text": "Position errors"},
            "x": 1.02,
            "xanchor": "left",
            "y": figure.layout.yaxis2.domain[1],
            "yanchor": "top",
        },
    )
    add_update_source_legend(figure, output_sources)
    add_mode_background(figure, mode_spans)
    add_sample_markers(figure)
    return figure


def orientation_component_figure(
    component: int,
    raw_imu_time: np.ndarray,
    raw_imu_integrated_orientation: np.ndarray,
    raw_imu_message_orientation: np.ndarray,
    imu_time: np.ndarray,
    imu_orientation: np.ndarray,
    imu_cumulative_orientation: np.ndarray,
    lidar_time: np.ndarray,
    lidar_orientation: np.ndarray,
    lidar_cumulative_orientation: np.ndarray,
    output_time: np.ndarray,
    output_orientation: np.ndarray,
    awsim_time: np.ndarray,
    awsim_orientation: np.ndarray,
    lidar_error_time: np.ndarray,
    lidar_orientation_error: np.ndarray,
    output_error_time: np.ndarray,
    output_orientation_error: np.ndarray,
    output_gt_error_time: np.ndarray,
    output_gt_orientation_error: np.ndarray,
    cumulative_error_time: np.ndarray,
    cumulative_orientation_error: np.ndarray,
    imu_cumulative_gt_error_time: np.ndarray,
    imu_cumulative_gt_orientation_error: np.ndarray,
    lidar_cumulative_gt_error_time: np.ndarray,
    lidar_cumulative_gt_orientation_error: np.ndarray,
    output_sources: Optional[np.ndarray] = None,
    output_error_sources: Optional[np.ndarray] = None,
    output_gt_error_sources: Optional[np.ndarray] = None,
    mode_spans: Optional[List[Tuple[float, float, int]]] = None,
) -> go.Figure:
    angle = ("Roll", "Pitch", "Yaw")[component]
    figure = make_subplots(
        rows=2,
        cols=1,
        shared_xaxes=True,
        row_heights=[0.68, 0.32],
        vertical_spacing=0.1,
        subplot_titles=(angle, f"{angle} differences"),
    )
    figure.add_trace(
        go.Scattergl(
            x=output_time,
            y=output_orientation[:, component],
            name="Mimosa output",
            mode="lines",
            line={"width": 3},
            **output_marker_kwargs(output_sources),
        ),
        row=1,
        col=1,
    )
    figure.add_trace(
        go.Scattergl(
            x=awsim_time,
            y=awsim_orientation[:, component],
            name="AWSIM ground truth",
            mode="lines",
            line={"width": 3, "dash": "dot"},
        ),
        row=1,
        col=1,
    )
    figure.add_trace(
        go.Scattergl(
            x=output_gt_error_time,
            y=output_gt_orientation_error[:, component],
            name="AWSIM GT - Mimosa output",
            mode="lines",
            line={"width": 3},
            **output_marker_kwargs(output_gt_error_sources),
        ),
        row=2,
        col=1,
    )
    figure.update_yaxes(title_text="Angle [deg]", row=1, col=1)
    figure.update_yaxes(title_text="Difference [deg]", row=2, col=1, zeroline=True)
    figure.update_xaxes(title_text="Time from first sample [s]", row=2, col=1)
    figure.update_traces(legend="legend", row=1, col=1)
    figure.update_traces(legend="legend2", row=2, col=1)
    figure.update_layout(
        title=f"Orientation {angle.lower()}: Mimosa output and AWSIM ground truth",
        height=700,
        hovermode="x unified",
        template="plotly_white",
        legend={
            "title": {"text": "Orientation"},
            "x": 1.02,
            "xanchor": "left",
            "y": 1.0,
            "yanchor": "top",
        },
        legend2={
            "title": {"text": "Orientation differences"},
            "x": 1.02,
            "xanchor": "left",
            "y": figure.layout.yaxis2.domain[1],
            "yanchor": "top",
        },
    )
    add_update_source_legend(figure, output_sources)
    add_mode_background(figure, mode_spans)
    add_sample_markers(figure)
    return figure


def imu_measurement_figure(
    time: np.ndarray,
    values: np.ndarray,
    title: str,
    yaxis_title: str,
) -> go.Figure:
    figure = go.Figure()
    for component, axis in enumerate(("x", "y", "z")):
        figure.add_trace(
            go.Scattergl(
                x=time,
                y=values[:, component],
                name=axis,
                mode="lines",
            )
        )
    figure.update_layout(
        title=title,
        height=500,
        hovermode="x unified",
        template="plotly_white",
        legend={"title": {"text": "Axis"}, "orientation": "h"},
        xaxis_title="Time from first sample [s]",
        yaxis_title=yaxis_title,
    )
    add_sample_markers(figure)
    return figure


def sensor_connection_figure(status_time: np.ndarray, sensor_connected: np.ndarray) -> go.Figure:
    figure = go.Figure()
    for index, name in enumerate(SENSOR_NAMES):
        color = SENSOR_COLORS[index]
        figure.add_trace(
            go.Scattergl(
                x=status_time,
                y=sensor_connected[:, index].astype(int),
                name=name,
                line={"color": color, "shape": "hv"},
                marker={"color": color},
            )
        )
    figure.update_layout(
        title="Sensor connection (/mast/navigation/status)",
        height=400,
        hovermode="x unified",
        template="plotly_white",
        legend={"orientation": "h"},
        xaxis_title="Status time from first sample [s]",
        yaxis={
            "tickvals": [0, 1],
            "ticktext": ["DISCONNECTED", "CONNECTED"],
            "range": [-0.2, 1.2],
        },
    )
    add_sample_markers(figure)
    return figure


def add_update_source_legend(figure: go.Figure, output_sources: Optional[np.ndarray]) -> None:
    """Legend entries explaining the per-sample marker colors of the Mimosa traces."""
    if output_sources is None or len(output_sources) == 0:
        return
    present = {int(value) for value in output_sources}
    for index, name in enumerate(SENSOR_NAMES):
        figure.add_trace(
            go.Scatter(
                x=[None],
                y=[None],
                mode="markers",
                marker={"color": SENSOR_COLORS[index], "size": 8},
                name=f"{name} update",
                legendgroup="update_source",
                legendgrouptitle={"text": "Sample color = update source"},
            ),
            row=1,
            col=1,
        )
    if -1 in present:
        figure.add_trace(
            go.Scatter(
                x=[None],
                y=[None],
                mode="markers",
                marker={"color": SENSOR_COLORS[-1], "size": 8},
                name="Unknown",
                legendgroup="update_source",
            ),
            row=1,
            col=1,
        )


def update_source_figure(output_time: np.ndarray, output_sources: np.ndarray) -> go.Figure:
    """Which sensor produced each Mimosa output sample (one y level per sensor)."""
    figure = go.Figure()
    for index, name in enumerate(SENSOR_NAMES):
        selected = output_sources == index
        figure.add_trace(
            go.Scattergl(
                x=output_time[selected],
                y=np.full(int(selected.sum()), index),
                name=f"{name} ({int(selected.sum())})",
                mode="markers",
                marker={"color": SENSOR_COLORS[index], "size": 5},
            )
        )
    figure.update_layout(
        title="Sensor behind each Mimosa output sample",
        height=400,
        hovermode="closest",
        template="plotly_white",
        legend={"orientation": "h"},
        xaxis_title="Time from first sample [s]",
        yaxis={
            "tickvals": list(range(len(SENSOR_NAMES))),
            "ticktext": list(SENSOR_NAMES),
            "range": [-0.5, len(SENSOR_NAMES) - 0.5],
        },
    )
    return figure


def mode_segments(
    mode_time: np.ndarray, mode: np.ndarray, end_time: float
) -> List[Tuple[float, float, int]]:
    """(start, end, mode) spans; each mode lasts until the next change (or end_time)."""
    segments = []
    for index in range(len(mode_time)):
        end = mode_time[index + 1] if index + 1 < len(mode_time) else end_time
        if end > mode_time[index]:
            segments.append((float(mode_time[index]), float(end), int(mode[index])))
    return segments


def add_mode_background(
    figure: go.Figure, segments: Optional[List[Tuple[float, float, int]]]
) -> None:
    """Shade every subplot by the navigation mode and add one legend entry per mode."""
    if not segments:
        return
    for start, end, value in segments:
        figure.add_vrect(
            x0=start,
            x1=end,
            fillcolor=MODE_COLORS.get(value, "#cccccc"),
            opacity=0.15,
            layer="below",
            line_width=0,
            row="all",
            col="all",
        )
    for value in sorted({value for _, _, value in segments}):
        figure.add_trace(
            go.Scatter(
                x=[None],
                y=[None],
                mode="markers",
                marker={
                    "symbol": "square",
                    "size": 12,
                    "color": MODE_COLORS.get(value, "#cccccc"),
                    "opacity": 0.5,
                },
                name=MODE_NAMES.get(value, str(value)).replace("_", " ").capitalize(),
                legendgroup="navigation_mode",
                legendgrouptitle={"text": "Navigation mode (background shading)"},
            ),
            row=1,
            col=1,
        )


def gps_trajectory_figure(
    raw_imu_position: np.ndarray,
    imu_position: np.ndarray,
    lidar_position: np.ndarray,
    imu_cumulative_position: np.ndarray,
    lidar_cumulative_position: np.ndarray,
    output_position: np.ndarray,
    gps_position: np.ndarray,
    awsim_position: np.ndarray,
) -> go.Figure:
    figure = go.Figure()
    for name, position in (
        ("Mimosa output", output_position),
        ("GPS", gps_position),
        ("AWSIM ground truth", awsim_position),
    ):
        figure.add_trace(
            go.Scatter3d(
                x=position[:, 0],
                y=position[:, 1],
                z=position[:, 2],
                name=name,
                mode="lines",
                visible=(
                    True
                    if name in ("Mimosa output", "AWSIM ground truth")
                    else "legendonly"
                ),
            )
        )
    figure.update_layout(
        title="Aligned 3D trajectories",
        height=1000,
        template="plotly_white",
        scene={
            "xaxis_title": "East [m]",
            "yaxis": {"title": "North [m]", "exponentformat": "power"},
            "zaxis_title": "Up [m]",
        },
    )
    add_sample_markers(figure)
    return figure


def match_updates(
    prior: StateSeries, updated: StateSeries, max_time_difference: float = 1.0e-3
) -> Tuple[np.ndarray, np.ndarray]:
    """Pair each updated state with its pre-update state (same graph key and stamp).

    Updates that reused an older graph key have no prior at their stamp and are skipped.
    """
    by_key: Dict[int, List[int]] = {}
    for index, key in enumerate(prior.state_index):
        by_key.setdefault(int(key), []).append(index)
    pairs = []
    for index, (key, time) in enumerate(zip(updated.state_index, updated.time)):
        candidates = by_key.get(int(key))
        if not candidates:
            continue
        best = min(candidates, key=lambda item: abs(prior.time[item] - time))
        if abs(prior.time[best] - time) <= max_time_difference:
            pairs.append((best, index))
    matches = np.asarray(pairs, dtype=int).reshape(-1, 2)
    return matches[:, 0], matches[:, 1]


def update_residual_figure(
    title: str,
    labels: Sequence[str],
    unit: str,
    traces: Sequence[Tuple[str, np.ndarray, np.ndarray, str]],
    mode_spans: Optional[List[Tuple[float, float, int]]] = None,
    sigma: Optional[Tuple[np.ndarray, np.ndarray]] = None,
) -> go.Figure:
    """One row per component; each trace is (name, time, values, color).

    sigma is (time, 1-sigma per component), drawn as +/-1, 2 and 3 sigma bounds.
    """
    figure = make_subplots(
        rows=len(labels),
        cols=1,
        shared_xaxes=True,
        vertical_spacing=0.07,
        subplot_titles=tuple(labels),
    )
    for component, label in enumerate(labels):
        for name, time, values, color in traces:
            figure.add_trace(
                go.Scattergl(
                    x=time,
                    y=values[:, component],
                    name=name,
                    legendgroup=name,
                    showlegend=component == 0,
                    marker={"color": color},
                    line={"color": color},
                ),
                row=component + 1,
                col=1,
            )
        figure.update_yaxes(title_text=f"{label} [{unit}]", row=component + 1, col=1)
    figure.update_xaxes(title_text="Time from first sample [s]", row=len(labels), col=1)
    figure.update_layout(
        title=title,
        height=900,
        hovermode="x unified",
        template="plotly_white",
    )
    add_mode_background(figure, mode_spans)
    add_sample_markers(figure)
    # Added after the common marker styling so that the bounds stay thin dashed lines.
    if sigma is not None and np.isfinite(sigma[1]).any():
        # Only 3 sigma is shown initially; the others are enabled from the legend.
        levels = ((3, "#d62728", True), (2, "#ff7f0e", "legendonly"), (1, "#2ca02c", "legendonly"))
        for component in range(len(labels)):
            for level, color, visible in levels:
                for sign in (1.0, -1.0):
                    figure.add_trace(
                        go.Scattergl(
                            x=sigma[0],
                            y=sign * level * sigma[1][:, component],
                            name=f"Mimosa \u00b1{level}\u03c3",
                            legendgroup=f"sigma{level}",
                            showlegend=component == 0 and sign > 0.0,
                            visible=visible,
                            mode="lines",
                            line={"width": 1, "dash": "dash", "color": color},
                        ),
                        row=component + 1,
                        col=1,
                    )
    return figure


def sigma_coverage_rows(
    quantity: str, labels: Sequence[str], difference: np.ndarray, sigma: np.ndarray
) -> List[Tuple[str, str]]:
    """Summary rows: share of differences within 1, 2 and 3 sigma, per component."""
    rows = []
    for level, gaussian in ((1, "68.3"), (2, "95.4"), (3, "99.7")):
        values = []
        for component, label in enumerate(labels):
            valid = np.isfinite(sigma[:, component]) & np.isfinite(difference[:, component])
            if not valid.any():
                values.append(f"{label}=n/a")
                continue
            inside = np.abs(difference[valid, component]) <= level * sigma[valid, component]
            values.append(
                f"{label}={100.0 * np.mean(inside):.1f}% "
                f"({np.count_nonzero(inside)}/{len(inside)})"
            )
        rows.append(
            (
                f"{quantity} GT update - GTSAM update within \u00b1{level}\u03c3 "
                f"(Gaussian: {gaussian}%)",
                ", ".join(values),
            )
        )
    return rows


def wrapped_angle_difference_deg(first: np.ndarray, second: np.ndarray) -> np.ndarray:
    return (first - second + 180.0) % 360.0 - 180.0


def quaternion_multiply(first: np.ndarray, second: np.ndarray) -> np.ndarray:
    """Compose two quaternions stored in ROS x, y, z, w order."""
    x1, y1, z1, w1 = first
    x2, y2, z2, w2 = second
    return np.asarray(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ]
    )


def rotate_vector(quaternion: np.ndarray, vector: np.ndarray) -> np.ndarray:
    vector_quaternion = np.asarray([vector[0], vector[1], vector[2], 0.0])
    conjugate = np.asarray(
        [-quaternion[0], -quaternion[1], -quaternion[2], quaternion[3]]
    )
    return quaternion_multiply(
        quaternion_multiply(quaternion, vector_quaternion), conjugate
    )[0:3]


def integrate_imu_measurements(
    series: ImuSeries,
    initial_position: np.ndarray,
    initial_quaternion: np.ndarray,
    initialization_duration: float = 1.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """Integrate gyro and accelerometer samples into position and orientation.

    The initial interval is assumed stationary, matching Mimosa's IMU
    initialization: its mean angular velocity is treated as gyro bias and its
    mean world-frame specific force is removed as gravity plus accelerometer
    bias. Position and orientation are anchored by the supplied initial pose;
    velocity starts at zero. The sensor_msgs/Imu.orientation field is never
    used by the integration.
    """
    if len(series) == 0:
        return np.empty((0, 3)), np.empty((0, 3))

    quaternion = np.asarray(initial_quaternion, dtype=float)
    quaternion_norm = np.linalg.norm(quaternion)
    if not np.isfinite(quaternion).all() or quaternion_norm <= 1.0e-12:
        quaternion = np.asarray([0.0, 0.0, 0.0, 1.0])
    else:
        quaternion = quaternion / quaternion_norm

    initialization_mask = series.time <= series.time[0] + initialization_duration
    if not np.any(initialization_mask):
        initialization_mask[0] = True
    gyro_bias = np.mean(series.angular_velocity[initialization_mask], axis=0)

    quaternions = np.empty((len(series), 4))
    quaternions[0] = quaternion
    for index in range(1, len(series)):
        dt = series.time[index] - series.time[index - 1]
        if not np.isfinite(dt) or dt <= 0.0:
            quaternions[index] = quaternion
            continue
        angular_velocity = 0.5 * (
            series.angular_velocity[index - 1] + series.angular_velocity[index]
        ) - gyro_bias

        angle = np.linalg.norm(angular_velocity) * dt
        if angle > 0.0 and np.isfinite(angle):
            axis = angular_velocity / np.linalg.norm(angular_velocity)
            delta_quaternion = np.concatenate(
                (axis * math.sin(0.5 * angle), [math.cos(0.5 * angle)])
            )
            quaternion = quaternion_multiply(quaternion, delta_quaternion)
            quaternion = quaternion / np.linalg.norm(quaternion)
        quaternions[index] = quaternion

    world_specific_force = np.asarray(
        [
            rotate_vector(quaternion, acceleration)
            for quaternion, acceleration in zip(
                quaternions, series.linear_acceleration
            )
        ]
    )
    stationary_specific_force = np.mean(
        world_specific_force[initialization_mask], axis=0
    )
    world_acceleration = world_specific_force - stationary_specific_force

    position = np.asarray(initial_position, dtype=float)
    if position.shape != (3,) or not np.isfinite(position).all():
        position = np.zeros(3)
    positions = np.empty((len(series), 3))
    positions[0] = position
    velocity = np.zeros(3)
    for index in range(1, len(series)):
        dt = series.time[index] - series.time[index - 1]
        if not np.isfinite(dt) or dt <= 0.0:
            positions[index] = positions[index - 1]
            continue
        acceleration = 0.5 * (
            world_acceleration[index - 1] + world_acceleration[index]
        )
        positions[index] = positions[index - 1] + velocity * dt + 0.5 * acceleration * dt**2
        velocity = velocity + acceleration * dt

    rpy = np.asarray([quaternion_to_rpy_deg(value) for value in quaternions])
    rpy = np.rad2deg(np.unwrap(np.deg2rad(rpy), axis=0))
    return positions, rpy


def accumulate_pose_deltas(series: StateSeries) -> Tuple[np.ndarray, np.ndarray]:
    """Compose body-frame deltas, anchored to the first recorded orientation."""
    if len(series) == 0:
        return np.empty((0, 3)), np.empty((0, 3))
    positions = np.empty((len(series), 3))
    quaternions = np.empty((len(series), 4))
    position = np.zeros(3)
    first_delta_quaternion = series.delta_quaternion[0]
    first_delta_norm = np.linalg.norm(first_delta_quaternion)
    if first_delta_norm == 0.0:
        first_delta_quaternion = np.asarray([0.0, 0.0, 0.0, 1.0])
    else:
        first_delta_quaternion = first_delta_quaternion / first_delta_norm
    first_orientation = series.quaternion[0]
    first_orientation = first_orientation / np.linalg.norm(first_orientation)
    first_delta_inverse = np.asarray(
        [
            -first_delta_quaternion[0],
            -first_delta_quaternion[1],
            -first_delta_quaternion[2],
            first_delta_quaternion[3],
        ]
    )
    # q_current = q_previous * q_delta. Recover q_previous so composing the
    # first delta produces exactly the first absolute orientation in the bag.
    quaternion = quaternion_multiply(first_orientation, first_delta_inverse)
    for index, (delta_position, delta_quaternion) in enumerate(
        zip(series.delta_position, series.delta_quaternion)
    ):
        delta_norm = np.linalg.norm(delta_quaternion)
        if delta_norm == 0.0:
            delta_quaternion = np.asarray([0.0, 0.0, 0.0, 1.0])
        else:
            delta_quaternion = delta_quaternion / delta_norm
        position = position + rotate_vector(quaternion, delta_position)
        quaternion = quaternion_multiply(quaternion, delta_quaternion)
        quaternion = quaternion / np.linalg.norm(quaternion)
        positions[index] = position
        quaternions[index] = quaternion
    rpy = np.asarray([quaternion_to_rpy_deg(value) for value in quaternions])
    rpy = np.rad2deg(np.unwrap(np.deg2rad(rpy), axis=0))
    return positions, rpy


def summary_html(
    bag_path: Path,
    git_branch: str,
    git_commit: str,
    imu: StateSeries,
    raw_imu: ImuSeries,
    lidar: StateSeries,
    gps: GpsSeries,
    output: PoseSeries,
    awsim: PoseSeries,
    gps_alignment: str,
    output_gt_position_error: np.ndarray,
    output_gt_orientation_error: np.ndarray,
    sigma_rows: Sequence[Tuple[str, str]] = (),
) -> str:
    def metric(values: np.ndarray, operation, fallback: str = "n/a") -> str:
        return fallback if values.size == 0 else f"{operation(values):.6g}"

    def component_metrics(
        values: np.ndarray,
        operation,
        labels: Sequence[str],
        unit: str,
        fallback: str = "n/a",
    ) -> str:
        if values.size == 0:
            return fallback
        result = operation(values)
        return ", ".join(
            f"{label}={value:.6g} {unit}" for label, value in zip(labels, result)
        )

    rows = [
        ("Bag", str(bag_path)),
        ("Git branch", git_branch),
        ("Git commit", git_commit),
        ("IMU samples", str(len(imu))),
        ("Raw IMU samples", str(len(raw_imu))),
        (
            "Raw IMU samples with message orientation",
            str(np.count_nonzero(np.isfinite(raw_imu.rpy_deg[:, 0]))),
        ),
        ("LiDAR samples", str(len(lidar))),
        ("Mimosa output samples", str(len(output))),
        ("AWSIM ground truth samples", str(len(awsim))),
        ("Valid GPS samples", str(len(gps))),
        ("GPS position alignment", gps_alignment),
        ("Mimosa output/AWSIM GT matched samples", str(len(output_gt_position_error))),
        (
            "AWSIM GT - Mimosa mean position error",
            component_metrics(
                output_gt_position_error,
                lambda value: np.mean(value, axis=0),
                ("x", "y", "z"),
                "m",
            ),
        ),
        (
            "AWSIM GT - Mimosa position RMSE by axis",
            component_metrics(
                output_gt_position_error,
                lambda value: np.sqrt(np.mean(value**2, axis=0)),
                ("x", "y", "z"),
                "m",
            ),
        ),
        (
            "AWSIM GT - Mimosa maximum absolute position error",
            component_metrics(
                output_gt_position_error,
                lambda value: np.max(np.abs(value), axis=0),
                ("x", "y", "z"),
                "m",
            ),
        ),
        (
            "Mimosa output position RMSE against AWSIM GT",
            metric(
                np.linalg.norm(output_gt_position_error, axis=1),
                lambda value: np.sqrt(np.mean(value**2)),
            )
            + " m",
        ),
        (
            "Mimosa output mean position error against AWSIM GT",
            metric(np.linalg.norm(output_gt_position_error, axis=1), np.mean) + " m",
        ),
        (
            "Mimosa output maximum position error against AWSIM GT",
            metric(np.linalg.norm(output_gt_position_error, axis=1), np.max) + " m",
        ),
        (
            "AWSIM GT - Mimosa mean orientation error",
            component_metrics(
                output_gt_orientation_error,
                lambda value: np.mean(value, axis=0),
                ("roll", "pitch", "yaw"),
                "deg",
            ),
        ),
        (
            "AWSIM GT - Mimosa orientation RMSE by angle",
            component_metrics(
                output_gt_orientation_error,
                lambda value: np.sqrt(np.mean(value**2, axis=0)),
                ("roll", "pitch", "yaw"),
                "deg",
            ),
        ),
        (
            "AWSIM GT - Mimosa maximum absolute orientation error",
            component_metrics(
                output_gt_orientation_error,
                lambda value: np.max(np.abs(value), axis=0),
                ("roll", "pitch", "yaw"),
                "deg",
            ),
        ),
        (
            "Mimosa output mean absolute orientation error against AWSIM GT",
            metric(np.abs(output_gt_orientation_error), np.mean) + " deg",
        ),
        (
            "Mimosa output maximum absolute orientation error against AWSIM GT",
            metric(np.abs(output_gt_orientation_error), np.max) + " deg",
        ),
    ]
    rows.extend(sigma_rows)
    return "<table>" + "".join(
        f"<tr><th>{html.escape(label)}</th><td>{html.escape(value)}</td></tr>"
        for label, value in rows
    ) + "</table>"


def write_report(
    output: Path,
    bag_path: Path,
    imu: StateSeries,
    raw_imu: ImuSeries,
    lidar: StateSeries,
    gps: GpsSeries,
    mimosa_output: PoseSeries,
    awsim: PoseSeries,
    mode: ModeSeries,
    status: StatusSeries,
    max_time_difference: float,
    gps_max_time_difference: float,
    gps_alignment: str,
    plotlyjs: str,
) -> None:
    git_branch, git_commit = git_revision()
    # Mode/status are stamped with the node clock, which can differ from the sensor stamps
    # used by every other topic. Shift them onto the data clock so the plots line up.
    clock_offset = status_clock_offset(status)
    if abs(clock_offset) > 0.0:
        print(
            f"Mode/status stamps lead the sensor stamps by {clock_offset:.3f} s; "
            "shifting them onto the sensor clock.",
            file=sys.stderr,
        )
        status = replace(status, time=status.time - clock_offset)
        mode = replace(mode, time=mode.time - clock_offset)
    available_start_times = [
        series.time[0]
        for series in (imu, raw_imu, lidar, gps, mimosa_output, awsim, mode, status)
        if len(series) > 0
    ]
    if not available_start_times:
        raise RuntimeError("The bag contains no usable messages for the report")
    start_time = min(available_start_times)
    imu_time = imu.time - start_time
    raw_imu_time = raw_imu.time - start_time
    lidar_time = lidar.time - start_time
    gps_time = gps.time - start_time
    output_time = mimosa_output.time - start_time
    awsim_time = awsim.time - start_time
    mode_time = mode.time - start_time
    status_time = status.time - start_time
    plot_end_time = max(
        (
            float(times[-1])
            for times in (raw_imu_time, imu_time, lidar_time, gps_time, output_time, awsim_time)
            if len(times) > 0
        ),
        default=0.0,
    )
    mode_spans = mode_segments(mode_time, mode.mode, plot_end_time)
    output_sources = update_source_per_sample(mimosa_output.time, status)
    if mimosa_output.correction_stamp is not None:
        # Color the sample where a late correction takes effect by the correcting sensor.
        correction_sources = update_source_per_sample(mimosa_output.correction_stamp, status)
        output_sources = np.where(correction_sources > 0, correction_sources, output_sources)
        # The status topic may not report corrections; match their stamps to LiDAR states.
        lidar_corrections, _ = nearest_matches(lidar.time, mimosa_output.correction_stamp, 1.0e-6)
        output_sources[lidar_corrections] = 1

    raw_imu_initial_pose_source = "the report origin with identity orientation"
    raw_imu_initial_position = np.zeros(3)
    raw_imu_initial_quaternion = np.asarray([0.0, 0.0, 0.0, 1.0])
    raw_imu_reference = "none"
    if len(mimosa_output) > 0:
        raw_imu_initial_pose_source = "the first Mimosa output pose"
        raw_imu_initial_position = mimosa_output.position[0]
        raw_imu_initial_quaternion = mimosa_output.quaternion[0]
        raw_imu_reference = "mimosa"
    elif len(awsim) > 0:
        raw_imu_initial_pose_source = "the first AWSIM ground-truth pose"
        raw_imu_initial_position = awsim.position[0]
        raw_imu_initial_quaternion = awsim.quaternion[0]
        raw_imu_reference = "awsim"
    raw_imu_integrated_position, raw_imu_integrated_rpy = integrate_imu_measurements(
        raw_imu,
        raw_imu_initial_position,
        raw_imu_initial_quaternion,
    )

    lidar_matches, imu_matches = nearest_matches(imu.time, lidar.time, max_time_difference)
    matched_time = lidar.time[lidar_matches] - start_time
    position_delta = lidar.position[lidar_matches] - imu.position[imu_matches]
    output_matches, imu_output_matches = nearest_matches(
        imu.time, mimosa_output.time, max_time_difference
    )
    output_orientation_error_time = mimosa_output.time[output_matches] - start_time

    rotation = np.eye(3)
    translation = np.zeros(3)
    alignment_source = next(
        (series for series in (imu, lidar, mimosa_output) if len(series) > 0),
        None,
    )
    if len(gps) > 0 and alignment_source is not None:
        source_for_alignment, gps_for_alignment = nearest_matches(
            gps.time, alignment_source.time, gps_max_time_difference
        )
        rotation, translation = estimate_position_alignment(
            alignment_source.position[source_for_alignment],
            gps.position_enu[gps_for_alignment],
            gps_alignment,
        )
    imu_position_aligned = transform_positions(imu.position, rotation, translation)
    lidar_position_aligned = transform_positions(lidar.position, rotation, translation)
    output_position_aligned = transform_positions(
        mimosa_output.position, rotation, translation
    )
    awsim_rotation = np.eye(3)
    awsim_translation = np.zeros(3)
    if len(gps) > 0 and len(awsim) > 0:
        awsim_for_alignment, gps_for_awsim_alignment = nearest_matches(
            gps.time, awsim.time, gps_max_time_difference
        )
        awsim_rotation, awsim_translation = estimate_position_alignment(
            awsim.position[awsim_for_alignment],
            gps.position_enu[gps_for_awsim_alignment],
            gps_alignment,
        )
    awsim_position_aligned = transform_positions(
        awsim.position, awsim_rotation, awsim_translation
    )
    if raw_imu_reference == "mimosa":
        raw_imu_integrated_position = transform_positions(
            raw_imu_integrated_position, rotation, translation
        )
    elif raw_imu_reference == "awsim":
        raw_imu_integrated_position = transform_positions(
            raw_imu_integrated_position, awsim_rotation, awsim_translation
        )
    else:
        raw_imu_integrated_position = transform_positions(
            raw_imu_integrated_position, rotation, np.zeros(3)
        )

    orientation_delta = wrapped_angle_difference_deg(
        lidar.rpy_deg[lidar_matches], imu.rpy_deg[imu_matches]
    )
    imu_cumulative_position, imu_cumulative_rpy = accumulate_pose_deltas(imu)
    lidar_cumulative_position, lidar_cumulative_rpy = accumulate_pose_deltas(lidar)
    # The existing position figures are displayed in the GPS-aligned axes. Deltas
    # are vectors, so apply the alignment rotation without its translation.
    imu_cumulative_position = transform_positions(
        imu_cumulative_position, rotation, np.zeros(3)
    )
    lidar_cumulative_position = transform_positions(
        lidar_cumulative_position, rotation, np.zeros(3)
    )
    imu_cumulative_position = zero_at_first_position(imu_cumulative_position)
    lidar_cumulative_position = zero_at_first_position(lidar_cumulative_position)
    cumulative_position_delta = (
        lidar_cumulative_position[lidar_matches]
        - imu_cumulative_position[imu_matches]
    )
    cumulative_orientation_delta = wrapped_angle_difference_deg(
        lidar_cumulative_rpy[lidar_matches], imu_cumulative_rpy[imu_matches]
    )
    output_orientation_error = wrapped_angle_difference_deg(
        mimosa_output.rpy_deg[output_matches], imu.rpy_deg[imu_output_matches]
    )

    # Per-update corrections. The GT update is the correction ground truth asks for over
    # the same step: GT motion minus predicted motion, both since the previous update.
    # This cancels the drift accumulated before the step.
    prior_matches, updated_matches = match_updates(imu, lidar)
    update_time = lidar.time[updated_matches] - start_time
    update_position_residual = (
        lidar_position_aligned[updated_matches] - imu_position_aligned[prior_matches]
    )
    update_orientation_residual = wrapped_angle_difference_deg(
        lidar.rpy_deg[updated_matches], imu.rpy_deg[prior_matches]
    )
    # A step needs the previous update to be the state its prediction started from.
    steps = np.flatnonzero(np.diff(prior_matches) == 1) + 1
    gt_found, gt_indices = nearest_matches(awsim.time, lidar.time, max_time_difference)
    gt_of_update = np.full(len(lidar), -1)
    gt_of_update[gt_found] = gt_indices
    steps = steps[
        (gt_of_update[updated_matches[steps]] >= 0)
        & (gt_of_update[updated_matches[steps - 1]] >= 0)
    ]
    current = updated_matches[steps]
    previous = updated_matches[steps - 1]
    prior = prior_matches[steps]
    gt_current = gt_of_update[current]
    gt_previous = gt_of_update[previous]
    gt_position_update = (
        awsim_position_aligned[gt_current] - awsim_position_aligned[gt_previous]
    ) - (imu_position_aligned[prior] - lidar_position_aligned[previous])
    gt_orientation_update = wrapped_angle_difference_deg(
        wrapped_angle_difference_deg(awsim.rpy_deg[gt_current], awsim.rpy_deg[gt_previous]),
        wrapped_angle_difference_deg(imu.rpy_deg[prior], lidar.rpy_deg[previous]),
    )
    position_difference = gt_position_update - update_position_residual[steps]
    orientation_difference = wrapped_angle_difference_deg(
        gt_orientation_update, update_orientation_residual[steps]
    )
    # Covariance at each update. Several output samples can share the update stamp; the
    # last one published is the one after the correction.
    position_sigma, orientation_sigma = pose_sigmas(mimosa_output, rotation)
    last = np.searchsorted(mimosa_output.time, lidar.time[current] + 1.0e-6, side="right") - 1
    has_output = last >= 0
    has_output[has_output] = (
        np.abs(mimosa_output.time[last[has_output]] - lidar.time[current][has_output])
        <= 1.0e-3
    )
    sigma_time = update_time[steps][has_output]
    residual_figures = []
    sigma_rows: List[Tuple[str, str]] = []
    for quantity, labels, unit, update_residual, gt_update, difference, sigma in (
        (
            "Position",
            ("x", "y", "z"),
            "m",
            update_position_residual,
            gt_position_update,
            position_difference,
            position_sigma[last[has_output]],
        ),
        (
            "Orientation",
            ("Roll", "Pitch", "Yaw"),
            "deg",
            update_orientation_residual,
            gt_orientation_update,
            orientation_difference,
            orientation_sigma[last[has_output]],
        ),
    ):
        if len(update_time) == 0:
            break
        sigma_rows.extend(sigma_coverage_rows(quantity, labels, difference[has_output], sigma))
        residual_figures.append(
            update_residual_figure(
                f"{quantity} correction per LiDAR update: GTSAM and ground truth",
                labels,
                unit,
                (
                    ("GTSAM update", update_time, update_residual, "#1f77b4"),
                    ("GT update", update_time[steps], gt_update, "#d62728"),
                ),
                mode_spans,
            )
        )
        residual_figures.append(
            update_residual_figure(
                f"{quantity} difference per LiDAR update: GT update - GTSAM update",
                labels,
                unit,
                (("GT update - GTSAM update", update_time[steps], difference, "#9467bd"),),
                mode_spans,
                (sigma_time, sigma),
            )
        )

    imu_position_aligned = zero_at_first_position(imu_position_aligned)
    raw_imu_integrated_position = zero_at_first_position(raw_imu_integrated_position)
    lidar_position_aligned = zero_at_first_position(lidar_position_aligned)
    output_position_aligned = zero_at_first_position(output_position_aligned)
    gps_position = zero_at_first_position(gps.position_enu)
    awsim_position_aligned = zero_at_first_position(awsim_position_aligned)

    imu_gps_matches, gps_imu_matches = nearest_matches(
        gps.time, imu.time, gps_max_time_difference
    )
    lidar_gps_matches, gps_lidar_matches = nearest_matches(
        gps.time, lidar.time, gps_max_time_difference
    )
    output_gps_matches, gps_output_matches = nearest_matches(
        gps.time, mimosa_output.time, gps_max_time_difference
    )
    imu_gps_error = (
        imu_position_aligned[imu_gps_matches] - gps_position[gps_imu_matches]
    )
    lidar_gps_error = (
        lidar_position_aligned[lidar_gps_matches] - gps_position[gps_lidar_matches]
    )
    gps_output_error = (
        gps_position[gps_output_matches] - output_position_aligned[output_gps_matches]
    )
    output_gt_matches, gt_output_matches = nearest_matches(
        awsim.time, mimosa_output.time, max_time_difference
    )
    output_gt_position_error = (
        awsim_position_aligned[gt_output_matches]
        - output_position_aligned[output_gt_matches]
    )
    output_gt_orientation_error = wrapped_angle_difference_deg(
        awsim.rpy_deg[gt_output_matches], mimosa_output.rpy_deg[output_gt_matches]
    )
    imu_cumulative_gt_matches, gt_imu_cumulative_matches = nearest_matches(
        awsim.time, imu.time, max_time_difference
    )
    lidar_cumulative_gt_matches, gt_lidar_cumulative_matches = nearest_matches(
        awsim.time, lidar.time, max_time_difference
    )
    imu_cumulative_gt_position_error = (
        awsim_position_aligned[gt_imu_cumulative_matches]
        - imu_cumulative_position[imu_cumulative_gt_matches]
    )
    lidar_cumulative_gt_position_error = (
        awsim_position_aligned[gt_lidar_cumulative_matches]
        - lidar_cumulative_position[lidar_cumulative_gt_matches]
    )
    imu_cumulative_gt_orientation_error = wrapped_angle_difference_deg(
        awsim.rpy_deg[gt_imu_cumulative_matches],
        imu_cumulative_rpy[imu_cumulative_gt_matches],
    )
    lidar_cumulative_gt_orientation_error = wrapped_angle_difference_deg(
        awsim.rpy_deg[gt_lidar_cumulative_matches],
        lidar_cumulative_rpy[lidar_cumulative_gt_matches],
    )

    imu_error_time = imu.time[imu_gps_matches] - start_time
    lidar_error_time = lidar.time[lidar_gps_matches] - start_time
    output_error_time = mimosa_output.time[output_gps_matches] - start_time
    output_gt_error_time = mimosa_output.time[output_gt_matches] - start_time
    imu_cumulative_gt_error_time = imu.time[imu_cumulative_gt_matches] - start_time
    lidar_cumulative_gt_error_time = lidar.time[lidar_cumulative_gt_matches] - start_time
    figures = []
    for component in range(3):
        figures.append(
            gps_component_figure(
                component,
                raw_imu_time,
                raw_imu_integrated_position,
                imu_time,
                imu_position_aligned,
                imu_cumulative_position,
                lidar_time,
                lidar_position_aligned,
                lidar_cumulative_position,
                output_time,
                output_position_aligned,
                gps_time,
                gps_position,
                awsim_time,
                awsim_position_aligned,
                imu_error_time,
                imu_gps_error,
                lidar_error_time,
                lidar_gps_error,
                output_error_time,
                gps_output_error,
                output_gt_error_time,
                output_gt_position_error,
                matched_time,
                cumulative_position_delta,
                imu_cumulative_gt_error_time,
                imu_cumulative_gt_position_error,
                lidar_cumulative_gt_error_time,
                lidar_cumulative_gt_position_error,
                output_sources,
                output_sources[output_gps_matches],
                output_sources[output_gt_matches],
                mode_spans,
            )
        )

    for component in range(3):
        figures.append(
            orientation_component_figure(
                component,
                raw_imu_time,
                raw_imu_integrated_rpy,
                raw_imu.rpy_deg,
                imu_time,
                imu.rpy_deg,
                imu_cumulative_rpy,
                lidar_time,
                lidar.rpy_deg,
                lidar_cumulative_rpy,
                output_time,
                mimosa_output.rpy_deg,
                awsim_time,
                awsim.rpy_deg,
                matched_time,
                orientation_delta,
                output_orientation_error_time,
                output_orientation_error,
                output_gt_error_time,
                output_gt_orientation_error,
                matched_time,
                cumulative_orientation_delta,
                imu_cumulative_gt_error_time,
                imu_cumulative_gt_orientation_error,
                lidar_cumulative_gt_error_time,
                lidar_cumulative_gt_orientation_error,
                output_sources,
                output_sources[output_matches],
                output_sources[output_gt_matches],
                mode_spans,
            )
        )

    figures.extend(residual_figures)

    if len(status) > 0:
        figures.append(sensor_connection_figure(status_time, status.sensor_connected))
    if len(status) > 0 and len(mimosa_output) > 0:
        figures.append(update_source_figure(output_time, output_sources))

    figures.append(
        gps_trajectory_figure(
            raw_imu_integrated_position,
            imu_position_aligned,
            lidar_position_aligned,
            imu_cumulative_position,
            lidar_cumulative_position,
            output_position_aligned,
            gps_position,
            awsim_position_aligned,
        )
    )

    include_plotlyjs = True if plotlyjs == "inline" else "cdn"
    plot_config = {"responsive": True, "displaylogo": False}
    fragments = [
        pio.to_html(
            figures[0],
            full_html=False,
            include_plotlyjs=include_plotlyjs,
            config=plot_config,
        )
    ]
    for index, figure in enumerate(figures[1:], start=1):
        figure_json = pio.to_json(
            figure, validate=False, pretty=False, remove_uids=True
        ).replace("</", "<\\/")
        height = figure.layout.height or 500
        fragments.append(
            f"""
<section class="lazy-plot-container" data-rendered="false">
  <div id="lazy-plot-{index}" class="lazy-plot" style="height: {height}px">
    <span>Plot loads when scrolled into view.</span>
  </div>
  <script type="application/json" class="plot-spec">{figure_json}</script>
</section>
"""
        )

    summary = summary_html(
        bag_path,
        git_branch,
        git_commit,
        imu,
        raw_imu,
        lidar,
        gps,
        mimosa_output,
        awsim,
        gps_alignment,
        output_gt_position_error,
        output_gt_orientation_error,
        sigma_rows,
    )
    document = f"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Mimosa state and output comparison report</title>
  <style>
    body {{ font-family: sans-serif; max-width: 1500px; margin: auto; padding: 1rem; }}
    h1, h2 {{ color: #263238; }}
    table {{ border-collapse: collapse; margin-bottom: 2rem; }}
    th, td {{ border: 1px solid #cfd8dc; padding: 0.45rem 0.8rem; text-align: left; }}
    th {{ background: #eceff1; }}
    .note {{ color: #455a64; }}
    .lazy-plot {{ width: 100%; display: flex; align-items: center; justify-content: center; }}
  </style>
</head>
<body>
  <h1>Mimosa IMU/LiDAR/output/GPS/AWSIM comparison</h1>
  <p class="note">Mimosa output samples (including the Mimosa error traces) are colored by update source (mode/status stamps were shifted by {-clock_offset:+.3f} s from the node clock to the sensor clock): <span style="color:{SENSOR_COLORS[0]}">IMU</span>, <span style="color:{SENSOR_COLORS[1]}">LiDAR</span>, <span style="color:{SENSOR_COLORS[2]}">radar</span>, <span style="color:{SENSOR_COLORS[-1]}">unknown</span>.</p>
  <p class="note">Mimosa output is shown as it was available in real time: a LiDAR/radar correction appears at the first output sample that includes it, not at the older timestamp of its scan.</p>
  <p class="note">The AWSIM odometry stream is already expressed in ROS coordinates with Z-up.
  Mimosa and AWSIM positions are aligned independently to GPS using {gps_alignment.upper()}.
  The raw IMU pose trace is dead reckoned from angular velocity and linear acceleration. The
  orientation field of the sensor_msgs/Imu message is shown as a separate orientation trace and
  does not affect the integration. The first second is assumed
  stationary to estimate gyroscope bias and world-frame stationary specific force, its initial
  velocity is zero, and its initial pose is taken from
  {raw_imu_initial_pose_source}. The raw measurements are
  also plotted in dedicated three-axis figures. GPS alignment is not applied to orientations.
  Mimosa output is paired to the
  nearest AWSIM
  ground-truth sample within {max_time_difference:.6g} s for position and orientation errors. GPS
  is converted from WGS84 to local ENU and matched within {gps_max_time_difference:.6g} s. Each
  position trace is relative to its own first sample, so every trace begins at (0, 0, 0). Errors
  therefore show relative-motion differences from the start of each source. Only Mimosa output,
  AWSIM ground truth, and their error are visible by default; the other traces can be enabled from
  the legends. Source traces retain their original timestamps. The <code>pose_delta cumsum</code>
  traces in the existing position, orientation, error, and 3D plots compose each source's recorded
  body-frame deltas, anchored to its first recorded orientation; they do not derive increments by
  subtracting absolute states. Each error subplot also includes AWSIM ground truth minus the IMU
  cumsum and AWSIM ground truth minus the LiDAR cumsum.</p>
  <p class="note">The per-update correction figures have one sample per GTSAM LiDAR update, paired
  with the IMU-predicted state of the same graph key and timestamp. The GTSAM update is the state
  after optimization minus the predicted state. The GT update is the AWSIM motion since the previous
  update minus the predicted motion since that update's optimized state, so a perfect correction of
  the step would make the two equal. The difference figures show the GT update minus the GTSAM
  update. Angles are roll/pitch/yaw differences.</p>
  <p class="note">The dashed lines on the difference figures are &plusmn;1, 2 and 3&sigma; from the
  Mimosa odometry covariance at each update; only 3&sigma; is shown until the others are enabled
  from the legend. The difference is the change in error over one step, while
  the covariance is the uncertainty of the whole pose, so the lines are a scale reference and not a
  consistency test.</p>
  <h2>Summary</h2>
  {summary}
  {''.join(fragments)}
  <script>
    (() => {{
      const plotConfig = {json.dumps(plot_config)};
      const containers = document.querySelectorAll('.lazy-plot-container');

      function renderPlot(container) {{
        if (container.dataset.rendered !== 'false') return;
        container.dataset.rendered = 'loading';
        container.dataset.releaseAfterLoad = 'false';
        const graph = container.querySelector('.lazy-plot');
        const spec = JSON.parse(container.querySelector('.plot-spec').textContent);
        Plotly.newPlot(graph, spec.data, spec.layout, plotConfig)
          .then(() => {{
            container.dataset.rendered = 'true';
            if (container.dataset.releaseAfterLoad === 'true') releasePlot(container);
          }})
          .catch((error) => {{
            container.dataset.rendered = 'error';
            graph.textContent = `Could not render plot: ${{error}}`;
          }});
      }}

      function releasePlot(container) {{
        if (container.dataset.rendered === 'loading') {{
          container.dataset.releaseAfterLoad = 'true';
          return;
        }}
        if (container.dataset.rendered !== 'true') return;
        const graph = container.querySelector('.lazy-plot');
        Plotly.purge(graph);
        graph.innerHTML = '<span>Plot loads when scrolled into view.</span>';
        container.dataset.rendered = 'false';
      }}

      const observer = new IntersectionObserver(
        (entries) => {{
          for (const entry of entries) {{
            if (entry.isIntersecting) renderPlot(entry.target);
            else releasePlot(entry.target);
          }}
        }},
        {{ rootMargin: '600px 0px' }}
      );
      containers.forEach((container) => observer.observe(container));
    }})();
  </script>
</body>
</html>
"""
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(document, encoding="utf-8")


def default_output_path(bag_path: Path) -> Path:
    if bag_path.is_dir():
        return bag_path / "mimosa_report.html"
    return bag_path.with_name(f"{bag_path.stem}_mimosa_report.html")


def find_profile_config(profile: str) -> List[Path]:
    script_path = Path(__file__).resolve()
    roots = (script_path.parents[1], script_path.parents[2] / "share/mimosa")
    for root in roots:
        config_dir = root / "config" / profile
        files = sorted(config_dir.glob("*.yaml")) if config_dir.is_dir() else []
        if files:
            return files
    searched = ", ".join(str(root / "config" / profile) for root in roots)
    raise FileNotFoundError(f"Could not find YAML configuration for profile '{profile}'; searched: {searched}")


def hardware_param(profile_config: List[Path], dotted_key: str) -> Optional[str]:
    """Read a dotted key (e.g. imu.topic) from the profile's hardware_params.yaml."""
    path = next((c for c in profile_config if c.name == "hardware_params.yaml"), None)
    if path is None:
        return None
    try:
        import yaml

        value = yaml.safe_load(path.read_text()) or {}
    except (ImportError, OSError, ValueError):
        return None
    for key in dotted_key.split("."):
        value = value.get(key) if isinstance(value, dict) else None
    return str(value) if value else None


def copy_profile_config(output: Path, profile: str, configs: List[Path]) -> List[Path]:
    destinations = []
    for config in configs:
        destination = output.parent / f"{profile}_{config.name}"
        shutil.copy2(config, destination)
        destinations.append(destination)
    return destinations


def main() -> int:
    args = parse_args()
    if args.max_time_difference < 0.0:
        raise SystemExit("--max-time-difference must be non-negative")
    if args.gps_max_time_difference < 0.0:
        raise SystemExit("--gps-max-time-difference must be non-negative")
    try:
        profile_config = find_profile_config(args.profile)
    except FileNotFoundError as exc:
        raise SystemExit(str(exc)) from exc
    if args.raw_imu_topic is None:
        args.raw_imu_topic = hardware_param(profile_config, "imu.topic") or DEFAULT_RAW_IMU_TOPIC
    print(f"Raw IMU topic: {args.raw_imu_topic}")
    load_plotly()

    try:
        series, raw_imu, gps, mimosa_output, awsim, mode, status = read_bag(
            args.bag.expanduser(),
            args.imu_topic,
            args.raw_imu_topic,
            args.lidar_topic,
            args.gps_topic,
            args.odometry_topic,
            args.awsim_topic,
            args.mode_topic,
            args.status_topic,
        )
    except (FileNotFoundError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from exc

    imu = series[args.imu_topic]
    lidar = series[args.lidar_topic]
    if not any(
        len(series) > 0 for series in (imu, raw_imu, lidar, gps, mimosa_output, awsim)
    ):
        raise SystemExit(
            "The bag contains no usable messages for the report: "
            f"IMU={len(imu)}, raw IMU={len(raw_imu)}, LiDAR={len(lidar)}, "
            f"valid GPS fixes={len(gps)}, "
            f"Mimosa output={len(mimosa_output)}, AWSIM ground truth={len(awsim)}"
        )

    output = args.output.expanduser() if args.output else default_output_path(args.bag.expanduser())
    write_report(
        output,
        args.bag.expanduser(),
        imu,
        raw_imu,
        lidar,
        gps,
        mimosa_output,
        awsim,
        mode,
        status,
        args.max_time_difference,
        args.gps_max_time_difference,
        args.gps_alignment,
        args.plotlyjs,
    )
    copied_configs = copy_profile_config(output, args.profile, profile_config)
    print(f"Report written to: {output.resolve()}")
    for copied_config in copied_configs:
        print(f"{args.profile} configuration copied to: {copied_config.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
