#!/usr/bin/env python3
"""Compare Mimosa pre-GTSAM IMU/LiDAR states with GPS and AWSIM ground truth."""

from __future__ import annotations

import argparse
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

import report_style as style
from report_style import Chip, Plot, Section

EXPECTED_TYPE = "mimosa_msgs/msg/FactorGraphState"
IMU_TYPE = "sensor_msgs/msg/Imu"
GPS_TYPE = "sensor_msgs/msg/NavSatFix"
ODOMETRY_TYPE = "nav_msgs/msg/Odometry"
DEFAULT_IMU_TOPIC = "/debug/imu/state"
DEFAULT_RAW_IMU_TOPIC = "/sensing/imu/imu_error"
DEFAULT_LIDAR_TOPIC = "/debug/lidar/state"
DEFAULT_GPS_TOPIC = "/awsim/sensing/gnss/nav_sat_fix"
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
SENSOR_COLORS = {0: style.BLUE, 1: style.ORANGE, 2: style.VIOLET, -1: style.MUTED}
AXES = ("x", "y", "z")
ANGLES = ("roll", "pitch", "yaw")

go = None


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
    global go
    try:
        import plotly.graph_objects as plotly_go
    except ImportError as exc:
        raise SystemExit(
            "Plotly is required. Install the package dependency with rosdep or run "
            "'sudo apt install python3-plotly'."
        ) from exc
    go = plotly_go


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
    # Those late graph correction messages themselves, at their own stamps.
    corrections: Optional["PoseSeries"] = None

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
            "sensor_msgs/msg/Imu input topic, used for the time span of the report "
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
        default="none",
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
    Such late messages are left out of the series and their stamp is attached to the next
    in-order sample, the first one that includes the correction. The messages themselves
    are kept in series.corrections for the values that belong to the scan time.
    """
    kept: List[DecodedPose] = []
    correction_stamps: List[float] = []
    late: List[DecodedPose] = []
    latest = -math.inf
    pending = math.nan
    for item in records:
        if item.timestamp <= latest:
            pending = item.timestamp
            late.append(item)
            continue
        latest = item.timestamp
        kept.append(item)
        correction_stamps.append(pending)
        pending = math.nan
    # kept is already strictly increasing, so the sort below does not reorder it.
    series = records_to_pose_series(kept)
    series.correction_stamp = np.asarray(correction_stamps)
    series.corrections = records_to_pose_series(late)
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


def add_uncertainty(
    figure: go.Figure,
    row: int,
    col: int,
    time: np.ndarray,
    sigma: np.ndarray,
    unit: str,
    error: np.ndarray,
    initial: Optional[Tuple[float, float]] = None,
) -> None:
    """Band of +-3 sigma and hidden lines of +-1 sigma around zero.

    initial is (time, 1-sigma) of the state before any LiDAR update; the bounds start from it,
    but the default range leaves it out because it would flatten the error.
    """

    def add_bound(x, y, name, legend, **kwargs):
        figure.add_trace(
            go.Scatter(
                x=x, y=y, name=name, legendgroup=name, showlegend=legend,
                hovertemplate="%{y:.4g}", **{"mode": "lines", **kwargs},
            ),
            row=row,
            col=col,
        )

    line = {"color": style.BLUE, "width": 1}
    for sign, fill in ((-1, None), (1, "tonexty")):
        add_bound(
            time, sign * 3.0 * sigma, "uncertainty ±3σ", row == 1 and sign > 0, fill=fill,
            fillcolor="rgba(37,125,224,0.25)", line=line,
        )
    for sign in (-1, 1):
        add_bound(
            time, sign * sigma, "±1σ", row == 1 and sign > 0, visible="legendonly",
            line={**line, "dash": "dash"},
        )
    if initial is None:
        return
    initial_time, initial_sigma = initial
    limit = 1.1 * np.nanmax(np.concatenate((np.abs(error), 3.0 * sigma)))
    figure.update_yaxes(range=[-limit, limit], row=row, col=col)
    for sign in (-1, 1):
        add_bound(
            [initial_time, time[0]], sign * 3.0 * np.array([initial_sigma, sigma[0]]),
            "initial state ±3σ", False, mode="lines+markers",
            line={"color": style.MUTED, "width": 1, "dash": "dot"},
            marker={"symbol": "diamond", "size": [9, 0]},
        )
    figure.add_annotation(
        x=0.01, xref="x domain", xanchor="left", y=0.98, yref="y domain", yanchor="top",
        text=f"initial state: 3σ = ±{3.0 * initial_sigma:.3g} {unit}", showarrow=False,
        font={"size": 11, "color": style.MUTED}, bgcolor="rgba(255,255,255,0.85)",
        row=row, col=col,
    )


def pose_figure(
    what: str,
    labels: Sequence[str],
    unit: str,
    output: Tuple[np.ndarray, np.ndarray],
    truth: Tuple[np.ndarray, np.ndarray],
    error: Tuple[np.ndarray, np.ndarray],
    sigma: Tuple[np.ndarray, np.ndarray],
    initial_sigma: Optional[Tuple[float, np.ndarray]] = None,
    gps: Optional[Tuple[np.ndarray, np.ndarray]] = None,
    gps_error: Optional[Tuple[np.ndarray, np.ndarray]] = None,
    mode_spans: Optional[List[Tuple[float, float, int]]] = None,
) -> go.Figure:
    """One row per component. Left: ground truth, Mimosa and GPS. Right: error and uncertainty.

    Every series is (time, values); sigma holds the 1-sigma that Mimosa claims.
    """
    titles = [title for label in labels for title in (f"{what} {label}", f"{what} {label} error")]
    figure = style.panels(3, 2, titles, panel_height=230)
    for row, label in enumerate(labels, start=1):
        style.zero_line(figure, row, 2)
        if len(sigma[0]):
            add_uncertainty(
                figure, row, 2, sigma[0], sigma[1][:, row - 1], unit, error[1][:, row - 1],
                None if initial_sigma is None else (initial_sigma[0], initial_sigma[1][row - 1]),
            )
        for series, name, col, color, size in (
            (truth, "ground truth", 1, style.INK, 3),
            (output, "MIMOSA output", 1, style.BLUE, 3),
            (error, "error", 2, style.ORANGE, 3),
            (gps, "GPS", 1, style.VIOLET, 4),
            (gps_error, "GPS", 2, style.VIOLET, 4),
        ):
            if series is None or not len(series[0]):
                continue
            # The panel titles name the error, so it has no legend entry.
            style.add_points(
                figure, series[0], series[1][:, row - 1], name, row, col, color, size=size,
                legend=False if name == "error" else None,
            )
            if name == "GPS":
                figure.data[-1].visible = "legendonly"
        figure.update_yaxes(title_text=f"{label} [{unit}]", row=row, col=1)
        figure.update_yaxes(title_text=f"{label} error [{unit}]", row=row, col=2)
    add_mode_background(figure, mode_spans)
    return figure


def updates_per_second(
    update_time: np.ndarray, end_time: float
) -> Tuple[np.ndarray, np.ndarray, float]:
    """Start of each full second, the updates in it, and their median after the first update."""
    seconds = np.arange(int(end_time))
    count = np.histogram(update_time, bins=np.arange(int(end_time) + 1))[0]
    running = seconds >= update_time[0] if len(update_time) else np.zeros(len(seconds), dtype=bool)
    return seconds, count, float(np.median(count[running])) if running.any() else 0.0


def sensor_figure(
    status_time: np.ndarray,
    sensor_connected: np.ndarray,
    output_time: np.ndarray,
    output_sources: np.ndarray,
    sensors: Sequence[int],
    end_time: float,
    mode_spans: Optional[List[Tuple[float, float, int]]] = None,
) -> go.Figure:
    """When each sensor was connected, and below it the updates of each sensor over time."""
    updating = [index for index in sensors if (output_sources == index).any()]
    titles = ["Sensor connection"] + (["Updates per second"] if updating else [])
    figure = style.panels(len(titles), 1, titles, panel_height=max(130, 55 * len(sensors)))

    def add_bars(row, name, color, **kwargs):
        figure.add_trace(
            go.Bar(
                name=name,
                legendgroup=name,
                showlegend=all(trace.name != name for trace in figure.data),
                marker={"color": color, "line": {"width": 0}},
                **kwargs,
            ),
            row=row,
            col=1,
        )

    for index in sensors:
        spans = mode_segments(status_time, sensor_connected[:, index].astype(int), end_time)
        for state, name, color in ((1, "connected", style.AQUA), (0, "disconnected", style.LATE)):
            selected = [(start, end) for start, end, value in spans if value == state]
            if selected:
                add_bars(
                    1, name, color, orientation="h", width=0.5,
                    y=[SENSOR_NAMES[index]] * len(selected),
                    base=[start for start, _ in selected],
                    x=[end - start for start, end in selected],
                    hovertext=[
                        f"{SENSOR_NAMES[index]} {name} from {start:.1f} s to {end:.1f} s"
                        for start, end in selected
                    ],
                    hoverinfo="text",
                )
    usual_height = 0.7  # of a row, which leaves room for seconds with more updates than usual
    for level, index in enumerate(updating):
        seconds, count, usual = updates_per_second(output_time[output_sources == index], end_time)
        name = SENSOR_NAMES[index]
        some = count > 0
        add_bars(
            2, f"{name} updates", SENSOR_COLORS[index], x=seconds[some] + 0.5,
            y=np.minimum(usual_height * count[some] / max(usual, 1.0), 0.95), base=level, width=0.9,
            customdata=count[some],
            hovertemplate=f"{name}: %{{customdata}} updates in this second<extra></extra>",
        )
    if updating:
        figure.update_yaxes(
            tickvals=[level + usual_height / 2 for level in range(len(updating))],
            ticktext=[SENSOR_NAMES[index] for index in updating],
            range=[-0.1, len(updating)], showgrid=False, row=2, col=1,
        )
    # Without an update a second has no bar, so the first panel fixes the time axis for all.
    figure.update_xaxes(range=[0, end_time])
    figure.update_layout(barmode="overlay", hovermode="closest")
    add_mode_background(figure, mode_spans)
    return figure


def mode_segments(
    mode_time: np.ndarray, mode: np.ndarray, end_time: float
) -> List[Tuple[float, float, int]]:
    """(start, end, mode) spans; each mode lasts until the next change (or end_time)."""
    if len(mode_time) == 0:
        return []
    changes = np.flatnonzero(np.concatenate(([True], np.diff(mode) != 0)))
    ends = np.append(mode_time[changes[1:]], end_time)
    return [
        (float(mode_time[index]), float(end), int(mode[index]))
        for index, end in zip(changes, ends)
        if end > mode_time[index]
    ]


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
                name=MODE_NAMES.get(value, str(value)).replace("_", " ").lower() + " mode",
            ),
            row=1,
            col=1,
        )


def trajectory_figure(
    output_position: np.ndarray,
    gps_position: np.ndarray,
    awsim_position: np.ndarray,
) -> go.Figure:
    figure = go.Figure()
    for name, position, color, visible in (
        ("ground truth", awsim_position, style.INK, True),
        ("MIMOSA output", output_position, style.BLUE, True),
        ("GPS", gps_position, style.VIOLET, "legendonly"),
    ):
        if len(position):
            figure.add_trace(
                go.Scatter3d(
                    x=position[:, 0],
                    y=position[:, 1],
                    z=position[:, 2],
                    name=name,
                    mode="lines+markers",
                    line={"color": color, "width": 1},
                    marker={"color": color, "size": 2},
                    visible=visible,
                )
            )
    # Every path starts at the origin, so one start point is enough; the end points differ.
    paths = [
        (name, position)
        for name, position in (("ground truth", awsim_position), ("MIMOSA output", output_position))
        if len(position)
    ]
    for label, points, color, symbol in (
        ("start", [("all paths", position[0]) for _, position in paths[:1]], style.AQUA, "circle"),
        ("end", [(name, position[-1]) for name, position in paths], style.LATE, "diamond"),
    ):
        if points:
            figure.add_trace(
                go.Scatter3d(
                    x=[point[0] for _, point in points],
                    y=[point[1] for _, point in points],
                    z=[point[2] for _, point in points],
                    name=label,
                    mode="markers+text",
                    text=[label] + [""] * (len(points) - 1),  # the end points nearly coincide
                    textposition="top center",
                    textfont={"size": 14, "color": color},
                    marker={"color": color, "size": 7, "symbol": symbol},
                    customdata=[name for name, _ in points],
                    hovertemplate=(
                        f"{label} of %{{customdata}}<br>"
                        "x %{x:.2f} m, y %{y:.2f} m, z %{z:.2f} m<extra></extra>"
                    ),
                )
            )
    positions = np.vstack((output_position, gps_position, awsim_position))
    positions = positions[np.isfinite(positions).all(axis=1)]

    # Look from the side of the (0, 0, 0) start point out along the path.
    middle = (
        (positions.min(axis=0) + positions.max(axis=0)) / 2.0
        if len(positions)
        else np.zeros(3)
    )
    toward_origin = -middle[:2]
    length = np.linalg.norm(toward_origin)
    toward_origin = (
        toward_origin / length if length > 0.0 else np.array([0.0, -1.0])
    )
    eye = {
        "x": float(2.3 * toward_origin[0]),
        "y": float(2.3 * toward_origin[1]),
        "z": 1.2,
    }

    # Box sides proportional to the data extents, i.e. true scale. The longest side
    # is fixed so that the camera distance frames every run alike.
    spans = np.ptp(positions, axis=0) if len(positions) else np.ones(3)
    ratios = np.maximum(spans / max(spans.max(), 1e-9), 0.02) * 2.0

    axis = {
        "gridcolor": style.GRID,
        "backgroundcolor": "#ffffff",
        "tickfont": {"size": 11, "color": style.MUTED},
        "exponentformat": "power",
    }
    figure.update_layout(
        height=700,
        template="plotly_white",
        margin={"l": 0, "r": 0, "t": 40, "b": 0},
        font={"family": style.FONT, "color": style.INK},
        legend={
            "orientation": "h",
            "x": 0,
            "xanchor": "left",
            "y": 1,
            "yref": "container",
            "yanchor": "top",
            "font": {"size": 13, "color": style.INK},
            "itemsizing": "constant",
        },
        scene={
            "xaxis": {"title": "East [m]", **axis},
            "yaxis": {"title": "North [m]", **axis},
            "zaxis": {"title": "Up [m]", "nticks": 3, **axis},
            # One metre has the same length on every axis.
            "aspectmode": "manual",
            "aspectratio": dict(zip("xyz", ratios.tolist())),
            "camera": {"eye": eye, "center": {"x": 0.0, "y": 0.0, "z": -0.35}},
        },
    )
    return figure


def wrapped_angle_difference_deg(first: np.ndarray, second: np.ndarray) -> np.ndarray:
    return (first - second + 180.0) % 360.0 - 180.0


def error_chips(
    time: np.ndarray, error: np.ndarray, sigma: Tuple[np.ndarray, np.ndarray], unit: str
) -> List[Chip]:
    """Typical, largest and final size of an error vector, and its share inside +-3 sigma."""
    size = np.linalg.norm(error, axis=1)
    size = size[np.isfinite(size)]
    if not len(size):
        return []
    chips = [
        Chip("typical error", f"{np.median(size):.3g} {unit}"),
        Chip("largest error", f"{size.max():.3g} {unit}"),
        Chip("error at the end", f"{size[-1]:.3g} {unit}"),
    ]
    sigma_time, sigma_values = sigma
    if len(sigma_time):
        covered = (time >= sigma_time[0]) & (time <= sigma_time[-1])
        if covered.any():
            bound = np.column_stack(
                [np.interp(time[covered], sigma_time, values) for values in sigma_values.T]
            )
            inside = (np.abs(error[covered]) <= 3.0 * bound).mean()
            chips.append(Chip("error within ±3σ", f"{100 * inside:.0f} %"))
    return chips


def sensor_chips(
    output_time: np.ndarray, output_sources: np.ndarray, sensors: Sequence[int], end_time: float
) -> List[Chip]:
    """Usual update rate and longest pause of every sensor that updated the output."""
    chips = []
    for index in sensors:
        update_time = output_time[output_sources == index]
        if len(update_time) < 2:
            continue
        name = SENSOR_NAMES[index]
        usual = updates_per_second(update_time, end_time)[2]
        if usual > 0:
            chips.append(Chip(f"usual {name} updates", f"{usual:.0f} per s"))
        pause = np.diff(update_time).max()
        pause_text = f"{pause:.1f} s" if pause >= 1.0 else f"{pause * 1e3:.0f} ms"
        chips.append(Chip(f"longest time without {name} update", pause_text))
    return chips


def write_report(
    output: Path,
    bag_path: Path,
    topics: Dict[str, str],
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
    gps_time = gps.time - start_time
    output_time = mimosa_output.time - start_time
    awsim_time = awsim.time - start_time
    mode_time = mode.time - start_time
    status_time = status.time - start_time
    plot_end_time = max(
        (
            float(series.time[-1]) - start_time
            for series in (raw_imu, imu, lidar, gps, mimosa_output, awsim)
            if len(series) > 0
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
    # Uncertainty at each LiDAR update. Several messages can share the update stamp: the late
    # correction messages are placed after the in-order samples, so that the stable sort
    # and side="right" pick the one published after the correction.
    sources = [mimosa_output]
    if mimosa_output.corrections is not None:
        sources.append(mimosa_output.corrections)
    pose_time = np.concatenate([source.time for source in sources])
    sigmas = [pose_sigmas(source, rotation) for source in sources]
    order = np.argsort(pose_time, kind="stable")
    pose_time = pose_time[order]
    position_sigma = np.concatenate([position for position, _ in sigmas])[order]
    orientation_sigma = np.concatenate([orientation for _, orientation in sigmas])[order]
    known = np.isfinite(position_sigma).all(axis=1) & np.isfinite(orientation_sigma).all(axis=1)
    last = np.searchsorted(pose_time, lidar.time + 1.0e-6, side="right") - 1
    update_time, last = lidar.time[last >= 0], last[last >= 0]
    last = last[(np.abs(pose_time[last] - update_time) <= 1.0e-3) & known[last]]
    sigma_time = pose_time[last] - start_time
    position_sigma_at_update = (sigma_time, position_sigma[last])
    orientation_sigma_at_update = (sigma_time, orientation_sigma[last])
    # The first recorded covariance is the prior if it precedes the first LiDAR update.
    initial_orientation_sigma = None
    if len(last) and pose_time[np.argmax(known)] < pose_time[last[0]] - 1.0e-3:
        first = np.argmax(known)
        initial_orientation_sigma = (pose_time[first] - start_time, orientation_sigma[first])

    output_position_aligned = zero_at_first_position(output_position_aligned)
    gps_position = zero_at_first_position(gps.position_enu)
    awsim_position_aligned = zero_at_first_position(awsim_position_aligned)

    output_gps_matches, gps_output_matches = nearest_matches(
        gps.time, mimosa_output.time, gps_max_time_difference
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

    pose_topics = [
        (topics[key], role)
        for key, role, series in (
            ("odometry", "MIMOSA output and covariance", mimosa_output),
            ("awsim", "ground truth", awsim),
            ("lidar", "stamps of the LiDAR updates", lidar),
        )
        if len(series)
    ]
    gps_topics = [(topics["gps"], "GPS")] if len(gps) else []
    mode_topics = [(topics["mode"], "navigation mode")] if mode_spans else []
    error_time = output_time[output_gt_matches]
    pose_caption = (
        "<b>Left:</b> the closer blue is to black, the better. <b>Right:</b> the ground truth minus "
        "the MIMOSA output; zero is perfect."
        + (
            " The band is the uncertainty MIMOSA claims. If it is realistic, almost all of the error "
            "lies inside it. Click ±1σ in the legend to show the narrower bound."
            if len(sigma_time)
            else ""
        )
        + (" The background color is the navigation mode." if mode_spans else "")
    )
    realtime_details = (
        "<p>The MIMOSA output is shown as it was available in real time: a LiDAR or radar correction "
        "appears at the first output sample that includes it, not at the older stamp of its scan. "
        "Each output sample is compared with the nearest ground truth sample within "
        f"{max_time_difference:.6g} s.</p>"
        + (
            "<p>The uncertainty is the square root of the diagonal of the odometry covariance at "
            "each LiDAR update, joined by straight lines.</p>"
            if len(sigma_time)
            else ""
        )
    )
    initial_details = (
        "<p>The dotted line starts at the uncertainty of the initial state, before any LiDAR update. "
        "It is off scale by default; use Autoscale to see it.</p>"
        if initial_orientation_sigma is not None
        else ""
    )
    clock_details = (
        f"<p>The mode and status stamps were shifted by {-clock_offset:+.3f} s, from the node clock "
        "to the sensor clock.</p>"
        if len(status) or mode_spans
        else ""
    )

    position_chips = error_chips(
        error_time, output_gt_position_error, position_sigma_at_update, "m"
    )
    if len(awsim) > 1:
        distance = np.linalg.norm(np.diff(awsim.position, axis=0), axis=1).sum()
        position_chips.insert(0, Chip("distance travelled", f"{distance:,.0f} m"))

    sections = []
    if len(mimosa_output) or len(awsim) or len(gps):
        sections.append(
            Section(
                "Position",
                "Position of the vehicle relative to where each source started.",
                [
                    Plot(
                        "Position and error",
                        pose_caption
                        + (
                            " Click GPS in the legend to show it, and GPS minus MIMOSA on the right."
                            if len(gps)
                            else ""
                        ),
                        pose_figure(
                            "Position",
                            AXES,
                            "m",
                            (output_time, output_position_aligned),
                            (awsim_time, awsim_position_aligned),
                            (error_time, output_gt_position_error),
                            position_sigma_at_update,
                            None,
                            (gps_time, gps_position),
                            (output_time[output_gps_matches], gps_output_error),
                            mode_spans,
                        ),
                    )
                ],
                chips=position_chips,
                topics=style.used_topics(*pose_topics, *gps_topics, *mode_topics),
                details=realtime_details
                + "<p>Each trace is relative to its own first sample, so every trace begins at zero."
                + (
                    " GPS is converted from WGS84 to local east, north, up and matched within "
                    f"{gps_max_time_difference:.6g} s. Alignment of MIMOSA and the ground truth to "
                    f"GPS: {gps_alignment}."
                    if len(gps)
                    else ""
                )
                + f"</p>{clock_details}",
            )
        )
    if len(mimosa_output) or len(awsim):
        sections.append(
            Section(
                "Orientation",
                "Roll, pitch and yaw of the vehicle.",
                [
                    Plot(
                        "Orientation and error",
                        pose_caption,
                        pose_figure(
                            "Orientation",
                            ANGLES,
                            "deg",
                            (output_time, mimosa_output.rpy_deg),
                            (awsim_time, awsim.rpy_deg),
                            (error_time, output_gt_orientation_error),
                            orientation_sigma_at_update,
                            initial_orientation_sigma,
                            mode_spans=mode_spans,
                        ),
                    )
                ],
                chips=error_chips(
                    error_time, output_gt_orientation_error, orientation_sigma_at_update, "deg"
                ),
                topics=style.used_topics(*pose_topics, *mode_topics),
                details=f"{realtime_details}<p>Orientations are absolute: they are not aligned to "
                "GPS or to the first sample. The error size in the key numbers combines roll, pitch "
                f"and yaw.</p>{initial_details}{clock_details}",
            )
        )
    # A sensor that never connected and never updated the state is not part of this recording.
    sensors = [
        index
        for index in range(len(SENSOR_NAMES))
        if status.sensor_connected[:, index].any() or (output_sources == index).any()
    ]
    if len(status) > 0 and sensors:
        sections.append(
            Section(
                "Sensor Updates",
                "Whether each sensor was connected, and how often it updated the MIMOSA output.",
                [
                    Plot(
                        "Sensor connection and update rate",
                        "<b>Top:</b> green means connected and red means disconnected. <b>Below:</b> one bar "
                        "per second for each sensor. All bars of a sensor at the same height is healthy. A "
                        "lower bar is a second with fewer updates than usual, and a gap is no updates at "
                        "all. Hover over a bar for the number."
                        + (" The background color is the navigation mode." if mode_spans else ""),
                        sensor_figure(
                            status_time,
                            status.sensor_connected,
                            output_time,
                            output_sources,
                            sensors,
                            plot_end_time,
                            mode_spans,
                        ),
                    )
                ],
                chips=sensor_chips(output_time, output_sources, sensors, plot_end_time),
                topics=style.used_topics(
                    (topics["status"], "sensor connection and update source"),
                    *([(topics["odometry"], "MIMOSA output")] if len(mimosa_output) else []),
                ),
                details="<p>Sensors that never connected are not shown. An output sample is a LiDAR or "
                "radar update if it is the first one that includes a correction from that sensor. "
                "All other samples are IMU updates. The usual number of updates is the median over "
                "the seconds after the first update of the sensor. The bar height is relative to it, "
                "so sensors with different rates can be compared. The last, incomplete second is left out.</p>"
                f"{clock_details}",
            )
        )
    if len(mimosa_output) or len(awsim) or len(gps):
        sections.append(
            Section(
                "3D Trajectory",
                "The path of the vehicle in space, drawn to scale.",
                [
                    Plot(
                        "Trajectory",
                        "Drag to rotate and scroll to zoom. The closer blue is to black, the better. The green "
                        "point is the start and the red points are the ends of both paths."
                        + (" Click GPS in the legend to show it." if len(gps) else ""),
                        trajectory_figure(
                            output_position_aligned, gps_position, awsim_position_aligned
                        ),
                    )
                ],
                topics=style.used_topics(*pose_topics[:-1] if len(lidar) else pose_topics, *gps_topics),
            )
        )

    missing = [
        f"{topics[key]} ({role})"
        for key, role, series in (
            ("odometry", "MIMOSA output", mimosa_output),
            ("awsim", "ground truth", awsim),
            ("lidar", "stamps of the LiDAR updates", lidar),
            ("gps", "valid GPS fixes", gps),
            ("mode", "navigation mode", mode),
            ("status", "sensor connection and update source", status),
        )
        if len(series) == 0
    ]
    info = [
        ("Recording name", bag_path.resolve().name),
        ("Topic name", topics["odometry"]),
        ("Length", f"{plot_end_time:.1f} s"),
        ("Number of messages", f"{len(mimosa_output):,}"),
        ("Git branch", git_branch),
        ("Git commit", git_commit),
    ]
    style.write_page(
        output,
        "MIMOSA Report",
        "",
        sections,
        missing=missing,
        info=info,
        embed_plotly=plotlyjs == "inline",
    )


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
        {
            "odometry": args.odometry_topic,
            "awsim": args.awsim_topic,
            "lidar": args.lidar_topic,
            "gps": args.gps_topic,
            "mode": args.mode_topic,
            "status": args.status_topic,
        },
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
