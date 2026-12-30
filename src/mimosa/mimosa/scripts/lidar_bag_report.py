#!/usr/bin/env python3
"""Plot report for MIMOSA lidar topics in a ROS 2 bag.

Reads the lidar PointCloud2 topic (header stamps only), ``/debug/lidar/state``
(FactorGraphState, the record of the scans when there are no point clouds) and
the lidar innovation (``/mimosa_node/lidar/geometric/pose_innovation``), and
writes one self-contained, interactive Plotly HTML report: point cloud timing
and, when available, the innovation and the IMU bias innovation
(``/mimosa_node/graph/imu_bias_innovation``). The IMU prediction
(``/mimosa_node/lidar/manager/imu_prediction``) and ground truth
(``/awsim/gt/odometry``) give the true innovation it is compared with. The
MIMOSA topics are only published by -DMIMOSA_VERBOSE=ON builds.

Run with ROS 2 and the workspace sourced, using the venv that has plotly:

    source /opt/ros/jazzy/setup.bash && source install/local_setup.bash
    .venv/bin/python src/mimosa/src/mimosa/mimosa/scripts/lidar_bag_report.py <bag_dir> -o report.html
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

import report_style as style
from report_style import Chip, Plot, Section

CLOUD_TOPIC = "/awsim/sensing/lidar/front/pointcloud_raw"
STATE_TOPIC = "/debug/lidar/state"
GT_TOPIC = "/awsim/gt/odometry"
CORRECTION_TOPIC = "/mimosa_node/lidar/geometric/pose_innovation"
OLD_CORRECTION_TOPIC = "/mimosa_node/lidar/geometric/pose_correction"  # its name in older bags
IMU_DELTA_TOPIC = "/mimosa_node/lidar/manager/imu_prediction"
BIAS_INNOVATION_TOPIC = "/mimosa_node/graph/imu_bias_innovation"
AXES = ("x", "y", "z")


# --------------------------------------------------------------------------- reading
def read_bag(bag: Path, storage_id: str, topics: list[str]) -> tuple[dict, dict]:
    """Return ({topic: [(bag_ns, msg), ...]}, {topic: type})."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    if storage_id == "auto":
        storage_id = "mcap" if list(bag.glob("*.mcap")) or bag.suffix == ".mcap" else "sqlite3"
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    present = [t for t in topics if t in types]
    if present:
        reader.set_filter(rosbag2_py.StorageFilter(topics=present))
    classes = {t: get_message(types[t]) for t in present}
    out: dict[str, list] = {t: [] for t in present}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        out[topic].append((stamp, deserialize_message(data, classes[topic])))
    return out, types


def bag_topics(bag: Path, storage_id: str) -> set[str]:
    """Names of all topics in the bag."""
    import rosbag2_py

    if storage_id == "auto":
        storage_id = "mcap" if list(bag.glob("*.mcap")) or bag.suffix == ".mcap" else "sqlite3"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id), rosbag2_py.ConverterOptions("", ""))
    return {t.name for t in reader.get_all_topics_and_types()}


def stamp_s(bag_ns: int, msg) -> float:
    header = getattr(msg, "header", None)
    if header is not None and (header.stamp.sec or header.stamp.nanosec):
        return header.stamp.sec + header.stamp.nanosec * 1e-9
    return bag_ns * 1e-9


def read_cloud_stamps(bag: Path, storage_id: str, topic: str) -> np.ndarray:
    """Header stamps [s] of a sensor_msgs/PointCloud2 topic, read from the raw CDR without deserializing the cloud."""
    import struct

    import rosbag2_py

    if storage_id == "auto":
        storage_id = "mcap" if list(bag.glob("*.mcap")) or bag.suffix == ".mcap" else "sqlite3"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id), rosbag2_py.ConverterOptions("", ""))
    if topic not in {t.name for t in reader.get_all_topics_and_types()}:
        return np.zeros(0)
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    t = []
    while reader.has_next():
        _, data, bag_ns = reader.read_next()
        fmt = "<iI" if data[1] == 1 else ">iI"  # CDR encapsulation: byte 1 = little endian flag
        sec, nsec = struct.unpack_from(fmt, data, 4)  # std_msgs/Header.stamp is the first field
        t.append(sec + nsec * 1e-9 if (sec or nsec) else bag_ns * 1e-9)
    return np.asarray(t)


# --------------------------------------------------------------------------- extraction
def extract_state(msgs) -> dict[str, np.ndarray]:
    def vec(fn):
        return np.array([fn(m) for _, m in msgs], dtype=float)

    return dict(
        t=np.array([stamp_s(b, m) for b, m in msgs]),
        quat=vec(lambda m: (m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w)),
        vel=vec(lambda m: (m.velocity.x, m.velocity.y, m.velocity.z)),
        grav=vec(lambda m: (m.gravity.x, m.gravity.y, m.gravity.z)),
    )


def extract_correction(msgs) -> dict[str, np.ndarray]:
    """LidarPoseCorrection messages; rotations in degrees, invalid messages as NaN."""
    valid = np.array([m.valid for _, m in msgs], dtype=bool)

    def vec(field, scale=1.0):
        v = np.array([(getattr(m, field).x, getattr(m, field).y, getattr(m, field).z) for _, m in msgs], dtype=float)
        v[~valid] = np.nan
        return v * scale

    return dict(
        t=np.array([stamp_s(b, m) for b, m in msgs]),
        valid=valid,
        n_corr=np.array([m.n_correspondances for _, m in msgs], dtype=float),
        trans=vec("translation"),
        rot=vec("rotation", 180.0 / np.pi),
        trans_std=vec("translation_std_dev"),
        rot_std=vec("rotation_std_dev", 180.0 / np.pi),
    )


def extract_imu_delta(msgs) -> dict[str, np.ndarray]:
    """ImuDelta messages: integrated IMU data without start pose, start velocity and gravity."""
    def vec(field):
        return np.array([(getattr(m, field).x, getattr(m, field).y, getattr(m, field).z) for _, m in msgs], dtype=float)

    return dict(
        t=np.array([stamp_s(b, m) for b, m in msgs]),
        dt=np.array([m.delta_t for _, m in msgs], dtype=float),
        rot=vec("rotation"),
        pos=vec("position"),
    )


def extract_bias_innovation(msgs) -> dict[str, np.ndarray]:
    """ImuBiasInnovation messages; accelerometer in m/s^2, gyroscope in deg/s."""
    def vec(field, scale=1.0):
        return scale * np.array([(getattr(m, field).x, getattr(m, field).y, getattr(m, field).z) for _, m in msgs])

    return dict(t=np.array([stamp_s(b, m) for b, m in msgs]), acc=vec("accelerometer"),
                gyro=vec("gyroscope", 180.0 / np.pi))


def extract_gt(msgs) -> dict[str, np.ndarray]:
    o = lambda m: m.pose.pose.orientation  # noqa: E731
    return dict(
        t=np.array([stamp_s(b, m) for b, m in msgs]),
        pos=np.array([(m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z) for _, m in msgs]),
        quat=np.array([(o(m).x, o(m).y, o(m).z, o(m).w) for _, m in msgs]),
    )


# --------------------------------------------------------------------------- ground truth innovation
def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    x, y, z, w = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1),
    ], axis=1)


def _exp_so3(w: np.ndarray) -> np.ndarray:
    """Rotation vectors [rad] (n, 3) -> rotation matrices (n, 3, 3)."""
    angle = np.linalg.norm(w, axis=1)
    x, y, z = w.T
    o = np.zeros_like(x)
    k = np.stack([np.stack([o, -z, y], -1), np.stack([z, o, -x], -1), np.stack([-y, x, o], -1)], axis=1)
    safe = np.where(angle > 1e-9, angle, 1.0)
    a = np.where(angle > 1e-9, np.sin(safe) / safe, 1.0)[:, None, None]
    b = np.where(angle > 1e-9, (1 - np.cos(safe)) / safe**2, 0.5)[:, None, None]
    return np.eye(3) + a * k + b * (k @ k)


def _log_so3(r: np.ndarray) -> np.ndarray:
    """Rotation matrices (n, 3, 3) -> rotation vectors [rad] (n, 3), for angles well below 180 deg."""
    v = np.stack([r[:, 2, 1] - r[:, 1, 2], r[:, 0, 2] - r[:, 2, 0], r[:, 1, 0] - r[:, 0, 1]], axis=1) / 2
    sin = np.linalg.norm(v, axis=1, keepdims=True)
    angle = np.arctan2(sin, (np.trace(r, axis1=1, axis2=2)[:, None] - 1) / 2)
    return v * np.where(sin > 1e-12, angle / np.where(sin > 1e-12, sin, 1.0), 1.0)


def _match_stamps(t_query: np.ndarray, t: np.ndarray, tol: float = 1e-4) -> np.ndarray:
    """Index into the sorted t of the sample equal to each query stamp, -1 if there is none."""
    i = np.clip(np.searchsorted(t, t_query - tol), 0, t.size - 1)
    return np.where(np.abs(t[i] - t_query) <= tol, i, -1)


def _truth_at(gt, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Ground-truth rotations and positions interpolated at t."""
    i = np.clip(np.searchsorted(gt["t"], t), 1, gt["t"].size - 1)
    a = ((t - gt["t"][i - 1]) / (gt["t"][i] - gt["t"][i - 1]))[:, None]
    q0, q1 = gt["quat"][i - 1], gt["quat"][i]
    q1 = q1 * np.where((q0 * q1).sum(axis=1, keepdims=True) < 0, -1, 1)  # q and -q are the same rotation
    return quat_to_matrix((1 - a) * q0 + a * q1), (1 - a) * gt["pos"][i - 1] + a * gt["pos"][i]


def true_innovation(t: np.ndarray, state, imu, gt) -> tuple[np.ndarray, np.ndarray]:
    """Step from the IMU-predicted pose to the true pose at the scan stamps t: translation [m], rotation [deg].

    Both poses are taken relative to the previous scan, so accumulated drift does not enter. NaN without data.
    """
    trans, rot = np.full((t.size, 3), np.nan), np.full((t.size, 3), np.nan)
    ts = state["t"]
    gt = {k: v[np.concatenate(([True], np.diff(gt["t"]) > 0))] for k, v in gt.items()}
    if ts.size < 2 or gt["t"].size < 2:
        return trans, rot
    # Needs the IMU message of the scan, an integration that started at the previous state, and ground truth at both
    i_imu, i_scan = _match_stamps(ts[1:], imu["t"]), _match_stamps(ts[1:], t)
    ok = (i_imu >= 0) & (i_scan >= 0) & (np.abs(imu["dt"][i_imu] - np.diff(ts)) < 1e-3)
    ok &= (ts[:-1] >= gt["t"][0]) & (ts[1:] <= gt["t"][-1])

    # Predicted motion in the body frame of the previous state: R0^T (v dt + g dt^2 / 2) + preintegrated position
    dt = imu["dt"][i_imu][:, None]
    free = state["vel"][:-1] * dt + 0.5 * state["grav"][:-1] * dt**2
    pred_p = np.einsum("nji,nj->ni", quat_to_matrix(state["quat"])[:-1], free) + imu["pos"][i_imu]
    pred_r = _exp_so3(imu["rot"][i_imu])
    # True motion in the same frame
    gt_r, gt_p = _truth_at(gt, ts)
    true_p = np.einsum("nji,nj->ni", gt_r[:-1], gt_p[1:] - gt_p[:-1])
    true_r = np.einsum("nji,njk->nik", gt_r[:-1], gt_r[1:])

    # delta = Log(predicted^-1 * true), like the lidar innovation. V(w)^-1 is I - [w]x / 2 to first order
    w = _log_so3(np.einsum("nji,njk->nik", pred_r, true_r))
    v = np.einsum("nji,nj->ni", pred_r, true_p - pred_p)
    v -= 0.5 * np.cross(w, v)
    trans[i_scan[ok]], rot[i_scan[ok]] = v[ok], np.degrees(w[ok])
    return trans, rot


# --------------------------------------------------------------------------- sections
def build_sections(cloud_t, correction, truth, bias, topics) -> list[Section]:
    """The input timing first, then the lidar innovation and the bias innovation that follows from it."""
    sections = []
    if cloud_t.size:
        sections.append(_rate_section(cloud_t, topics))
    if correction is not None and correction["t"].size:
        sections.append(_innovation_section(correction, truth, topics))
    if bias is not None:
        sections.append(_bias_innovation_section(bias, topics))
    return sections


def _rate_section(t: np.ndarray, topics) -> Section:
    """Time between scans, rate = 1/dt, the first and second time derivatives of dt, and the rate distribution."""
    chips = style.timing_chips(np.diff(t), "scans")
    section = Section(
        "Scan Timing Analysis", "Timing of the raw point clouds, from the message header stamps.", chips=chips,
        topics=style.used_topics((topics["cloud"], "PointCloud2, header stamps only")),
        details=f"<p>A scan is late when Δt is more than {style.LATE_FACTOR:g} times the median Δt. Scans with a repeated or "
        f"backward stamp are left out of the plots. {style.DERIVATIVE_DETAILS}</p>")
    dt = np.diff(t)
    keep = dt > 0
    tm, dt = t[1:][keep], dt[keep]
    if dt.size < 4:
        return section
    rate = 1.0 / dt
    section.plots += [
        Plot("Timing of every scan",
             "Healthy timing is a flat blue row in every panel. Red points are late scans.",
             style.timing_figure(tm - t[0], dt * 1e3, rate, "scan")),
        Plot("Rate distribution", "Healthy timing is a single bar. The log scale keeps even one slow scan visible.",
             style.rate_histogram(rate, "scan")),
    ]
    return section


def _innovation_figure(t, innovation, truth, sigma, what, unit):
    """One row per axis. Left: lidar and true innovation. Right: their difference inside the +-1 sigma band."""
    import plotly.graph_objects as go

    fig = style.panels(3, 2, [title for axis in AXES for title in (
        f"{what} innovation {axis}", f"{what} innovation error and uncertainty {axis}")], panel_height=230)
    for a, axis in enumerate(AXES):
        style.zero_line(fig, a + 1, 1)
        style.zero_line(fig, a + 1, 2)
        first = a == 0
        for v, name, color, size in ((innovation, "ICP innovation", style.VIOLET, 4),
                                     (truth, "ground truth innovation", style.INK, 3)):
            if v is not None:
                style.add_points(fig, t, v[:, a], name, a + 1, 1, color, size=size)
        known = np.isfinite(sigma[:, a])  # a gap would break the filled band
        for sign, fill in ((-1, None), (1, "tonexty")):
            fig.add_trace(go.Scatter(x=t[known], y=sign * sigma[known, a], mode="lines", name="uncertainty ±1σ",
                                     legendgroup="sigma", showlegend=first and sign > 0, fill=fill,
                                     fillcolor="rgba(37,125,224,0.25)", line=dict(color=style.BLUE, width=1),
                                     hovertemplate="%{y:.4g}"), row=a + 1, col=2)
        if truth is not None:
            fig.add_trace(go.Scatter(x=t, y=innovation[:, a] - truth[:, a], mode="lines+markers", legendgroup="error",
                                     name="error (ICP − ground truth)", showlegend=first,
                                     line=dict(color=style.ORANGE, width=1), marker=dict(color=style.ORANGE, size=4),
                                     hovertemplate="%{y:.4g}"), row=a + 1, col=2)
        fig.update_yaxes(title_text=f"{what.lower()} {axis} [{unit}]", row=a + 1, col=1)
        fig.update_yaxes(title_text=f"error {axis} [{unit}]", row=a + 1, col=2)
    return fig


def _innovation_section(corr, truth, topics) -> Section:
    """Lidar innovation (scan-to-map pose relative to the IMU-predicted pose) next to the true one; truth may be None."""
    t = corr["t"] - corr["t"][0]
    kinds = (("Translation", "m", corr["trans"], truth and truth[0], corr["trans_std"]),
             ("Rotation", "deg", corr["rot"], truth and truth[1], corr["rot_std"]))
    invalid = int((~corr["valid"]).sum())
    chips = [Chip("scans", f"{t.size:,}"), Chip("scans without a solution", str(invalid), invalid == 0)]
    for what, unit, v, v_true, sigma in kinds:
        size = np.linalg.norm(v, axis=1)
        if np.isfinite(size).any():
            chips.append(Chip(f"typical {what.lower()}", f"{np.nanmedian(size):.3f} {unit}"))
        if v_true is not None:
            error = np.abs(v - v_true)
            known = np.isfinite(error)
            if known.any():
                chips.append(Chip(f"{what.lower()} error within ±1σ", f"{100 * (error <= sigma)[known].mean():.0f} %"))
    left = ("<b>Left:</b> the ICP innovation is the step the lidar asks for. "
            + ("The ground truth innovation is the step that was really needed, from the same prediction to the true pose. "
               "The closer the two are, the better. " if truth else ""))
    right = ("<b>Right:</b> the error is the ICP innovation minus the ground truth innovation. The band is the "
             "uncertainty the lidar claims. If it is realistic, about 68 % of the error lies inside it."
             if truth else "<b>Right:</b> the uncertainty the lidar claims. The error needs ground truth and the IMU "
             "prediction, which are not available in this bag.")
    details = (
        "<p>The innovation is one Gauss-Newton step of the scan-to-map residuals alone, starting at the predicted pose: "
        "<code>&delta; = &minus;H<sup>-1</sup>J<sup>T</sup>e</code>, so that <code>T<sub>lidar</sub> = "
        "T<sub>predicted</sub>&middot;Exp(&delta;)</code>. It is expressed in the body frame. MIMOSA does not apply all of "
        "it: the smoother weighs it against the IMU. The band is the square root of the diagonal of the covariance "
        "<code>H<sup>-1</sup></code>; it includes the point noise only, so it is optimistic.</p>")
    if truth:
        details += (
            "<p>The ground truth innovation is <code>Log(&Delta;T<sub>predicted</sub><sup>-1</sup>&middot;"
            "&Delta;T<sub>truth</sub>)</code>, where both motions are from the previous scan to this one. The predicted "
            "motion is the preintegrated IMU data completed with the velocity, orientation and gravity of MIMOSA's previous "
            "state. MIMOSA's drift therefore does not enter. The ICP innovation also contains the offset between MIMOSA's "
            "previous pose and the map, which the ground truth innovation does not, so that offset is part of the error.</p>")
    return Section(
        "Lidar Innovation",
        "The innovation is the difference between what the lidar measures and what MIMOSA predicted. For every scan, MIMOSA "
        "first predicts the pose with the IMU. Matching the scan to the map (ICP) then gives the pose the lidar measures. "
        "The innovation is the step from the predicted pose to the measured one: the new information the lidar brings.",
        [Plot(f"{what} innovation", left + right, _innovation_figure(t, v, v_true, sigma, what, unit))
         for what, unit, v, v_true, sigma in kinds],
        chips=chips,
        topics=style.used_topics((topics["correction"], "LidarPoseCorrection, ICP innovation"), *([
            (topics["imu_delta"], "ImuDelta, IMU prediction"), (topics["state"], "FactorGraphState, start of each prediction"),
            (topics["gt"], "nav_msgs/Odometry, ground truth")] if truth else [])),
        details=details)


def _bias_innovation_section(bias, topics) -> Section:
    """Change of the accelerometer and gyroscope bias estimates at every update."""
    t = bias["t"] - bias["t"][0]
    kinds = (("Accelerometer", "acc", "m/s²", bias["acc"]), ("Gyroscope", "gyro", "deg/s", bias["gyro"]))
    chips = [Chip("updates", f"{t.size:,}")]
    fig = style.panels(3, 2, [f"{name} bias innovation {axis}" for axis in AXES for name, *_ in kinds])
    for col, (name, label, unit, values) in enumerate(kinds, start=1):
        size = np.linalg.norm(values, axis=1)
        chips += [Chip(f"typical {name.lower()}", f"{np.median(size):.2g} {unit}"),
                  Chip(f"largest {name.lower()}", f"{size.max():.2g} {unit}")]
        for row, axis in enumerate(AXES, start=1):
            style.zero_line(fig, row, col)
            style.add_points(fig, t, values[:, row - 1], "bias innovation", row, col, style.VIOLET, legend=False)
            fig.update_yaxes(title_text=f"{label} {axis} [{unit}]", row=row, col=col)
    return Section(
        "IMU Bias Innovation",
        "The IMU bias is a slowly changing offset that MIMOSA estimates and removes. The bias innovation is how much "
        "one update changed that estimate.",
        [Plot("Bias innovation at every update",
              "Healthy is small scatter around zero. Values that stay on one side of zero mean the estimate is still "
              "moving in that direction, and a spike means one update changed the bias abruptly.", fig)],
        chips=chips,
        topics=style.used_topics((topics["bias"], "ImuBiasInnovation")),
        details="<p>The bias innovation is the bias estimate after the update minus the bias predicted before it. The "
        "predicted bias is the estimate at the previous graph state, because the bias model is constant. No sensor "
        "measures the bias directly: the optimizer infers it from the pose innovation. So this is the change that was "
        "applied, already weighted by the uncertainties. The typical and largest values are the size of the vector over "
        "x, y and z. LiDAR and radar updates are both included.</p>")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bag", type=Path, help="ROS 2 bag directory (or .mcap/.db3 file)")
    p.add_argument("-o", "--output", type=Path, help="output HTML (default: <bag_dir>/lidar_report.html)")
    p.add_argument("--cloud-topic", default=CLOUD_TOPIC, help="PointCloud2 topic used for the rate section")
    p.add_argument("--state-topic", default=STATE_TOPIC)
    p.add_argument("--gt-topic", default=GT_TOPIC, help="ground-truth nav_msgs/Odometry ('' to disable)")
    p.add_argument("--correction-topic", default=CORRECTION_TOPIC, help="LidarPoseCorrection topic ('' to disable)")
    p.add_argument("--imu-delta-topic", default=IMU_DELTA_TOPIC, help="ImuDelta topic ('' to disable)")
    p.add_argument("--bias-innovation-topic", default=BIAS_INNOVATION_TOPIC,
                   help="ImuBiasInnovation topic ('' to disable)")
    p.add_argument("--storage-id", default="auto", help="auto, mcap or sqlite3")
    p.add_argument("--embed-plotly", action="store_true", help="embed plotly.js (offline, +3.5 MB) instead of CDN")
    args = p.parse_args()

    bag = args.bag.resolve()
    if args.correction_topic == CORRECTION_TOPIC:
        recorded = bag_topics(bag, args.storage_id)
        if CORRECTION_TOPIC not in recorded and OLD_CORRECTION_TOPIC in recorded:
            args.correction_topic = OLD_CORRECTION_TOPIC
    verbose_topics = [t for t in (args.correction_topic, args.imu_delta_topic, args.bias_innovation_topic) if t]
    topics = [args.state_topic] + ([args.gt_topic] if args.gt_topic else []) + verbose_topics
    data, _ = read_bag(bag, args.storage_id, topics)
    cloud_t = read_cloud_stamps(bag, args.storage_id, args.cloud_topic)
    print(f"{args.cloud_topic}: {cloud_t.size} messages")
    missing = [t for t in topics if t not in data] + ([args.cloud_topic] if not cloud_t.size else [])
    for t, m in data.items():
        print(f"{t}: {len(m)} messages")
    for t in missing:
        print(f"warning: topic {t} not in bag")

    state = extract_state(data[args.state_topic]) if data.get(args.state_topic) else None
    correction = extract_correction(data[args.correction_topic]) if data.get(args.correction_topic) else None
    bias = (extract_bias_innovation(data[args.bias_innovation_topic])
            if data.get(args.bias_innovation_topic) else None)
    truth = None
    if correction and state and data.get(args.gt_topic) and data.get(args.imu_delta_topic):
        truth = true_innovation(correction["t"], state, extract_imu_delta(data[args.imu_delta_topic]),
                                extract_gt(data[args.gt_topic]))
        if not np.isfinite(truth[0]).any():
            print("warning: no scan has matching IMU, state and ground truth data; no ground truth innovation")
            truth = None
    if not cloud_t.size and state is None:
        raise SystemExit("no lidar messages; nothing to report")

    bag_dir = bag.parent if bag.is_file() else bag
    out = args.output or bag_dir / "lidar_report.html"
    names = dict(cloud=args.cloud_topic, state=args.state_topic, gt=args.gt_topic, correction=args.correction_topic,
                 imu_delta=args.imu_delta_topic, bias=args.bias_innovation_topic)
    notes = [f"{t} (needs a MIMOSA build with -DMIMOSA_VERBOSE=ON)" if t in verbose_topics else t for t in missing]
    # Without point clouds, the lidar state is the only record of the scans
    scan_t, scan_topic = (cloud_t, args.cloud_topic) if cloud_t.size else (state["t"], args.state_topic)
    info = [("Recording name", bag.name), ("Topic name", scan_topic),
            ("Length", f"{scan_t.max() - scan_t.min():.1f} s"), ("Number of scans", f"{scan_t.size:,}")]
    style.write_page(out, "Lidar Report", "", build_sections(cloud_t, correction, truth, bias, names),
                     missing=notes, info=info, embed_plotly=args.embed_plotly)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
