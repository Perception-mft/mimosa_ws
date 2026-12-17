#!/usr/bin/env python3
"""Plot report for MIMOSA lidar topics in a ROS 2 bag.

Reads the lidar PointCloud2 topic (rate section only), ``/debug/lidar/state``
(FactorGraphState) and writes one self-contained, interactive Plotly HTML
report (plots and a few key numbers, no tables): point cloud rate / timing, the
error against ground truth (``/awsim/gt/odometry``) and, when available, the
lidar pose correction (``/mimosa_node/lidar/geometric/pose_correction``) and what
it adds to the IMU prediction (``/mimosa_node/lidar/manager/imu_prediction``),
both only published by -DMIMOSA_VERBOSE=ON builds.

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

CLOUD_TOPIC = "/sensing/lidar/Front/pointcloud_raw"
STATE_TOPIC = "/debug/lidar/state"
GT_TOPIC = "/awsim/gt/odometry"
CORRECTION_TOPIC = "/mimosa_node/lidar/geometric/pose_correction"
IMU_DELTA_TOPIC = "/mimosa_node/lidar/manager/imu_prediction"
AXES = ("x", "y", "z")
RPY = ("roll", "pitch", "yaw")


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
        pos=vec(lambda m: (m.pose.position.x, m.pose.position.y, m.pose.position.z)),
        quat=vec(lambda m: (m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w)),
        vel=vec(lambda m: (m.velocity.x, m.velocity.y, m.velocity.z)),
        ba=vec(lambda m: (m.accelerometer_bias.x, m.accelerometer_bias.y, m.accelerometer_bias.z)),
        bg=vec(lambda m: (m.gyroscope_bias.x, m.gyroscope_bias.y, m.gyroscope_bias.z)),
        grav=vec(lambda m: (m.gravity.x, m.gravity.y, m.gravity.z)),
        dpos=vec(lambda m: (m.pose_delta.position.x, m.pose_delta.position.y, m.pose_delta.position.z)),
        dquat=vec(
            lambda m: (
                m.pose_delta.orientation.x,
                m.pose_delta.orientation.y,
                m.pose_delta.orientation.z,
                m.pose_delta.orientation.w,
            )
        ),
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


def extract_gt(msgs) -> dict[str, np.ndarray]:
    o = lambda m: m.pose.pose.orientation  # noqa: E731
    return dict(
        t=np.array([stamp_s(b, m) for b, m in msgs]),
        pos=np.array([(m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z) for _, m in msgs]),
        quat=np.array([(o(m).x, o(m).y, o(m).z, o(m).w) for _, m in msgs]),
    )


def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    x, y, z, w = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1),
    ], axis=1)


def matrix_to_rpy_deg(r: np.ndarray) -> np.ndarray:
    roll = np.arctan2(r[:, 2, 1], r[:, 2, 2])
    pitch = np.arcsin(np.clip(-r[:, 2, 0], -1, 1))
    yaw = np.arctan2(r[:, 1, 0], r[:, 0, 0])
    return np.degrees(np.stack([roll, pitch, yaw], axis=1))


def wrap_deg(a: np.ndarray) -> np.ndarray:
    return (a + 180.0) % 360.0 - 180.0


def umeyama(src: np.ndarray, dst: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Rigid (rotation + translation) alignment of src onto dst."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((dst - mu_d).T @ (src - mu_s))
    s = np.eye(3)
    if np.linalg.det(u @ vt) < 0:
        s[2, 2] = -1
    r = u @ s @ vt
    return r, mu_d - r @ mu_s


# --------------------------------------------------------------------------- sections
def build_sections(cloud_t, state, gt, correction, imu_delta, topics) -> list[Section]:
    """The input timing first, then accuracy and what drives it."""
    has_state = state is not None and state["t"].size > 1
    has_gt = gt is not None and gt["t"].size > 3
    has_correction = correction is not None and correction["t"].size > 0
    sections = []
    if cloud_t.size:
        sections.append(_rate_section(cloud_t, topics))
    if has_state and has_gt and state["t"].size > 3:
        sections.append(_gt_section(state, gt, topics))
    if has_correction:
        sections.append(_correction_section(correction, topics))
    if has_state and has_correction and imu_delta is not None and imu_delta["t"].size:
        sections.append(_imu_lidar_sum_section(state, correction, imu_delta, gt if has_gt else None, topics))
    return sections


def _pair_titles(left: str, right: str, right_names=RPY) -> list[str]:
    return [title for a in range(3) for title in (f"{left} {AXES[a]}", f"{right} {right_names[a]}")]


def _rate_section(t: np.ndarray, topics) -> Section:
    """Time between scans, rate = 1/dt and its first and second time derivatives."""
    chips = style.timing_chips(np.diff(t), "scans")
    section = Section(
        "Did the scans arrive on time?", "Timing of the raw point clouds, from the message header stamps.", chips=chips,
        details=style.used_topics((topics["cloud"], "PointCloud2, header stamps only")) +
        f"<p>A scan is late when dt is more than {style.LATE_FACTOR:g} times the median dt. Scans with a repeated or "
        "backward stamp are left out of the plots.</p>")
    dt = np.diff(t)
    keep = dt > 0
    tm, dt = t[1:][keep], dt[keep]
    if dt.size < 4:
        return section
    rate = 1.0 / dt
    d1 = np.diff(rate) / np.diff(tm)  # Hz/s
    d2 = np.diff(d1) / np.diff(tm[1:])  # Hz/s^2
    late = dt > style.LATE_FACTOR * np.median(dt)
    typical = float(np.median(rate))
    fig = style.panels(2, 2, ["Time between scans dt", "Scan rate 1/dt", "How fast the rate changes",
                              "How fast that change changes"])
    # Axes always span at least a 10 % rate change, so a steady rate looks flat
    for i, (v, name, unit, half_span) in enumerate((
            (dt * 1e3, "dt", "ms", 100 / typical), (rate, "rate", "Hz", 0.1 * typical),
            (d1, "d(rate)/dt", "Hz/s", 0.1 * typical**2), (d2, "d²(rate)/dt²", "Hz/s²", 0.1 * typical**3))):
        skip = max(i - 1, 0)  # each derivative starts one sample later
        style.timing_panel(fig, i // 2 + 1, i % 2 + 1, tm[skip:] - t[0], v, name, unit, half_span,
                           late[skip:], "scan")
    section.plots.append(Plot(
        "Timing of every scan", "Healthy timing is a flat blue row in every panel. Red points are late scans: a dropped "
        "scan, or a stalled driver or playback.", fig))
    return section


def _relative_pose(pos: np.ndarray, quat: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """T_{k-1}^-1 T_k for consecutive poses: translation in the previous body frame and relative xyzw quaternion."""
    rot = quat_to_matrix(quat)
    dp = np.einsum("nji,nj->ni", rot[:-1], pos[1:] - pos[:-1])  # R_{k-1}^T (p_k - p_{k-1})
    x1, y1, z1, w1 = (quat[:-1, i] * (-1 if i < 3 else 1) for i in range(4))  # conjugate of q_{k-1}
    x2, y2, z2, w2 = (quat[1:, i] for i in range(4))
    dq = np.stack([w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                   w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                   w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                   w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2], axis=1)
    return dp, dq


def _correction_section(corr, topics) -> Section:
    """Pose correction requested by the scan-to-map residuals alone, with its standard deviations."""
    t = corr["t"] - corr["t"][0]
    fig = style.panels(3, 2, _pair_titles("Shift along", "Turn about", AXES))
    for a in range(3):
        for col, (v, label) in enumerate(((corr["trans"], "shift {} [m]"), (corr["rot"], "turn {} [deg]")), 1):
            style.zero_line(fig, a + 1, col)
            style.add_points(fig, t, v[:, a], "lidar correction", a + 1, col, style.VIOLET, legend=False)
            fig.update_yaxes(title_text=label.format(AXES[a]), row=a + 1, col=col)
    std = style.panels(1, 2, ["Shift uncertainty (1σ)", "Turn uncertainty (1σ)"], panel_height=260)
    for col, (v, label) in enumerate(((corr["trans_std"], "shift 1σ [m]"), (corr["rot_std"], "turn 1σ [deg]")), 1):
        for a, color in enumerate((style.BLUE, style.ORANGE, style.AQUA)):
            style.add_points(std, t, v[:, a], AXES[a], 1, col, color)
        std.update_yaxes(title_text=label, rangemode="tozero", row=1, col=col)

    invalid = int((~corr["valid"]).sum())
    chips = [Chip("scans", f"{t.size:,}"), Chip("scans without a solution", str(invalid), invalid == 0)]
    size = np.linalg.norm(corr["trans"], axis=1)
    size = size[np.isfinite(size)]
    if size.size:
        chips += [Chip("typical shift", f"{np.median(size):.3f} m"), Chip("largest shift", f"{size.max():.3f} m")]
    return Section(
        "How much does the lidar correct the IMU prediction?",
        "MIMOSA predicts each pose with the IMU, then compares the scan with its map. This is the change the scan asks for.",
        [Plot("Requested correction",
              "Near zero means the prediction already fits the map. A curve that stays on one side of zero means a constant "
              "error in that direction. A spike means the scan and the map disagree there.", fig),
         Plot("How sure the lidar is",
              "Lower is better. If one axis rises well above the others, the surroundings do not constrain it, so do not "
              "trust the correction on that axis.", std)],
        chips=chips,
        details=style.used_topics((topics["correction"], "LidarPoseCorrection")) +
        "<p>One Gauss-Newton step of the scan-to-map residuals alone, "
        "<code>&delta; = &minus;H<sup>-1</sup>J<sup>T</sup>e</code>, applied as <code>T&middot;Exp(&delta;)</code> in the "
        "body frame. It is not the correction after the smoother, which also weighs the IMU, and it is not the lidar "
        "mounting error. The uncertainty is the diagonal of <code>H<sup>-1</sup></code>; it includes the point noise only, "
        "so it is optimistic.</p>")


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


def _accumulate(rot: np.ndarray, trans: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Chain relative motions into poses that start at identity; returns (n+1) rotations and positions."""
    r_out, p_out = [np.eye(3)], [np.zeros(3)]
    for dr, dp in zip(rot, trans):
        p_out.append(p_out[-1] + r_out[-1] @ dp)
        r_out.append(r_out[-1] @ dr)
    return np.array(r_out), np.array(p_out)


def _match_stamps(t_query: np.ndarray, t: np.ndarray, tol: float = 1e-4) -> np.ndarray:
    """Index into the sorted t of the sample equal to each query stamp, -1 if there is none."""
    i = np.clip(np.searchsorted(t, t_query - tol), 0, t.size - 1)
    return np.where(np.abs(t[i] - t_query) <= tol, i, -1)


def _imu_lidar_sum_section(state, corr, imu, gt, topics) -> Section:
    """Per-scan sum of IMU preintegration and lidar correction, and its accumulation against ground truth."""
    section = Section(
        "What does the lidar add to each IMU prediction?",
        "At every scan MIMOSA predicts the motion since the previous scan with the IMU, and the lidar corrects it.",
        details=style.used_topics(
            (topics["imu_delta"], "ImuDelta"), (topics["correction"], "LidarPoseCorrection"),
            (topics["state"], "FactorGraphState, start velocity, orientation and gravity of each step"),
            *([(topics["gt"], "nav_msgs/Odometry, ground truth")] if gt is not None else [])) +
        "<p><b>IMU prediction</b> is the preintegrated IMU data, completed with the velocity, orientation and gravity of "
        "the previous <code>FactorGraphState</code>. It restarts from MIMOSA's state at every scan, so it does not show "
        "IMU drift. With the <b>lidar correction</b>, the full requested <code>&delta;</code> is applied after it. "
        "Motion is in the body frame of the previous scan.</p>")
    ts = state["t"]
    rot0 = quat_to_matrix(state["quat"])[:-1]
    state_dp, state_dq = _relative_pose(state["pos"], state["quat"])
    state_dr = quat_to_matrix(state_dq)

    # A step needs its IMU and correction messages, and an integration that started at the previous state
    i_imu, i_corr = _match_stamps(ts[1:], imu["t"]), _match_stamps(ts[1:], corr["t"])
    ok = (i_imu >= 0) & (i_corr >= 0)
    ok &= np.abs(imu["dt"][i_imu] - np.diff(ts)) < 1e-3
    ok &= corr["valid"][i_corr]
    if not ok.any():
        section.summary = "No scan has matching IMU, correction and state messages."
        return section

    # IMU motion in the body frame of the previous state: R0^T (v dt + g dt^2 / 2) + preintegrated position
    dt = imu["dt"][i_imu][:, None]
    free = state["vel"][:-1] * dt + 0.5 * state["grav"][:-1] * dt**2
    imu_dp = np.einsum("nji,nj->ni", rot0, free) + imu["pos"][i_imu]
    imu_dr = _exp_so3(imu["rot"][i_imu])
    # Right-multiply by Exp(correction). V(w) is I + [w]x / 2 to first order, exact enough for these angles
    cw, cv = np.radians(corr["rot"][i_corr]), corr["trans"][i_corr]
    sum_dp = imu_dp + np.einsum("nij,nj->ni", imu_dr, cv + 0.5 * np.cross(cw, cv))
    sum_dr = imu_dr @ _exp_so3(cw)
    # Steps without data take the published state motion, so that the accumulated trajectories stay connected
    for dr, dp in ((imu_dr, imu_dp), (sum_dr, sum_dp)):
        dr[~ok], dp[~ok] = state_dr[~ok], state_dp[~ok]

    t = ts - ts[0]
    step = style.panels(3, 2, _pair_titles("Moved along", "Change of"))
    for a in range(3):
        for col, (v_imu, v_sum) in enumerate(((imu_dp, sum_dp),
                                              (matrix_to_rpy_deg(imu_dr), matrix_to_rpy_deg(sum_dr))), 1):
            for v, name, color in ((v_sum, "IMU + lidar", style.AQUA),
                                   (v_imu, "IMU", style.MAGENTA)):
                style.add_points(step, t[1:], np.where(ok, v[:, a], np.nan), name, a + 1, col, color,
                                 size=5 if v is v_sum else 3)
            step.update_yaxes(title_text=f"moved {AXES[a]} [m]" if col == 1 else f"change of {RPY[a]} [deg]",
                              row=a + 1, col=col)
    section.plots.append(Plot(
        "Motion per scan", "Where the two colors lie on top of each other, the lidar agreed with the IMU. Where they "
        "separate, the distance between them is the lidar correction.", step))
    unmatched = int((~ok).sum())
    section.chips = [Chip("scans used", f"{int(ok.sum()):,}"), Chip("scans without matching data", str(unmatched))]
    if unmatched:
        section.details += "<p>Scans without matching data use the motion of the published state.</p>"
    if gt is None:
        return section

    # Accumulate from the first state that ground truth covers
    inside = np.flatnonzero((ts >= gt["t"][0]) & (ts <= gt["t"][-1]))
    if inside.size < 3:
        section.details += "<p>There is no time overlap with ground truth.</p>"
        return section
    lo, hi = inside[0], inside[-1]
    tq = ts[lo:hi + 1]
    gt_pos, gt_rot = _truth_from_start(gt, tq)

    # Each prediction starts from MIMOSA's pose at the previous scan, so its errors do not accumulate
    mimosa_rot, mimosa_pos = _accumulate(state_dr[lo:hi], state_dp[lo:hi])

    def from_previous_state(dr, dp):
        pos = mimosa_pos[:-1] + np.einsum("nij,nj->ni", mimosa_rot[:-1], dp[lo:hi])
        return np.concatenate((mimosa_rot[:1], mimosa_rot[:-1] @ dr[lo:hi])), np.concatenate((mimosa_pos[:1], pos))

    tracks = [("X(t-1) + IMU + lidar", style.AQUA, *from_previous_state(sum_dr, sum_dp)),
              ("X(t-1) + IMU", style.MAGENTA, *from_previous_state(imu_dr, imu_dp))]
    path = float(np.linalg.norm(np.diff(gt_pos, axis=0), axis=1).sum())
    gt_rpy = _unwrapped_rpy(gt_rot)

    def add_plots(title, caption, curves):
        """Position and rotation plots of curves (name, color, rotations, positions) against ground truth."""
        for what, names, unit, truth in (("Position", AXES, "m", gt_pos), ("Rotation", RPY, "deg", gt_rpy)):
            rows = []
            for name, color, rot, pos in curves:
                err = pos - truth if unit == "m" else wrap_deg(_unwrapped_rpy(rot) - truth)
                rows.append((name, color, truth + err, err))
            section.plots.append(Plot(title.format(what), caption, _truth_figure(tq - ts[0], truth, rows, what, names, unit)))

    # The steps of "Motion per scan" chained one after the other, never restarted from MIMOSA's pose
    add_plots("{}: sum of the motion per scan",
              "All the steps of the graph above added up from the first scan, each one turned into the start frame first. "
              "Left: the sum next to the truth. Right: the error. Each step adds the full lidar correction, while MIMOSA "
              "applies only part of it and the next scan asks for the rest again. So IMU + lidar counts corrections more than "
              "once and can drift further than IMU.",
              [("IMU + lidar", style.AQUA, *_accumulate(sum_dr[lo:hi], sum_dp[lo:hi])),
               ("IMU", style.MAGENTA, *_accumulate(imu_dr[lo:hi], imu_dp[lo:hi]))])
    add_plots("{} since the start, restarted from X(t-1) at every scan",
              "Left: the result next to the truth. Right: the error, where closer to zero is better. "
              "X(t-1) is MIMOSA's state at the previous scan. The small pink points are that state moved by the IMU "
              "prediction. The aqua curve adds the full lidar correction to it, so the gap between pink and aqua is the "
              "correction.", tracks)
    section.details += (
        f"<p>The path is {path:.0f} m long. In the last two graphs, the pink and aqua poses start again at every scan "
        "from MIMOSA's published pose at the previous scan, so their errors do not accumulate. MIMOSA itself weighs the "
        "lidar correction against the IMU, so its own pose is not the aqua curve. Ground truth is expressed relative to "
        "its own pose at the first scan, so every curve starts at zero and no alignment is fitted. A small orientation "
        "error at the start therefore grows with distance in all curves.</p>")
    return section


def _truth_from_start(gt, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Ground-truth positions and rotations at t, relative to the ground-truth pose at t[0]."""
    nearest = np.clip(np.searchsorted(gt["t"], t), 1, gt["t"].size - 1)
    nearest -= (t - gt["t"][nearest - 1]) < (gt["t"][nearest] - t)
    pos = np.stack([np.interp(t, gt["t"], gt["pos"][:, a]) for a in range(3)], axis=1)
    rot = quat_to_matrix(gt["quat"][nearest])
    return (pos - pos[0]) @ rot[0], rot[0].T @ rot


def _unwrapped_rpy(rot: np.ndarray) -> np.ndarray:
    return np.degrees(np.unwrap(np.radians(matrix_to_rpy_deg(rot)), axis=0))


def _truth_figure(t, truth, curves, what, names, unit):
    """Left: value against truth. Right: error. One row per axis; curves are (name, color, values, errors)."""
    fig = style.panels(3, 2, [title for n in names for title in (f"{what} {n}", f"Error in {n}")])
    for a in range(3):
        style.zero_line(fig, a + 1, 2)
        for name, color, values, errors in curves:
            # The curves nearly coincide: small pink on top of the others, so that all stay visible
            size = {style.BLUE: 5, style.MAGENTA: 2}.get(color, 4)
            style.add_points(fig, t, values[:, a], name, a + 1, 1, color, size=size)
            style.add_points(fig, t, errors[:, a], name, a + 1, 2, color, size=size)
        style.add_points(fig, t, truth[:, a], "ground truth", a + 1, 1, style.INK, size=2)
        fig.update_yaxes(title_text=f"{what.lower()} {names[a]} [{unit}]", row=a + 1, col=1)
        fig.update_yaxes(title_text=f"error {names[a]} [{unit}]", row=a + 1, col=2)
    return fig


def _gt_section(state, gt, topics) -> Section:
    """Lidar state vs ground truth, per axis, after one rigid alignment of the whole run."""
    section = Section(
        "How accurate is MIMOSA?", "The estimated trajectory against the simulator's ground truth.",
        details=style.used_topics((topics["state"], "FactorGraphState, estimated pose"),
                                  (topics["gt"], "nav_msgs/Odometry, ground truth")))
    ts, tg = state["t"], gt["t"]
    mask = (ts >= tg[0]) & (ts <= tg[-1])
    if mask.sum() < 3:
        section.summary = "There is no time overlap between the lidar state and ground truth."
        return section
    tq = ts[mask]
    gt_pos = np.stack([np.interp(tq, tg, gt["pos"][:, a]) for a in range(3)], axis=1)
    nearest = np.clip(np.searchsorted(tg, tq), 1, tg.size - 1)
    nearest -= (tq - tg[nearest - 1]) < (tg[nearest] - tq)  # pick the closer neighbour
    gt_rot = quat_to_matrix(gt["quat"][nearest])
    est_pos, est_rot = state["pos"][mask], quat_to_matrix(state["quat"][mask])

    r, tr = umeyama(est_pos, gt_pos)
    est_pos_al = est_pos @ r.T + tr
    est_rot_al = r @ est_rot  # rotate each estimated orientation into the GT frame

    pos_err = est_pos_al - gt_pos
    gt_rpy = _unwrapped_rpy(gt_rot)
    rpy_err = wrap_deg(matrix_to_rpy_deg(est_rot_al) - gt_rpy)
    rel = np.einsum("nji,njk->nik", gt_rot, est_rot_al)  # R_gt^T R_est
    ang_err = np.degrees(np.arccos(np.clip((np.trace(rel, axis1=1, axis2=2) - 1) / 2, -1, 1)))
    pos_norm = np.linalg.norm(pos_err, axis=1)
    path = float(np.linalg.norm(np.diff(gt_pos, axis=0), axis=1).sum())
    t = tq - ts[0]

    section.chips = [
        Chip("path length", f"{path:.0f} m"),
        Chip("position error (RMSE)", f"{np.sqrt((pos_norm**2).mean()):.3f} m"),
        Chip("largest position error", f"{pos_norm.max():.3f} m"),
        Chip("rotation error (RMSE)", f"{np.sqrt((ang_err**2).mean()):.3f}°"),
    ]
    caption = "Left: the black truth should lie on the blue points. Right: the difference, where closer to zero is better."
    section.plots = [
        Plot("Position", caption,
             _truth_figure(t, gt_pos, [("MIMOSA", style.BLUE, est_pos_al, pos_err)], "Position", AXES, "m")),
        Plot("Rotation", caption,
             _truth_figure(t, gt_rpy, [("MIMOSA", style.BLUE, gt_rpy + rpy_err, rpy_err)], "Rotation", RPY, "deg")),
    ]
    section.details += (
        "<p>The whole run is first aligned to ground truth with one rigid transform (Umeyama, on positions). The errors "
        "therefore show drift and shape differences, not the offset between the two start frames. The rotation RMSE uses "
        "the angle of the relative rotation.</p>")
    return section


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bag", type=Path, help="ROS 2 bag directory (or .mcap/.db3 file)")
    p.add_argument("-o", "--output", type=Path, help="output HTML (default: <bag_dir>/lidar_report.html)")
    p.add_argument("--cloud-topic", default=CLOUD_TOPIC, help="PointCloud2 topic used for the rate section")
    p.add_argument("--state-topic", default=STATE_TOPIC)
    p.add_argument("--gt-topic", default=GT_TOPIC, help="ground-truth nav_msgs/Odometry ('' to disable)")
    p.add_argument("--correction-topic", default=CORRECTION_TOPIC, help="LidarPoseCorrection topic ('' to disable)")
    p.add_argument("--imu-delta-topic", default=IMU_DELTA_TOPIC, help="ImuDelta topic ('' to disable)")
    p.add_argument("--storage-id", default="auto", help="auto, mcap or sqlite3")
    p.add_argument("--embed-plotly", action="store_true", help="embed plotly.js (offline, +3.5 MB) instead of CDN")
    args = p.parse_args()

    bag = args.bag.resolve()
    topics = [args.state_topic] + ([args.gt_topic] if args.gt_topic else [])
    verbose_topics = [t for t in (args.correction_topic, args.imu_delta_topic) if t]
    topics += verbose_topics
    data, _ = read_bag(bag, args.storage_id, topics)
    cloud_t = read_cloud_stamps(bag, args.storage_id, args.cloud_topic)
    print(f"{args.cloud_topic}: {cloud_t.size} messages")
    missing = [t for t in topics if t not in data] + ([args.cloud_topic] if not cloud_t.size else [])
    for t, m in data.items():
        print(f"{t}: {len(m)} messages")
    for t in missing:
        print(f"warning: topic {t} not in bag")

    state = extract_state(data[args.state_topic]) if data.get(args.state_topic) else None
    gt = extract_gt(data[args.gt_topic]) if args.gt_topic and data.get(args.gt_topic) else None
    has_correction = args.correction_topic and data.get(args.correction_topic)
    correction = extract_correction(data[args.correction_topic]) if has_correction else None
    has_imu_delta = args.imu_delta_topic and data.get(args.imu_delta_topic)
    imu_delta = extract_imu_delta(data[args.imu_delta_topic]) if has_imu_delta else None
    if not cloud_t.size and state is None:
        raise SystemExit("no lidar messages; nothing to report")

    bag_dir = bag.parent if bag.is_file() else bag
    out = args.output or bag_dir / "lidar_report.html"
    names = dict(cloud=args.cloud_topic, state=args.state_topic, gt=args.gt_topic, correction=args.correction_topic,
                 imu_delta=args.imu_delta_topic)
    notes = [f"{t} (needs a MIMOSA build with -DMIMOSA_VERBOSE=ON)" if t in verbose_topics else t for t in missing]
    style.write_page(out, "Lidar report", bag.name, build_sections(cloud_t, state, gt, correction, imu_delta, names),
                     missing=notes, embed_plotly=args.embed_plotly)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
