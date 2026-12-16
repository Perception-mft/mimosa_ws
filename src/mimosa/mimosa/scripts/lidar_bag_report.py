#!/usr/bin/env python3
"""Statistics report for MIMOSA lidar topics in a ROS 2 bag.

Reads the lidar PointCloud2 topic (rate section only), ``/debug/lidar/state``
(FactorGraphState) and writes one self-contained, interactive Plotly HTML
report: point cloud rate / timing, per-step motion and, when available, the
lidar pose correction (``/mimosa_node/lidar/geometric/pose_correction``), its sum
with the IMU preintegration (``/mimosa_node/lidar/manager/imu_prediction``), both
only published by -DMIMOSA_VERBOSE=ON builds, and the error against ground truth
(``/awsim/gt/odometry``).

Run with ROS 2 and the workspace sourced, using the venv that has plotly:

    source /opt/ros/jazzy/setup.bash && source install/local_setup.bash
    .venv/bin/python src/mimosa/src/mimosa/mimosa/scripts/lidar_bag_report.py <bag_dir> -o report.html
"""

from __future__ import annotations

import argparse
import html
from pathlib import Path

import numpy as np

CLOUD_TOPIC = "/sensing/lidar/Front/pointcloud_raw"
STATE_TOPIC = "/debug/lidar/state"
GT_TOPIC = "/awsim/gt/odometry"
CORRECTION_TOPIC = "/mimosa_node/lidar/geometric/pose_correction"
IMU_DELTA_TOPIC = "/mimosa_node/lidar/manager/imu_prediction"
AXES = ("x", "y", "z")
REJECT_FIELDS = (
    "n_rejected_insufficient_corres_points",
    "n_rejected_max_corres_dist",
    "n_rejected_eigensolver_fail",
    "n_rejected_min_eigen_value_low",
    "n_rejected_line",
    "n_rejected_plane",
    "n_rejected_max_error",
)
TIMING_FIELDS = (
    "t_preprocess",
    "t_get_factors",
    "t_update_map",
    "t_insertion",
)
COUNT_FIELDS = (
    "n_unprocessed",
    "n_correspondances",
    "n_linearize_calls",
    "n_points_in",
    "n_points_in_ss_ds",
    "n_points_in_sm_ds",
)
LOCALIZABILITY_FIELDS = (
    "localizability_trans_comp",
    "localizability_rot_comp",
    "localizability_trans_final",
    "localizability_rot_final",
)
DEGEN_FIELDS = ("degen_trans_val", "degen_rot_val", "degen_trans_bool", "degen_rot_bool")
COLORS = ["#1f77b4", "#d62728", "#2ca02c", "#ff7f0e", "#9467bd", "#8c564b", "#17becf"]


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


# --------------------------------------------------------------------------- helpers
def quat_to_rpy_deg(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q.T
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.degrees(np.unwrap(np.stack([roll, pitch, yaw], axis=1), axis=0))


def rot_angle_deg(q: np.ndarray) -> np.ndarray:
    return np.degrees(2 * np.arccos(np.clip(np.abs(q[:, 3]), 0, 1)))


def describe(values: np.ndarray) -> dict:
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    if v.size == 0:
        return {k: np.nan for k in ("mean", "std", "min", "p5", "p50", "p95", "p99", "max")}
    p5, p50, p95, p99 = np.percentile(v, [5, 50, 95, 99])
    return dict(mean=v.mean(), std=v.std(), min=v.min(), p5=p5, p50=p50, p95=p95, p99=p99, max=v.max())


def fmt(x) -> str:
    if isinstance(x, (int, np.integer)):
        return f"{x:d}"
    if x is None or not np.isfinite(x):
        return "–"
    ax = abs(x)
    if ax != 0 and (ax < 1e-3 or ax >= 1e6):
        return f"{x:.3e}"
    return f"{x:.4g}" if ax < 1000 else f"{x:,.1f}"


def stats_table(rows: dict[str, np.ndarray], unit: dict[str, str] | None = None) -> str:
    cols = ("mean", "std", "min", "p5", "p50", "p95", "p99", "max")
    head = "".join(f"<th>{c}</th>" for c in ("quantity", "unit") + cols)
    body = []
    for name, vals in rows.items():
        d = describe(vals)
        u = (unit or {}).get(name, "")
        body.append(
            f"<tr><td>{html.escape(name)}</td><td>{u}</td>"
            + "".join(f"<td>{fmt(d[c])}</td>" for c in cols)
            + "</tr>"
        )
    return f"<table><thead><tr>{head}</tr></thead><tbody>{''.join(body)}</tbody></table>"


def kv_table(items: list[tuple[str, str]]) -> str:
    rows = "".join(f"<tr><td>{html.escape(k)}</td><td>{html.escape(v)}</td></tr>" for k, v in items)
    return f"<table class='kv'><tbody>{rows}</tbody></table>"


def para(text: str) -> str:
    return f"<p style='font-size:13px;color:#444;max-width:900px'>{text}</p>"


def topics_line(*items: tuple[str, str]) -> str:
    """'Topics used' line: (topic, role) pairs."""
    body = "; ".join(f"<code>{html.escape(t)}</code> ({html.escape(r)})" for t, r in items)
    return f"<p style='font-size:13px;color:#444'><b>Topics used:</b> {body}</p>"


def rate_stats(t: np.ndarray) -> list[tuple[str, str]]:
    if t.size < 2:
        return [("messages", str(t.size))]
    dt = np.diff(t)
    med = np.median(dt)
    return [
        ("messages", f"{t.size}"),
        ("duration", f"{t[-1] - t[0]:.2f} s"),
        ("mean rate", f"{(t.size - 1) / (t[-1] - t[0]):.2f} Hz"),
        ("median dt", f"{med * 1e3:.1f} ms"),
        ("max dt", f"{dt.max() * 1e3:.1f} ms"),
        ("gaps > 2×median dt", f"{int((dt > 2 * med).sum())}"),
        ("non-monotonic stamps", f"{int((dt <= 0).sum())}"),
    ]


# --------------------------------------------------------------------------- extraction
def extract_debug(msgs) -> dict[str, np.ndarray]:
    d: dict[str, np.ndarray] = {"t": np.array([stamp_s(b, m) for b, m in msgs])}
    for f in TIMING_FIELDS + ("t_preprocess1", "t_preprocess2", "t_preprocess3") + REJECT_FIELDS + COUNT_FIELDS:
        d[f] = np.array([getattr(m, f) for _, m in msgs], dtype=float)
    for f in LOCALIZABILITY_FIELDS + DEGEN_FIELDS:
        d[f] = np.array([list(getattr(m, f)) for _, m in msgs], dtype=float).reshape(-1, 3)
    return d


def extract_state(msgs) -> dict[str, np.ndarray]:
    def vec(fn):
        return np.array([fn(m) for _, m in msgs], dtype=float)

    return dict(
        t=np.array([stamp_s(b, m) for b, m in msgs]),
        idx=np.array([m.state_index for _, m in msgs], dtype=np.int64),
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


# --------------------------------------------------------------------------- figures
def timing_section_content(t: np.ndarray, go, make_subplots, layout) -> str | tuple:
    """Time series of dt, rate = 1/dt and its first and second time derivatives vs timestamp."""
    dt = np.diff(t)
    keep = dt > 0
    tm = t[1:][keep]
    dt = dt[keep]
    if dt.size < 4:
        return None
    rate = 1.0 / dt
    d1 = np.diff(rate) / np.diff(tm)  # Hz/s
    d2 = np.diff(d1) / np.diff(tm[1:])  # Hz/s^2
    t0 = t[0]
    # each series is plotted against the timestamp of the sample it belongs to
    series = [
        ("dt between messages [ms]", tm - t0, dt * 1e3, "ms"),
        ("rate = 1/dt [Hz]", tm - t0, rate, "Hz"),
        ("d(rate)/dt [Hz/s]", tm[1:] - t0, d1, "Hz/s"),
        ("d²(rate)/dt² [Hz/s²]", tm[2:] - t0, d2, "Hz/s²"),
    ]
    fig = make_subplots(rows=2, cols=2, subplot_titles=[n for n, _, _, _ in series], vertical_spacing=0.14)
    for i, (name, x, v, _) in enumerate(series):
        r, c = divmod(i, 2)
        fig.add_trace(
            go.Scattergl(x=x, y=v, mode="lines", name=name, line=dict(color=COLORS[i], width=1), showlegend=False),
            row=r + 1,
            col=c + 1,
        )
        fig.update_xaxes(title_text="time since first message [s]", row=r + 1, col=c + 1)
        fig.update_yaxes(title_text=series[i][3], row=r + 1, col=c + 1)
    fig.update_layout(**{**layout, "height": 650, "hovermode": "closest"})
    table = stats_table({n: v for n, _, v, _ in series}, {n: u for n, _, _, u in series})
    note = ""
    return table + note, fig


def build_figures(cloud_t, state, gt, correction, imu_delta, topics):
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    sections: list[tuple[str, str, list]] = []  # (title, html, [figures])
    layout = dict(template="plotly_white", height=420, margin=dict(l=60, r=20, t=50, b=45), hovermode="x unified")

    def line(fig, x, y, name, row=None, col=None, color=None, **kw):
        fig.add_trace(go.Scattergl(x=x, y=y, mode="lines", name=name, line=dict(color=color, width=1.2), **kw), row=row, col=col)

    if cloud_t.size:
        blurb = para(
            "Arrival statistics of the raw lidar point cloud topic, from the message header stamps: message count, "
            "mean rate and the gaps between scans. The plots show the time between scans (dt), the instantaneous rate "
            "(1/dt) and its first and second derivatives. Spikes in dt or gaps larger than twice the median point to "
            "dropped scans or a stalled driver or playback; non-monotonic stamps indicate a timestamping problem."
        ) + topics_line((topics["cloud"], "PointCloud2, header stamps only")) + kv_table(rate_stats(cloud_t))
        figs = []
        tc = timing_section_content(cloud_t, go, make_subplots, layout)
        if tc:
            blurb += tc[0]
            figs.append(tc[1])
        sections.append(("Lidar point cloud rate", blurb, figs))

    if state is not None and state["t"].size:
        title, blurb, figs = _step_section(state, go, make_subplots, layout, line)
        sections.append((title, topics_line((topics["state"], "FactorGraphState, pose")) + blurb, figs))

    if correction is not None and correction["t"].size:
        title, blurb, figs = _correction_section(correction, make_subplots, layout, line)
        sections.append((title, topics_line((topics["correction"], "LidarPoseCorrection")) + blurb, figs))

    if all(d is not None and d["t"].size for d in (state, correction, imu_delta)):
        title, blurb, figs = _imu_lidar_sum_section(state, correction, imu_delta, gt, make_subplots, layout, line)
        used = [(topics["imu_delta"], "ImuDelta"), (topics["correction"], "LidarPoseCorrection"),
                (topics["state"], "FactorGraphState, start velocity, orientation and gravity of each step")]
        if gt is not None and gt["t"].size:
            used.append((topics["gt"], "nav_msgs/Odometry, ground truth"))
        sections.append((title, topics_line(*used) + blurb, figs))

    if state is not None and state["t"].size:
        if gt is not None and gt["t"].size > 3 and state["t"].size > 3:
            title, blurb, figs = _gt_section(state, gt, go, make_subplots, layout, line)
            sections.append((title, topics_line((topics["state"], "FactorGraphState, estimate pose"),
                                                (topics["gt"], "nav_msgs/Odometry, ground truth")) + blurb, figs))
    return sections


def _rotvec_deg(quat: np.ndarray) -> np.ndarray:
    """xyzw quaternions -> shortest-rotation vectors [deg]."""
    q = quat / np.linalg.norm(quat, axis=1, keepdims=True)
    q = np.where(q[:, 3:4] < 0, -q, q)
    half = np.arccos(np.clip(q[:, 3], -1, 1))
    sin_half = np.sin(half)
    scale = np.where(sin_half > 1e-9, 2 * half / np.where(sin_half > 1e-9, sin_half, 1), 2.0)
    return np.degrees(q[:, :3] * scale[:, None])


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


def _step_section(state, go, make_subplots, layout, line):
    """Motion between consecutive lidar states, recomputed from the published (pre-GTSAM-update) state poses."""
    t = state["t"][1:] - state["t"][0]
    dp, dq = _relative_pose(state["pos"], state["quat"])
    rot = _rotvec_deg(dq)
    lab = ("x", "y", "z")

    fig = make_subplots(rows=2, cols=1, shared_xaxes=True, vertical_spacing=0.09,
                        row_titles=("translation [m]", "rotation [deg]"))
    for a in range(3):
        for r, (v, nm) in enumerate(((dp, "t"), (rot, "rot")), 1):
            name = f"{nm} {lab[a]}"
            line(fig, t, v[:, a], name, r, 1, COLORS[a], legendgroup=name, showlegend=(r == 1))
    fig.update_xaxes(title_text="time [s]", row=2, col=1)
    fig.update_layout(**{**layout, "height": 650})

    rows = {f"step trans {l}": dp[:, a] for a, l in enumerate(lab)}
    rows.update({f"step rot {l}": rot[:, a] for a, l in enumerate(lab)})
    rows["|step trans|"] = np.linalg.norm(dp, axis=1)
    rows["step rotation angle"] = np.linalg.norm(rot, axis=1)
    units = {k: ("deg" if "rot" in k else "m") for k in rows}
    n_gap = int((np.diff(state["idx"]) != 1).sum())
    note = para("Per-update motion between consecutive lidar states, expressed in the previous body frame "
                "(translation, top; rotation vector, bottom). It is computed here from the <code>pose</code> of consecutive "
                "FactorGraphState messages, <code>T<sub>k-1</sub><sup>-1</sup>&middot;T<sub>k</sub></code>, i.e. the step "
                "between the states as published, before the GTSAM graph update. It is the fused (IMU + ICP) step, "
                f"not a lidar-only registration. {n_gap} state-index gap(s) in this bag. Use it to spot jumps, jitter or "
                "implausible speeds between consecutive lidar updates.")
    return ("Motion between consecutive lidar states (before GTSAM update)", note + stats_table(rows, units), [fig])


def _correction_section(corr, make_subplots, layout, line):
    """Pose correction requested by the scan-to-map residuals alone, with its standard deviations."""
    t = corr["t"] - corr["t"][0]

    def figure(trans, rot, suffix):
        fig = make_subplots(rows=2, cols=1, shared_xaxes=True, vertical_spacing=0.09,
                            row_titles=(f"translation{suffix} [m]", f"rotation{suffix} [deg]"))
        for a, ax in enumerate(AXES):
            for r, v in enumerate((trans, rot), 1):
                line(fig, t, v[:, a], ax, r, 1, COLORS[a], legendgroup=ax, showlegend=(r == 1))
        fig.update_xaxes(title_text="time [s]", row=2, col=1)
        fig.update_layout(**{**layout, "height": 600})
        return fig

    rows, units = {}, {}
    for key, name, unit in (("trans", "translation", "m"), ("rot", "rotation", "deg")):
        for a, ax in enumerate(AXES):
            rows[f"{name} {ax}"], units[f"{name} {ax}"] = corr[key][:, a], unit
        rows[f"|{name}|"], units[f"|{name}|"] = np.linalg.norm(corr[key], axis=1), unit
    for key, name, unit in (("trans_std", "translation std dev", "m"), ("rot_std", "rotation std dev", "deg")):
        for a, ax in enumerate(AXES):
            rows[f"{name} {ax}"], units[f"{name} {ax}"] = corr[key][:, a], unit
    rows["correspondences"] = corr["n_corr"]

    kv = kv_table([("messages", str(t.size)), ("invalid (not solvable)", str(int((~corr["valid"]).sum())))])
    note = para(
        "The change to the predicted (IMU-propagated) body pose that the scan-to-map lidar residuals ask for on their own: one "
        "Gauss-Newton step, <code>&delta; = &minus;H<sup>-1</sup>J<sup>T</sup>e</code>, applied as "
        "<code>T&middot;Exp(&delta;)</code> and expressed in the body frame. It is not the correction after the smoother, "
        "which also weighs the IMU, and it is not the lidar mounting error. A mean away from zero means the "
        "prediction is consistently off in that direction; spikes mark scans where prediction and map disagree.")
    std_note = para(
        "The second figure shows the standard deviations, from the diagonal of <code>H<sup>-1</sup></code>. An axis whose "
        "standard deviation rises well above the others is poorly constrained by the scene, so its correction should not "
        "be trusted. They include the point noise only and are optimistic.")
    return ("Lidar pose correction (scan-to-map)", note + std_note + kv + stats_table(rows, units),
            [figure(corr["trans"], corr["rot"], ""), figure(corr["trans_std"], corr["rot_std"], " std dev")])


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


def _imu_lidar_sum_section(state, corr, imu, gt, make_subplots, layout, line):
    """Per-scan sum of IMU preintegration and lidar correction, and its accumulation against ground truth."""
    title = "IMU preintegration + lidar correction"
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
        return (title, "<p>No scan has matching IMU, correction and state messages.</p>", [])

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
    rpy = ("roll", "pitch", "yaw")
    c_imu, c_corr, c_sum, c_state = COLORS[0], COLORS[3], COLORS[1], COLORS[2]

    def gaps(v):
        return np.where(ok[:, None], v, np.nan)

    step = make_subplots(rows=3, cols=2, shared_xaxes=True, vertical_spacing=0.06, horizontal_spacing=0.08,
                         column_titles=("Translation per scan [m]", "Rotation per scan [deg]"))
    columns = ((imu_dp, corr["trans"][i_corr], sum_dp),
               (matrix_to_rpy_deg(imu_dr), corr["rot"][i_corr], matrix_to_rpy_deg(sum_dr)))
    for col, (v_imu, v_corr, v_sum) in enumerate(columns, 1):
        for a in range(3):
            for v, name, color in ((v_imu, "IMU preintegration", c_imu), (v_corr, "lidar correction", c_corr),
                                   (v_sum, "sum", c_sum)):
                line(step, t[1:], gaps(v)[:, a], name, a + 1, col, color, legendgroup=name,
                     showlegend=(a == 0 and col == 1))
            step.update_yaxes(title_text=AXES[a] if col == 1 else rpy[a], row=a + 1, col=col)
        step.update_xaxes(title_text="time [s]", row=3, col=col)
    step.update_layout(**{**layout, "height": 750})

    rows, units = {}, {}
    for col, (unit, names) in enumerate((("m", AXES), ("deg", rpy))):
        for v, name in zip(columns[col], ("IMU", "lidar correction", "sum")):
            for a in range(3):
                rows[f"{name} {names[a]}"], units[f"{name} {names[a]}"] = v[ok][:, a], unit
    html_out = para(
        "Motion of the body from the previous scan to this one, in the previous body frame. <b>IMU preintegration</b> is the "
        "integrated IMU data, completed with the start velocity and gravity of the previous "
        "<code>FactorGraphState</code> so that it is a real motion. <b>Lidar correction</b> is the full requested "
        "<code>&delta;</code>, and <b>sum</b> is the IMU motion followed by it. The correction is much smaller than the motion: "
        "hide the other curves in the legend to see it."
    ) + kv_table([("scans used", str(int(ok.sum()))),
                  ("scans without matching data (state motion used)", str(int((~ok).sum())))]) + stats_table(rows, units)
    figs = [step]
    if gt is None or gt["t"].size < 4:
        return title, html_out, figs

    # Accumulate from the first state that ground truth covers
    inside = np.flatnonzero((ts >= gt["t"][0]) & (ts <= gt["t"][-1]))
    if inside.size < 3:
        return title, html_out + "<p>No time overlap with ground truth.</p>", figs
    lo, hi = inside[0], inside[-1]
    tq = ts[lo:hi + 1]
    nearest = np.clip(np.searchsorted(gt["t"], tq), 1, gt["t"].size - 1)
    nearest -= (tq - gt["t"][nearest - 1]) < (gt["t"][nearest] - tq)
    gt_pos = np.stack([np.interp(tq, gt["t"], gt["pos"][:, a]) for a in range(3)], axis=1)
    gt_rot = quat_to_matrix(gt["quat"][nearest])
    gt_pos, gt_rot = (gt_pos - gt_pos[0]) @ gt_rot[0], gt_rot[0].T @ gt_rot

    tracks = [(name, color, *_accumulate(dr[lo:hi], dp[lo:hi])) for name, color, dr, dp in (
        ("IMU preintegration", c_imu, imu_dr, imu_dp),
        ("IMU + lidar correction", c_sum, sum_dr, sum_dp),
        ("smoother state", c_state, state_dr, state_dp))]
    unwrap = lambda m: np.degrees(np.unwrap(np.radians(matrix_to_rpy_deg(m)), axis=0))  # noqa: E731
    gt_rpy = unwrap(gt_rot)
    path = float(np.linalg.norm(np.diff(gt_pos, axis=0), axis=1).sum())

    head = "".join(f"<th>{h}</th>" for h in ("accumulated", "position RMSE [m]", "final position error [m]",
                                             "final, % of path", "rotation RMSE [deg]", "final rotation error [deg]"))
    body = ""
    for i, (names, gt_v, what) in enumerate(((AXES, gt_pos, "Position from start [m]"),
                                             (rpy, gt_rpy, "Rotation from start [deg]"))):
        fig = make_subplots(rows=3, cols=2, shared_xaxes=True, vertical_spacing=0.06, horizontal_spacing=0.08,
                            column_titles=(what, "Error (accumulated − GT)"))
        for a in range(3):
            line(fig, tq - ts[0], gt_v[:, a], "ground truth", a + 1, 1, "black", legendgroup="gt", showlegend=(a == 0))
            for name, color, rot, pos in tracks:
                v = pos if i == 0 else unwrap(rot)
                err = v[:, a] - gt_v[:, a]
                line(fig, tq - ts[0], v[:, a], name, a + 1, 1, color, legendgroup=name, showlegend=(a == 0))
                line(fig, tq - ts[0], err if i == 0 else wrap_deg(err), name, a + 1, 2, color, legendgroup=name,
                     showlegend=False)
            fig.update_yaxes(title_text=names[a], row=a + 1, col=1)
        for col in (1, 2):
            fig.update_xaxes(title_text="time [s]", row=3, col=col)
        fig.update_layout(**{**layout, "height": 750})
        figs.append(fig)
    for name, _, rot, pos in tracks:
        e = np.linalg.norm(pos - gt_pos, axis=1)
        rel = np.einsum("nji,njk->nik", gt_rot, rot)
        ang = np.degrees(np.arccos(np.clip((np.trace(rel, axis1=1, axis2=2) - 1) / 2, -1, 1)))
        cells = (np.sqrt((e**2).mean()), e[-1], 100 * e[-1] / max(path, 1e-9), np.sqrt((ang**2).mean()), ang[-1])
        body += f"<tr><td>{name}</td>" + "".join(f"<td>{fmt(c)}</td>" for c in cells) + "</tr>"
    html_out += para(
        "<b>Accumulated against ground truth</b> (second and third figure). The per-scan motions are chained from the first "
        "scan, and ground truth is expressed relative to its own pose at that scan, so every curve starts at zero and no "
        "alignment is fitted. A small orientation error at the start therefore grows with distance in all estimated curves."
    ) + para(
        "<b>Reading the accumulated sum:</b> mimosa applies only part of each <code>&delta;</code>, so the part that is left is "
        "requested again at the next scan. Adding the full <code>&delta;</code> every time counts it repeatedly, so this curve "
        "can drift away from ground truth even when mimosa is accurate. It is not mimosa's trajectory: that is the "
        "<b>smoother state</b> curve, which accumulates the corrections that were really applied. The IMU curve is not "
        "free-running either, because each step starts from the smoothed velocity and biases."
    ) + f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>" + para(f"Ground-truth path length: {path:.1f} m.")
    return title, html_out, figs


def _index_stats(idx: np.ndarray) -> list[tuple[str, str]]:
    if idx.size < 2:
        return []
    d = np.diff(idx.astype(np.int64))
    return [
        ("state_index range", f"{idx.min()} … {idx.max()}"),
        ("state_index jumps ≠ +1", f"{int((d != 1).sum())}"),
    ]


def _gt_section(state, gt, go, make_subplots, layout, line):
    """Lidar state vs ground truth, per axis, after one rigid alignment of the whole run."""
    ts, tg = state["t"], gt["t"]
    mask = (ts >= tg[0]) & (ts <= tg[-1])
    if mask.sum() < 3:
        return ("Ground-truth comparison", "<p>No time overlap between lidar state and ground truth.</p>", [])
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
    gt_rpy, est_rpy = matrix_to_rpy_deg(gt_rot), matrix_to_rpy_deg(est_rot_al)
    rpy_err = wrap_deg(est_rpy - gt_rpy)
    rel = np.einsum("nji,njk->nik", gt_rot, est_rot_al)  # R_gt^T R_est
    ang_err = np.degrees(np.arccos(np.clip((np.trace(rel, axis1=1, axis2=2) - 1) / 2, -1, 1)))
    t = tq - ts[0]
    pos_norm = np.linalg.norm(pos_err, axis=1)
    path = float(np.linalg.norm(np.diff(gt_pos, axis=0), axis=1).sum())

    kv = kv_table([
        ("alignment", "one rigid SE(3) (Umeyama, position-based) of the lidar state onto GT for the whole run"),
        ("samples compared", str(int(mask.sum()))),
        ("ATE RMSE (3D)", f"{np.sqrt((pos_norm ** 2).mean()):.3f} m"),
        ("final position error", f"{pos_norm[-1]:.3f} m ({pos_norm[-1] / max(path, 1e-9) * 100:.2f} % of {path:.1f} m path)"),
        ("orientation RMSE (angle)", f"{np.sqrt((ang_err ** 2).mean()):.3f} deg"),
    ])

    rows, units = {}, {}
    for a, ax in enumerate(AXES):
        rows[f"position error {ax}"], units[f"position error {ax}"] = pos_err[:, a], "m"
    rows["position error |3D|"], units["position error |3D|"] = pos_norm, "m"
    for a, nm in enumerate(("roll", "pitch", "yaw")):
        rows[f"{nm} error"], units[f"{nm} error"] = rpy_err[:, a], "deg"
    rows["orientation error angle"], units["orientation error angle"] = ang_err, "deg"

    pos_fig = make_subplots(rows=3, cols=2, shared_xaxes=True, vertical_spacing=0.06, horizontal_spacing=0.08,
                            column_titles=("Position [m]", "Position error (lidar − GT) [m]"))
    for a, ax in enumerate(AXES, 1):
        line(pos_fig, t, gt_pos[:, a - 1], f"GT {ax}", a, 1, "black", legendgroup="gt", showlegend=(a == 1))
        line(pos_fig, t, est_pos_al[:, a - 1], f"lidar {ax}", a, 1, COLORS[a - 1], legendgroup=ax)
        line(pos_fig, t, pos_err[:, a - 1], f"error {ax}", a, 2, COLORS[a - 1], legendgroup=ax, showlegend=False)
        pos_fig.update_yaxes(title_text=ax, row=a, col=1)
    pos_fig.update_xaxes(title_text="time [s]", row=3, col=1)
    pos_fig.update_xaxes(title_text="time [s]", row=3, col=2)
    pos_fig.update_layout(**{**layout, "height": 750})

    names = ("roll", "pitch", "yaw")
    ori_fig = make_subplots(rows=3, cols=2, shared_xaxes=True, vertical_spacing=0.06, horizontal_spacing=0.08,
                            column_titles=("Orientation [deg]", "Orientation error (lidar − GT) [deg]"))
    for a, nm in enumerate(names, 1):
        line(ori_fig, t, gt_rpy[:, a - 1], f"GT {nm}", a, 1, "black", legendgroup="gt", showlegend=(a == 1))
        line(ori_fig, t, est_rpy[:, a - 1], f"lidar {nm}", a, 1, COLORS[a - 1], legendgroup=nm)
        line(ori_fig, t, rpy_err[:, a - 1], f"error {nm}", a, 2, COLORS[a - 1], legendgroup=nm, showlegend=False)
        ori_fig.update_yaxes(title_text=nm, row=a, col=1)
    ori_fig.update_xaxes(title_text="time [s]", row=3, col=1)
    ori_fig.update_xaxes(title_text="time [s]", row=3, col=2)
    ori_fig.update_layout(**{**layout, "height": 750})

    return ("Position &amp; orientation vs ground truth", para(
        "Compares the estimated lidar-state trajectory with the ground-truth odometry. The whole run is first aligned with "
        "one rigid transform (Umeyama on positions), so errors show drift and shape differences, not the initial frame "
        "offset. Left plots overlay the estimate on GT per axis; right plots show the error (estimate &minus; GT). "
        "ATE RMSE summarises the position error, and the orientation error is the angle of the relative rotation.")
        + kv + stats_table(rows, units), [pos_fig, ori_fig])


CSS = """
body{font-family:system-ui,sans-serif;margin:0;background:#f6f7f9;color:#222}
header{background:#1f2d3d;color:#fff;padding:18px 32px}
header h1{margin:0 0 4px;font-size:22px} header div{opacity:.8;font-size:13px}
main{max-width:1300px;margin:auto;padding:16px 24px 60px}
section{background:#fff;border-radius:8px;box-shadow:0 1px 3px #0002;padding:6px 22px 18px;margin:18px 0}
h2{border-bottom:1px solid #e3e6ea;padding-bottom:6px}
table{border-collapse:collapse;font-size:12.5px;margin:10px 0;width:100%}
th,td{padding:4px 8px;text-align:right;border-bottom:1px solid #eceff2}
th:first-child,td:first-child{text-align:left} th{background:#f0f2f5}
table.kv{width:auto;min-width:420px} table.kv td:last-child{text-align:left}
nav a{color:#9cc9ff;margin-right:14px;font-size:13px;text-decoration:none}
"""


def write_html(path: Path, bag: Path, sections, missing: list[str], embed_js: bool):
    import plotly.io as pio

    first_plot = True
    nav, body = [], []
    for i, (title, blurb, figs) in enumerate(sections):
        nav.append(f'<a href="#s{i}">{title}</a>')
        parts = [f'<section id="s{i}"><h2>{title}</h2>{blurb}']
        for fig in figs:
            include = ("cdn" if not embed_js else True) if first_plot else False
            parts.append(pio.to_html(fig, full_html=False, include_plotlyjs=include))
            first_plot = False
        parts.append("</section>")
        body.append("".join(parts))
    warn = "".join(f"<p style='color:#b00'>Topic not found in bag: {html.escape(m)}</p>" for m in missing)
    doc = (
        f"<!DOCTYPE html><html><head><meta charset='utf-8'><title>MIMOSA lidar report – {html.escape(bag.name)}</title>"
        f"<style>{CSS}</style></head><body><header><h1>MIMOSA lidar report</h1>"
        f"<div>bag: {html.escape(str(bag))}</div><nav style='margin-top:8px'>{''.join(nav)}</nav></header>"
        f"<main>{warn}{''.join(body)}</main></body></html>"
    )
    path.write_text(doc, encoding="utf-8")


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
    write_html(out, bag, build_figures(cloud_t, state, gt, correction, imu_delta, names), notes, args.embed_plotly)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
