#!/usr/bin/env python3
"""Statistics report for MIMOSA lidar topics in a ROS 2 bag.

Reads ``/mimosa_node/lidar/geometric/debug`` (LidarGeometricDebug) and
``/debug/lidar/state`` (FactorGraphState) and writes one self-contained,
interactive Plotly HTML report: summary tables, timing, correspondence and
rejection statistics, localizability / degeneracy, lidar-only trajectory,
velocity, IMU biases, per-step motion and, when available, the error against
ground truth (``/awsim/gt/odometry``).

Run with ROS 2 and the workspace sourced, using the venv that has plotly:

    source /opt/ros/jazzy/setup.bash && source install/local_setup.bash
    .venv/bin/python src/mimosa/src/mimosa/mimosa/scripts/lidar_bag_report.py <bag_dir> -o report.html
"""

from __future__ import annotations

import argparse
import html
from pathlib import Path

import numpy as np

DEBUG_TOPIC = "/mimosa_node/lidar/geometric/debug"
STATE_TOPIC = "/debug/lidar/state"
GT_TOPIC = "/awsim/gt/odometry"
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


def build_figures(debug, state, gt):
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    sections: list[tuple[str, str, list]] = []  # (title, html, [figures])
    layout = dict(template="plotly_white", height=420, margin=dict(l=60, r=20, t=50, b=45), hovermode="x unified")

    def line(fig, x, y, name, row=None, col=None, color=None, **kw):
        fig.add_trace(go.Scattergl(x=x, y=y, mode="lines", name=name, line=dict(color=color, width=1.2), **kw), row=row, col=col)

    if debug is not None and debug["t"].size:
        blurb, figs = kv_table(rate_stats(debug["t"])), []
        tc = timing_section_content(debug["t"], go, make_subplots, layout)
        if tc:
            blurb += tc[0]
            figs.append(tc[1])
        sections.append(("Scan rate (LidarGeometricDebug)", blurb, figs))

    if state is not None and state["t"].size:
        blurb = kv_table(rate_stats(state["t"]) + _index_stats(state["idx"]))
        figs = []
        tc = timing_section_content(state["t"], go, make_subplots, layout)
        if tc:
            blurb += tc[0]
            figs.append(tc[1])
        sections.append(("State message rate (FactorGraphState)", blurb, figs))
        sections.append(_step_section(state, go, make_subplots, layout, line))
        if gt is not None and gt["t"].size > 3 and state["t"].size > 3:
            sections.append(_gt_section(state, gt, go, make_subplots, layout, line))
    return sections


def _step_section(state, go, make_subplots, layout, line):
    """Motion between consecutive lidar states (pose_delta, previous body frame) and its cumsum."""
    t = state["t"] - state["t"][0]
    dp = state["dpos"]  # [m] in the previous body frame
    q = state["dquat"] / np.linalg.norm(state["dquat"], axis=1, keepdims=True)
    q = np.where(q[:, 3:4] < 0, -q, q)  # shortest rotation
    half = np.arccos(np.clip(q[:, 3], -1, 1))
    sin_half = np.sin(half)
    axis_scale = np.where(sin_half > 1e-9, 2 * half / np.where(sin_half > 1e-9, sin_half, 1), 2.0)
    rot = np.degrees(q[:, :3] * axis_scale[:, None])  # rotation vector [deg]
    lab = ("x", "y", "z")

    fig = make_subplots(rows=2, cols=2, shared_xaxes=True, vertical_spacing=0.09, horizontal_spacing=0.08,
                        column_titles=("Per-update step", "Cumulative sum (cumsum)"),
                        row_titles=("translation [m]", "rotation [deg]"))
    for a in range(3):
        for r, (v, nm) in enumerate(((dp, "t"), (rot, "rot")), 1):
            name = f"{nm} {lab[a]}"
            line(fig, t, v[:, a], name, r, 1, COLORS[a], legendgroup=name, showlegend=False)
            line(fig, t, np.cumsum(v[:, a]), name, r, 2, COLORS[a], legendgroup=name, showlegend=(r == 1))
    fig.update_xaxes(title_text="time [s]", row=2, col=1)
    fig.update_xaxes(title_text="time [s]", row=2, col=2)
    fig.update_layout(**{**layout, "height": 650})

    rows = {f"step trans {l}": dp[:, a] for a, l in enumerate(lab)}
    rows.update({f"step rot {l}": rot[:, a] for a, l in enumerate(lab)})
    rows["|step trans|"] = np.linalg.norm(dp, axis=1)
    rows["step rotation angle"] = np.linalg.norm(rot, axis=1)
    units = {k: ("deg" if "rot" in k else "m") for k in rows}
    note = ("<p style='font-size:12.5px;color:#555'>From <code>pose_delta</code> of /debug/lidar/state: the motion from the "
            "previous graph pose to this one, expressed in the previous body frame. It is the fused (IMU + ICP) step, "
            "not a lidar-only registration. Summing body-frame steps mixes frames, so the cumsum is a "
            "magnitude-of-motion indicator, not a trajectory.</p>")
    # World-frame cumsum: rotate each step by the previous state's orientation, then sum.
    idx, pos = state["idx"], state["pos"]
    rot_w = quat_to_matrix(state["quat"])
    cons = np.diff(idx) == 1  # step i+1 starts at message i only when the keys are consecutive
    step_w = np.einsum("nij,nj->ni", rot_w[:-1], dp[1:])
    step_w[~cons] = (pos[1:] - pos[:-1])[~cons]  # previous state not in the bag: use the position difference
    cum_w = np.concatenate([np.zeros((1, 3)), np.cumsum(step_w, axis=0)])
    p_rel = pos - pos[0]
    err = cum_w - p_rel
    fig2 = make_subplots(rows=2, cols=1, shared_xaxes=True, vertical_spacing=0.09,
                         row_titles=("position vs world-frame cumsum [m]", "cumsum - position [m]"))
    for a in range(3):
        line(fig2, t, p_rel[:, a], f"position {lab[a]}", 1, 1, COLORS[a], legendgroup=f"p{a}")
        line(fig2, t, cum_w[:, a], f"cumsum(R·step) {lab[a]}", 1, 1, COLORS[a], legendgroup=f"c{a}")
        fig2.data[-1].line.dash = "dash"
        line(fig2, t, err[:, a], f"error {lab[a]}", 2, 1, COLORS[a], legendgroup=f"e{a}")
    fig2.update_xaxes(title_text="time [s]", row=2, col=1)
    fig2.update_layout(**{**layout, "height": 650})
    n_gap = int((~cons).sum())
    note2 = ("<p style='font-size:12.5px;color:#555'>Each step is rotated into the world frame by the previous state's "
             "orientation (<code>R<sub>k-1</sub> · pose_delta</code>) before summing, then compared with the position "
             f"relative to the first state. Max |error| {np.abs(err).max():.4f} m."
             + (f" {n_gap} step(s) follow a missing state and use the position difference." if n_gap else "")
             + "</p>")
    rows2 = {f"cumsum - position {l}": err[:, a] for a, l in enumerate(lab)}
    return ("Motion between consecutive lidar states (pose_delta)",
            note + stats_table(rows, units) + note2 + stats_table(rows2, {k: "m" for k in rows2}), [fig, fig2])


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

    return ("Position &amp; orientation vs ground truth", kv + stats_table(rows, units), [pos_fig, ori_fig])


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
    p.add_argument("--debug-topic", default=DEBUG_TOPIC)
    p.add_argument("--state-topic", default=STATE_TOPIC)
    p.add_argument("--gt-topic", default=GT_TOPIC, help="ground-truth nav_msgs/Odometry ('' to disable)")
    p.add_argument("--storage-id", default="auto", help="auto, mcap or sqlite3")
    p.add_argument("--embed-plotly", action="store_true", help="embed plotly.js (offline, +3.5 MB) instead of CDN")
    args = p.parse_args()

    bag = args.bag.resolve()
    topics = [args.debug_topic, args.state_topic] + ([args.gt_topic] if args.gt_topic else [])
    data, _ = read_bag(bag, args.storage_id, topics)
    missing = [t for t in topics if t not in data]
    for t, m in data.items():
        print(f"{t}: {len(m)} messages")
    for t in missing:
        print(f"warning: topic {t} not in bag")

    debug = extract_debug(data[args.debug_topic]) if data.get(args.debug_topic) else None
    state = extract_state(data[args.state_topic]) if data.get(args.state_topic) else None
    gt = extract_gt(data[args.gt_topic]) if args.gt_topic and data.get(args.gt_topic) else None
    if debug is None and state is None:
        raise SystemExit("neither lidar topic has messages; nothing to report")

    bag_dir = bag.parent if bag.is_file() else bag
    out = args.output or bag_dir / "lidar_report.html"
    write_html(out, bag, build_figures(debug, state, gt), missing, args.embed_plotly)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
