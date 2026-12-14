#!/usr/bin/env python3
"""Create an interactive IMU report using only message header timestamps."""

import argparse
from dataclasses import dataclass, field
from html import escape
import math
from pathlib import Path
import struct
import time
import warnings

import numpy as np
from rosbags.highlevel import AnyReader


SEC2NANOSEC = 1_000_000_000
NANOSEC2SEC = 1.0 / SEC2NANOSEC
NANOSEC2MILLISEC = 1.0 / 1_000_000
ROS1_HEADER_PREFIX_BYTES = 16
ROS1_FRAME_LENGTH_OFFSET = 12
IMU_FLOAT64_COUNT = 37
FLOAT64_BYTES = 8
IMU_MSGTYPE = "sensor_msgs/msg/Imu"
DEFAULT_TOPIC = "/lester/imu/data"
DEFAULT_BIAS_TOPIC = "/mimosa_node/graph/debug"
DEFAULT_LONG_TERM_BIAS_TOPIC = "/sensing/imu/imu_error_components/bias_long_term"
# (title, unit, estimate field in GraphManagerDebug, injected field in Imu)
BIAS_KINDS = (
    ("Accelerometer", "m/s²", "acc_bias", "linear_acceleration"),
    ("Gyroscope", "rad/s", "gyro_bias", "angular_velocity"),
)
AXES = "xyz"
AXIS_COLORS = {"x": "#d62728", "y": "#2ca02c", "z": "#1f77b4"}
MARKER_SIZE = 4
PROGRESS_INTERVAL_S = 2.0


@dataclass(frozen=True)
class ReportOptions:
    bag: Path
    topic: str = DEFAULT_TOPIC
    start_time_s: float = 0.0
    duration_s: float | None = None
    bins: int | None = None
    output: Path | None = None
    bias_topic: str = DEFAULT_BIAS_TOPIC
    long_term_bias_topic: str = DEFAULT_LONG_TERM_BIAS_TOPIC

    @property
    def output_path(self) -> Path:
        bag_name = self.bag.name if self.bag.is_dir() else self.bag.stem
        if self.output is not None:
            return self.output
        bag_dir = self.bag if self.bag.is_dir() else self.bag.parent
        return bag_dir / f"{bag_name}_imu_report.html"

    @classmethod
    def from_cli(cls):
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("bag", type=Path, help="ROS 1 bag file or ROS 2 bag directory")
        parser.add_argument("--topic", default=DEFAULT_TOPIC)
        parser.add_argument("--start-time", type=float, default=0.0, metavar="SECONDS",
                            help="start time relative to the earliest topic message header stamp")
        parser.add_argument("--duration", type=float, metavar="SECONDS")
        parser.add_argument("--bins", type=int, help="number of histogram bins")
        parser.add_argument("-o", "--output", type=Path,
                            help="HTML path (default: <bag_dir>/<bag_name>_imu_report.html)")
        parser.add_argument("--bias-topic", default=DEFAULT_BIAS_TOPIC,
                            help="MIMOSA GraphManagerDebug topic with the estimated biases")
        parser.add_argument("--long-term-bias-topic", default=DEFAULT_LONG_TERM_BIAS_TOPIC,
                            help="Imu topic with the injected long-term bias")
        args = parser.parse_args()
        if not args.bag.exists():
            parser.error(f"bag path does not exist: {args.bag}")
        if not math.isfinite(args.start_time) or args.start_time < 0:
            parser.error("--start-time must be finite and nonnegative")
        if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
            parser.error("--duration must be finite and greater than zero")
        if args.bins is not None and args.bins < 1:
            parser.error("--bins must be at least 1")
        return cls(args.bag, args.topic, args.start_time, args.duration,
                   args.bins, args.output, args.bias_topic, args.long_term_bias_topic)


@dataclass
class ImuSamples:
    timestamps_ns: list[int] = field(default_factory=list)
    elapsed_s: list[float] = field(default_factory=list)
    linear_acceleration: dict[str, list[float]] = field(
        default_factory=lambda: {axis: [] for axis in AXES})
    angular_velocity: dict[str, list[float]] = field(
        default_factory=lambda: {axis: [] for axis in AXES})

    def sort_and_select(self, start_ns: int, end_ns: int | None):
        """Stably sort complete samples before selecting a header-time window."""
        if not self.timestamps_ns:
            return
        order = sorted(range(len(self.timestamps_ns)), key=self.timestamps_ns.__getitem__)
        origin_ns = self.timestamps_ns[order[0]]
        order = [index for index in order
                 if self.timestamps_ns[index] - origin_ns >= start_ns
                 and (end_ns is None or self.timestamps_ns[index] - origin_ns <= end_ns)]
        self.timestamps_ns = [self.timestamps_ns[index] for index in order]
        self.elapsed_s = [(timestamp - origin_ns) * NANOSEC2SEC
                          for timestamp in self.timestamps_ns]
        for values in (self.linear_acceleration, self.angular_velocity):
            for axis in AXES:
                values[axis] = [values[axis][index] for index in order]

    def timing_series(self):
        """Return rate, delta time, and two successive differences of delta time.

        Values are aligned to elapsed_s[1:], [1:], [2:], and [3:], respectively.
        Differences stay in integer nanoseconds until the final unit conversion.
        """
        intervals_ns = [
            right - left for left, right in zip(self.timestamps_ns, self.timestamps_ns[1:])
        ]
        first_diff_ns = [right - left for left, right in zip(intervals_ns, intervals_ns[1:])]
        second_diff_ns = [right - left for left, right in zip(first_diff_ns, first_diff_ns[1:])]
        intervals = np.asarray(intervals_ns, dtype=np.float64)
        rates_hz = np.full(intervals.shape, np.nan)
        np.divide(SEC2NANOSEC, intervals, out=rates_hz, where=intervals > 0)
        return (
            rates_hz,
            intervals * NANOSEC2MILLISEC,
            np.asarray(first_diff_ns, dtype=np.float64) * NANOSEC2MILLISEC,
            np.asarray(second_diff_ns, dtype=np.float64) * NANOSEC2MILLISEC,
        )


class ImuBagReader:
    def __init__(self, options: ReportOptions):
        self.options = options
        self._warned_extra_bytes = False

    def _deserialize(self, reader, connection, raw_data):
        if not reader.is2 and connection.msgtype == IMU_MSGTYPE:
            if len(raw_data) < ROS1_HEADER_PREFIX_BYTES:
                raise RuntimeError(f"truncated IMU header on {connection.topic!r}")
            frame_length = struct.unpack_from("<I", raw_data, ROS1_FRAME_LENGTH_OFFSET)[0]
            expected_size = ROS1_HEADER_PREFIX_BYTES + frame_length + IMU_FLOAT64_COUNT * FLOAT64_BYTES
            if len(raw_data) < expected_size:
                raise RuntimeError(f"truncated IMU on {connection.topic!r}: "
                                   f"expected {expected_size} bytes, got {len(raw_data)}")
            if len(raw_data) > expected_size:
                if not self._warned_extra_bytes:
                    warnings.warn(f"{connection.topic!r}: ignoring trailing bytes beyond "
                                  "the ROS 1 Imu layout.", stacklevel=2)
                    self._warned_extra_bytes = True
                raw_data = raw_data[:expected_size]
        return reader.deserialize(raw_data, connection.msgtype)

    def _timestamp_ns(self, message) -> int:
        stamp = getattr(getattr(message, "header", None), "stamp", None)
        if stamp is None:
            raise RuntimeError("IMU message has no header stamp")
        seconds = getattr(stamp, "sec", None)
        nanoseconds = getattr(stamp, "nanosec", None)
        if nanoseconds is None:
            nanoseconds = getattr(stamp, "nsec", None)
        if seconds is None or nanoseconds is None:
            raise RuntimeError("IMU message header stamp is missing seconds or nanoseconds")
        return seconds * SEC2NANOSEC + nanoseconds

    def read(self) -> ImuSamples:
        self._warned_extra_bytes = False
        print(f"Opening {self.options.bag} ...", flush=True)
        with AnyReader([self.options.bag]) as reader:
            connections = [c for c in reader.connections if c.topic == self.options.topic]
            if not connections:
                available = ", ".join(sorted({c.topic for c in reader.connections}))
                raise RuntimeError(f"topic {self.options.topic!r} not found; available: {available}")
            if any(c.msgtype != IMU_MSGTYPE for c in connections):
                raise RuntimeError(f"topic {self.options.topic!r} must contain sensor_msgs/Imu")
            samples = ImuSamples()
            total_messages = sum(connection.msgcount for connection in connections)
            print(f"Reading {total_messages:,} messages on {self.options.topic} ...", flush=True)
            last_progress_time = time.monotonic()
            scanned_messages = 0
            start_ns = round(self.options.start_time_s * SEC2NANOSEC)
            end_ns = (None if self.options.duration_s is None else
                      start_ns + round(self.options.duration_s * SEC2NANOSEC))
            for connection, _, raw_data in reader.messages(connections=connections):
                scanned_messages += 1
                now = time.monotonic()
                if now - last_progress_time >= PROGRESS_INTERVAL_S:
                    print(f"Scanned {scanned_messages:,}/{total_messages:,} messages; "
                          f"loaded {len(samples.timestamps_ns):,} ...", flush=True)
                    last_progress_time = now
                message = self._deserialize(reader, connection, raw_data)
                timestamp_ns = self._timestamp_ns(message)
                samples.timestamps_ns.append(timestamp_ns)
                for axis in AXES:
                    samples.linear_acceleration[axis].append(getattr(message.linear_acceleration, axis))
                    samples.angular_velocity[axis].append(getattr(message.angular_velocity, axis))
        samples.sort_and_select(start_ns, end_ns)
        print(f"Finished reading: scanned {scanned_messages:,}, "
              f"selected {len(samples.timestamps_ns):,} messages.", flush=True)
        if len(samples.timestamps_ns) < 4:
            raise RuntimeError(f"at least 4 IMU messages are required in the selected window; "
                               f"found {len(samples.timestamps_ns)}")
        return samples


@dataclass
class BiasSeries:
    """Accelerometer and gyroscope bias vectors over header time."""

    elapsed_s: np.ndarray
    values: tuple[np.ndarray, np.ndarray]  # each (N, 3), ordered as BIAS_KINDS


def read_bias(options: ReportOptions, topic: str, fields: tuple[str, str],
              samples: ImuSamples) -> BiasSeries | None:
    """Read bias vectors on the IMU time axis and window; None if there are none."""
    # Same time origin as the IMU plots: the earliest IMU header stamp.
    origin_ns = samples.timestamps_ns[0] - round(samples.elapsed_s[0] * SEC2NANOSEC)
    rows = []
    with AnyReader([options.bag]) as reader:
        connections = [c for c in reader.connections if c.topic == topic]
        if connections:
            for connection, _, raw_data in reader.messages(connections=connections):
                message = reader.deserialize(raw_data, connection.msgtype)
                stamp = message.header.stamp
                elapsed_s = (stamp.sec * SEC2NANOSEC + stamp.nanosec - origin_ns) * NANOSEC2SEC
                if elapsed_s < options.start_time_s or (
                        options.duration_s is not None
                        and elapsed_s > options.start_time_s + options.duration_s):
                    continue
                rows.append([elapsed_s] + [getattr(getattr(message, name), axis)
                                           for name in fields for axis in AXES])
    if not rows:
        warnings.warn(f"no bias messages on {topic!r} in the selected window", stacklevel=2)
        return None
    data = np.asarray(rows, dtype=np.float64)
    data = data[np.argsort(data[:, 0], kind="stable")]
    return BiasSeries(data[:, 0], (data[:, 1:4], data[:, 4:7]))


class ImuReport:
    def __init__(self, options: ReportOptions):
        self.options = options

    def build_figure(self, samples: ImuSamples, estimate: BiasSeries | None = None,
                     long_term: BiasSeries | None = None):
        try:
            import plotly.graph_objects as go
            from plotly.subplots import make_subplots
        except ImportError as error:
            raise RuntimeError("plotting requires the plotly package") from error

        titles = [
            "Message rate distribution",
            "Message rate: 1/Δt",
            "Message interval: Δt[i] = t[i] − t[i−1]",
            "First difference: Δt[i] − Δt[i−1]",
            "Second difference: Δt[i] − 2Δt[i−1] + Δt[i−2]",
        ]
        titles += [title for axis in AXES.upper() for title in
                   (f"Linear acceleration {axis}", f"Angular velocity {axis}")]
        rows = 8
        if estimate is not None:
            rows += 3
            for axis_index, axis in enumerate(AXES):
                for kind, (name, unit, _, _) in enumerate(BIAS_KINDS):
                    value = ("not recorded" if long_term is None else
                             f"{long_term.values[kind][:, axis_index].mean():+.4g} {unit}")
                    titles.append(f"{name} bias {axis.upper()}<br>long-term bias: {value}")
        height = 325 * rows
        figure = make_subplots(
            rows=rows, cols=2,
            specs=[[{"colspan": 2}, None] for _ in range(5)] + [[{}, {}] for _ in range(rows - 5)],
            subplot_titles=titles, vertical_spacing=117 / height,
        )
        rates_hz, intervals_ms, first_diff_ms, second_diff_ms = samples.timing_series()
        histogram_options = {} if self.options.bins is None else {"nbinsx": self.options.bins}
        figure.add_trace(go.Histogram(x=rates_hz[np.isfinite(rates_hz)], name="Message rate",
                                     **histogram_options), row=1, col=1)
        figure.update_xaxes(title_text="Rate [Hz]", row=1, col=1)
        figure.update_yaxes(title_text="Message count", row=1, col=1)
        for row, offset, values, name, unit in (
            (2, 1, rates_hz, "Message rate", "Hz"),
            (3, 1, intervals_ms, "Δt", "ms"),
            (4, 2, first_diff_ms, "First difference of Δt", "ms"),
            (5, 3, second_diff_ms, "Second difference of Δt", "ms"),
        ):
            figure.add_trace(go.Scattergl(x=samples.elapsed_s[offset:], y=values,
                                         mode="markers", marker={"size": MARKER_SIZE},
                                         name=name), row=row, col=1)
            figure.update_yaxes(title_text=f"{name} [{unit}]", row=row, col=1)
        for row, axis in enumerate(AXES, start=6):
            for col, values, name, unit in (
                (1, samples.linear_acceleration[axis], "Linear acceleration", "m/s²"),
                (2, samples.angular_velocity[axis], "Angular velocity", "rad/s"),
            ):
                figure.add_trace(go.Scattergl(
                    x=samples.elapsed_s, y=values, mode="markers",
                    marker={"color": AXIS_COLORS[axis], "size": MARKER_SIZE},
                    name=f"{name} {axis}"), row=row, col=col)
                figure.update_yaxes(title_text=unit, row=row, col=col)

        if estimate is not None:
            for row, axis in enumerate(AXES, start=9):
                for col, (_, unit, _, _) in enumerate(BIAS_KINDS, start=1):
                    figure.add_trace(go.Scattergl(
                        x=estimate.elapsed_s, y=estimate.values[col - 1][:, row - 9],
                        mode="lines", line={"color": AXIS_COLORS[axis]},
                        name="MIMOSA estimate"), row=row, col=col)
                    if long_term is not None:
                        figure.add_trace(go.Scattergl(
                            x=long_term.elapsed_s, y=long_term.values[col - 1][:, row - 9],
                            mode="lines", line={"color": "black", "dash": "dash"},
                            name="Long-term bias"), row=row, col=col)
                    figure.update_yaxes(title_text=unit, exponentformat="e", row=row, col=col)

        # x is the rate histogram; x2 is the first time axis.
        for row in range(2, rows + 1):
            for col in ((1, 2) if row >= 6 else (1,)):
                figure.update_xaxes(matches="x2", title_text="Header time from earliest topic message [s]",
                                    row=row, col=col)
        header_span_s = (max(samples.timestamps_ns) - min(samples.timestamps_ns)) * NANOSEC2SEC
        invalid_rates = int(np.count_nonzero(~np.isfinite(rates_hz)))
        figure.update_layout(
            title={"text": (
                f"IMU report: {escape(self.options.bag.name)} — {escape(self.options.topic)}<br>"
                f"<sup>{len(samples.timestamps_ns):,} messages | Selected header span: {header_span_s:.3f} s | "
                f"header timestamps only<br>"
                f"Bias plots: solid = MIMOSA estimate, dashed black = injected long-term bias<br>"
                f"Nonpositive intervals omitted from rate plots: {invalid_rates}</sup>"), "x": 0.5},
            height=height, margin={"t": 150}, template="plotly_white",
            hovermode="x unified", showlegend=False,
        )
        return figure

    def run(self) -> Path:
        samples = ImuBagReader(self.options).read()
        print("Building plots ...", flush=True)
        estimate = read_bias(self.options, self.options.bias_topic,
                             tuple(kind[2] for kind in BIAS_KINDS), samples)
        long_term = None if estimate is None else read_bias(
            self.options, self.options.long_term_bias_topic,
            tuple(kind[3] for kind in BIAS_KINDS), samples)
        figure = self.build_figure(samples, estimate, long_term)
        output = self.options.output_path
        output.parent.mkdir(parents=True, exist_ok=True)
        print(f"Writing HTML to {output.resolve()} ...", flush=True)
        figure.write_html(output, include_plotlyjs=True)
        print(f"Read {len(samples.timestamps_ns):,} messages from {self.options.topic} "
              f"({samples.elapsed_s[0]:.3f}–{samples.elapsed_s[-1]:.3f} s)")
        print(f"Saved interactive report to {output.resolve()}")
        return output


def main():
    options = ReportOptions.from_cli()
    try:
        ImuReport(options).run()
    except (OSError, RuntimeError) as error:
        raise SystemExit(f"error: {error}") from error


if __name__ == "__main__":
    main()
