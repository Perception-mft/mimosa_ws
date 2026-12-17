#!/usr/bin/env python3
"""Create an interactive IMU report using only message header timestamps."""

import argparse
from dataclasses import dataclass, field
import math
from pathlib import Path
import struct
import time
import warnings

import numpy as np
from rosbags.highlevel import AnyReader

import report_style as style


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
RAD2DEG = 180.0 / math.pi
# (title, plot unit, plot units per SI unit, estimate field in GraphManagerDebug, injected field in Imu)
BIAS_KINDS = (
    ("Accelerometer", "m/s²", 1.0, "acc_bias", "linear_acceleration"),
    ("Gyroscope", "deg/s", RAD2DEG, "gyro_bias", "angular_velocity"),
)
AXES = "xyz"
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
        if self.output is not None:
            return self.output
        bag_dir = self.bag if self.bag.is_dir() else self.bag.parent
        return bag_dir / "imu_report.html"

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
                            help="HTML path (default: <bag_dir>/imu_report.html)")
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

    def build_sections(self, samples: ImuSamples, estimate: BiasSeries | None = None,
                       long_term: BiasSeries | None = None) -> list[style.Section]:
        sections = [self._timing_section(samples), self._measurement_section(samples)]
        if estimate is not None:
            sections.append(self._bias_section(estimate, long_term))
        return sections

    def _measurement_section(self, samples: ImuSamples) -> style.Section:
        t = np.asarray(samples.elapsed_s)
        kinds = ((samples.linear_acceleration, "Acceleration", "m/s²", 1.0),
                 (samples.angular_velocity, "Angular velocity", "deg/s", RAD2DEG))
        fig = style.panels(3, 2, [f"{name} {axis.upper()}" for axis in AXES for _, name, _, _ in kinds])
        for row, axis in enumerate(AXES, start=1):
            for col, (vectors, name, unit, scale) in enumerate(kinds, start=1):
                style.add_points(fig, t, np.asarray(vectors[axis]) * scale, "measured", row, col, style.BLUE,
                                 size=3, legend=False)
                fig.update_yaxes(title_text=f"{name.lower()} {axis.upper()} [{unit}]", row=row, col=col)
        return style.Section(
            "What the IMU measured",
            "Acceleration and rotation speed on each IMU axis.",
            [style.Plot("Acceleration and angular velocity",
                        "Every point is one message, so the thickness of the band is vibration and noise. At rest and "
                        "level, acceleration Z sits near 9.8 m/s² (gravity) and everything else near zero.", fig)],
            details=style.used_topics((self.options.topic, "sensor_msgs/Imu")))

    def _bias_section(self, estimate: BiasSeries, long_term: BiasSeries | None) -> style.Section:
        titles = []
        for index, axis in enumerate(AXES):
            for kind, (name, unit, scale, _, _) in enumerate(BIAS_KINDS):
                title = f"{name} bias {axis.upper()}"
                if long_term is not None:
                    title += f"   (injected {long_term.values[kind][:, index].mean() * scale:+.3g} {unit})"
                titles.append(title)
        fig = style.panels(3, 2, titles)
        for row in range(1, 4):
            for col, (_, unit, scale, _, _) in enumerate(BIAS_KINDS, start=1):
                style.add_points(fig, estimate.elapsed_s, estimate.values[col - 1][:, row - 1] * scale,
                               "MIMOSA estimate", row, col, style.BLUE)
                if long_term is not None:
                    style.add_points(fig, long_term.elapsed_s, long_term.values[col - 1][:, row - 1] * scale,
                                   "injected long-term bias (truth)", row, col, style.INK, size=2)
                fig.update_yaxes(title_text=f"{'accel' if col == 1 else 'gyro'} bias {AXES[row - 1].upper()} [{unit}]", row=row, col=col)
        caption = ("The closer the blue points get to the black ones, the better MIMOSA learned the bias."
                   if long_term is not None else
                   "The injected bias was not recorded in this bag, so only the estimate is shown. "
                   "A good estimate settles to a steady value.")
        topics = [(self.options.bias_topic, "MIMOSA estimate")]
        if long_term is not None:
            topics.append((self.options.long_term_bias_topic, "injected long-term bias"))
        return style.Section(
            "Did MIMOSA find the IMU bias?",
            "A bias is a constant offset the sensor adds to every reading. MIMOSA has to estimate it and remove it.",
            [style.Plot("Estimated bias", caption + " Each panel has its own scale.", fig)],
            details=style.used_topics(*topics) + "<p>Only the long-term bias is drawn as truth. The estimate also "
                    "absorbs the other slowly changing IMU errors, so a small offset is expected.</p>")

    def _timing_section(self, samples: ImuSamples) -> style.Section:
        import plotly.graph_objects as go

        t = np.asarray(samples.elapsed_s)
        rates_hz, intervals_ms, first_diff_ms, second_diff_ms = samples.timing_series()
        median_ms = float(np.median(intervals_ms))
        late = intervals_ms > style.LATE_FACTOR * median_ms
        valid = np.isfinite(rates_hz)

        fig = style.panels(2, 2, ["Time between messages Δt", "Message rate 1/Δt",
                                  "Change of Δt from one message to the next", "Change of that change"])
        rate = float(np.median(rates_hz[valid])) if valid.any() else 1.0
        tolerance_ms = max(0.1 * median_ms, 1e-3)
        for row, col, offset, values, name, unit, half_span in (
            (1, 1, 1, intervals_ms, "Δt", "ms", tolerance_ms), (1, 2, 1, rates_hz, "rate", "Hz", 0.1 * rate),
            (2, 1, 2, first_diff_ms, "change of Δt", "ms", tolerance_ms), (2, 2, 3, second_diff_ms, "2nd change of Δt", "ms", tolerance_ms),
        ):
            style.timing_panel(fig, row, col, t[offset:], values, name, unit, half_span, late[offset - 1:])

        histogram = style.panels(1, 1, ["Number of messages at each rate (log scale)"], x_title="rate [Hz]",
                                 panel_height=240)
        low, high = style.readable_range(rates_hz, 0.1 * rate)
        bins = ({"nbinsx": self.options.bins} if self.options.bins is not None else
                {"xbins": {"start": low, "end": high, "size": (high - low) / 60}})
        histogram.add_trace(go.Histogram(x=rates_hz[valid], marker={"color": style.BLUE, "cornerradius": 4},
                                         showlegend=False, hovertemplate="%{y:,} messages<extra></extra>", **bins))
        histogram.update_xaxes(range=[low, high])
        # Start below 1 so that a bar with a single message still has a height
        histogram.update_yaxes(type="log", title_text="number of messages", nticks=None, dtick=1,
                               range=[-0.5, np.log10(max(valid.sum(), 1)) + 0.3])
        histogram.update_layout(bargap=0.08, margin={"t": 44}, height=340)
        return style.Section(
            "Did the messages arrive on time?",
            "Timing from the message header stamps only.",
            [style.Plot("Timing of every message",
                        "Healthy timing is a flat blue row in every panel. Red points are late messages: at least one "
                        "message before them is probably missing.", fig),
             style.Plot("Rate distribution",
                        "Healthy timing is a single bar. The log scale keeps even one slow message visible.", histogram)],
            chips=style.timing_chips(intervals_ms / 1e3, "messages"),
            details=style.used_topics((self.options.topic, "header stamps")) +
            f"<p>A message is late when Δt is more than {style.LATE_FACTOR:g} times the median Δt. The lower panels show "
            "Δt[i] − Δt[i−1] and Δt[i] − 2Δt[i−1] + Δt[i−2]. Messages with a repeated or backward stamp have no rate "
            "and are left out of the rate plots.</p>")

    def run(self) -> Path:
        samples = ImuBagReader(self.options).read()
        print("Building plots ...", flush=True)
        estimate = read_bias(self.options, self.options.bias_topic,
                             tuple(kind[3] for kind in BIAS_KINDS), samples)
        long_term = None if estimate is None else read_bias(
            self.options, self.options.long_term_bias_topic,
            tuple(kind[4] for kind in BIAS_KINDS), samples)
        sections = self.build_sections(samples, estimate, long_term)
        output = self.options.output_path
        print(f"Writing HTML to {output.resolve()} ...", flush=True)
        duration_s = samples.elapsed_s[-1] - samples.elapsed_s[0]
        missing = [] if estimate is not None else [f"{self.options.bias_topic} (MIMOSA bias estimate)"]
        style.write_page(output, "IMU report",
                         f"{self.options.bag.resolve().name} · {self.options.topic} · {duration_s:.1f} s",
                         sections, missing=missing)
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
