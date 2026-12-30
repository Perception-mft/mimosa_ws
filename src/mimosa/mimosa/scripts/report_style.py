"""Shared look of the MIMOSA, IMU and lidar bag reports: colors, figure layout and the HTML page.

Colors mean the same thing in all reports: blue is what MIMOSA (or the sensor) says, orange and aqua are
the alternatives it is compared with, and black is always the truth.
Every sample is drawn as one point, joined by a thin line.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from html import escape
from pathlib import Path

import numpy as np

BLUE, ORANGE, AQUA, VIOLET = "#257de0", "#f47230", "#00b894", "#6a4ce2"
LATE = "#dc3c3d"
INK, MUTED, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
FONT = 'system-ui, -apple-system, "Segoe UI", sans-serif'
LATE_FACTOR = 1.5  # a message is late when its interval exceeds this many median intervals
PANEL_HEIGHT = 190
PANEL_GAP = 88  # room for the x axis of one panel and the title of the next
TIME_LABEL = "time [s]"


@dataclass
class Chip:
    """One key number shown above the plots; ok adds a check mark or a warning sign."""

    label: str
    value: str
    ok: bool | None = None


@dataclass
class Plot:
    title: str
    caption: str  # HTML: how to read it, in a sentence or two
    figure: object


@dataclass
class Section:
    title: str
    summary: str  # HTML
    plots: list[Plot] = field(default_factory=list)
    chips: list[Chip] = field(default_factory=list)
    details: str = ""  # HTML, folded away
    topics: str = ""  # HTML from used_topics(), shown first in the section


def panels(rows: int, cols: int, titles: list[str], *, x_title: str = TIME_LABEL, share_x: bool = True,
           panel_height: int = PANEL_HEIGHT):
    """Grid of plots with left-aligned titles; titles are given row by row."""
    from plotly.subplots import make_subplots

    inner = rows * panel_height + (rows - 1) * PANEL_GAP
    fig = make_subplots(rows=rows, cols=cols, subplot_titles=titles, shared_xaxes="all" if share_x else False,
                        vertical_spacing=PANEL_GAP / inner if rows > 1 else 0, horizontal_spacing=0.08)
    for i, note in enumerate(fig.layout.annotations):  # one title per cell, in the order of titles
        domain = fig.get_subplot(i // cols + 1, i % cols + 1).xaxis.domain
        note.update(x=domain[0], xanchor="left", yshift=4, font=dict(size=13, color=INK))
    axis = dict(gridcolor=GRID, linecolor=AXIS, zeroline=False, tickfont=dict(size=11, color=MUTED),
                title_font=dict(size=12, color=MUTED))
    fig.update_xaxes(showline=True, showspikes=True, spikemode="across", spikethickness=1, spikedash="solid",
                     spikecolor=AXIS, **axis)
    fig.update_yaxes(nticks=6, **axis)
    fig.update_xaxes(title_text=x_title, title_standoff=6, showticklabels=True)
    fig.update_layout(
        template="plotly_white", height=inner + 130, margin=dict(l=64, r=16, t=76, b=54),
        font=dict(family=FONT, color=INK), hovermode="x unified", hoverlabel=dict(font_size=12),
        legend=dict(orientation="h", x=0, xanchor="left", y=1, yref="container", yanchor="top",
                    font=dict(size=13, color=INK), itemsizing="constant"),
    )
    return fig


def _add_swatch(fig, name, row, col, color, mode):
    """Legend entry of a faint series, which would be unreadable at the opacity of the series itself."""
    import plotly.graph_objects as go

    fig.add_trace(go.Scattergl(x=[None], y=[None], mode=mode, name=name, legendgroup=name, opacity=0.5,
                               line=dict(color=color, width=1), marker=dict(color=color)), row=row, col=col)


def add_points(fig, x, y, name, row, col, color, *, size=4, legend=None, opacity=1.0):
    """Add one point per sample, joined by a thin line."""
    import plotly.graph_objects as go

    if legend is None:  # one entry per name
        legend = all(trace.name != name for trace in fig.data)
    if legend and opacity < 1:
        _add_swatch(fig, name, row, col, color, "lines+markers")
        legend = False
    fig.add_trace(go.Scattergl(x=x, y=y, mode="lines+markers", name=name, legendgroup=name, showlegend=legend,
                               opacity=opacity,
                               line=dict(color=color, width=1),
                               marker=dict(color=color, size=size, line=dict(width=0)),
                               hovertemplate="%{y:.4g}"), row=row, col=col)


def add_line(fig, x, y, name, row, col, color, *, width=2, opacity=1.0):
    """Add a line without points, so that its opacity adds up less where samples overlap."""
    import plotly.graph_objects as go

    if opacity < 1 and all(trace.name != name for trace in fig.data):
        _add_swatch(fig, name, row, col, color, "lines")

    fig.add_trace(go.Scattergl(x=x, y=y, mode="lines", name=name, legendgroup=name, opacity=opacity,
                               showlegend=all(trace.name != name for trace in fig.data),
                               line=dict(color=color, width=width), hovertemplate="%{y:.4g}"), row=row, col=col)


def zero_line(fig, row, col):
    """Draw zero stronger than the grid and keep it in view, for values that should be near zero."""
    fig.update_yaxes(zeroline=True, zerolinecolor=MUTED, zerolinewidth=1, rangemode="tozero", row=row, col=col)


def readable_range(values: np.ndarray, min_half_span: float) -> list[float]:
    """Axis range that never zooms in further than +-min_half_span, so that rounding noise looks flat."""
    v = values[np.isfinite(values)]
    if not v.size:
        return [-min_half_span, min_half_span]
    mid = float(np.median(v))
    lo, hi = min(float(v.min()), mid - min_half_span), max(float(v.max()), mid + min_half_span)
    pad = 0.06 * (hi - lo)
    return [lo - pad, hi + pad]


def timing_panel(fig, row, col, x, y, name, unit, min_half_span, late, what="message"):
    """Points over time, joined by a thin line, with the late messages in red; late is a mask over x."""
    import plotly.graph_objects as go

    fig.add_trace(go.Scattergl(x=x, y=y, mode="lines", line=dict(color=BLUE, width=1), showlegend=False,
                               hoverinfo="skip"), row=row, col=col)
    for mask, label, color, size in ((~late, f"on-time {what}", BLUE, 4), (late, f"late {what}", LATE, 9)):
        if mask.any():
            fig.add_trace(go.Scattergl(
                x=x[mask], y=y[mask], mode="markers", name=label, legendgroup=label,
                showlegend=all(trace.name != label for trace in fig.data),
                marker=dict(color=color, size=size, line=dict(color="white", width=1 if size > 4 else 0)),
                hovertemplate="%{y:.4g} " + unit), row=row, col=col)
    fig.update_yaxes(title_text=f"{name} [{unit}]", range=readable_range(y, min_half_span), row=row, col=col)


def derivative(t: np.ndarray, values: np.ndarray) -> np.ndarray:
    """Time derivative of values sampled at t [s], as the slope from the previous sample; belongs to t[1:].

    NaN where the time does not advance.
    """
    step = np.diff(t)
    return np.divide(np.diff(values), step, out=np.full(step.shape, np.nan), where=step > 0)


def timing_figure(t: np.ndarray, dt_ms: np.ndarray, rate_hz: np.ndarray, what: str):
    """Interval, rate and the first and second time derivatives of the interval; t [s] is the end of each interval."""
    first = derivative(t, dt_ms)
    second = derivative(t[1:], first)
    median_ms = float(np.median(dt_ms))
    late = dt_ms > LATE_FACTOR * median_ms
    valid = np.isfinite(rate_hz)
    rate = float(np.median(rate_hz[valid])) if valid.any() else 1.0
    # Axes always span at least a 10 % interval change from one message to the next, so a steady rate looks flat
    span_ms = max(0.1 * median_ms, 1e-3)
    fig = panels(2, 2, [f"Time between {what}s Δt", f"{what.capitalize()} rate 1/Δt",
                        "First derivative of Δt", "Second derivative of Δt"])
    for row, col, skip, values, name, unit, half_span in (
        (1, 1, 0, dt_ms, "Δt", "ms", span_ms),
        (1, 2, 0, rate_hz, "rate", "Hz", 0.1 * rate),
        (2, 1, 1, first, "d(Δt)/dt", "ms/s", span_ms * rate),
        (2, 2, 2, second, "d²(Δt)/dt²", "ms/s²", span_ms * rate**2),
    ):
        timing_panel(fig, row, col, t[skip:], values, name, unit, half_span, late[skip:], what)
    return fig


DERIVATIVE_DETAILS = (
    "The lower panels are the first and second time derivatives of the Δt plot: the change of Δt since the previous "
    "point divided by the time between the two points, then the same applied to the first derivative.")


def rate_histogram(rate_hz: np.ndarray, what: str, bins: int | None = None):
    """Number of messages at each rate, on a log scale."""
    import plotly.graph_objects as go

    rate_hz = rate_hz[np.isfinite(rate_hz)]
    rate = float(np.median(rate_hz)) if rate_hz.size else 1.0
    fig = panels(1, 1, [f"Number of {what}s at each rate (log scale)"], x_title="rate [Hz]", panel_height=240)
    low, high = readable_range(rate_hz, 0.1 * rate)
    size = (high - low) / 60
    # One bin is centered on the typical rate, so rounding noise in a steady rate does not split it over two bars
    start = rate - (np.ceil((rate - low) / size) + 0.5) * size
    binning = {"nbinsx": bins} if bins is not None else {"xbins": {"start": start, "end": high + size, "size": size}}
    fig.add_trace(go.Histogram(x=rate_hz, marker={"color": BLUE, "cornerradius": 4}, showlegend=False,
                               hovertemplate=f"%{{y:,}} {what}s<extra></extra>", **binning))
    fig.update_xaxes(range=[low, high])
    # Start below 1 so that a bar with a single message still has a height
    fig.update_yaxes(type="log", title_text=f"number of {what}s", nticks=None, dtick=1,
                     range=[-0.5, np.log10(max(rate_hz.size, 1)) + 0.3])
    fig.update_layout(bargap=0.08, margin={"t": 44}, height=340)
    return fig


def timing_chips(dt_s: np.ndarray, what: str) -> list[Chip]:
    """Key numbers of a message stream from the intervals between its header stamps."""
    if not dt_s.size:
        return [Chip(what, "1")]
    median = float(np.median(dt_s))
    late, backwards = int((dt_s > LATE_FACTOR * median).sum()), int((dt_s <= 0).sum())
    rate = f"{1 / median:.4g} Hz" if median > 0 else "–"
    return [
        Chip(what, f"{dt_s.size + 1:,}"),
        Chip("typical rate", rate),
        Chip("longest gap", f"{dt_s.max() * 1e3:.4g} ms"),
        Chip("late messages", f"{late:,}", late == 0),
        Chip("repeated or backward stamps", f"{backwards:,}", backwards == 0),
    ]


def used_topics(*items: tuple[str, str]) -> str:
    return "<p><b>Topics:</b> " + "; ".join(
        f"<code>{escape(topic)}</code> ({escape(role)})" for topic, role in items) + "</p>"


CSS = """
:root{color-scheme:light}
*{box-sizing:border-box}
html{scroll-behavior:smooth;scroll-padding-top:60px}
body{font:15px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif;margin:0;background:#f9f9f9;color:#191919}
header,main{max-width:1320px;margin:auto;padding:0 24px}
header{padding-top:28px;padding-bottom:14px}
h1{margin:0;font-size:26px;line-height:1.25} header p{margin:4px 0 0;color:#666;overflow-wrap:anywhere}
nav{position:sticky;top:0;z-index:9;background:#f9f9f9;border-bottom:1px solid #e7e7e7}
nav div{max-width:1320px;margin:auto;padding:10px 24px;display:flex;flex-wrap:wrap;gap:4px 22px}
nav a{color:#1b64be;text-decoration:none;font-size:14px} nav a:hover{text-decoration:underline}
section{background:#fff;border:1px solid #e7e7e7;border-radius:12px;padding:22px 26px;margin:22px 0}
h2{margin:0;font-size:20px} h3{margin:30px 0 0;font-size:16px}
section p{margin:4px 0 0;max-width:88ch;color:#666}
.chips{display:flex;flex-wrap:wrap;gap:14px 36px;margin:16px 0 0;padding:0;list-style:none}
.chips span{display:block;font-size:13px;color:#666} .chips b{font-size:20px;font-weight:600}
.chips i{font-style:normal}
.good{color:#006c10}.bad{color:#b3261e}
details{margin-top:18px;font-size:14px} summary{cursor:pointer;color:#1b64be}
.info{border-collapse:collapse;margin:14px 0 0;background:#fff;border:1px solid #e7e7e7}
.info th,.info td{text-align:left;padding:7px 16px;border-bottom:1px solid #e7e7e7;overflow-wrap:anywhere}
.info th{font-weight:600;color:#666;white-space:nowrap}
.missing{border-left:3px solid #f2a600;padding:2px 0 2px 12px;margin:18px 0 0;color:#191919}
code{font-size:.92em;overflow-wrap:anywhere}
@media(max-width:700px){section{padding:16px 12px}header,main{padding-left:12px;padding-right:12px}}
"""


# Browsers keep only about 16 WebGL contexts and silently blank the oldest plots beyond that, and each figure needs
# three. So a figure is drawn when it scrolls into view and its contexts are released when it leaves.
DRAW_SCRIPT = """
const config = {displaylogo: false, responsive: true, scrollZoom: "gl3d"};  // 3D plots only
const visible = new Set();
function draw(div) {
  if (div.dataset.drawn) return;
  div.figure = div.figure || JSON.parse(div.nextElementSibling.textContent);
  div.dataset.drawn = "1";
  Plotly.newPlot(div, div.figure.data, div.figure.layout, config);
}
function release(div) {
  if (!div.dataset.drawn) return;
  div.figure.layout = div.layout;  // keeps the zoom
  const canvases = [...div.querySelectorAll("canvas")];
  Plotly.purge(div);
  for (const canvas of canvases) {
    const gl = canvas.getContext("webgl") || canvas.getContext("experimental-webgl");
    const lose = gl && gl.getExtension("WEBGL_lose_context");
    if (lose) lose.loseContext();
  }
  div.replaceChildren();
  delete div.dataset.drawn;
}
let timer;
const observer = new IntersectionObserver(entries => {
  for (const e of entries) e.isIntersecting ? visible.add(e.target) : visible.delete(e.target);
  clearTimeout(timer);  // wait until scrolling settles
  timer = setTimeout(() => {
    for (const div of document.querySelectorAll(".plot")) if (!visible.has(div)) release(div);
    visible.forEach(draw);
  }, 80);
}, {rootMargin: "150px"});
document.querySelectorAll(".plot").forEach(div => observer.observe(div));
"""


def _plot_html(figure) -> str:
    """Placeholder of the final height, followed by the figure data that DRAW_SCRIPT reads."""
    data = figure.to_json().replace("</", "<\\/")
    return (f'<div class="plot" style="height:{figure.layout.height}px"></div>'
            f'<script type="application/json">{data}</script>')


def _chip_html(chip: Chip) -> str:
    mark = {None: "", True: ' <i class="good" title="good">✓</i>', False: ' <i class="bad" title="check this">⚠</i>'}
    return f"<li><span>{escape(chip.label)}</span><b>{escape(chip.value)}{mark[chip.ok]}</b></li>"


def write_page(path: Path, title: str, subtitle: str, sections: list[Section], *, missing: list[str] = (),
               info: list[tuple[str, str]] = (), embed_plotly: bool = True) -> None:
    """Write the page; info is a table of general information (label, value) shown under the title."""
    from plotly.offline import get_plotlyjs, get_plotlyjs_version

    plotly_js = (f"<script>{get_plotlyjs()}</script>" if embed_plotly else
                 f'<script src="https://cdn.plot.ly/plotly-{get_plotlyjs_version()}.min.js"></script>')
    body = []
    for i, section in enumerate(sections):
        parts = [f'<section id="s{i}"><h2>{escape(section.title)}</h2>{section.topics}<p>{section.summary}</p>']
        if section.chips:
            parts.append(f'<ul class="chips">{"".join(map(_chip_html, section.chips))}</ul>')
        for plot in section.plots:
            parts.append(f"<h3>{escape(plot.title)}</h3><p>{plot.caption}</p>")
            parts.append(_plot_html(plot.figure))
        if section.details:
            parts.append(f"<details><summary>How this is computed</summary>{section.details}</details>")
        body.append("".join(parts) + "</section>")
    nav = "".join(f'<a href="#s{i}">{escape(s.title)}</a>' for i, s in enumerate(sections))
    notes = "".join(f'<p class="missing">Not in this bag: {escape(m)}</p>' for m in missing)
    subtitle_html = f"<p>{escape(subtitle)}</p>" if subtitle else ""
    table = "".join(f'<tr><th scope="row">{escape(label)}</th><td>{escape(value)}</td></tr>' for label, value in info)
    info_html = f'<table class="info">{table}</table>' if info else ""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        '<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width,initial-scale=1">'
        f"<title>{escape(title)}</title><style>{CSS}</style></head><body>"
        f"<header><h1>{escape(title)}</h1>{subtitle_html}{info_html}</header>"
        f"<nav><div>{nav}</div></nav><main>{notes}{''.join(body)}</main>"
        f"{plotly_js}<script>{DRAW_SCRIPT}</script></body></html>", encoding="utf-8")
