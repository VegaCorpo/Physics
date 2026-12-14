from __future__ import annotations

import math
from dataclasses import dataclass
from datetime import datetime
from html import escape

MILLISECONDS_PER_SECOND = 1000.0
SECONDS_PER_HOUR = 3600.0
SIGNIFICANT_DIGITS = 2
NO_VALUE = "—"
CHART_TITLE = "Time to compute one step, version after version (lower is better)"

WIDTH = 1000
LABEL_WIDTH = 290
COLUMN_WIDTH = 236
BAR_SPAN = 136
LABELLED_DECADE_STEP = 2
TWO_DIGIT_RATIO = 10
HEADER_HEIGHT = 92
ROW_HEIGHT = 40
AXIS_HEIGHT = 34
BAR_HEIGHT = 14
BAR_RADIUS = 4
TEXT_GAP = 6

STYLE = """
<style>
  .title { font: 600 16px sans-serif; fill: #191919; }
  .subtitle, .date, .tick, .ratio, .skipped { font: 12px sans-serif; fill: #666666; }
  .skipped { font-style: italic; }
  .gain { font-weight: 600; fill: #191919; }
  .column, .version { font: 600 13px sans-serif; fill: #191919; }
  .value { font: 13px sans-serif; fill: #191919; }
  .grid { stroke: #e3e3e3; stroke-width: 1; }
  .bar { fill: #257de0; }
  @media (prefers-color-scheme: dark) {
    .title, .column, .version, .value, .gain { fill: #efefef; }
    .subtitle, .date, .tick, .ratio, .skipped { fill: #9c9c9c; }
    .grid { stroke: #3a3a3a; }
    .bar { fill: #338ced; }
  }
</style>
"""


@dataclass(frozen=True)
class LogScale:
    lowest_decade: int
    highest_decade: int

    def length(self, milliseconds: float) -> float:
        span = self.highest_decade - self.lowest_decade
        return (math.log10(milliseconds) - self.lowest_decade) / span * BAR_SPAN


@dataclass(frozen=True)
class Cell:
    record: dict
    bodies: int
    previous: dict | None


@dataclass(frozen=True)
class Placement:
    left: float
    top: float
    scale: LogScale
    plan: dict


def format_duration(milliseconds: float) -> str:
    if milliseconds >= MILLISECONDS_PER_SECOND:
        return f"{milliseconds / MILLISECONDS_PER_SECOND:.3g} s"
    return f"{milliseconds:.3g} ms"


def median_ms(record: dict, bodies: int) -> float | None:
    entry = next((result for result in record["results"] if result["bodies"] == bodies), None)
    if entry is None or "update_ms" not in entry:
        return None
    return entry["update_ms"]["median"]


def _round_significant(value: float) -> int:
    magnitude = 10 ** (math.floor(math.log10(value)) - SIGNIFICANT_DIGITS + 1)
    return int(round(value / magnitude) * magnitude)


def _measured_points(record: dict) -> list[tuple[int, float]]:
    return [(entry["bodies"], entry["update_ms"]["median"]) for entry in record["results"] if "update_ms" in entry]


def _interpolate_bodies(below: tuple[int, float], above: tuple[int, float], budget_ms: float) -> int:
    fraction = math.log(budget_ms / below[1]) / math.log(above[1] / below[1])
    return _round_significant(below[0] * (above[0] / below[0]) ** fraction)


def _largest_without_crossing(record: dict, points: list[tuple[int, float]]) -> str:
    if "max_bodies" in record:
        return f"{record['max_bodies']:,} (limit of this version)"
    return f"over {points[-1][0]:,}"


def largest_scene_within(record: dict, budget_ms: float) -> str:
    points = _measured_points(record)
    if not points:
        return NO_VALUE
    crossing = next((index for index, point in enumerate(points) if point[1] > budget_ms), None)
    if crossing is None:
        return _largest_without_crossing(record, points)
    if crossing == 0:
        return f"under {points[0][0]:,}"
    return f"about {_interpolate_bodies(points[crossing - 1], points[crossing], budget_ms):,}"


def _date(record: dict) -> str:
    return datetime.fromisoformat(record["commit_date"]).date().isoformat()


def _table_cell(record: dict, bodies: int) -> str:
    milliseconds = median_ms(record, bodies)
    return format_duration(milliseconds) if milliseconds is not None else NO_VALUE


def _table_row(record: dict, plan: dict) -> str:
    summary = plan["summary"]
    cells = [_table_cell(record, bodies) for bodies in summary["body_counts"]]
    largest = largest_scene_within(record, summary["tick_budget_ms"])
    return f"| {_date(record)} | `{record['ref']}` | {record['title']} | {' | '.join(cells)} | {largest} |"


def markdown_table(records: list[dict], plan: dict) -> str:
    counts = plan["summary"]["body_counts"]
    header = " | ".join(f"{bodies:,}" for bodies in counts)
    budget = f"{plan['summary']['tick_budget_ms']:g} ms"
    lines = [f"| Date | Commit | Change | {header} | Largest scene in {budget} |",
             "|---|---|---|" + "---:|" * len(counts) + "---|"]
    return "\n".join(lines + [_table_row(record, plan) for record in records])


def _scale(records: list[dict], counts: list[int]) -> LogScale:
    values = [median_ms(record, bodies) for record in records for bodies in counts]
    measured = [value for value in values if value is not None]
    return LogScale(math.floor(math.log10(min(measured))), math.ceil(math.log10(max(measured))))


def _times(ratio: float) -> str:
    return f"×{ratio:.2g}" if ratio < TWO_DIGIT_RATIO else f"×{ratio:.0f}"


def _ratio(cell: Cell, current: float, plan: dict) -> tuple[str, str]:
    before = median_ms(cell.previous, cell.bodies) if cell.previous else None
    if before is None:
        return "", "ratio"
    ratio = before / current
    if ratio >= plan["summary"]["notable_ratio"]:
        return f"{_times(ratio)} faster", "ratio gain"
    if ratio <= 1 / plan["summary"]["notable_ratio"]:
        return f"{_times(1 / ratio)} slower", "ratio"
    return "about the same", "ratio"


def _bar_path(left: float, top: float, length: float) -> str:
    right = left + max(length, BAR_RADIUS)
    bottom = top + BAR_HEIGHT
    return (f"M{left:.1f} {top:.1f} H{right - BAR_RADIUS:.1f} "
            f"Q{right:.1f} {top:.1f} {right:.1f} {top + BAR_RADIUS:.1f} V{bottom - BAR_RADIUS:.1f} "
            f"Q{right:.1f} {bottom:.1f} {right - BAR_RADIUS:.1f} {bottom:.1f} H{left:.1f} Z")


def _skipped_cell(cell: Cell, placement: Placement) -> list[str]:
    reason = escape(cell.record.get("short_limit", "not measured"))
    return [f'<text class="skipped" x="{placement.left:.1f}" y="{placement.top + BAR_HEIGHT - 2:.1f}">{reason}</text>']


def _measured_cell(cell: Cell, milliseconds: float, placement: Placement) -> list[str]:
    length = placement.scale.length(milliseconds)
    text_left = placement.left + length + TEXT_GAP
    value = format_duration(milliseconds)
    label = escape(f"{cell.record['title']}, {cell.bodies:,} bodies: {value}")
    ratio, ratio_class = _ratio(cell, milliseconds, placement.plan)
    return [f'<path class="bar" d="{_bar_path(placement.left, placement.top, length)}"><title>{label}</title></path>',
            f'<text class="value" x="{text_left:.1f}" y="{placement.top + BAR_HEIGHT - 3:.1f}">{value}</text>',
            f'<text class="{ratio_class}" x="{text_left:.1f}" y="{placement.top + BAR_HEIGHT + 12:.1f}">{ratio}</text>']


def _cell(cell: Cell, placement: Placement) -> list[str]:
    milliseconds = median_ms(cell.record, cell.bodies)
    if milliseconds is None:
        return _skipped_cell(cell, placement)
    return _measured_cell(cell, milliseconds, placement)


def _previous_measured(records: list[dict], index: int, bodies: int) -> dict | None:
    earlier = [record for record in records[:index] if median_ms(record, bodies) is not None]
    return earlier[-1] if earlier else None


def _column_left(column: int) -> float:
    return LABEL_WIDTH + column * COLUMN_WIDTH


def _row_top(row: int) -> float:
    return HEADER_HEIGHT + row * ROW_HEIGHT


def _version_label(record: dict, row: int) -> list[str]:
    top = _row_top(row)
    return [f'<text class="version" x="16" y="{top + 11:.1f}">{escape(record["title"])}</text>',
            f'<text class="date" x="16" y="{top + 27:.1f}">{_date(record)} · {escape(record["ref"])}</text>']


def _row(records: list[dict], row: int, context: tuple[LogScale, dict]) -> list[str]:
    scale, plan = context
    elements = _version_label(records[row], row)
    for column, bodies in enumerate(plan["summary"]["body_counts"]):
        cell = Cell(records[row], bodies, _previous_measured(records, row, bodies))
        elements += _cell(cell, Placement(_column_left(column), _row_top(row), scale, plan))
    return elements


def _tick(left: float, decade: int, scale: LogScale, bottom: float) -> list[str]:
    x = left + scale.length(10.0 ** decade)
    grid = f'<line class="grid" x1="{x:.1f}" x2="{x:.1f}" y1="{HEADER_HEIGHT - 8}" y2="{bottom:.1f}"/>'
    if (decade - scale.lowest_decade) % LABELLED_DECADE_STEP != 0:
        return [grid]
    label = format_duration(10.0 ** decade)
    return [grid, f'<text class="tick" x="{x:.1f}" y="{bottom + 16:.1f}" text-anchor="middle">{label}</text>']


def _column_axis(column: int, scale: LogScale, rows: int) -> list[str]:
    decades = range(scale.lowest_decade, scale.highest_decade + 1)
    return [element for decade in decades for element in _tick(_column_left(column), decade, scale, _row_top(rows))]


def _column_header(column: int, bodies: int) -> str:
    return f'<text class="column" x="{_column_left(column):.1f}" y="{HEADER_HEIGHT - 16}">{bodies:,} bodies</text>'


def _header(records: list[dict], plan: dict) -> list[str]:
    machine = records[-1]["machine"]
    benchmark = plan["benchmark"]
    subtitle = (f"Median time of one {benchmark['dt'] / SECONDS_PER_HOUR:g}-hour Verlet step on random clusters, "
                f"log scale. {machine['cpu']}, {machine['threads']} threads.")
    return [f'<text class="title" x="16" y="26">{CHART_TITLE}</text>',
            f'<text class="subtitle" x="16" y="48">{escape(subtitle)}</text>']


def svg_chart(records: list[dict], plan: dict) -> str:
    counts = plan["summary"]["body_counts"]
    scale = _scale(records, counts)
    height = _row_top(len(records)) + AXIS_HEIGHT
    elements = _header(records, plan) + [_column_header(column, bodies) for column, bodies in enumerate(counts)]
    for column in range(len(counts)):
        elements += _column_axis(column, scale, len(records))
    for row in range(len(records)):
        elements += _row(records, row, (scale, plan))
    opening = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {height:.0f}" width="{WIDTH}" '
               f'height="{height:.0f}" role="img"><title>Physics module speed history</title>')
    return "\n".join([opening, STYLE, *elements, "</svg>"]) + "\n"
