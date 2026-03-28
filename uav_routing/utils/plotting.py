# This file exports routing and battery visualizations as PNG images.
from __future__ import annotations

from pathlib import Path
from typing import Iterable, List, Sequence, Tuple

from PIL import Image, ImageDraw, ImageFont

from .. import config
from ..models import MCUNode, ProblemInstance

WIDTH = 1560
HEIGHT = 1040
MARGIN = 150
LEGEND_SPACING_SCALE = 1.5


#==========================================================================================
# Load a Times-style font when available and fall back to the default PIL font.

def _load_font(size: int):
    for path in (
        "/Library/Fonts/Times New Roman.ttf",
        "/System/Library/Fonts/Times.ttc",
        "/System/Library/Fonts/Supplemental/Times New Roman.ttf",
    ):
        try:
            return ImageFont.truetype(path, size)
        except Exception:
            continue
    return ImageFont.load_default()


#==========================================================================================
# Draw a full route map with MCU battery labels and optional route annotations.

def plot_route_with_batteries(
    problem: ProblemInstance,
    save_path: str,
    route: Sequence[str] | None = None,
    charged_nodes: Iterable[str] | None = None,
    charging_set: Iterable[str] | None = None,
    next_set: Iterable[str] | None = None,
    font_scale: float = 1.0,
    extra_right_margin: int = 0,
) -> None:
    charged = set(charged_nodes or [])
    charging_priority = set(charging_set or [])
    next_priority = set(next_set or [])
    canvas_width = WIDTH + max(0, extra_right_margin)
    img = Image.new("RGB", (canvas_width, HEIGHT), "white")
    draw = ImageDraw.Draw(img)
    font = _load_font(max(1, int(round(26 * font_scale))))

    nodes = problem.mcus
    home = config.UAV_DEFAULTS.home_position
    coords = [home, *[node.coords for node in nodes.values()]]
    xs = [pt[0] for pt in coords]
    ys = [pt[1] for pt in coords]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)

    _draw_axes(draw, font, min_x, max_x, min_y, max_y)

    if route:
        path_points = [home] + [nodes[name].coords for name in route] + [home]
        for idx in range(len(path_points) - 1):
            start = _project(path_points[idx], min_x, max_x, min_y, max_y)
            end = _project(path_points[idx + 1], min_x, max_x, min_y, max_y)
            draw.line([start, end], fill="#555", width=3)
            _draw_arrow_head(draw, start, end)
            mid = ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2)
            draw.text((mid[0] + 4, mid[1] + 4), str(idx + 1), fill="#444", font=font)

    home_proj = _project(home, min_x, max_x, min_y, max_y)
    draw.rectangle(
        [home_proj[0] - 8, home_proj[1] - 8, home_proj[0] + 8, home_proj[1] + 8],
        fill="black",
    )
    draw.text((home_proj[0] + 12, home_proj[1] - 4), "HOME", fill="black", font=font)

    for name, node in nodes.items():
        px, py = _project(node.coords, min_x, max_x, min_y, max_y)
        fill, outline = _node_style(name, charged, charging_priority, next_priority)
        draw.ellipse([px - 9, py - 9, px + 9, py + 9], fill=fill, outline=outline, width=2)
        label = f"{name} ({node.battery_capacity:.1f}%)"
        draw.text((px + 12, py - 6), label, fill="black", font=font)

    legend_entries = []
    if charging_priority or next_priority:
        legend_entries.append(("#ff4d4f", "Charge set"))
        legend_entries.append(("#f9a825", "Next charge set"))
        legend_entries.append(("#1f77b4", "Regular nodes"))
    else:
        legend_entries.append(("#d62728", "Charged nodes"))
        legend_entries.append(("#1f77b4", "Regular nodes"))
    _draw_legend(draw, font, legend_entries, route is not None)
    img.save(save_path)


#==========================================================================================
# Draw a simple bar chart of MCU battery percentages.

def plot_battery_levels(nodes: Sequence[MCUNode], save_path: str | None = None) -> None:
    width = 40 * len(nodes) + 2 * MARGIN
    height = 400
    img = Image.new("RGB", (width, height), "white")
    draw = ImageDraw.Draw(img)
    font = ImageFont.load_default()
    max_node = max((node.battery_capacity for node in nodes), default=100.0)
    x = MARGIN
    for node in nodes:
        bar_height = (node.battery_capacity / max(1.0, max_node)) * (height - 2 * MARGIN)
        y = height - MARGIN - bar_height
        draw.rectangle([x, y, x + 25, height - MARGIN], fill="#2ca02c")
        draw.text((x + 12, height - MARGIN / 2), node.name, fill="black", anchor="mm", font=font)
        draw.text((x + 12, y - 10), f"{node.battery_capacity:.1f}%", fill="black", anchor="mm", font=font)
        x += 40
    img.save(save_path or "mcu_batteries.png")


#==========================================================================================
# Choose node colors based on charging state and priority grouping.

def _node_style(
    name: str,
    charged: set[str],
    charging_priority: set[str],
    next_priority: set[str],
) -> Tuple[str, str]:
    if name in charged:
        return ("#d62728", "#610000")
    if name in charging_priority:
        return ("#ff4d4f", "#8b1f1f")
    if name in next_priority:
        return ("#f9a825", "#8a6100")
    return ("#1f77b4", "#123a63")


#==========================================================================================
# Draw map axes and coordinate tick labels for the projected canvas.

def _draw_axes(
    draw: ImageDraw.ImageDraw,
    font: ImageFont.ImageFont,
    min_x: float,
    max_x: float,
    min_y: float,
    max_y: float,
) -> None:
    x_axis_y = HEIGHT - MARGIN
    y_axis_x = MARGIN
    draw.line([MARGIN, x_axis_y, WIDTH - MARGIN, x_axis_y], fill="#333", width=2)
    draw.line([y_axis_x, MARGIN, y_axis_x, HEIGHT - MARGIN], fill="#333", width=2)
    draw.text((WIDTH / 2, HEIGHT - 30), "X (m)", fill="black", anchor="mm", font=font)
    draw.text((MARGIN - 80 , HEIGHT / 2), "Y (m)", fill="black", anchor="mm", font=font)
    for tick in _axis_ticks(min_x, max_x):
        if abs(tick - 1200.0) < 1e-6:
            continue
        px, _ = _project((tick, min_y), min_x, max_x, min_y, max_y)
        draw.line([px, x_axis_y, px, x_axis_y + 8], fill="#333", width=1)
        draw.text((px, x_axis_y + 18), f"{tick:.0f}", fill="black", anchor="mm", font=font)
    for tick in _axis_ticks(min_y, max_y):
        _, py = _project((min_x, tick), min_x, max_x, min_y, max_y)
        draw.line([y_axis_x - 8, py, y_axis_x, py], fill="#333", width=1)
        draw.text((y_axis_x - 12, py), f"{tick:.0f}", fill="black", anchor="rm", font=font)


#==========================================================================================
# Generate evenly spaced axis tick values that cover a numeric range.

def _axis_ticks(min_val: float, max_val: float, step: float = 200.0) -> List[float]:
    if step <= 0:
        step = 200.0
    start = step * int(min_val // step)
    if start > min_val:
        start -= step
    end = step * int(max_val // step + 1)
    ticks: List[float] = []
    val = start
    while val <= end + 1e-6:
        ticks.append(val)
        val += step
    if not ticks:
        ticks = [min_val, max_val]
    return ticks


#==========================================================================================
# Project world coordinates into canvas coordinates.

def _project(
    coords: Tuple[float, float],
    min_x: float,
    max_x: float,
    min_y: float,
    max_y: float,
) -> Tuple[float, float]:
    span_x = max(max_x - min_x, 1.0)
    span_y = max(max_y - min_y, 1.0)
    norm_x = (coords[0] - min_x) / span_x
    norm_y = (coords[1] - min_y) / span_y
    x = MARGIN + norm_x * (WIDTH - 2 * MARGIN)
    y = HEIGHT - (MARGIN + norm_y * (HEIGHT - 2 * MARGIN))
    return x, y


#==========================================================================================
# Draw an arrow head at the end of one route segment.

def _draw_arrow_head(draw: ImageDraw.ImageDraw, start: Tuple[float, float], end: Tuple[float, float]) -> None:
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length = (dx**2 + dy**2) ** 0.5 or 1.0
    ux, uy = dx / length, dy / length
    left = (end[0] - ux * 12 - uy * 4, end[1] - uy * 12 + ux * 4)
    right = (end[0] - ux * 12 + uy * 4, end[1] - uy * 12 - ux * 4)
    draw.polygon([end, left, right], fill="#555")


#==========================================================================================
# Draw the route legend in the upper-right area of the canvas.

def _draw_legend(
    draw: ImageDraw.ImageDraw,
    font: ImageFont.ImageFont,
    entries: List[Tuple[str, str]],
    route_present: bool,
) -> None:
    offset_x = WIDTH - 220
    offset_y = (MARGIN - 100) if route_present else (MARGIN - 100)
    legend_spacing = int(30 * LEGEND_SPACING_SCALE)
    for idx, (color, label) in enumerate(entries):
        y = offset_y + idx * legend_spacing
        draw.ellipse([offset_x, y, offset_x + 18, y + 18], fill=color, outline="#222")
        draw.text((offset_x + 24, y + 9), label, fill="black", anchor="lm", font=font)


__all__ = ["plot_route_with_batteries", "plot_battery_levels"]
