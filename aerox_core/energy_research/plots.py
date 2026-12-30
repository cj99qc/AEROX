"""Dependency-free SVG sensitivity plots for the three prediction models."""

from dataclasses import replace
import math
from statistics import fmean

from .experiment import Experiment, LABEL
from .regression import MODELS
from .simulation import Mission


def plot(experiment: Experiment, axis: str) -> str:
    """Vary one preflight input, average predictions over fitted seeds."""
    base = Mission(0.7 * experiment.model.max_payload_kg, 1000.0)
    if axis == "payload_kg":
        xs = [experiment.model.max_payload_kg * (i / 10) for i in range(11)]
        title = "Energy versus payload"
        xlabel, fixed = "Outbound payload (kg)", "1,000 m each way"
    elif axis == "distance_m":
        xs = list(range(250, 2001, 250))
        title = "Energy versus distance"
        xlabel, fixed = "One-way route distance (m)", f"{base.payload_kg:g} kg outbound"
    else:
        raise ValueError("expected payload_kg or distance_m")

    series = {name: [] for name in MODELS}
    for x in xs:
        mission = replace(base, **{axis: x})
        physics = mission.nominal_plan(experiment.model).total_wh
        points = [fit.predict(mission, physics) for fit in experiment.fits]
        for name in MODELS:
            series[name].append(fmean(row[name] for row in points))
    values = [value for ys in series.values() for value in ys]
    step = max(1, math.ceil((max(values) - min(values)) / 5))
    low = math.floor(min(values) / step) * step
    high = max(low + step, math.ceil(max(values) / step) * step)

    def x_coord(x):
        return 102 + (x - xs[0]) * 716 / (xs[-1] - xs[0])

    def y_coord(y):
        return 395 - (y - low) * 248 / (high - low)

    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="880" height="480" viewBox="0 0 880 480" role="img">',
        f'<title>{title} · {LABEL}</title>',
        '<desc>Predicted round-trip pack depletion. Reserve and diversion excluded. No measurements.</desc>',
        '<rect width="880" height="480" fill="#ffffff"/>',
        '<g font-family="sans-serif" font-size="14" fill="#13243a">',
        f'<text x="40" y="38" font-size="24" font-weight="bold">{title}</text>',
        f'<text x="834" y="36" text-anchor="end" font-weight="bold" fill="#0a7162">{LABEL}</text>',
        f'<text x="40" y="68">Predictions averaged over {len(experiment.fits)} seed(s) · {fixed}'
        ' · empty return · 2 m/s crosswind · 20 °C</text>',
        f'<text x="460" y="458" text-anchor="middle">{xlabel}</text>',
        '<text transform="translate(32 271) rotate(-90)" text-anchor="middle">Round-trip energy (Wh)</text>',
    ]
    for y in range(low, high + 1, step):
        yy = y_coord(y)
        svg.append(f'<path d="M102 {yy:.2f}h716" stroke="#d7e0e9"/>')
        svg.append(f'<text x="84" y="{yy+5:.2f}" text-anchor="end">{y}</text>')
    for x in xs:
        svg.append(f'<text x="{x_coord(x):.2f}" y="421" text-anchor="middle">{x:g}</text>')
    styles = (("#1c57a0", "none"), ("#b74b0c", "9 5"), ("#087565", "3 4"))
    for i, (name, (color, dash)) in enumerate(zip(MODELS, styles, strict=True)):
        left = 102 + i * 244
        stroke = f'stroke="{color}" stroke-width="3" stroke-dasharray="{dash}"'
        svg.append(f'<path d="M{left} 106h44" {stroke}/>')
        svg.append(f'<text x="{left+54}" y="111">{name.title()}</text>')
        points = " ".join(f"{x_coord(x):.2f},{y_coord(y):.2f}" for x, y in zip(xs, series[name]))
        svg.append(f'<polyline fill="none" {stroke} points="{points}"/>')
    svg.append('</g></svg>')
    return "\n".join(svg) + "\n"
