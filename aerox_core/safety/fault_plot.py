"""Render the Part 5 evidence figure from an evaluation report, without rerunning it."""

from __future__ import annotations

from xml.etree import ElementTree as ET


def fault_svg(report: dict) -> str:
    """Seven one-vs-rest matrices and the first link-only recovery trajectory."""
    stats = report["detectors"]["deterministic"]
    trial = next(t for t in report["trials"]
                 if [i["mode"] for i in t["injections"]] == ["silence"])
    events = trial["recovery"]["events"]
    svg = ET.Element("svg", xmlns="http://www.w3.org/2000/svg", viewBox="0 0 960 580",
                     width="960", height="580")
    ET.SubElement(svg, "title").text = "SIMULATION RESULTS · Fault detection and recovery"
    ET.SubElement(svg, "rect", width="960", height="580", fill="white")

    def text(x, y, value, size=15, color="#17344a", anchor="start"):
        style = {"font-family": "sans-serif", "font-size": str(size), "text-anchor": anchor}
        ET.SubElement(svg, "text", x=str(x), y=str(y), fill=color, **style).text = str(value)

    text(30, 35, "SIMULATION RESULTS   /   Deterministic detection", 23)
    text(930, 34, f'Batch seed {report["seed"]}', anchor="end")
    columns = (312, 392, 472, 552, 668, 794, 928)
    text(30, 76, "Channel")
    for x, name in zip(columns, ("TP", "FN", "FP", "TN", "Recall", "False alarms", "Max delay")):
        text(x, 76, name, anchor="end")
    for i, (category, row) in enumerate(stats["per_category"].items()):
        y = 103 + 25 * i
        if i % 2 == 0:
            ET.SubElement(svg, "rect", x="22", y=str(y - 18), width="916", height="25",
                          fill="#eef5f7")
        text(30, y, category.replace("_", " "))
        delay = row["latency_s_max"]
        values = [row[k] for k in ("tp", "fn", "fp", "tn")]
        values += [f'{row["recall"]:.1%}', f'{row["false_alarm_rate"]:.1%}',
                   "—" if delay is None else f"{delay:.2f} s"]
        for x, value in zip(columns, values):
            text(x, y, value, anchor="end")
    text(30, 284, f'Clean controls with alarms   {stats["clean_false_alarms"]}/{report["clean_trials"]}')
    text(30, 329, "Link loss   /   kinematic replay", 21)
    text(930, 329, f'Flight seed {trial["seed"]}', anchor="end")
    text(30, 354, "  →  ".join(trial["recovery"]["actions"]), 14)
    top = max(2, max(e["x_m"] for e in events))
    duration = events[-1]["timestamp_s"]
    for i in range(5):
        y = 520 - i * 34
        ET.SubElement(svg, "line", x1="86", x2="920", y1=str(y), y2=str(y), stroke="#cfdde0")
        text(78, y + 5, f"{top * i / 4:.1f} m", 13, anchor="end")
        text(86 + 834 * i / 4, 546, f"{duration * i / 4:.2f} s", 13, anchor="middle")
    for field, name, color, x in (("x_m", "East position", "#0068aa", 675),
                                  ("altitude_m", "Altitude", "#bb4515", 823)):
        text(x, 354, name, color=color)
        points = []
        for event in events:
            px = 86 + 834 * event["timestamp_s"] / duration
            py = 520 - 136 * event[field] / top
            points.append(f"{px:.2f},{py:.2f}")
            ET.SubElement(svg, "circle", cx=str(px), cy=str(py), r="4", fill=color)
        ET.SubElement(svg, "polyline", points=" ".join(points), fill="none", stroke=color,
                      **{"stroke-width": "3"})
    return ET.tostring(svg, encoding="unicode")
