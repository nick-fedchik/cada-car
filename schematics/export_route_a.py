#!/usr/bin/env python3
"""Export one TOP/BOTTOM picture after every soldering step of the MB2 drive-first route.

KiCad 11 CLI renders the perfboard with the parts soldered so far; the insulated wires are
overlaid on top in their real AF-200 colours. Wires and hole addresses are read from the
tables of docs/board-assembly-and-unit-testing.md, so pictures cannot drift from the text.
"""

from __future__ import annotations

import heapq
import math
import re
import subprocess
import tempfile
from pathlib import Path

from export_assembly_stages import (
    OUT_STAGES_DIR,
    ROOT,
    StageSpec,
    build_stage_pcb,
    compose_dual_stage_svg,
)
from export_views import DEFAULT_CLI, normalize_svg_for_web, resolve_cli

GUIDE = ROOT.parent / "docs" / "board-assembly-and-unit-testing.md"
PCB = "mb2-esp32-sensors/cada-mb2-esp32-sensors.kicad_pcb"
COLS = "ABCDEFGHIJKLMNOPQR"
ROWS = 24
PRESOLDERED = {"XP1", "U6", "U19"}
COLORS = {
    "Чорний": "#111827",
    "Червоний": "#D32F2F",
    "Жовтий": "#E0A100",
    "Синій": "#1565C0",
    "Зелений": "#15803D",
}
NEW_PART = "#E8590C"
XP1_PINS = {(row, col) for row in range(6, 11) for col in "AB"}
SOCKET_PINS = (
    {(row, col) for row in (13, 23) for col in COLS[2:17]}
    | {(24, col) for col in COLS[1:11]}
)
TITLES = {
    1: "деталі зверху",
    2: "земля",
    3: "живлення 3,3 В",
    4: "живлення 5 В",
    5: "шина I²C",
    6: "мотори та сигнал перевантаження",
}
HOLE = re.compile(r"(\d\d)([A-R])")


def holes(cell: str) -> list[tuple[int, str]]:
    """Parse "06D, 07D" or a range such as "24B..24G" into (row, col) pairs."""
    found = [(int(r), c) for r, c in HOLE.findall(cell)]
    if ".." in cell and len(found) == 2:
        (r1, c1), (r2, c2) = found
        return [(r, COLS[c]) for r in range(r1, r2 + 1) for c in range(COLS.index(c1), COLS.index(c2) + 1)]
    return found


def read_guide() -> tuple[dict[str, list], dict[int, list[str]]]:
    """Return parts of step A1 as {ref: holes} and wire names of every step."""
    text = GUIDE.read_text(encoding="utf-8")
    colors = dict(re.findall(r"^\| 2\.\d \| \*\*(JW\d+)\*\* \| (\S+) \|", text, re.M))
    route = text.split("### Маршрут А", 1)[1].split("### Маршрут Б", 1)[0]
    parts: dict[str, list] = {}
    steps: dict[int, list] = {}
    for block in re.split(r"^#### Крок А", route, flags=re.M)[1:]:
        step = int(block[0])
        if step not in TITLES:
            continue
        steps[step] = []
        for line in block.splitlines():
            cells = [c.strip() for c in line.strip("|").split("|")]
            if not line.startswith("| ☐ |") or cells[1] in ("Деталь", "Провід"):
                continue
            if step == 1:
                parts[cells[1].split(":")[0]] = holes(cells[2])
            else:
                name, src, dst = cells[1], cells[-2], cells[-1]
                steps[step].append((name, COLORS[colors[name]], holes(src)[0], holes(dst)[0]))
    return parts, steps


def hole_mapper(svg: str, mirrored: bool):
    """Locate the drawn perfboard hole matrix and map (row, col) to SVG coordinates."""
    pts = [
        (float(x), float(y))
        for x, y in re.findall(r'<circle cx="([-\d.]+)" cy="([-\d.]+)" r="0\.3[78]\d*"', svg)
    ]
    if not pts:
        raise RuntimeError("Perfboard hole matrix not found in KiCad SVG")
    x0, x1 = min(p[0] for p in pts), max(p[0] for p in pts)
    y0, y1 = min(p[1] for p in pts), max(p[1] for p in pts)

    def xy(hole: tuple[float, str | float]) -> tuple[float, float]:
        row, col = hole
        ci = COLS.index(col) if isinstance(col, str) else col
        if mirrored:
            ci = len(COLS) - 1 - ci
        return x0 + ci * (x1 - x0) / (len(COLS) - 1), y0 + (row - 1) * (y1 - y0) / (ROWS - 1)

    return xy


class Labels:
    """Place short labels beside their anchor, keeping soldered holes and wires visible."""

    def __init__(self) -> None:
        self.boxes: list[tuple[float, float, float, float]] = []
        self.wires: list[tuple[tuple[float, float], tuple[float, float]]] = []

    def keep_clear(self, x: float, y: float, r: float = 1.0) -> None:
        self.boxes.append((x - r, y - r, x + r, y + r))

    def _cost(self, box: tuple[float, float, float, float]) -> int:
        if any(box[0] < b[2] and b[0] < box[2] and box[1] < b[3] and b[1] < box[3] for b in self.boxes):
            return 1000
        covered = 0
        for (x1, y1), (x2, y2) in self.wires:
            covered += any(
                box[0] <= x1 + (x2 - x1) * i / 60 <= box[2] and box[1] <= y1 + (y2 - y1) * i / 60 <= box[3]
                for i in range(61)
            )
        return covered

    def add(self, text: str, anchors: list[tuple[float, float]], color: str) -> str:
        """Draw a label with a leader line starting at one of the anchors."""
        w, h = 0.95 * len(text) + 0.7, 2.0
        best = None
        for d in (3.0, 4.5, 6.0, 7.5, 9.0, 11.0, 13.0):
            for ax, ay in anchors:
                for deg in (90, 270, 0, 180, 45, 135, 315, 225):
                    cx = ax + d * math.cos(math.radians(deg))
                    cy = ay + d * math.sin(math.radians(deg))
                    box = (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)
                    score = self._cost(box) * 100 + d
                    if best is None or score < best[0]:
                        best = (score, ax, ay, cx, cy, box)
        _, ax, ay, cx, cy, box = best
        self.boxes.append(box)
        return (
            f'<line x1="{ax:.3f}" y1="{ay:.3f}" x2="{cx:.3f}" y2="{cy:.3f}" stroke="{color}" stroke-width="0.2"/>'
            + tag(text, box, color)
        )


def tag(text: str, box: tuple[float, float, float, float], color: str) -> str:
    cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    return (
        f'<rect x="{box[0]:.3f}" y="{box[1]:.3f}" width="{box[2] - box[0]:.3f}" height="{box[3] - box[1]:.3f}" '
        f'rx="0.5" fill="#FFFFFF" stroke="{color}" stroke-width="0.25"/>'
        f'<text x="{cx:.3f}" y="{cy + 0.55:.3f}" font-family="DejaVu Sans Mono, monospace" '
        f'font-size="1.55" font-weight="bold" text-anchor="middle" fill="{color}" stroke="none" '
        f'opacity="1">{text}</text>'
    )


def xp1_tags(pins: dict, xy, mirrored: bool, labels: Labels) -> list[str]:
    """Stack "hole wire" labels outside the XP1 edge so that no connector pin is covered."""
    if not pins:
        return []
    pitch = xy((2, "A"))[1] - xy((1, "A"))[1]
    side = 1 if mirrored else -1
    order = sorted(pins, key=lambda pin: (pin[0], pin[1] != "B"))
    step = 2.3
    middle = sum(xy(pin)[1] for pin in order) / len(order)
    out = []
    for i, pin in enumerate(order):
        color, names = pins[pin]
        text = f"{pin[0]:02d}{pin[1]} {' '.join(names)}"
        w = 0.95 * len(text) + 0.7
        px, py = xy(pin)
        ax = xy((pin[0], "A"))[0]
        near = ax + side * 1.6
        cy = middle + (i - (len(order) - 1) / 2) * step
        box = (min(near, near + side * w), cy - 1.0, max(near, near + side * w), cy + 1.0)
        labels.boxes.append(box)
        # A leader from an inner (column B) pin runs between the rows to miss the column A pin.
        bend = f" L {ax:.3f} {py - pitch / 2:.3f}" if pin[1] == "B" else ""
        out.append(
            f'<path d="M {px:.3f} {py:.3f}{bend} L {near:.3f} {cy:.3f}" fill="none" '
            f'stroke="{color}" stroke-width="0.2"/>' + tag(text, box, color)
        )
    return out


def route_wires(parts: dict, steps: dict) -> dict[str, list[tuple[float, float]]]:
    """Lay every wire around the soldered pins on a half-pitch grid.

    Returns {wire: [(row, column index), ...]} with fractional positions between holes.
    """
    pads = {
        (2 * (row - 1), 2 * COLS.index(col))
        for row, col in XP1_PINS | SOCKET_PINS | {h for part in parts.values() for h in part}
    }
    used: set[tuple[int, int]] = set()

    def crowding(v: int, u: int) -> float:
        if (v % 2 and {(v - 1, u), (v + 1, u)} <= pads) or (u % 2 and {(v, u - 1), (v, u + 1)} <= pads):
            return 6.0  # squeezing between two neighbouring joints
        return 2.0 if any((v + i, u + j) in pads for i in (-1, 0, 1) for j in (-1, 0, 1)) else 0.0

    routes = {}
    for step in sorted(steps):
        for name, _, a, b in steps[step]:
            start, goal = [(2 * (row - 1), 2 * COLS.index(col)) for row, col in (a, b)]
            queue = [(0.0, start, (0, 0), [start])]
            seen = set()
            while queue:
                cost, node, heading, path = heapq.heappop(queue)
                if node == goal:
                    break
                if (node, heading) in seen:
                    continue
                seen.add((node, heading))
                for move in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
                    nxt = node[0] + move[0], node[1] + move[1]
                    # One half-row below row 24 and above row 1 is free board margin.
                    if not (-1 <= nxt[0] <= 2 * ROWS - 1 and -1 <= nxt[1] <= 2 * len(COLS) - 1):
                        continue
                    if nxt in pads and nxt != goal:
                        continue
                    price = math.hypot(*move) + crowding(*nxt) + (3.0 if nxt in used else 0.0)
                    price += 0.4 if move != heading else 0.0
                    heapq.heappush(queue, (cost + price, nxt, move, path + [nxt]))
            else:
                raise RuntimeError(f"No route for {name}")
            used.update(path[1:-1])
            corners = [
                p for i, p in enumerate(path)
                if i in (0, len(path) - 1)
                or (p[0] - path[i - 1][0], p[1] - path[i - 1][1]) != (path[i + 1][0] - p[0], path[i + 1][1] - p[1])
            ]
            routes[name] = [(v / 2 + 1, u / 2) for v, u in corners]
    return routes


def point_along(points: list[tuple[float, float]], t: float) -> tuple[float, float]:
    """Point at fraction t of a polyline's length."""
    lengths = [math.dist(p, q) for p, q in zip(points, points[1:])]
    rest = t * sum(lengths)
    for (p, q), length in zip(zip(points, points[1:]), lengths):
        if rest <= length:
            k = rest / length
            return p[0] + (q[0] - p[0]) * k, p[1] + (q[1] - p[1]) * k
        rest -= length
    return points[-1]


def overlay(svg_path: Path, mirrored: bool, step: int, parts: dict, steps: dict, routes: dict) -> None:
    svg = svg_path.read_text(encoding="utf-8")
    xy = hole_mapper(svg, mirrored)
    out: list[str] = []
    labels = Labels()
    tags: list[str] = []

    for name, _, a, b in steps[step]:
        points = [xy(p) for p in routes[name]]
        labels.wires += zip(points, points[1:])
        labels.keep_clear(*xy(a))
        labels.keep_clear(*xy(b))

    for hole in XP1_PINS | SOCKET_PINS | {h for part in parts.values() for h in part}:
        labels.keep_clear(*xy(hole))

    xp1: dict[tuple, tuple[str, list[str]]] = {}
    for name, color, a, b in steps[step]:
        for pin in {a, b} & XP1_PINS:
            xp1.setdefault(pin, (color, []))[1].append(name)
    tags += xp1_tags(xp1, xy, mirrored, labels)

    ends = [h for _, _, a, b in steps[step] for h in (a, b)]
    for n in range(2, step + 1):
        new = n == step
        for name, color, a, b in steps[n]:
            (x1, y1), (x2, y2) = xy(a), xy(b)
            points = [xy(p) for p in routes[name]]
            path = " L ".join(f"{x:.3f} {y:.3f}" for x, y in points)
            # On the component side the wires are behind the board: draw them dashed.
            dash = "" if mirrored else ' stroke-dasharray="1.3 0.8"'
            width, alpha = (0.65, 1.0 if mirrored else 0.65) if new else (0.4, 0.28)
            out.append(
                f'<path d="M {path}" fill="none" stroke="{color}" stroke-width="{width}" '
                f'stroke-linecap="round" stroke-linejoin="round" opacity="{alpha}"{dash}/>'
            )
            if new:
                out += [f'<circle cx="{x:.3f}" cy="{y:.3f}" r="0.85" fill="{color}"/>' for x, y in ((x1, y1), (x2, y2))]
                if {a, b} & XP1_PINS:
                    continue
                # Point the leader at a hole used by this wire only, otherwise at the wire body.
                anchors = [xy(h) for h in (b, a) if ends.count(h) == 1] or [
                    point_along(points, t) for t in (0.5, 0.35, 0.65)
                ]
                if anchors[0] not in (xy(a), xy(b)):
                    out.append(f'<circle cx="{anchors[0][0]:.3f}" cy="{anchors[0][1]:.3f}" r="0.5" fill="{color}"/>')
                tags.append(labels.add(name, anchors, color))

    if step == 1:
        for ref_holes in parts.values():
            for hole in ref_holes:
                labels.keep_clear(*xy(hole), r=1.4)
        for ref, ref_holes in parts.items():
            pts = [xy(h) for h in ref_holes]
            out += [
                f'<circle cx="{x:.3f}" cy="{y:.3f}" r="1.15" fill="{NEW_PART}" fill-opacity="0.45" '
                f'stroke="{NEW_PART}" stroke-width="0.35"/>'
                for x, y in pts
            ]
            tags.append(labels.add(ref, pts, NEW_PART))

    end = svg.rfind("</svg>")
    layer = '<g fill-opacity="1" stroke-opacity="1">' + "".join(out + tags) + "</g>\n"
    svg_path.write_text(svg[:end] + layer + svg[end:], encoding="utf-8")


def main() -> None:
    cli = resolve_cli(DEFAULT_CLI)
    parts, steps = read_guide()
    routes = route_wires(parts, steps)
    OUT_STAGES_DIR.mkdir(parents=True, exist_ok=True)
    spec = StageSpec(
        out_name="",
        pcb_rel=PCB,
        header_title="",
        right_col_letter="R",
        keep_refs=PRESOLDERED | set(parts),
        keep_segment_pred=lambda _: False,
        keep_via_pred=lambda _: False,
    )

    with tempfile.TemporaryDirectory() as tmp:
        stage_pcb = Path(tmp) / "route_a.kicad_pcb"
        build_stage_pcb(ROOT / PCB, spec, stage_pcb)
        for step in sorted(steps):
            views = []
            for mirrored, layers in (
                (False, "F.Cu,User.1,F.SilkS,F.Fab,Edge.Cuts,User.3"),
                (True, "B.Cu,User.2,B.SilkS,B.Fab,Edge.Cuts,User.4"),
            ):
                svg = Path(tmp) / f"a{step}_{int(mirrored)}.svg"
                subprocess.run(
                    [
                        cli, "pcb", "export", "svg",
                        "--mode-single", *(["--mirror"] if mirrored else []),
                        "--fit-page-to-board", "--exclude-drawing-sheet",
                        "--sketch-pads-on-fab-layers", "--sketch-pad-numbers", "--drill-shape-opt", "2",
                        "--layers", layers, "-o", str(svg), str(stage_pcb),
                    ],
                    check=True,
                    capture_output=True,
                    text=True,
                )
                normalize_svg_for_web(svg, target_width_px=760, pad_mm=2.5, kind="pcb")
                overlay(svg, mirrored, step, parts, steps, routes)
                views.append(svg)

            out_svg = OUT_STAGES_DIR / f"mb2-route-a{step}.svg"
            compose_dual_stage_svg(*views, out_svg, f"Плата MB2 — після кроку А{step}: {TITLES[step]}", "R")
            print(f"[OK] {out_svg.relative_to(ROOT.parent)}: {len(steps[step]) or len(parts)} new item(s)")


if __name__ == "__main__":
    main()
