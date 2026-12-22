#!/usr/bin/env python3
"""Parametric VRML 2.0 3D library & real perfboard wire-jumper builder for CaDA Car (KiCad 11).

Generates:
1. Detailed multi-material `.wrl` 3D models (`schematics/libs/CadaCar.3dshapes/*.wrl`) for
   perfboard modules, screw terminals, shrouded IDC box headers, electrolytics, diodes,
   color-banded resistors, PLS square gold test posts, and M2.5 brass standoffs.
2. `Perfboard_FR4_Floor1` (`board_only` mechanical carrier): drills unoccupied 2.54 mm holes,
   adds HASL tin annular rings on Top & Bottom, renders 3D white silkscreen coordinates
   (`A..R`, `01..24`) on both sides, and renders 3D shiny tinned 22 AWG solder buses on `B.Cu`.
3. `Jumper_f1_JW*` footprints + `.wrl` 3D insulated hookup wires (formed solid-core jumpers
   on Top in open corridors + point-to-point МГТФ insulated wires on Bottom) with collision-free
   Z-levels and calm 2D SVG wire-color encoding on `User.1` (Top) / `User.2` (Bottom).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

ROOT = Path(__file__).resolve().parent
LIBS_DIR = ROOT / "libs"
PRETTY_DIR = LIBS_DIR / "CadaCar.pretty"
SHAPES_DIR = LIBS_DIR / "CadaCar.3dshapes"
SHAPES_REL = "${KIPRJMOD}/../libs/CadaCar.3dshapes"

VRML_MM_SCALE = "0.3937008"  # 1.000 VRML unit == 1.000 mm in KiCad 11 3D raytracer
P = 2.54
COL_LETTERS = "ABCDEFGHIJKLMNOPQR"
FLOOR1_COL_A_X = 5.08
FLOOR1_ROW_1_Y = 7.62
PCB_THICK_MM = 1.60

# Realistic 3D material diffuse colors
CLR_TIN = (0.78, 0.80, 0.83)
CLR_GOLD = (0.86, 0.70, 0.22)
CLR_BRASS = (0.80, 0.65, 0.22)
CLR_STEEL = (0.72, 0.75, 0.78)
CLR_IC_BLACK = (0.14, 0.15, 0.18)
CLR_SHROUD = (0.17, 0.19, 0.22)
CLR_PCB_PURPLE = (0.34, 0.14, 0.54)
CLR_PCB_RED = (0.74, 0.15, 0.16)
CLR_PCB_BLUE = (0.10, 0.32, 0.66)
CLR_TERM_BLUE = (0.12, 0.38, 0.78)
CLR_TERM_GREEN = (0.11, 0.54, 0.28)
CLR_TERM_IVORY = (0.88, 0.84, 0.72)
CLR_CAP_NAVY = (0.11, 0.15, 0.24)
CLR_RES_BLUE = (0.22, 0.56, 0.80)
CLR_SILK_WHITE = (0.94, 0.94, 0.91)

# Wire insulation colors: (3D diffuse RGB, 2D User.1/User.2 stroke width mm for SVG color mapping)
WIRE_STYLES: Dict[str, Tuple[Tuple[float, float, float], float]] = {
    "RED":    ((0.85, 0.16, 0.14), 0.34),  # Power (+BAT, V_SYS, +5V_LOGIC, +5V_CAM, WPT_P)
    "ORANGE": ((0.94, 0.44, 0.06), 0.35),  # +3V3 logic rail
    "YELLOW": ((0.95, 0.76, 0.06), 0.36),  # PWM drive/steering signals
    "BLUE":   ((0.12, 0.42, 0.88), 0.37),  # I2C_SDA, I2C_SCL, INA_ALERT
    "GREEN":  ((0.10, 0.62, 0.30), 0.38),  # CAM_TX, CAM_RX, CAM_SERVO
    "PURPLE": ((0.58, 0.22, 0.80), 0.39),  # HL1_CTRL, XSHUT_FRONT, SR505_OUT
    "BLACK":  ((0.46, 0.25, 0.10), 0.40),  # GND jumpers (DIN 72552 Kl.31 dark espresso brown)
    "MOTOR":  ((0.06, 0.58, 0.58), 0.41),  # M2 steering motor leads (distinct teal-cyan!)
}


def _col_index(col: str | float) -> float:
    if isinstance(col, (int, float)):
        return float(col)
    if "." in col:
        base, frac = col.split(".", 1)
        return COL_LETTERS.index(base) + float("0." + frac)
    return float(COL_LETTERS.index(col))


def f1_rc_xy(row: float, col: str | float) -> Tuple[float, float]:
    return (round(FLOOR1_COL_A_X + _col_index(col) * P, 4), round(FLOOR1_ROW_1_Y + (row - 1.0) * P, 4))


# ==============================================================================
# 1. Parametric VRML 2.0 Solid 3D Builder (`1 unit = 1.000 mm`, `vy = -y_pcb`)
# ==============================================================================
class VrmlBuilder:
    def __init__(self) -> None:
        self.nodes: List[str] = []

    @staticmethod
    def _mat(
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.28, 0.28, 0.28),
        shininess: float = 0.35,
        transparency: float = 0.0,
        ambient: float = 0.26,
    ) -> str:
        dr, dg, db = diffuse
        sr, sg, sb = specular
        tr_s = f" transparency {transparency:.3f}" if transparency > 0 else ""
        return (
            f"appearance Appearance {{ material Material {{ "
            f"diffuseColor {dr:.3f} {dg:.3f} {db:.3f} "
            f"specularColor {sr:.3f} {sg:.3f} {sb:.3f} "
            f"ambientIntensity {ambient:.3f} shininess {shininess:.3f}{tr_s} }} }}"
        )

    def add_box(
        self,
        cx: float,
        cy: float,
        cz: float,
        sx: float,
        sy: float,
        sz: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.24, 0.24, 0.24),
        shininess: float = 0.30,
        transparency: float = 0.0,
        rot: Optional[Tuple[float, float, float, float]] = None,
    ) -> None:
        r_str = f"rotation {rot[0]:.4f} {rot[1]:.4f} {rot[2]:.4f} {rot[3]:.4f} " if rot else ""
        self.nodes.append(
            f"Transform {{ translation {cx:.3f} {cy:.3f} {cz:.3f} {r_str}children [\n"
            f"  Shape {{ {self._mat(diffuse, specular, shininess, transparency)}\n"
            f"    geometry Box {{ size {sx:.3f} {sy:.3f} {sz:.3f} }} }}\n] }}"
        )

    def _add_ifs(
        self,
        verts: Sequence[Tuple[float, float, float]],
        faces: Sequence[Sequence[int]],
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.35, 0.35, 0.35),
        shininess: float = 0.42,
        transparency: float = 0.0,
        crease: float = 0.95,
    ) -> None:
        pts_s = ", ".join(f"{x:.3f} {y:.3f} {z:.3f}" for x, y, z in verts)
        idx_s = ", ".join(" ".join(str(i) for i in f) + " -1" for f in faces)
        self.nodes.append(
            f"Shape {{ {self._mat(diffuse, specular, shininess, transparency)}\n"
            f"  geometry IndexedFaceSet {{ solid FALSE creaseAngle {crease:.2f}\n"
            f"    coord Coordinate {{ point [ {pts_s} ] }}\n"
            f"    coordIndex [ {idx_s} ] }} }}"
        )

    def add_sphere(
        self,
        cx: float,
        cy: float,
        cz: float,
        radius: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.40, 0.40, 0.40),
        shininess: float = 0.48,
        transparency: float = 0.0,
        n_lon: int = 14,
        n_lat: int = 8,
    ) -> None:
        verts: List[Tuple[float, float, float]] = [(cx, cy, cz - radius)]
        for i in range(1, n_lat):
            phi = -0.5 * math.pi + math.pi * i / n_lat
            cp, sp = math.cos(phi), math.sin(phi)
            for j in range(n_lon):
                th = 2.0 * math.pi * j / n_lon
                verts.append((cx + radius * cp * math.cos(th), cy + radius * cp * math.sin(th), cz + radius * sp))
        verts.append((cx, cy, cz + radius))
        top_idx = len(verts) - 1
        faces: List[Sequence[int]] = []
        for j in range(n_lon):
            jn = (j + 1) % n_lon
            faces.append((0, 1 + jn, 1 + j))
        for i in range(n_lat - 2):
            r0 = 1 + i * n_lon
            r1 = 1 + (i + 1) * n_lon
            for j in range(n_lon):
                jn = (j + 1) % n_lon
                faces.append((r0 + j, r0 + jn, r1 + jn, r1 + j))
        last_r = 1 + (n_lat - 2) * n_lon
        for j in range(n_lon):
            jn = (j + 1) % n_lon
            faces.append((last_r + j, last_r + jn, top_idx))
        self._add_ifs(verts, faces, diffuse, specular, shininess, transparency, crease=1.1)

    @staticmethod
    def _orthonormal_basis(ux: float, uy: float, uz: float) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        if abs(uz) < 0.85:
            rx, ry, rz = -uy, ux, 0.0
        else:
            rx, ry, rz = 0.0, -uz, uy
        rn = math.sqrt(rx * rx + ry * ry + rz * rz)
        rx, ry, rz = rx / rn, ry / rn, rz / rn
        bx = uy * rz - uz * ry
        by = uz * rx - ux * rz
        bz = ux * ry - uy * rx
        return (rx, ry, rz), (bx, by, bz)

    def add_segment(
        self,
        p1: Tuple[float, float, float],
        p2: Tuple[float, float, float],
        radius: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.35, 0.35, 0.35),
        shininess: float = 0.42,
        transparency: float = 0.0,
        cap_spheres: bool = False,
        n_sides: int = 16,
    ) -> None:
        dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if length < 1e-4:
            return
        ux, uy, uz = dx / length, dy / length, dz / length
        (rx, ry, rz), (bx, by, bz) = self._orthonormal_basis(ux, uy, uz)
        verts: List[Tuple[float, float, float]] = []
        for px, py, pz in (p1, p2):
            for j in range(n_sides):
                th = 2.0 * math.pi * j / n_sides
                ct, st = math.cos(th), math.sin(th)
                verts.append((
                    px + radius * (ct * rx + st * bx),
                    py + radius * (ct * ry + st * by),
                    pz + radius * (ct * rz + st * bz),
                ))
        c0 = len(verts)
        verts.append(p1)
        c1 = len(verts)
        verts.append(p2)
        faces: List[Sequence[int]] = []
        for j in range(n_sides):
            jn = (j + 1) % n_sides
            faces.append((j, jn, n_sides + jn, n_sides + j))
            faces.append((c0, jn, j))
            faces.append((c1, n_sides + j, n_sides + jn))
        self._add_ifs(verts, faces, diffuse, specular, shininess, transparency, crease=0.80)
        if cap_spheres:
            self.add_sphere(p1[0], p1[1], p1[2], radius, diffuse, specular, shininess, transparency, n_lon=12, n_lat=7)
            self.add_sphere(p2[0], p2[1], p2[2], radius, diffuse, specular, shininess, transparency, n_lon=12, n_lat=7)

    def add_cylinder_z(
        self,
        cx: float,
        cy: float,
        z0: float,
        z1: float,
        radius: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.35, 0.35, 0.35),
        shininess: float = 0.42,
        transparency: float = 0.0,
        n_sides: int = 20,
    ) -> None:
        self.add_segment((cx, cy, min(z0, z1)), (cx, cy, max(z0, z1)), radius, diffuse, specular, shininess, transparency, cap_spheres=False, n_sides=n_sides)

    def add_cone_z(
        self,
        cx: float,
        cy: float,
        z_base: float,
        z_tip: float,
        r_base: float,
        r_tip: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.55, 0.55, 0.58),
        shininess: float = 0.65,
        n_sides: int = 16,
    ) -> None:
        verts: List[Tuple[float, float, float]] = []
        for r, z in ((r_base, z_base), (r_tip, z_tip)):
            for j in range(n_sides):
                th = 2.0 * math.pi * j / n_sides
                verts.append((cx + r * math.cos(th), cy + r * math.sin(th), z))
        cb = len(verts)
        verts.append((cx, cy, z_base))
        ct = len(verts)
        verts.append((cx, cy, z_tip))
        faces: List[Sequence[int]] = []
        for j in range(n_sides):
            jn = (j + 1) % n_sides
            faces.append((j, jn, n_sides + jn, n_sides + j))
            faces.append((cb, jn, j))
            faces.append((ct, n_sides + j, n_sides + jn))
        self._add_ifs(verts, faces, diffuse, specular, shininess, crease=0.85)

    def add_ring_z(
        self,
        cx: float,
        cy: float,
        z: float,
        r_in: float,
        r_out: float,
        thick: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.50, 0.52, 0.55),
        shininess: float = 0.60,
        n_sides: int = 18,
    ) -> None:
        z0, z1 = z - 0.5 * thick, z + 0.5 * thick
        verts: List[Tuple[float, float, float]] = []
        for zz in (z0, z1):
            for rr in (r_in, r_out):
                for j in range(n_sides):
                    th = 2.0 * math.pi * j / n_sides
                    verts.append((cx + rr * math.cos(th), cy + rr * math.sin(th), zz))
        # Offsets: 0=z0_in, n=z0_out, 2n=z1_in, 3n=z1_out
        n = n_sides
        faces: List[Sequence[int]] = []
        for j in range(n):
            jn = (j + 1) % n
            faces.append((2 * n + j, 2 * n + jn, 3 * n + jn, 3 * n + j))  # top
            faces.append((j, n + j, n + jn, jn))                          # bottom
            faces.append((n + j, 3 * n + j, 3 * n + jn, n + jn))          # outer wall
            faces.append((j, jn, 2 * n + jn, 2 * n + j))                  # inner wall
        self._add_ifs(verts, faces, diffuse, specular, shininess, crease=0.9)

    def add_polyline(
        self,
        pts: Sequence[Tuple[float, float, float]],
        radius: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.35, 0.35, 0.35),
        shininess: float = 0.42,
    ) -> None:
        for i in range(len(pts) - 1):
            self.add_segment(pts[i], pts[i + 1], radius, diffuse, specular, shininess, cap_spheres=True, n_sides=14)

    def save(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("#VRML V2.0 utf8\n" + "\n".join(self.nodes) + "\n", encoding="utf-8")


# Crisp vector glyph strokes in [0..1] x [0..1] (+Y up) for 3D silkscreen coordinates
_GLYPHS: Dict[str, Sequence[Tuple[float, float, float, float]]] = {
    "0": ((0,0,1,0),(1,0,1,1),(1,1,0,1),(0,1,0,0)),
    "1": ((0.5,0,0.5,1),(0.2,0.8,0.5,1),(0.2,0,0.8,0)),
    "2": ((0,0.85,0.2,1),(0.2,1,0.8,1),(0.8,1,1,0.8),(1,0.8,0,0),(0,0,1,0)),
    "3": ((0,1,1,1),(1,1,1,0),(0,0,1,0),(0.2,0.5,1,0.5)),
    "4": ((0,1,0,0.45),(0,0.45,1,0.45),(0.8,0,0.8,1)),
    "5": ((1,1,0,1),(0,1,0,0.52),(0,0.52,1,0.52),(1,0.52,1,0),(0,0,1,0)),
    "6": ((1,1,0,1),(0,1,0,0),(0,0,1,0),(1,0,1,0.5),(1,0.5,0,0.5)),
    "7": ((0,1,1,1),(1,1,0.35,0)),
    "8": ((0,0,1,0),(1,0,1,1),(1,1,0,1),(0,1,0,0),(0,0.5,1,0.5)),
    "9": ((0,0,1,0),(1,0,1,1),(1,1,0,1),(0,1,0,0.5),(0,0.5,1,0.5)),
    "A": ((0,0,0,0.75),(0,0.75,0.5,1),(0.5,1,1,0.75),(1,0.75,1,0),(0,0.42,1,0.42)),
    "B": ((0,0,0,1),(0,1,0.8,1),(0.8,1,1,0.75),(1,0.75,0.8,0.5),(0,0.5,0.85,0.5),(0.85,0.5,1,0.25),(1,0.25,0.8,0),(0,0,0.8,0)),
    "C": ((1,0.15,0.8,0),(0.8,0,0.2,0),(0.2,0,0,0.2),(0,0.2,0,0.8),(0,0.8,0.2,1),(0.2,1,0.8,1),(0.8,1,1,0.85)),
    "D": ((0,0,0,1),(0,1,0.7,1),(0.7,1,1,0.75),(1,0.75,1,0.25),(1,0.25,0.7,0),(0.7,0,0,0)),
    "E": ((1,1,0,1),(0,1,0,0),(0,0,1,0),(0,0.5,0.8,0.5)),
    "F": ((1,1,0,1),(0,1,0,0),(0,0.5,0.8,0.5)),
    "G": ((1,0.85,0.8,1),(0.8,1,0.15,1),(0.15,1,0,0.8),(0,0.8,0,0.2),(0,0.2,0.15,0),(0.15,0,1,0),(1,0,1,0.45),(0.5,0.45,1,0.45)),
    "H": ((0,0,0,1),(1,0,1,1),(0,0.5,1,0.5)),
    "I": ((0.2,1,0.8,1),(0.5,0,0.5,1),(0.2,0,0.8,0)),
    "J": ((0.2,1,1,1),(0.8,1,0.8,0.2),(0.8,0.2,0.5,0),(0.5,0,0,0.2)),
    "K": ((0,0,0,1),(1,1,0.1,0.5),(0.1,0.5,1,0)),
    "L": ((0,1,0,0),(0,0,1,0)),
    "M": ((0,0,0,1),(0,1,0.5,0.45),(0.5,0.45,1,1),(1,1,1,0)),
    "N": ((0,0,0,1),(0,1,1,0),(1,0,1,1)),
    "O": ((0.15,0,0.85,0),(0.85,0,1,0.2),(1,0.2,1,0.8),(1,0.8,0.85,1),(0.85,1,0.15,1),(0.15,1,0,0.8),(0,0.8,0,0.2),(0,0.2,0.15,0)),
    "P": ((0,0,0,1),(0,1,0.85,1),(0.85,1,1,0.75),(1,0.75,0.85,0.5),(0.85,0.5,0,0.5)),
    "Q": ((0.15,0,0.85,0),(0.85,0,1,0.2),(1,0.2,1,0.8),(1,0.8,0.85,1),(0.85,1,0.15,1),(0.15,1,0,0.8),(0,0.8,0,0.2),(0,0.2,0.15,0),(0.55,0.35,1.05,-0.08)),
    "R": ((0,0,0,1),(0,1,0.85,1),(0.85,1,1,0.75),(1,0.75,0.85,0.5),(0.85,0.5,0,0.5),(0.45,0.5,1,0)),
    "S": ((1,0.9,0.2,1),(0.2,1,0,0.75),(0,0.75,1,0.3),(1,0.3,0.8,0),(0.8,0,0,0.1)),
    "T": ((0,1,1,1),(0.5,0,0.5,1)),
    "U": ((0,1,0,0.2),(0,0.2,0.2,0),(0.2,0,0.8,0),(0.8,0,1,0.2),(1,0.2,1,1)),
    "V": ((0,1,0.5,0),(0.5,0,1,1)),
    "W": ((0,1,0.25,0),(0.25,0,0.5,0.55),(0.5,0.55,0.75,0),(0.75,0,1,1)),
}


def draw_vrml_label(
    vb: VrmlBuilder,
    text: str,
    cx: float,
    cy: float,
    z: float,
    char_h: float = 1.05,
    clr: Tuple[float, float, float] = CLR_SILK_WHITE,
    mirror_x: bool = False,
) -> None:
    char_w = char_h * 0.66
    step = char_w + char_h * 0.24
    total_w = max(0.0, (len(text) - 1) * step + char_w)
    r_stroke = max(0.075, char_h * 0.085)
    dir_x = -1.0 if mirror_x else 1.0
    start_x = cx - dir_x * 0.5 * total_w
    for idx, ch in enumerate(text.upper()):
        strokes = _GLYPHS.get(ch, ())
        ox = start_x + dir_x * idx * step
        oy = cy - 0.5 * char_h
        for x0, y0, x1, y1 in strokes:
            p1 = (ox + dir_x * x0 * char_w, oy + y0 * char_h, z)
            p2 = (ox + dir_x * x1 * char_w, oy + y1 * char_h, z)
            vb.add_segment(p1, p2, r_stroke, clr, shininess=0.15, cap_spheres=True, n_sides=8)


# ==============================================================================
# 2. Detailed Component `.wrl` 3D Shapes for `CadaCar.pretty`
# ==============================================================================
def _add_solder_joint_bottom(vb: VrmlBuilder, vx: float, vy: float, pin_z_bot: float = -2.25) -> None:
    vb.add_cone_z(vx, vy, -PCB_THICK_MM, -PCB_THICK_MM - 0.48, 0.72, 0.30, CLR_TIN)
    vb.add_cylinder_z(vx, vy, pin_z_bot, 0.1, 0.28, CLR_TIN, specular=(0.6, 0.6, 0.65), shininess=0.7)


def _add_pls_post(vb: VrmlBuilder, vx: float, vy: float) -> None:
    vb.add_box(vx, vy, 1.25, 2.45, 2.45, 2.50, CLR_IC_BLACK, shininess=0.25)
    vb.add_box(vx, vy, 3.30, 0.64, 0.64, 6.20, CLR_GOLD, specular=(0.75, 0.64, 0.24), shininess=0.78)
    _add_solder_joint_bottom(vb, vx, vy, -2.15)


def _add_zl262_female_socket_strip(vb: VrmlBuilder, pin_vxy: Sequence[Tuple[float, float]]) -> None:
    xs = [p[0] for p in pin_vxy]
    ys = [p[1] for p in pin_vxy]
    cx, cy = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys))
    sx = (max(xs) - min(xs)) + 2.50
    sy = (max(ys) - min(ys)) + 2.50
    vb.add_box(cx, cy, 4.25, sx, sy, 8.50, CLR_IC_BLACK, shininess=0.25)
    for px, py in pin_vxy:
        vb.add_box(px, py, 8.46, 1.05, 1.05, 0.12, (0.06, 0.06, 0.08), shininess=0.1)
        _add_solder_joint_bottom(vb, px, py, -2.20)


def build_component_3d_models() -> Dict[str, str]:
    """Generate realistic `.wrl` models and return `{footprint_name: wrl_filename}`."""
    SHAPES_DIR.mkdir(parents=True, exist_ok=True)
    mapping: Dict[str, str] = {}

    def reg(fp_name: str, vb: VrmlBuilder) -> None:
        wrl = f"{fp_name}.wrl"
        vb.save(SHAPES_DIR / wrl)
        mapping[fp_name] = wrl

    # 1. M2.5 corner mounting assembly: Ø2.5 mm stainless M2.5x40 stud + nylon washers + 4.0 mm M2.5x4x3.5 knurled sleeves
    vb = VrmlBuilder()
    # Ø2.5 mm (r=1.25 mm) stainless steel M2.5x40 vertical stud protruding above & below
    vb.add_cylinder_z(0.0, 0.0, -PCB_THICK_MM - 9.50, 6.20, 1.25, CLR_STEEL, specular=(0.75, 0.78, 0.82), shininess=0.75)
    # Dielectric nylon washers (dz=0.50 mm, r=2.20 mm) hugging top & bottom of FR4
    vb.add_ring_z(0.0, 0.0, 0.25, 1.26, 2.20, 0.50, CLR_SILK_WHITE, shininess=0.20, n_sides=20)
    vb.add_ring_z(0.0, 0.0, -PCB_THICK_MM - 0.25, 1.26, 2.20, 0.50, CLR_SILK_WHITE, shininess=0.20, n_sides=20)
    # Upper & lower M2.5x4x3.5 knurled sleeves (4.0 mm height, Ø2.5 mm inner bore r=1.25, Ø3.5 mm outer r=1.75)
    vb.add_ring_z(0.0, 0.0, 2.50, 1.25, 1.75, 4.00, (0.68, 0.56, 0.26), specular=(0.72, 0.62, 0.30), shininess=0.62, n_sides=20)
    vb.add_ring_z(0.0, 0.0, -PCB_THICK_MM - 2.50, 1.25, 1.75, 4.00, (0.68, 0.56, 0.26), specular=(0.72, 0.62, 0.30), shininess=0.62, n_sides=20)
    vb.add_ring_z(0.0, 0.0, -PCB_THICK_MM - 6.60, 1.25, 1.75, 4.00, (0.68, 0.56, 0.26), specular=(0.72, 0.62, 0.30), shininess=0.62, n_sides=20)
    reg("MountingHole_M2.5_FR4", vb)

    # 2. Screw terminals (DG301 3P right, DT166 2P left/rear/WPT, DC308 2P rear)
    def make_screw_term(fp_name: str, pins_pcb: Sequence[Tuple[float, float]], box_pcb: Tuple[float, float, float, float], mouth_dir: str, clr: Tuple[float, float, float]) -> None:
        x0, y0, x1, y1 = box_pcb
        b = VrmlBuilder()
        cx, cy = 0.5 * (x0 + x1), -0.5 * (y0 + y1)
        sx, sy = x1 - x0, y1 - y0
        b.add_box(cx, cy, 5.0, sx, sy, 10.0, clr, shininess=0.38)
        for px, py in pins_pcb:
            vx, vy = px, -py
            _add_solder_joint_bottom(b, vx, vy, -2.35)
            # Top recessed screw head + slot
            b.add_cylinder_z(vx, vy, 9.2, 10.05, 1.45, (0.08, 0.12, 0.18), shininess=0.15)
            b.add_cylinder_z(vx, vy, 9.0, 9.75, 1.22, CLR_STEEL, specular=(0.75, 0.75, 0.78), shininess=0.78)
            b.add_box(vx, vy, 9.76, 1.90, 0.34, 0.12, (0.15, 0.16, 0.18))
            # Outward wire clamp mouth + brass cage
            mx, my = vx, vy
            msx, msy = 1.0, 2.4
            if mouth_dir == "+X":
                mx = x1 - 0.35; msx, msy = 0.8, 2.4
            elif mouth_dir == "-X":
                mx = x0 + 0.35; msx, msy = 0.8, 2.4
            elif mouth_dir == "+Y":
                my = -y1 + 0.35; msx, msy = 2.4, 0.8
            b.add_box(mx, my, 4.0, msx, msy, 3.2, (0.08, 0.09, 0.11), shininess=0.1)
            b.add_box(mx, my, 3.2, msx * 0.82, msy * 0.82, 1.4, CLR_BRASS, shininess=0.65)
        reg(fp_name, b)

    make_screw_term("DG301_5.0_3P_Right", [(0, 0), (0, 2 * P), (0, 4 * P)], (-3.2, -1.3, 2.0, 11.46), "+X", CLR_TERM_BLUE)
    make_screw_term("DT166_5.0_2P_Left", [(0, 0), (0, 2 * P)], (-2.0, -2.0, 3.2, 7.08), "-X", CLR_TERM_BLUE)
    make_screw_term("DT166_5.0_2P_Rear", [(0, 0), (2 * P, 0)], (-2.0, -3.2, 7.08, 2.0), "+Y", CLR_TERM_BLUE)
    make_screw_term("DT166_5.0_2P_Rear_WPT", [(0, 0), (2 * P, 0)], (-2.0, -3.2, 7.08, 2.0), "+Y", CLR_TERM_GREEN)

    vb = VrmlBuilder()
    vb.add_box(0.5 * P, 0.6, 3.6, 4.9, 5.0, 7.2, CLR_TERM_IVORY, shininess=0.35)
    vb.add_box(0.5 * P, -1.5, 3.6, 3.8, 1.4, 4.8, (0.18, 0.18, 0.20), shininess=0.15)
    for px in (0.0, P):
        _add_solder_joint_bottom(vb, px, 0.0, -2.2)
        vb.add_box(px, -0.6, 3.6, 0.64, 3.4, 0.64, CLR_TIN, shininess=0.7)
    reg("DC308_2.54_2P_Rear", vb)
    reg("DC308_2.54_2P_Rear_Rev", vb)

    # 3. PLS pin headers & test points
    vb = VrmlBuilder()
    _add_pls_post(vb, 0.0, 0.0)
    reg("TestPoint_1P_2.54", vb)

    vb = VrmlBuilder()
    for i in range(3):
        _add_pls_post(vb, i * P, 0.0)
    reg("Header_1x3_Rear_Light", vb)

    vb = VrmlBuilder()
    _add_pls_post(vb, 0.0, 0.0)
    _add_pls_post(vb, 0.0, -P)
    reg("Jumper_1x2_V", vb)

    # 4. Right-angle shrouded IDC 2x8 XP1 (Top right edge 03Q..10R, mouth facing +X)
    vb = VrmlBuilder()
    cy_xp1 = -3.5 * P
    shroud_y = 7 * P + 7.6
    # Hollow box shroud facing +X (x = 3.2 .. 11.8 mm)
    vb.add_box(4.0, cy_xp1, 4.45, 1.6, shroud_y, 8.9, CLR_SHROUD, shininess=0.28)         # back wall
    vb.add_box(7.6, cy_xp1, 0.65, 8.6, shroud_y, 1.3, CLR_SHROUD, shininess=0.28)         # bottom wall
    vb.add_box(7.6, cy_xp1 + 3.2, 8.25, 8.6, shroud_y * 0.36, 1.3, CLR_SHROUD, shininess=0.28)  # top wall L (leaves key notch!)
    vb.add_box(7.6, cy_xp1 - 3.2, 8.25, 8.6, shroud_y * 0.36, 1.3, CLR_SHROUD, shininess=0.28)  # top wall R
    vb.add_box(7.6, cy_xp1 + 0.5 * shroud_y - 0.65, 4.45, 8.6, 1.3, 8.9, CLR_SHROUD, shininess=0.28)
    vb.add_box(7.6, cy_xp1 - 0.5 * shroud_y + 0.65, 4.45, 8.6, 1.3, 8.9, CLR_SHROUD, shininess=0.28)
    for k in range(8):
        py = -k * P
        for px, z_row in ((0.0, 3.20), (P, 5.74)):
            _add_solder_joint_bottom(vb, px, py, -2.15)
            vb.add_polyline([(px, py, 0.0), (px, py, z_row), (10.8, py, z_row)], 0.34, CLR_GOLD, shininess=0.78)
    reg("IDC_RA_2x8_ZL231_16KG", vb)

    # Note: XP2 (`IDC_RA_2x7_ZL231_14KG_M1`) is flipped onto B.Cu on the board; to avoid KiCad's
    # `flip_items()` 3D rotation quirk, its exact 3D shrouded body & 14 pins are rendered directly
    # in unflipped world coordinates inside `Perfboard_FR4_Floor1.wrl`!

    # 6. U1: INA226_Compact_6x4 (ZL262 socket + purple CJMCU-226 PCB + INA226 MSOP-10 + R100 2512 shunt)
    vb = VrmlBuilder()
    _add_zl262_female_socket_strip(vb, [(0.0, -i * P) for i in range(6)])
    _add_zl262_female_socket_strip(vb, [(3 * P, -3 * P), (3 * P, -4 * P)])
    cx_u1, cy_u1 = 1.5 * P, -2.5 * P
    vb.add_box(cx_u1, cy_u1, 9.2, 3 * P + 2.6, 5 * P + 2.6, 1.4, CLR_PCB_PURPLE, shininess=0.38)
    vb.add_box(cx_u1 + 0.4, cy_u1 + 2.2, 10.35, 3.2, 4.9, 0.95, CLR_IC_BLACK, shininess=0.3)
    vb.add_box(cx_u1 - 0.2, cy_u1 - 3.6, 10.45, 6.3, 3.2, 1.10, (0.12, 0.12, 0.14), shininess=0.25)
    vb.add_box(cx_u1 - 2.9, cy_u1 - 3.6, 10.45, 1.0, 3.22, 1.12, CLR_TIN, shininess=0.7)
    vb.add_box(cx_u1 + 2.5, cy_u1 - 3.6, 10.45, 1.0, 3.22, 1.12, CLR_TIN, shininess=0.7)
    reg("INA226_Compact_6x4", vb)

    # 7. U2 & U3: MX1508 Dual H-Bridge MOSFET Driver Modules on ZL262 sockets
    for fp_name, nx_sp, left_rows, right_rows in (
        ("MX1508_Floor1_6x6", 5, (3, 4), (1, 2, 3, 4)),
        ("MX1508_Floor1_6x5", 4, (1, 2), (1, 2, 3, 4)),
    ):
        vb = VrmlBuilder()
        _add_zl262_female_socket_strip(vb, [(0.0, -r * P) for r in left_rows])
        _add_zl262_female_socket_strip(vb, [(nx_sp * P, -r * P) for r in right_rows])
        cx_m, cy_m = 0.5 * nx_sp * P, -2.5 * P
        vb.add_box(cx_m, cy_m, 9.2, nx_sp * P + 2.6, 5 * P + 2.4, 1.4, CLR_PCB_RED, shininess=0.38)
        vb.add_box(cx_m, cy_m + 2.6, 10.4, 6.2, 4.0, 1.1, CLR_IC_BLACK, shininess=0.3)
        vb.add_box(cx_m, cy_m - 2.8, 10.4, 6.2, 4.0, 1.1, CLR_IC_BLACK, shininess=0.3)
        vb.add_box(cx_m - 3.8, cy_m, 10.3, 1.6, 2.4, 0.9, (0.78, 0.60, 0.32), shininess=0.35)
        reg(fp_name, vb)

    # 8. U4 & U5: MT3608 2A DC-DC Boost Modules (blue PCB + 22 uH inductor + SS34 + blue Bourns 3296 pot)
    for fp_name, nx, ny in (("MT3608_6x4", 4, 6), ("MT3608_5x4", 4, 5)):
        vb = VrmlBuilder()
        xr, yb = (nx - 1) * P, (ny - 1) * P
        for px, py in ((P, 0.0), (xr, 0.0), (P, yb), (xr, yb)):
            vb.add_cylinder_z(px, -py, 0.0, 3.2, 0.34, CLR_GOLD, shininess=0.75)
            _add_solder_joint_bottom(vb, px, -py, -2.2)
        cx_b, cy_b = 0.5 * xr, -0.5 * yb
        vb.add_box(cx_b, cy_b, 3.3, xr + 2.0, yb + 2.0, 1.4, CLR_PCB_BLUE, shininess=0.38)
        vb.add_box(cx_b + 1.4, cy_b - 2.4, 5.4, 5.2, 5.2, 2.8, (0.18, 0.19, 0.22), shininess=0.32)
        vb.add_box(cx_b + 1.6, cy_b + 2.2, 4.55, 2.6, 4.2, 1.1, CLR_IC_BLACK, shininess=0.3)
        vb.add_box(cx_b - 1.6, cy_b - 2.0, 4.45, 2.8, 1.8, 0.9, CLR_IC_BLACK, shininess=0.3)
        vb.add_box(cx_b - 1.7, cy_b + 2.2, 6.8, 4.6, 6.6, 5.6, (0.12, 0.44, 0.84), shininess=0.42)
        vb.add_cylinder_z(cx_b - 3.0, cy_b + 4.3, 9.6, 10.6, 1.05, CLR_BRASS, shininess=0.78)
        vb.add_box(cx_b - 3.0, cy_b + 4.3, 10.62, 1.6, 0.28, 0.10, (0.18, 0.16, 0.12))
        reg(fp_name, vb)

    # 9. Radial Low-ESR 470 uF Electrolytic Capacitors (PlusBot & PlusTop)
    for fp_name, minus_dy in (("Cap_El_P2.54_PlusBot", -P), ("Cap_El_P2.54_PlusTop", P)):
        vb = VrmlBuilder()
        for py in (0.0, minus_dy):
            vb.add_cylinder_z(0.0, -py, 0.0, 1.4, 0.28, CLR_TIN)
            _add_solder_joint_bottom(vb, 0.0, -py, -2.1)
        cy_c = -0.5 * minus_dy
        vb.add_cylinder_z(0.0, cy_c, 1.2, 10.8, 2.75, CLR_CAP_NAVY, shininess=0.45)
        vb.add_cylinder_z(0.0, cy_c, 10.8, 10.98, 2.45, CLR_TIN, specular=(0.75, 0.77, 0.80), shininess=0.78)
        # White negative polarity stripe facing minus pin
        stripe_y = cy_c + (1.95 if minus_dy < 0 else -1.95)
        vb.add_box(0.0, stripe_y, 6.0, 1.25, 1.65, 9.4, CLR_SILK_WHITE, shininess=0.35)
        reg(fp_name, vb)

    # 10. 1N5819 Schottky Diode DO-41 (Pin 2 Anode at (0,0), Pin 1 Cathode at (2*P, 0))
    vb = VrmlBuilder()
    z_d = 2.8
    vb.add_polyline([(0.0, 0.0, 0.0), (0.0, 0.0, z_d), (0.9, 0.0, z_d)], 0.32, CLR_TIN, shininess=0.7)
    vb.add_polyline([(2 * P, 0.0, 0.0), (2 * P, 0.0, z_d), (2 * P - 0.9, 0.0, z_d)], 0.32, CLR_TIN, shininess=0.7)
    _add_solder_joint_bottom(vb, 0.0, 0.0, -2.1)
    _add_solder_joint_bottom(vb, 2 * P, 0.0, -2.1)
    vb.add_segment((0.9, 0.0, z_d), (2 * P - 0.9, 0.0, z_d), 1.25, CLR_IC_BLACK, shininess=0.35)
    vb.add_segment((2 * P - 1.75, 0.0, z_d), (2 * P - 1.05, 0.0, z_d), 1.29, CLR_TIN, shininess=0.75)
    reg("Diode_DO41_H_P5.08", vb)

    # 11. Horizontal 3-hole Ballast Resistor R1 (3.33 Ohm, raised at z=3.1 mm for airflow)
    vb = VrmlBuilder()
    z_r = 3.1
    span = 3 * P
    vb.add_polyline([(0.0, 0.0, 0.0), (0.0, 0.0, z_r), (1.3, 0.0, z_r)], 0.30, CLR_TIN, shininess=0.7)
    vb.add_polyline([(span, 0.0, 0.0), (span, 0.0, z_r), (span - 1.3, 0.0, z_r)], 0.30, CLR_TIN, shininess=0.7)
    _add_solder_joint_bottom(vb, 0.0, 0.0, -2.1)
    _add_solder_joint_bottom(vb, span, 0.0, -2.1)
    vb.add_segment((1.3, 0.0, z_r), (span - 1.3, 0.0, z_r), 1.15, CLR_RES_BLUE, shininess=0.40)
    bands_3r3 = [(0.90, 0.44, 0.10), (0.90, 0.44, 0.10), (0.84, 0.68, 0.18), (0.84, 0.68, 0.18)]
    for idx, bclr in enumerate(bands_3r3):
        bx = 2.1 + idx * 1.15
        vb.add_segment((bx, 0.0, z_r), (bx + 0.42, 0.0, z_r), 1.19, bclr, shininess=0.45)
    reg("Res_THT_H_P7.62", vb)

    # 12. Standing 1-hole Vertical Metal-Film Resistor (R7, R8: body upright at (0,0), hairpin arch to (0,-P))
    vb = VrmlBuilder()
    _add_solder_joint_bottom(vb, 0.0, 0.0, -2.1)
    _add_solder_joint_bottom(vb, 0.0, -P, -2.1)
    vb.add_cylinder_z(0.0, 0.0, 0.0, 1.2, 0.27, CLR_TIN, shininess=0.7)
    vb.add_cylinder_z(0.0, 0.0, 1.1, 6.1, 0.98, CLR_RES_BLUE, shininess=0.40)
    v_bands = [(0.90, 0.44, 0.10), (0.90, 0.44, 0.10), (0.52, 0.24, 0.08), (0.84, 0.68, 0.18)]
    for idx, bclr in enumerate(v_bands):
        bz = 2.0 + idx * 0.95
        vb.add_cylinder_z(0.0, 0.0, bz, bz + 0.34, 1.02, bclr, shininess=0.45)
    vb.add_polyline([(0.0, 0.0, 6.1), (0.0, 0.0, 7.1), (0.0, -0.5 * P, 7.35), (0.0, -P, 6.8), (0.0, -P, 0.0)], 0.27, CLR_TIN, shininess=0.72)
    reg("Res_THT_V_P2.54", vb)

    return mapping


# ==============================================================================
# 3. Floor 1 Verified Solder Buses & 35 Real Insulated Hookup Wires (`JW1..JW35`)
# ==============================================================================
FLOOR1_SOLDER_BUSES: List[Tuple[str, float, List[Tuple[int, str]]]] = [
    # Star GND bare 22 AWG tinned backbone strictly along 2.54 mm hole centers on B.Cu
    ("GND", 0.90, [(23, "L"), (3, "L")]),
    ("GND", 0.90, [(21, "R"), (23, "R"), (23, "L")]),
    ("GND", 0.75, [(3, "Q"), (3, "L")]),
    ("GND", 0.65, [(8, "K"), (8, "L")]),
    ("GND", 0.65, [(18, "K"), (18, "L")]),
    ("GND", 0.65, [(21, "K"), (21, "L")]),
    ("GND", 0.65, [(24, "K"), (23, "K"), (23, "L")]),
    ("GND", 0.65, [(24, "M"), (23, "M")]),
    ("GND", 0.70, [(4, "D"), (8, "D")]),
    ("GND", 0.70, [(4, "D"), (4, "L")]),
    ("GND", 0.70, [(10, "D"), (10, "L")]),
    ("GND", 0.70, [(15, "D"), (16, "D"), (21, "D")]),
    ("GND", 0.70, [(15, "D"), (15, "L")]),
    ("GND", 0.70, [(15, "Q"), (15, "R"), (11, "R"), (11, "L")]),
    # Local collinear passive & power solder bridges on B.Cu
    ("/TAIL_RED",       0.65, [(23, "B"), (24, "B")]),
    ("/TAIL_STOP_CTRL", 0.65, [(23, "C"), (22, "C"), (22, "B")]),
    ("/REV_WHT",        0.65, [(23, "D"), (24, "D")]),
    ("Net-(VD1-K)",     0.75, [(21, "O"), (20, "O"), (20, "M"), (19, "M")]),
    ("/+BAT",           0.85, [(19, "R"), (17, "R"), (17, "N")]),
    ("Net-(U1-IN-)",    0.85, [(16, "N"), (16, "M"), (18, "M"), (18, "P"), (19, "P")]),
    ("Net-(C1-+)",      0.80, [(19, "K"), (20, "K"), (20, "J"), (22, "J"), (22, "K")]),
    ("/V_SYS",          0.80, [(8, "B"), (9, "B"), (9, "D"), (9, "K")]),
    ("/+5V_CAM",        0.80, [(3, "A"), (3, "B"), (4, "B")]),
    ("/+5V_CAM",        0.80, [(3, "B"), (3, "C"), (1, "C")]),
    ("/+5V_LOGIC",      0.80, [(16, "B"), (14, "B"), (14, "D"), (13, "D"), (13, "E")]),
    # Traction motor M1 heavy tinned buses on B.Cu
    ("Net-(J2-1_(+))",  0.85, [(19, "F"), (24, "F")]),
    ("Net-(J2-2_(-))",  0.85, [(18, "F"), (18, "H"), (24, "H")]),
]

# 100% Orthogonal (`90 deg` H/V only, 0 diagonals!) combed wire harness:
# Q-column XP1 pins exit straight left on integer rows; R-column XP1 pins exit on half-rows (`+0.5`)!
FLOOR1_WIRE_SPECS: List[Tuple[str, str, str, List[Tuple[float, str | float]], List[Tuple[float, str | float]]]] = [
    # 2 Top short formed solid-core jumpers for +5V_CAM dual-pin XP2 feed
    ("JW1",  "RED",    "TOP",  [(1, "C"), (1, "H"), (2, "H"), (2, "J")], []),
    ("JW2",  "RED",    "TOP",  [(2, "J"), (1.5, "J"), (1.5, "K"), (1, "K")], []),

    # 12 Through-board orthogonal jumpers (combed cleanly out of XP1 across open columns E..P!)
    ("JW3",  "RED",    "THRU", [(3, "K"), (2, "K")],                                       [(13, "E"), (13, "D.4"), (2.5, "D.4"), (2.5, "K"), (3, "K")]),
    ("JW6",  "BLACK",  "THRU", [(2, "Q"), (2, "P")],                                       [(3, "Q"), (2, "Q")]),
    ("JW7",  "BLACK",  "THRU", [(1, "I"), (1, "J")],                                       [(4, "D"), (4, "C.3"), (1.0, "C.3"), (1.0, "I")]),
    ("JW8",  "PURPLE", "THRU", [(4, "N"), (2, "N")],                                       [(3, "R"), (3.5, "R"), (3.5, "N"), (4, "N")]),
    ("JW9",  "PURPLE", "THRU", [(3, "I"), (3, "H.4"), (0.2, "H.4"), (0.2, "L"), (1, "L")], [(4, "Q"), (4, "G.4"), (3, "G.4"), (3, "I")]),
    ("JW10", "GREEN",  "THRU", [(1, "R"), (0.2, "R"), (0.2, "O"), (1, "O")],               [(4, "R"), (4, 17.75), (1, 17.75), (1, "R")]),
    ("JW11", "GREEN",  "THRU", [(4, "O"), (2, "O")],                                       [(5, "Q"), (5, "O"), (4, "O")]),
    ("JW12", "GREEN",  "THRU", [(1, "Q"), (1, "P")],                                       [(5, "R"), (4.5, "R"), (4.5, "P.4"), (1, "P.4"), (1, "Q")]),
    ("JW13", "PURPLE", "THRU", [(2, "R"), (-0.35, "R"), (-0.35, "N"), (1, "N")],           [(6, "Q"), (6, "O.4"), (2, "O.4"), (2, "R")]),
    ("JW14", "BLUE",   "THRU", [(2, "I"), (-0.35, "I"), (-0.35, "M"), (1, "M")],           [(14, "N"), (14, "M.1"), (10.8, "M.1"), (10.8, "H"), (2, "H"), (2, "I")]),
    ("JW15", "BLUE",   "THRU", [(4, "M"), (2, "M")],                                       [(13, "N"), (12.4, "N"), (12.4, "L.5"), (4, "L.5"), (4, "M")]),
    ("JW16", "ORANGE", "THRU", [(3, "J"), (3, "L"), (2, "L")],                             [(10, "Q"), (10, "I.6"), (3, "I.6"), (3, "J")]),

    # 21 Bottom orthogonal МГТФ hookup wires (combed on 1.27 mm half-rows out of XP1, zero tangles!)
    ("JW4",  "MOTOR",  "BOT",  [], [(6, "G"), (6, "E.6"), (11, "E.6"), (11, "A")]),
    ("JW5",  "MOTOR",  "BOT",  [], [(7, "G"), (7, "F.3"), (13, "F.3"), (13, "A")]),
    ("JW17", "YELLOW", "BOT",  [], [(6, "R"), (5.5, "R"), (5.5, "K"), (6, "K")]),
    ("JW18", "YELLOW", "BOT",  [], [(7, "Q"), (7, "K")]),
    ("JW19", "YELLOW", "BOT",  [], [(8, "Q"), (8, "J.1"), (17, "J.1"), (17, "K")]),
    ("JW20", "YELLOW", "BOT",  [], [(16, "K"), (16, "K.6"), (6.5, "K.6"), (6.5, "R"), (7, "R")]),
    ("JW21", "YELLOW", "BOT",  [], [(16, "K"), (14.4, "K"), (14.4, "E"), (21.5, "E"), (21.5, "D"), (22, "D")]),
    ("JW22", "BLUE",   "BOT",  [], [(8, "R"), (7.5, "R"), (7.5, "P.5"), (15, "P.5"), (15, "N")]),
    ("JW23", "BLUE",   "BOT",  [], [(14, "N"), (14, "O.7"), (9, "O.7"), (9, "Q")]),
    ("JW24", "BLUE",   "BOT",  [], [(13, "N"), (13, "N.8"), (9.5, "N.8"), (9.5, "R"), (9, "R")]),
    ("JW25", "ORANGE", "BOT",  [], [(10, "Q"), (10.6, "Q"), (10.6, 17.75), (16, 17.75), (16, "Q")]),
    ("JW26", "RED",    "BOT",  [], [(13, "E"), (13.6, "E"), (13.6, "G.3"), (11.5, "G.3"), (11.5, "R"), (10, "R")]),
    ("JW27", "RED",    "BOT",  [], [(17, "N"), (17, "N.4"), (12, "N.4"), (12, "N")]),
    ("JW28", "RED",    "BOT",  [], [(24, "O"), (23.3, "O"), (23.3, "N.2"), (21, "N.2"), (21, "M")]),
    ("JW29", "RED",    "BOT",  [], [(9, "K"), (9, "H.6"), (19, "H.6"), (19, "K")]),
    ("JW30", "RED",    "BOT",  [], [(9, "K"), (9.6, "K"), (9.6, "J.8"), (14.2, "J.8"), (14.2, "L.7"), (16, "L.7"), (16, "N")]),
    ("JW31", "RED",    "BOT",  [], [(9, "D"), (9, "B.6"), (21, "B.6"), (21, "B")]),
    ("JW32", "RED",    "BOT",  [], [(9, "D"), (9.7, "D"), (9.7, "C.4"), (23, "C.4"), (23, "A")]),
    ("JW33", "BLACK",  "BOT",  [], [(4, "D"), (4, "A"), (2, "A")]),
    ("JW34", "BLACK",  "BOT",  [], [(21, "D"), (21.6, "D"), (21.6, "A"), (22, "A")]),
    ("JW35", "BLACK",  "BOT",  [], [(21, "D"), (20.4, "D"), (20.4, "E.7"), (24, "E.7"), (24, "C")]),
]


def _seg_dist_2d(a1: Tuple[float, float], a2: Tuple[float, float], b1: Tuple[float, float], b2: Tuple[float, float]) -> float:
    x1, y1 = a1
    x2, y2 = a2
    x3, y3 = b1
    x4, y4 = b2

    def pt_seg(px: float, py: float, sx1: float, sy1: float, sx2: float, sy2: float) -> float:
        dx, dy = sx2 - sx1, sy2 - sy1
        l2 = dx * dx + dy * dy
        if l2 < 1e-9:
            return math.hypot(px - sx1, py - sy1)
        t = max(0.0, min(1.0, ((px - sx1) * dx + (py - sy1) * dy) / l2))
        return math.hypot(px - (sx1 + t * dx), py - (sy1 + t * dy))

    def ccw(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> bool:
        return (cy - ay) * (bx - ax) > (by - ay) * (cx - ax)

    if (ccw(x1, y1, x3, y3, x4, y4) != ccw(x2, y2, x3, y3, x4, y4)) and (
        ccw(x1, y1, x2, y2, x3, y3) != ccw(x1, y1, x2, y2, x4, y4)
    ):
        return 0.0
    return min(
        pt_seg(x1, y1, x3, y3, x4, y4),
        pt_seg(x2, y2, x3, y3, x4, y4),
        pt_seg(x3, y3, x1, y1, x2, y2),
        pt_seg(x4, y4, x1, y1, x2, y2),
    )


def _seg_dist_3d(
    a1: Tuple[float, float, float],
    a2: Tuple[float, float, float],
    b1: Tuple[float, float, float],
    b2: Tuple[float, float, float],
) -> float:
    """Exact minimum Euclidean distance between two 3D line segments."""
    ux, uy, uz = a2[0] - a1[0], a2[1] - a1[1], a2[2] - a1[2]
    vx, vy, vz = b2[0] - b1[0], b2[1] - b1[1], b2[2] - b1[2]
    wx, wy, wz = a1[0] - b1[0], a1[1] - b1[1], a1[2] - b1[2]
    a = ux * ux + uy * uy + uz * uz
    b = ux * vx + uy * vy + uz * vz
    c = vx * vx + vy * vy + vz * vz
    d = ux * wx + uy * wy + uz * wz
    e = vx * wx + vy * wy + vz * wz
    D = a * c - b * b
    sD, tD = D, D
    if D < 1e-9:
        sN, sD = 0.0, 1.0
        tN, tD = e, c
    else:
        sN = b * e - c * d
        tN = a * e - b * d
        if sN < 0.0:
            sN = 0.0
            tN, tD = e, c
        elif sN > sD:
            sN = sD
            tN, tD = e + b, c
    if tN < 0.0:
        tN = 0.0
        if -d < 0.0:
            sN = 0.0
        elif -d > a:
            sN = sD
        else:
            sN, sD = -d, a
    elif tN > tD:
        tN = tD
        if (-d + b) < 0.0:
            sN = 0.0
        elif (-d + b) > a:
            sN = sD
        else:
            sN, sD = -d + b, a
    sc = 0.0 if abs(sN) < 1e-9 else sN / sD
    tc = 0.0 if abs(tN) < 1e-9 else tN / tD
    dx = wx + sc * ux - tc * vx
    dy = wy + sc * uy - tc * vy
    dz = wz + sc * uz - tc * vz
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _compute_auto_bow(
    p0_xy: Tuple[float, float],
    p1_xy: Tuple[float, float],
    pad_xy_list: Sequence[Tuple[float, float]],
) -> float:
    """If straight chord p0->p1 passes right over an intermediate solder pad (<0.70 mm), bow gently by 1.65 mm."""
    dx, dy = p1_xy[0] - p0_xy[0], p1_xy[1] - p0_xy[1]
    L = math.hypot(dx, dy)
    if L < 3.0:
        return 0.0
    nx, ny = -dy / L, dx / L

    def hits_pad(bow: float) -> bool:
        for px, py in pad_xy_list:
            if math.hypot(px - p0_xy[0], py - p0_xy[1]) < 0.65 or math.hypot(px - p1_xy[0], py - p1_xy[1]) < 0.65:
                continue
            t = ((px - p0_xy[0]) * dx + (py - p0_xy[1]) * dy) / (L * L)
            if 0.05 < t < 0.95:
                s = math.sin(math.pi * t)
                cx = p0_xy[0] + t * dx + bow * s * nx
                cy = p0_xy[1] + t * dy + bow * s * ny
                if math.hypot(px - cx, py - cy) < 0.78:
                    return True
        return False

    if not hits_pad(0.0):
        return 0.0
    for b_cand in (1.65, -1.65, 2.30, -2.30):
        if not hits_pad(b_cand):
            return b_cand
    return 1.65


def _sample_direct_bezier_3d(
    p0_xy: Tuple[float, float],
    p1_xy: Tuple[float, float],
    z0: float,
    z1: float,
    z_peak: float,
    bow_mm: float = 0.0,
    n_steps: int = 20,
) -> List[Tuple[float, float, float]]:
    """Sample a direct point-to-point 3D wire (with optional gentle lateral bow around inline header pins)."""
    dx_p, dy_p = p1_xy[0] - p0_xy[0], p1_xy[1] - p0_xy[1]
    L = math.hypot(dx_p, dy_p)
    if L < 1e-4:
        return [(p0_xy[0], -p0_xy[1], z0), (p1_xy[0], -p1_xy[1], z1)]
    nx_p, ny_p = -dy_p / L, dx_p / L
    ramp_u = min(0.28, 0.95 / L)
    sign_z = 1.0 if z_peak >= 0.5 * (z0 + z1) else -1.0
    slack = 0.06 * sign_z * min(1.0, L / 25.0)
    pts: List[Tuple[float, float, float]] = []
    for k in range(n_steps + 1):
        u = k / n_steps
        lat = bow_mm * math.sin(math.pi * u)
        px = p0_xy[0] + u * dx_p + lat * nx_p
        py = p0_xy[1] + u * dy_p + lat * ny_p
        bx, by = px, -py
        if u < ramp_u:
            s = u / ramp_u
            h = s * s * (3.0 - 2.0 * s)
            bz = z0 + h * (z_peak - z0)
        elif u > 1.0 - ramp_u:
            s = (1.0 - u) / ramp_u
            h = s * s * (3.0 - 2.0 * s)
            bz = z1 + h * (z_peak - z1)
        else:
            bz = z_peak + slack * math.sin(math.pi * u)
        pts.append((round(bx, 4), round(by, 4), round(bz, 4)))
    return pts


def _assign_direct_3d_z_peaks(
    chords: Dict[str, Tuple[Tuple[float, float], Tuple[float, float], float, float]],
    z_pool: Sequence[float],
    pin_obstacles_xy: Sequence[Tuple[float, float]],
    wire_pads_xy: Sequence[Tuple[float, float]],
    pin_clear_tier: int = 1,
    min_3d_sep: float = 0.54,
) -> Tuple[Dict[str, float], Dict[str, float]]:
    """Assign collision-free (z_peak, bow_mm) to direct point-to-point 3D wires."""
    ordered = sorted(
        chords.keys(),
        key=lambda k: math.hypot(chords[k][1][0] - chords[k][0][0], chords[k][1][1] - chords[k][0][1]),
    )
    assigned_z: Dict[str, float] = {}
    assigned_bow: Dict[str, float] = {}
    placed_curves: Dict[str, List[Tuple[float, float, float]]] = {}

    for ki in ordered:
        p0, p1, z0, z1 = chords[ki]
        bow = _compute_auto_bow(p0, p1, wire_pads_xy)
        assigned_bow[ki] = bow

        # Check if bowed XY curve still passes over any intermediate THT component pin
        min_tier = 0
        dx_c, dy_c = p1[0] - p0[0], p1[1] - p0[1]
        Lc = max(1e-4, math.hypot(dx_c, dy_c))
        nx_c, ny_c = -dy_c / Lc, dx_c / Lc
        for ox, oy in pin_obstacles_xy:
            if math.hypot(ox - p0[0], oy - p0[1]) < 0.65 or math.hypot(ox - p1[0], oy - p1[1]) < 0.65:
                continue
            t = ((ox - p0[0]) * dx_c + (oy - p0[1]) * dy_c) / (Lc * Lc)
            if 0.04 < t < 0.96:
                cx = p0[0] + t * dx_c + bow * math.sin(math.pi * t) * nx_c
                cy = p0[1] + t * dy_c + bow * math.sin(math.pi * t) * ny_c
                if math.hypot(ox - cx, oy - cy) < 0.80:
                    min_tier = max(min_tier, pin_clear_tier)
                    break

        chosen_z = z_pool[-1]
        for tidx in range(min_tier, len(z_pool)):
            cand_z = z_pool[tidx]
            cand_pts = _sample_direct_bezier_3d(p0, p1, z0, z1, cand_z, bow_mm=bow, n_steps=16)
            segs_i = list(zip(cand_pts, cand_pts[1:]))
            ok = True
            for kj, pts_j in placed_curves.items():
                q0, q1, _, _ = chords[kj]
                segs_j = list(zip(pts_j, pts_j[1:]))
                for a1, a2 in segs_i:
                    for b1, b2 in segs_j:
                        amx, amy = 0.5 * (a1[0] + a2[0]), -0.5 * (a1[1] + a2[1])
                        bmx, bmy = 0.5 * (b1[0] + b2[0]), -0.5 * (b1[1] + b2[1])
                        near_shared = False
                        for sp in (p0, p1):
                            for sq in (q0, q1):
                                if math.hypot(sp[0] - sq[0], sp[1] - sq[1]) < 0.25:
                                    if math.hypot(amx - sp[0], amy - sp[1]) < 3.20 and math.hypot(bmx - sq[0], bmy - sq[1]) < 3.20:
                                        near_shared = True
                        if near_shared:
                            continue
                        if _seg_dist_3d(a1, a2, b1, b2) < min_3d_sep:
                            ok = False
                            break
                    if not ok:
                        break
                if not ok:
                    break
            if ok:
                chosen_z = cand_z
                break

        assigned_z[ki] = chosen_z
        placed_curves[ki] = _sample_direct_bezier_3d(p0, p1, z0, z1, chosen_z, bow_mm=bow, n_steps=16)
    return assigned_z, assigned_bow


def build_floor1_perfboard_and_jumpers(
    occupied_component_holes: Sequence[Tuple[int, str]],
) -> Dict[str, Tuple[str, Tuple[int, str]]]:
    """Build `Perfboard_FR4_Floor1` + all 35 `Jumper_f1_JW*` footprints & `.wrl` models.

    Returns `{jw_ref: (footprint_id, start_rc)}` so `gen_floor1_project` places each jumper cleanly.
    """
    PRETTY_DIR.mkdir(parents=True, exist_ok=True)
    SHAPES_DIR.mkdir(parents=True, exist_ok=True)

    # 1. Compute all holes touched by component pins or B.Cu solder buses
    bus_holes: set[Tuple[int, int]] = set()
    bus_segments_xy: List[Tuple[float, Tuple[float, float], Tuple[float, float]]] = []
    for _, w_mm, pts in FLOOR1_SOLDER_BUSES:
        for (r1, c1), (r2, c2) in zip(pts, pts[1:]):
            ci1, ci2 = COL_LETTERS.index(c1), COL_LETTERS.index(c2)
            dr = 0 if r1 == r2 else (1 if r2 > r1 else -1)
            dc = 0 if ci1 == ci2 else (1 if ci2 > ci1 else -1)
            cr, cc = r1, ci1
            while True:
                bus_holes.add((cr, cc))
                if (cr, cc) == (r2, ci2):
                    break
                cr += dr
                cc += dc
            bus_segments_xy.append((w_mm, f1_rc_xy(r1, c1), f1_rc_xy(r2, c2)))

    comp_hole_set = {(r, COL_LETTERS.index(c)) for r, c in occupied_component_holes}
    # Exclude NPTH drill pads inside component courtyards so KiCad 11 DRC `npth_inside_courtyard` = 0!
    courtyard_boxes = [
        (3, "Q", 10, "R"),   # XP1
        (1, "I", 2,  "Q"),   # XP2 (including ±4.5 mm shroud overhang)
        (4, "A", 8,  "D"),   # U5
        (5, "G", 10, "K"),   # U3
        (12, "N", 17, "Q"),  # U1
        (15, "F", 20, "K"),  # U2
        (16, "A", 21, "D"),  # U4
        (18, "Q", 24, "R"),  # J1
        (10, "A", 14, "B"),  # J3
        (23, "A", 24, "O"),  # Rear perimeter connectors & passives (C4, J4, J2, XS1, XS2)
        (18, "M", 21, "P"),  # R1 & VD1
        (2,  "A", 3,  "A"),  # C7
        (9,  "D", 10, "D"),  # C6
        (14, "D", 15, "D"),  # C5
        (21, "K", 22, "K"),  # C1
        (22, "B", 23, "D"),  # R7, J5, R8
    ]
    crtyd_holes: set[Tuple[int, int]] = set()
    for r0, c0, r1, c1 in courtyard_boxes:
        for rr in range(r0, r1 + 1):
            for cc in range(COL_LETTERS.index(c0), COL_LETTERS.index(c1) + 1):
                crtyd_holes.add((rr, cc))
    active_holes = comp_hole_set | bus_holes | crtyd_holes

    # 2. Build `Perfboard_FR4_Floor1` (origin at (0, 0) world! Wait: place at 01A = (5.08, 7.62) so local = world - (5.08, 7.62))
    ox, oy = FLOOR1_COL_A_X, FLOOR1_ROW_1_Y
    vb_pb = VrmlBuilder()

    # Shiny HASL tin annular rings on BOTH Top (z=+0.015) and Bottom (z=-1.615) for all 18x24 = 432 holes!
    np_pads: List[str] = []
    for ci in range(18):
        for r in range(1, 25):
            wx, wy = f1_rc_xy(r, COL_LETTERS[ci])
            lx, ly = round(wx - ox, 4), round(wy - oy, 4)
            vx, vy = lx, -ly
            vb_pb.add_ring_z(vx, vy, 0.015, 0.44, 0.76, 0.025, CLR_TIN, shininess=0.72, n_sides=14)
            vb_pb.add_ring_z(vx, vy, -PCB_THICK_MM - 0.015, 0.44, 0.76, 0.025, CLR_TIN, shininess=0.72, n_sides=14)
            if (r, ci) not in active_holes:
                np_pads.append(
                    f'  (pad "" np_thru_hole circle (at {lx:.3f} {ly:.3f}) (size 0.85 0.85) (drill 0.85) (layers "*.Cu" "*.Mask"))'
                )

    # 3D flat low-profile metallic pewter-tin HASL solder bridges on underside (z = -1.67 mm, dz = 0.14 mm)
    # Physically-based metal shading: mid pewter diffuse + crisp specular highlight so it reads as real tin solder, not white!
    solder_bus_rgb = (0.45, 0.49, 0.54)
    solder_joint_rgb = (0.48, 0.52, 0.57)
    for w_mm, (x1, y1), (x2, y2) in bus_segments_xy:
        vx1, vy1 = x1 - ox, -(y1 - oy)
        vx2, vy2 = x2 - ox, -(y2 - oy)
        cx_s, cy_s = 0.5 * (vx1 + vx2), 0.5 * (vy1 + vy2)
        bw = 1.05 * w_mm
        sx_s = abs(vx2 - vx1) + bw
        sy_s = abs(vy2 - vy1) + bw
        vb_pb.add_box(cx_s, cy_s, -PCB_THICK_MM - 0.07, sx_s, sy_s, 0.14, solder_bus_rgb, specular=(0.82, 0.85, 0.88), shininess=0.72)
    for r, ci in sorted(bus_holes - comp_hole_set):
        wx, wy = f1_rc_xy(r, COL_LETTERS[ci])
        vx, vy = wx - ox, -(wy - oy)
        vb_pb.add_cone_z(vx, vy, -PCB_THICK_MM, -PCB_THICK_MM - 0.20, 0.66, 0.28, solder_bus_rgb, specular=(0.82, 0.85, 0.88), shininess=0.72)

    # Exact world-coordinate 3D model of bottom-mounted right-angle IDC 2x7 `XP2` (`01J..02P`, mouth forward `-Y_pcb`!):
    # Pins at cols J..P (`ci = 9..15`), rows `01` (`wy = 7.62`) & `02` (`wy = 10.16`).
    # Includes 2x7 black pin-spacer strip under `01J..02P`, forward shroud (`wy = 5.8 .. -2.8 mm`),
    # and prominent Top soldered THT pin tails (`z = 0.0 .. +1.85 mm`)!
    wx_j, _ = f1_rc_xy(1, "J")
    wx_p, _ = f1_rc_xy(1, "P")
    cx_xp2_v = 0.5 * (wx_j + wx_p) - ox
    shroud_w_x = (wx_p - wx_j) + 7.6
    # Black 2x7 plastic pin spacer directly under 01J..02P (`wy = 6.35 .. 11.43 mm`)
    vy_spacer = -(8.89 - oy)
    vb_pb.add_box(cx_xp2_v, vy_spacer, -PCB_THICK_MM - 1.10, (wx_p - wx_j) + 2.54, 5.08, 2.20, CLR_IC_BLACK, shininess=0.22)
    # Forward shroud goes from wy = 5.8 mm forward to wy = -2.8 mm
    vy_back = -(5.8 - oy)
    vy_mid = -(1.5 - oy)
    z_sh_mid = -PCB_THICK_MM - 4.45
    vb_pb.add_box(cx_xp2_v, vy_back, z_sh_mid, shroud_w_x, 1.5, 8.9, CLR_SHROUD, shininess=0.25)
    vb_pb.add_box(cx_xp2_v, vy_mid, -PCB_THICK_MM - 0.65, shroud_w_x, 8.6, 1.3, CLR_SHROUD, shininess=0.25)
    vb_pb.add_box(cx_xp2_v - 3.1, vy_mid, -PCB_THICK_MM - 8.25, shroud_w_x * 0.36, 8.6, 1.3, CLR_SHROUD, shininess=0.25)
    vb_pb.add_box(cx_xp2_v + 3.1, vy_mid, -PCB_THICK_MM - 8.25, shroud_w_x * 0.36, 8.6, 1.3, CLR_SHROUD, shininess=0.25)
    vb_pb.add_box(cx_xp2_v - 0.5 * shroud_w_x + 0.65, vy_mid, z_sh_mid, 1.3, 8.6, 8.9, CLR_SHROUD, shininess=0.25)
    vb_pb.add_box(cx_xp2_v + 0.5 * shroud_w_x - 0.65, vy_mid, z_sh_mid, 1.3, 8.6, 8.9, CLR_SHROUD, shininess=0.25)
    vy_pin_tip = -(-1.8 - oy)
    for col_ch in ("J", "K", "L", "M", "N", "O", "P"):
        for r_idx, z_bend in ((2, -PCB_THICK_MM - 3.20), (1, -PCB_THICK_MM - 5.74)):
            wx_p0, wy_p0 = f1_rc_xy(r_idx, col_ch)
            vx_p0, vy_p0 = wx_p0 - ox, -(wy_p0 - oy)
            # Prominent Top soldered fillet + square gold pin tip at 01J..02P!
            vb_pb.add_cone_z(vx_p0, vy_p0, 0.0, 0.62, 0.78, 0.34, solder_joint_rgb, specular=(0.45, 0.46, 0.48), shininess=0.55)
            vb_pb.add_box(vx_p0, vy_p0, 0.95, 0.64, 0.64, 1.90, CLR_GOLD, specular=(0.65, 0.55, 0.22), shininess=0.72)
            # Right-angle pin bending forward into bottom shroud!
            vb_pb.add_polyline([(vx_p0, vy_p0, -PCB_THICK_MM), (vx_p0, vy_p0, z_bend), (vx_p0, vy_pin_tip, z_bend)], 0.34, CLR_GOLD, shininess=0.72)

    # Unobstructed outer 3D coordinate ruler bars (`A..R` & `01..24`) placed outside all connector overhangs!
    # Board Edge.Cuts: x=[1.67..51.67], y=[1.83..71.83]; XP2 overhangs to y=-3.2, XP1 overhangs to x=56.2, J2/XS2 to y=68.0
    ruler_bar_clr = (0.91, 0.90, 0.86)
    ruler_ink_clr = (0.16, 0.20, 0.26)
    z_bar = -0.80
    # Top & bottom horizontal coordinate strips (`A..R` at y_world = -13.0 and y_world = 77.0, completely clear of XP2's 3D shroud!)
    cx_brd_v = 26.67 - ox
    for y_w in (-13.0, 77.0):
        vy_b = -(y_w - oy)
        vb_pb.add_box(cx_brd_v, vy_b, z_bar, 48.0, 3.0, 0.30, ruler_bar_clr, shininess=0.15)
        for ci in range(18):
            ch = COL_LETTERS[ci]
            vx_c = (FLOOR1_COL_A_X + ci * P) - ox
            draw_vrml_label(vb_pb, ch, vx_c, vy_b, z_bar + 0.18, char_h=1.25, clr=ruler_ink_clr, mirror_x=False)
            draw_vrml_label(vb_pb, ch, vx_c, vy_b, z_bar - 0.18, char_h=1.25, clr=ruler_ink_clr, mirror_x=True)
    # Left & right vertical coordinate strips (`01..24` at x_world = -6.0 and x_world = 65.5, clear of XP1's 9mm 3D height!)
    cy_brd_v = -(36.83 - oy)
    for x_w in (-6.0, 65.5):
        vx_b = x_w - ox
        vb_pb.add_box(vx_b, cy_brd_v, z_bar, 4.2, 62.5, 0.30, ruler_bar_clr, shininess=0.15)
        for r in range(1, 25):
            vy_r = -((FLOOR1_ROW_1_Y + (r - 1) * P) - oy)
            lbl = f"{r:02d}"
            draw_vrml_label(vb_pb, lbl, vx_b, vy_r, z_bar + 0.18, char_h=1.05, clr=ruler_ink_clr, mirror_x=False)
            draw_vrml_label(vb_pb, lbl, vx_b, vy_r, z_bar - 0.18, char_h=1.05, clr=ruler_ink_clr, mirror_x=True)

    pb_wrl = "Perfboard_FR4_Floor1.wrl"
    vb_pb.save(SHAPES_DIR / pb_wrl)
    pb_mod = "\n".join([
        '(footprint "Perfboard_FR4_Floor1"',
        '  (version 20241229)',
        '  (generator "cada_kicad11_libgen")',
        '  (generator_version "11.0")',
        '  (layer "F.Cu")',
        '  (descr "50x70 mm 18x24 FR4 perfboard carrier with 3D HASL rings, solder buses & silkscreen grid")',
        '  (attr board_only exclude_from_pos_files exclude_from_bom)',
        '  (property "Reference" "H**" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 0.8 0.8) (thickness 0.12))))',
        '  (property "Value" "Perfboard_FR4_Floor1" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 0.8 0.8) (thickness 0.12))))',
        *np_pads,
        f'  (model "{SHAPES_REL}/{pb_wrl}"',
        '    (offset (xyz 0 0 0))',
        f'    (scale (xyz {VRML_MM_SCALE} {VRML_MM_SCALE} {VRML_MM_SCALE}))',
        '    (rotate (xyz 0 0 0))',
        '  )',
        ')',
    ]) + "\n"
    (PRETTY_DIR / "Perfboard_FR4_Floor1.kicad_mod").write_text(pb_mod, encoding="utf-8")

    # 3. Assign collision-free direct point-to-point 3D Bezier arches (0 sharp 90-deg corners in 3D!)
    # Short wires sit closest to the FR4 surface; longer cross-wires arch smoothly over them.
    comp_pins_xy = [f1_rc_xy(r, COL_LETTERS[ci]) for r, ci in comp_hole_set]
    xp2_pins_xy = [f1_rc_xy(r, c) for r in (1, 2) for c in "JKLMNOP"]

    top_chords_3d: Dict[str, Tuple[Tuple[float, float], Tuple[float, float], float, float]] = {}
    bot_chords_3d: Dict[str, Tuple[Tuple[float, float], Tuple[float, float], float, float]] = {}
    for wref, _, mode, tpts, bpts in FLOOR1_WIRE_SPECS:
        if mode == "TOP":
            top_chords_3d[wref] = (f1_rc_xy(*tpts[0]), f1_rc_xy(*tpts[-1]), 0.24, 0.24)
        elif mode == "BOT":
            bot_chords_3d[wref] = (f1_rc_xy(*bpts[0]), f1_rc_xy(*bpts[-1]), -PCB_THICK_MM - 0.22, -PCB_THICK_MM - 0.22)
        else:  # THRU: Bottom pad -> feedthrough hole -> Top XP2 pad
            bot_chords_3d[wref] = (f1_rc_xy(*bpts[0]), f1_rc_xy(*tpts[0]), -PCB_THICK_MM - 0.22, -PCB_THICK_MM - 0.06)
            top_chords_3d[wref] = (f1_rc_xy(*tpts[0]), f1_rc_xy(*tpts[-1]), 0.06, 0.34)

    # All occupied THT pins + all wire solder/feedthrough endpoints must be cleared if passed over!
    all_wire_pts = list({(round(x, 2), round(y, 2)) for x, y in ([p0 for p0, _, _, _ in bot_chords_3d.values()] + [p1 for _, p1, _, _ in bot_chords_3d.values()])})
    bot_obstacles_xy = list({(round(x, 2), round(y, 2)) for x, y in (comp_pins_xy + all_wire_pts)})
    all_top_pts = list({(round(x, 2), round(y, 2)) for x, y in ([p0 for p0, _, _, _ in top_chords_3d.values()] + [p1 for _, p1, _, _ in top_chords_3d.values()])})
    top_obstacles_xy = list({(round(x, 2), round(y, 2)) for x, y in (xp2_pins_xy + all_top_pts)})

    top_z_map, top_bow_map = _assign_direct_3d_z_peaks(
        top_chords_3d,
        [0.72, 1.32, 2.38, 2.94, 3.50],
        top_obstacles_xy,
        all_top_pts,
        pin_clear_tier=2,  # >= +2.38 mm clears +1.85 mm XP2 gold pin tips cleanly!
        min_3d_sep=0.54,
    )
    bot_z_map, bot_bow_map = _assign_direct_3d_z_peaks(
        bot_chords_3d,
        [-1.98, -2.52, -3.06, -3.60, -4.14, -4.68],
        bot_obstacles_xy,
        all_wire_pts,
        pin_clear_tier=1,  # <= -2.52 mm clears -2.10 mm THT component solder cones!
        min_3d_sep=0.54,
    )

    def _emit_direct_arch_3d(
        vb_target: VrmlBuilder,
        p0_loc: Tuple[float, float],
        p1_loc: Tuple[float, float],
        z0: float,
        z1: float,
        z_pk: float,
        bow_val: float,
        w_rad: float,
        ins_rgb: Tuple[float, float, float],
        strip_start: bool,
        strip_end: bool,
    ) -> None:
        pts = _sample_direct_bezier_3d(p0_loc, p1_loc, z0, z1, z_pk, bow_mm=bow_val, n_steps=20)
        i0 = 1 if strip_start else 0
        i1 = len(pts) - 2 if strip_end else len(pts) - 1
        if strip_start:
            vb_target.add_polyline(pts[:2], 0.17, CLR_TIN, specular=(0.75, 0.78, 0.82), shininess=0.68)
        if strip_end:
            vb_target.add_polyline(pts[-2:], 0.17, CLR_TIN, specular=(0.75, 0.78, 0.82), shininess=0.68)
        vb_target.add_polyline(pts[i0 : i1 + 1], w_rad, ins_rgb, shininess=0.22)

    out_jumpers: Dict[str, Tuple[str, Tuple[int, str]]] = {}
    for wref, clr_key, mode, tpts, bpts in FLOOR1_WIRE_SPECS:
        rgb_3d, w_2d = WIRE_STYLES[clr_key]
        start_rc_raw = tpts[0] if mode == "TOP" else bpts[0]
        start_rc = (int(round(start_rc_raw[0])), str(start_rc_raw[1]))
        end_rc = tpts[-1] if mode in ("TOP", "THRU") else bpts[-1]
        sx, sy = f1_rc_xy(*start_rc)
        ex, ey = f1_rc_xy(*end_rc)
        dx_end, dy_end = round(ex - sx, 4), round(ey - sy, 4)

        vb_w = VrmlBuilder()
        gfx_lines: List[str] = []
        wire_r = 0.29 if clr_key in ("RED", "MOTOR") else 0.25
        solder_tin_rgb = (0.52, 0.56, 0.61)

        def rel_xy(rc_pt: Tuple[float, str | float]) -> Tuple[float, float]:
            px, py = f1_rc_xy(*rc_pt)
            return (round(px - sx, 4), round(py - sy, 4))

        if mode == "TOP":
            zt = top_z_map[wref]
            bt_bow = top_bow_map[wref]
            rpts = [rel_xy(p) for p in tpts]
            vb_w.add_cone_z(0.0, 0.0, 0.0, 0.34, 0.56, 0.22, solder_tin_rgb, specular=(0.80, 0.83, 0.86), shininess=0.70)
            vb_w.add_cone_z(dx_end, -dy_end, 0.0, 0.34, 0.56, 0.22, solder_tin_rgb, specular=(0.80, 0.83, 0.86), shininess=0.70)
            _emit_direct_arch_3d(vb_w, rpts[0], rpts[-1], 0.24, 0.24, zt, bt_bow, wire_r, rgb_3d, True, True)
            for (x0, y0), (x1, y1) in zip(rpts, rpts[1:]):
                gfx_lines.append(f'  (fp_line (start {x0:.3f} {y0:.3f}) (end {x1:.3f} {y1:.3f}) (stroke (width {w_2d:.2f}) (type solid)) (layer "User.1"))')
            for cx_d, cy_d in (rpts[0], rpts[-1]):
                gfx_lines.append(f'  (fp_circle (center {cx_d:.3f} {cy_d:.3f}) (end {cx_d + 0.22:.3f} {cy_d:.3f}) (stroke (width {w_2d:.2f}) (type solid)) (fill none) (layer "User.1"))')
            pad1_lyr, pad2_lyr = '"F.Cu"', '"F.Cu"'

        elif mode == "BOT":
            zb = bot_z_map[wref]
            bb_bow = bot_bow_map[wref]
            rpts = [rel_xy(p) for p in bpts]
            vb_w.add_cone_z(0.0, 0.0, -PCB_THICK_MM, -PCB_THICK_MM - 0.30, 0.58, 0.22, solder_tin_rgb, specular=(0.80, 0.83, 0.86), shininess=0.70)
            vb_w.add_cone_z(dx_end, -dy_end, -PCB_THICK_MM, -PCB_THICK_MM - 0.30, 0.58, 0.22, solder_tin_rgb, specular=(0.80, 0.83, 0.86), shininess=0.70)
            _emit_direct_arch_3d(vb_w, rpts[0], rpts[-1], -PCB_THICK_MM - 0.22, -PCB_THICK_MM - 0.22, zb, bb_bow, wire_r, rgb_3d, True, True)
            for (x0, y0), (x1, y1) in zip(rpts, rpts[1:]):
                gfx_lines.append(f'  (fp_line (start {x0:.3f} {y0:.3f}) (end {x1:.3f} {y1:.3f}) (stroke (width {w_2d:.2f}) (type solid)) (layer "User.2"))')
            for cx_d, cy_d in (rpts[0], rpts[-1]):
                gfx_lines.append(f'  (fp_circle (center {cx_d:.3f} {cy_d:.3f}) (end {cx_d + 0.22:.3f} {cy_d:.3f}) (stroke (width {w_2d:.2f}) (type solid)) (fill none) (layer "User.2"))')
            pad1_lyr, pad2_lyr = '"B.Cu"', '"B.Cu"'

        else:  # mode == "THRU": Direct Bottom arch -> through FR4 feedthrough hole -> Direct Top arch onto XP2!
            zt = top_z_map[wref]
            zb = bot_z_map[wref]
            bt_bow = top_bow_map[wref]
            bb_bow = bot_bow_map[wref]
            rpts_b = [rel_xy(p) for p in bpts]
            rpts_t = [rel_xy(p) for p in tpts]
            ft_x, ft_y = rpts_t[0]
            vb_w.add_cone_z(0.0, 0.0, -PCB_THICK_MM, -PCB_THICK_MM - 0.30, 0.58, 0.22, solder_tin_rgb, specular=(0.80, 0.83, 0.86), shininess=0.70)
            vb_w.add_cone_z(dx_end, -dy_end, 0.0, 0.38, 0.56, 0.22, solder_tin_rgb, specular=(0.80, 0.83, 0.86), shininess=0.70)
            _emit_direct_arch_3d(vb_w, rpts_b[0], (ft_x, ft_y), -PCB_THICK_MM - 0.22, -PCB_THICK_MM - 0.06, zb, bb_bow, wire_r, rgb_3d, True, False)
            vb_w.add_segment((ft_x, -ft_y, -PCB_THICK_MM - 0.06), (ft_x, -ft_y, 0.06), wire_r, rgb_3d, shininess=0.22, cap_spheres=True)
            _emit_direct_arch_3d(vb_w, (ft_x, ft_y), rpts_t[-1], 0.06, 0.34, zt, bt_bow, wire_r, rgb_3d, False, True)
            for (x0, y0), (x1, y1) in zip(rpts_b, rpts_b[1:]):
                gfx_lines.append(f'  (fp_line (start {x0:.3f} {y0:.3f}) (end {x1:.3f} {y1:.3f}) (stroke (width {w_2d:.2f}) (type solid)) (layer "User.2"))')
            gfx_lines.append(f'  (fp_circle (center {rpts_b[0][0]:.3f} {rpts_b[0][1]:.3f}) (end {rpts_b[0][0] + 0.22:.3f} {rpts_b[0][1]:.3f}) (stroke (width {w_2d:.2f}) (type solid)) (fill none) (layer "User.2"))')
            gfx_lines.append(f'  (fp_circle (center {ft_x:.3f} {ft_y:.3f}) (end {ft_x + 0.62:.3f} {ft_y:.3f}) (stroke (width {w_2d:.2f}) (type solid)) (fill none) (layer "User.2"))')
            for (x0, y0), (x1, y1) in zip(rpts_t, rpts_t[1:]):
                gfx_lines.append(f'  (fp_line (start {x0:.3f} {y0:.3f}) (end {x1:.3f} {y1:.3f}) (stroke (width {w_2d:.2f}) (type solid)) (layer "User.1"))')
            gfx_lines.append(f'  (fp_circle (center {ft_x:.3f} {ft_y:.3f}) (end {ft_x + 0.62:.3f} {ft_y:.3f}) (stroke (width {w_2d:.2f}) (type solid)) (fill none) (layer "User.1"))')
            gfx_lines.append(f'  (fp_circle (center {dx_end:.3f} {dy_end:.3f}) (end {dx_end + 0.22:.3f} {dy_end:.3f}) (stroke (width {w_2d:.2f}) (type solid)) (fill none) (layer "User.1"))')
            pad1_lyr, pad2_lyr = '"B.Cu"', '"F.Cu"'

        fp_name = f"Jumper_f1_{wref}"
        wrl_name = f"{fp_name}.wrl"
        vb_w.save(SHAPES_DIR / wrl_name)
        mod_txt = "\n".join([
            f'(footprint "{fp_name}"',
            '  (version 20241229)',
            '  (generator "cada_kicad11_libgen")',
            '  (generator_version "11.0")',
            '  (layer "F.Cu")',
            f'  (descr "Insulated hookup wire {wref} ({clr_key}, {mode})")',
            '  (attr exclude_from_pos_files exclude_from_bom)',
            f'  (property "Reference" "{wref}" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 0.8 0.8) (thickness 0.12))))',
            f'  (property "Value" "{wref}" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 0.8 0.8) (thickness 0.12))))',
            *gfx_lines,
            f'  (pad "1" smd circle (at 0 0) (size 1.00 1.00) (layers {pad1_lyr}))',
            f'  (pad "2" smd circle (at {dx_end:.3f} {dy_end:.3f}) (size 1.00 1.00) (layers {pad2_lyr}))',
            f'  (model "{SHAPES_REL}/{wrl_name}"',
            '    (offset (xyz 0 0 0))',
            f'    (scale (xyz {VRML_MM_SCALE} {VRML_MM_SCALE} {VRML_MM_SCALE}))',
            '    (rotate (xyz 0 0 0))',
            '  )',
            ')',
        ]) + "\n"
        (PRETTY_DIR / f"{fp_name}.kicad_mod").write_text(mod_txt, encoding="utf-8")
        out_jumpers[wref] = (f"CadaCar:{fp_name}", start_rc)

    return out_jumpers
