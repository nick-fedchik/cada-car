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

# Strict 6-color AF-200 (0.35 mm2 / 22 AWG PTFE, RCS 219763..219768) inventory palette:
# (3D diffuse RGB, 2D User.1/User.2 stroke width mm for SVG color mapping)
WIRE_STYLES: Dict[str, Tuple[Tuple[float, float, float], float]] = {
    "RED":    ((0.85, 0.14, 0.12), 0.34),  # Червоний AF-200: +BAT, V_SYS, +5V_LOGIC, +5V_CAM, +3V3/3V3_IO
    "YELLOW": ((0.95, 0.76, 0.06), 0.36),  # Жовтий AF-200: ШІМ приводів/зумера + плюсові виводи моторів M1+/MR
    "BLUE":   ((0.12, 0.42, 0.88), 0.37),  # Синій AF-200: I2C_SCL, переривання INA_ALERT/IMU_INT1, UART RX
    "GREEN":  ((0.10, 0.62, 0.30), 0.38),  # Зелений AF-200: I2C_SDA, UART TX, CAM_BOOT
    "WHITE":  ((0.93, 0.94, 0.96), 0.39),  # Білий AF-200: автосвітлотехніка, XSHUT + мінусові виводи моторів M1-/ML
    "BLACK":  ((0.14, 0.15, 0.18), 0.40),  # Чорний AF-200: ізольовані перемички маси GND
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
    make_screw_term("DT166_5.0_2P_Right", [(0, 0), (0, 2 * P)], (-3.2, -2.0, 2.0, 7.08), "+X", CLR_TERM_BLUE)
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
    for i in range(5):
        _add_pls_post(vb, i * P, 0.0)
    reg("Header_1x5_Rear_Light", vb)

    vb = VrmlBuilder()
    for i in range(3):
        _add_pls_post(vb, i * P, 0.0)
    reg("Header_1x3_Rear_Light", vb)

    vb = VrmlBuilder()
    _add_pls_post(vb, 0.0, 0.0)
    _add_pls_post(vb, 0.0, -P)
    reg("Jumper_1x2_V", vb)

    # Passive Piezo Buzzer BZ1 (Ø12.0 mm x 8.5 mm, 1-4 kHz audio only, pins at (0,0)=+ and (3*P, 0)=-)
    vb = VrmlBuilder()
    _add_solder_joint_bottom(vb, 0.0, 0.0, -2.15)
    _add_solder_joint_bottom(vb, 3 * P, 0.0, -2.15)
    vb.add_cylinder_z(0.0, 0.0, 0.0, 1.2, 0.30, CLR_TIN, shininess=0.7)
    vb.add_cylinder_z(3 * P, 0.0, 0.0, 1.2, 0.30, CLR_TIN, shininess=0.7)
    cx_bz = 1.5 * P
    vb.add_cylinder_z(cx_bz, 0.0, 0.4, 8.6, 5.95, CLR_IC_BLACK, shininess=0.32, n_sides=28)
    vb.add_cylinder_z(cx_bz, 0.0, 8.55, 8.70, 1.85, (0.05, 0.05, 0.06), shininess=0.10, n_sides=20)
    vb.add_cylinder_z(cx_bz, 0.0, 8.40, 8.56, 1.55, CLR_BRASS, shininess=0.75, n_sides=20)
    # '+' polarity mark near Pin 1
    vb.add_box(cx_bz - 3.6, 0.0, 8.66, 1.4, 0.32, 0.10, CLR_SILK_WHITE)
    vb.add_box(cx_bz - 3.6, 0.0, 8.66, 0.32, 1.4, 0.10, CLR_SILK_WHITE)
    reg("Buzzer_Piezo_12mm", vb)

    # 4. Right-angle shrouded IDC 2x8 XP1 (03Q..10R, +X) & v2.0 2x7 XP1 on LEFT edge (04A..10B, mouth facing -X)
    vb = VrmlBuilder()
    cy_xp1 = -3.5 * P
    shroud_y = 7 * P + 7.6
    vb.add_box(4.0, cy_xp1, 4.45, 1.6, shroud_y, 8.9, CLR_SHROUD, shininess=0.28)
    vb.add_box(7.6, cy_xp1, 0.65, 8.6, shroud_y, 1.3, CLR_SHROUD, shininess=0.28)
    vb.add_box(7.6, cy_xp1 + 3.0, 8.25, 8.6, shroud_y * 0.35, 1.3, CLR_SHROUD, shininess=0.28)
    vb.add_box(7.6, cy_xp1 - 3.0, 8.25, 8.6, shroud_y * 0.35, 1.3, CLR_SHROUD, shininess=0.28)
    vb.add_box(7.6, cy_xp1 + 0.5 * shroud_y - 0.65, 4.45, 8.6, 1.3, 8.9, CLR_SHROUD, shininess=0.28)
    vb.add_box(7.6, cy_xp1 - 0.5 * shroud_y + 0.65, 4.45, 8.6, 1.3, 8.9, CLR_SHROUD, shininess=0.28)
    for k in range(8):
        py = -k * P
        for px, z_row in ((0.0, 3.20), (P, 5.74)):
            _add_solder_joint_bottom(vb, px, py, -2.15)
            vb.add_polyline([(px, py, 0.0), (px, py, z_row), (10.8, py, z_row)], 0.34, CLR_GOLD, shininess=0.78)
    reg("IDC_RA_2x8_ZL231_16KG", vb)

    # IDC_RA_2x7_ZL231_14KG_Left: origin at Pin 1 (04A), odd pins at x=0 (col A), even pins at x=+P (col B), mouth facing LEFT (-X)!
    vb = VrmlBuilder()
    cy_xp14 = -3.0 * P
    shroud_y14 = 6 * P + 7.6
    vb.add_box(-1.46, cy_xp14, 4.45, 1.6, shroud_y14, 8.9, CLR_SHROUD, shininess=0.28)
    vb.add_box(-5.06, cy_xp14, 0.65, 8.6, shroud_y14, 1.3, CLR_SHROUD, shininess=0.28)
    vb.add_box(-5.06, cy_xp14 + 2.8, 8.25, 8.6, shroud_y14 * 0.34, 1.3, CLR_SHROUD, shininess=0.28)
    vb.add_box(-5.06, cy_xp14 - 2.8, 8.25, 8.6, shroud_y14 * 0.34, 1.3, CLR_SHROUD, shininess=0.28)
    vb.add_box(-5.06, cy_xp14 + 0.5 * shroud_y14 - 0.65, 4.45, 8.6, 1.3, 8.9, CLR_SHROUD, shininess=0.28)
    vb.add_box(-5.06, cy_xp14 - 0.5 * shroud_y14 + 0.65, 4.45, 8.6, 1.3, 8.9, CLR_SHROUD, shininess=0.28)
    for k in range(7):
        py = -k * P
        for px, z_row in ((0.0, 5.74), (P, 3.20)):
            _add_solder_joint_bottom(vb, px, py, -2.15)
            vb.add_polyline([(px, py, 0.0), (px, py, z_row), (-8.26, py, z_row)], 0.34, CLR_GOLD, shininess=0.78)
    reg("IDC_RA_2x7_ZL231_14KG_Left", vb)

    # 4a-motor. Compact 2.54 mm 2-pin right-angle motor pairs (ZL263-2SG + ZL211-2KG)
    # Note: Conn_Motor_2P_Rear_Bot (J2 on B.Cu at 23O..23P) is rendered directly in world space
    # inside Perfboard_FR4_Floor1.wrl so KiCad's flip_items() never mirrors/shifts its 3D housing!

    # Conn_Motor_2P_Rear (legacy top-side variant)
    vb = VrmlBuilder()
    vb.add_box(0.5 * P, -4.4, 2.15, 2 * P + 0.2, 8.4, 4.3, CLR_SHROUD, shininess=0.30)
    for px in (0.0, P):
        _add_solder_joint_bottom(vb, px, 0.0, -2.1)
        vb.add_polyline([(px, 0.0, 0.0), (px, 0.0, 2.15), (px, -8.2, 2.15)], 0.32, CLR_GOLD, shininess=0.78)
    reg("Conn_Motor_2P_Rear", vb)

    # Conn_Motor_2P_Fwd: origin at Pin 1 (02H=MR), Pin 2 at (P, 0) (02I=ML), mouth facing forward (+vy over 01H..01I)
    vb = VrmlBuilder()
    vb.add_box(0.5 * P, 4.4, 2.15, 2 * P + 0.2, 8.4, 4.3, CLR_SHROUD, shininess=0.30)
    for px in (0.0, P):
        _add_solder_joint_bottom(vb, px, 0.0, -2.1)
        vb.add_polyline([(px, 0.0, 0.0), (px, 0.0, 2.15), (px, 8.2, 2.15)], 0.32, CLR_GOLD, shininess=0.78)
    reg("Conn_Motor_2P_Fwd", vb)

    # DC308_2.54_2P_Right: right-edge 2-pin manual charge terminal XS1 at 23R(2=GND)..24R(1=CHG+), mouth facing +X
    vb = VrmlBuilder()
    vb.add_box(0.5, -0.5 * P, 4.25, 6.2, 2 * P + 1.4, 8.5, (0.88, 0.46, 0.08), shininess=0.34)
    for py in (0.0, -P):
        _add_solder_joint_bottom(vb, 0.0, py, -2.1)
        vb.add_cylinder_z(0.0, py, 8.2, 8.65, 0.95, CLR_STEEL, shininess=0.75)
        vb.add_box(3.1, py, 3.0, 1.2, 1.7, 2.2, CLR_IC_BLACK, shininess=0.1)
    reg("DC308_2.54_2P_Right", vb)

    # 4a-oled. Vertical Rear-Facing 0.96" OLED SSD1306 via 4-pin ZL263-4SG socket at 21H(SDA)..21K(GND)!
    # ZL263-4SG horizontal body covers 22H..24K (vy = -1.5..-10.0 mm), and vertical OLED PCB rises upward (z = 0..27 mm)
    # clear behind Row 24 (vy = -14.2 mm), glass screen facing rear (-vy) (180 deg rotation in firmware -> 21H=SDA..21K=GND)!
    vb = VrmlBuilder()
    cx_oled = 1.5 * P
    vb.add_box(cx_oled, -5.8, 2.15, 4 * P + 0.3, 8.5, 4.3, CLR_SHROUD, shininess=0.30)
    for k in range(4):
        px = k * P
        _add_solder_joint_bottom(vb, px, 0.0, -2.1)
        vb.add_polyline([(px, 0.0, 0.0), (px, 0.0, 2.15), (px, -14.0, 2.15)], 0.32, CLR_GOLD, shininess=0.78)
    # Photo-realistic vertical 0.96" OLED (27.0 x 27.0 x 1.4 mm dark-blue PCB from boards12 scan, 4 corner M2 rings, amber FPC & rear SMD bank)
    vb.add_box(cx_oled, -14.2, 13.5, 27.0, 1.4, 27.0, (0.07, 0.16, 0.34), shininess=0.36)
    for ox_m in (-11.4, 11.4):
        for oz_m in (2.2, 24.8):
            vb.add_box(cx_oled + ox_m, -14.2, oz_m, 3.2, 1.48, 3.2, CLR_TIN, shininess=0.72)
            vb.add_box(cx_oled + ox_m, -14.2, oz_m, 1.8, 1.54, 1.8, (0.08, 0.10, 0.12), shininess=0.10)
    # Rear OLED glass bezel + active 128x64 screen + bottom amber Kapton FPC flex ribbon
    vb.add_box(cx_oled, -15.20, 14.8, 26.4, 0.75, 16.4, (0.04, 0.05, 0.07), shininess=0.84)
    vb.add_box(cx_oled, -15.62, 15.6, 21.8, 0.14, 11.2, (0.05, 0.18, 0.28), shininess=0.92)
    vb.add_box(cx_oled, -15.10, 5.4, 12.0, 0.45, 3.6, (0.78, 0.50, 0.12), shininess=0.48)
    # Front-facing rear SMD passives (C1..C9, R5..R12, SOT-23 LDO U2) visible on back of OLED PCB (+vy side)
    vb.add_box(cx_oled - 4.5, -13.25, 11.0, 2.8, 0.7, 1.6, CLR_IC_BLACK, shininess=0.30)
    for k_smd in range(8):
        vb.add_box(cx_oled + 2.2, -13.25, 5.5 + k_smd * 2.3, 2.0, 0.65, 1.0, (0.68, 0.54, 0.32), shininess=0.35)
    reg("OLED_096_Rear_ZL263_4P", vb)

    # 4b. v2.0 4-pin right-angle inter-stack sockets (ZL263-4SG / XH2.54-4P) & 5-pin XF1 right-edge socket
    # Conn_Bridge_4P_Fwd: origin at Pin 1 (01L on Floor 1), pins along +X (0..3*P), mouth facing forward (-Y_pcb = +vy!)
    vb = VrmlBuilder()
    cx_4p = 1.5 * P
    vb.add_box(cx_4p, 2.2, 2.75, 4 * P + 1.6, 5.8, 5.5, CLR_SHROUD, shininess=0.30)
    vb.add_box(cx_4p, 3.8, 2.75, 4 * P - 0.2, 2.8, 3.6, (0.06, 0.07, 0.09), shininess=0.15)
    for k in range(4):
        px = k * P
        _add_solder_joint_bottom(vb, px, 0.0, -2.1)
        vb.add_polyline([(px, 0.0, 0.0), (px, 0.0, 2.75), (px, 4.6, 2.75)], 0.32, CLR_GOLD, shininess=0.78)
    reg("Conn_Bridge_4P_Fwd", vb)

    # Conn_Bridge_4P_Rear: origin at Pin 1 (20G on Front F1), pins along +X (0..3*P), mouth facing rear (+Y_pcb = -vy!)
    vb = VrmlBuilder()
    vb.add_box(cx_4p, -2.2, 2.75, 4 * P + 1.6, 5.8, 5.5, CLR_SHROUD, shininess=0.30)
    vb.add_box(cx_4p, -3.8, 2.75, 4 * P - 0.2, 2.8, 3.6, (0.06, 0.07, 0.09), shininess=0.15)
    for k in range(4):
        px = k * P
        _add_solder_joint_bottom(vb, px, 0.0, -2.1)
        vb.add_polyline([(px, 0.0, 0.0), (px, 0.0, 2.75), (px, -4.6, 2.75)], 0.32, CLR_GOLD, shininess=0.78)
    reg("Conn_Bridge_4P_Rear", vb)

    # Conn_Front_5P_Right: origin at Pin 1 (10N on Front F1 & F2), pins along +Y_pcb (-vy: 0..-4*P), mouth facing +X!
    vb = VrmlBuilder()
    cy_5p = -2.0 * P
    vb.add_box(2.2, cy_5p, 2.75, 5.8, 5 * P + 1.6, 5.5, CLR_SHROUD, shininess=0.30)
    for k in range(5):
        py = -k * P
        _add_solder_joint_bottom(vb, 0.0, py, -2.1)
        vb.add_polyline([(0.0, py, 0.0), (0.0, py, 2.75), (4.6, py, 2.75)], 0.32, CLR_GOLD, shininess=0.78)
    reg("Conn_Front_5P_Right", vb)

    # ESP32_30Pin_Transverse (Caliper & Component_Vision/models/esp32_devkit30.py:
    # 51.0 x 28.5 mm black PCB, FIRST_PIN=9.3 mm -> vx=[-9.30..+41.70], USB-C overhangs 2.3 mm to -11.60 -> 53.3 mm total, 25.4 mm row spacing!)
    vb = VrmlBuilder()
    _add_zl262_female_socket_strip(vb, [(i * P, 0.0) for i in range(15)])
    _add_zl262_female_socket_strip(vb, [(i * P, -10 * P) for i in range(15)])
    cx_e32 = 16.20   # (-9.30 + 41.70) / 2 = +16.20 mm
    cy_e32 = -5.0 * P
    vb.add_box(cx_e32, cy_e32, 9.25, 51.0, 28.5, 1.55, CLR_IC_BLACK, shininess=0.36)
    # 4 corner Ø3.0 mm mounting rings from esp32_devkit30.py
    for hx_e in (-9.30 + 2.30, -9.30 + 49.20):
        for hy_e in (cy_e32 + 11.80, cy_e32 - 11.80):
            vb.add_ring_z(hx_e, hy_e, 9.25, 1.35, 2.25, 1.62, CLR_GOLD, shininess=0.72, n_sides=16)
    # USB-C receptacle overhanging 2.3 mm past left PCB edge (-11.60 .. -4.20 mm -> total length 53.3 mm!)
    vb.add_box(-7.90, cy_e32, 11.55, 7.40, 8.95, 3.15, CLR_STEEL, specular=(0.82, 0.84, 0.88), shininess=0.82)
    vb.add_box(-11.45, cy_e32, 11.55, 0.40, 6.80, 1.80, (0.05, 0.06, 0.08), shininess=0.10)
    # EN & BOOT tactile switches (SW1, SW2), CH340C SOIC-16 (U2), AMS1117 SOT-223 (U3), 2 yellow Kemet tantalum caps, LEDs
    for sy_sw in (cy_e32 + 7.85, cy_e32 - 7.65):
        vb.add_box(-6.40, sy_sw, 10.55, 3.0, 4.0, 1.15, CLR_STEEL, shininess=0.68)
        vb.add_box(-6.40, sy_sw, 11.30, 1.5, 2.0, 0.55, (0.92, 0.92, 0.90), shininess=0.25)
    vb.add_box(5.80, cy_e32 - 2.40, 10.65, 9.9, 4.0, 1.35, (0.11, 0.12, 0.14), shininess=0.30)   # CH340C SOIC-16
    vb.add_box(7.00, cy_e32 + 6.75, 10.75, 6.5, 3.6, 1.55, (0.11, 0.12, 0.14), shininess=0.30)   # AMS1117 SOT-223
    for tx_cap, ty_cap in ((1.85, cy_e32 + 6.60), (12.20, cy_e32 + 7.20)):
        vb.add_box(tx_cap, ty_cap, 10.90, 1.8, 3.3, 1.75, (0.88, 0.68, 0.14), shininess=0.38)    # Kemet-A yellow tantalums
    vb.add_box(13.20, cy_e32 + 0.60, 10.35, 1.0, 1.7, 0.65, (0.88, 0.18, 0.14), shininess=0.55)  # PWR LED
    vb.add_box(13.20, cy_e32 - 5.45, 10.35, 1.0, 1.7, 0.65, (0.18, 0.48, 0.92), shininess=0.55)  # D2 LED
    # ESP32-WROOM-32E RF shield + right PCB meander antenna ending at +41.70 mm
    vb.add_box(25.20, cy_e32, 11.55, 15.8, 18.0, 3.0, CLR_STEEL, specular=(0.82, 0.84, 0.88), shininess=0.78)
    vb.add_box(37.40, cy_e32, 10.06, 8.4, 18.0, 0.14, (0.16, 0.17, 0.20), shininess=0.25)
    for ay in (-6.0, -3.0, 0.0, 3.0, 6.0):
        vb.add_box(37.80, cy_e32 + ay, 10.16, 5.8, 0.72, 0.08, CLR_GOLD, shininess=0.78)
    reg("ESP32_30Pin_Transverse", vb)

    # ESP32_CAM_Socket (Unified Front F1: two 8-pin ZL262 sockets at (0, -i*P) and (9*P, -i*P), fixed forward OV2640 camera!)
    vb = VrmlBuilder()
    _add_zl262_female_socket_strip(vb, [(0.0, -i * P) for i in range(8)])
    _add_zl262_female_socket_strip(vb, [(9 * P, -i * P) for i in range(8)])
    cx_cam = 4.5 * P
    cy_cam = -3.6 * P
    # AI-Thinker 27 x 40.5 mm dark PCB sitting at z = 9.25 mm
    vb.add_box(cx_cam, cy_cam, 9.25, 27.0, 40.5, 1.4, CLR_IC_BLACK, shininess=0.36)
    # Underside ESP32-S RF shield between sockets + rear PCB meander antenna (-vy side, rows 16..18)
    vb.add_box(cx_cam, -4.8 * P, 7.65, 15.8, 16.0, 2.2, CLR_STEEL, shininess=0.75)
    for ay in (0.0, -2.2, -4.4):
        vb.add_box(cx_cam, -7.8 * P + ay, 10.02, 14.0, 0.75, 0.08, CLR_GOLD, shininess=0.78)
    # Top MicroSD metal cage + bright yellow SMD flash LED at front (+vy side, toward Row 01)
    vb.add_box(cx_cam, -0.5 * P, 10.95, 15.0, 14.5, 2.0, CLR_STEEL, specular=(0.78, 0.80, 0.84), shininess=0.76)
    vb.add_box(cx_cam + 8.2, 1.4 * P, 10.55, 3.2, 3.2, 1.2, (0.96, 0.84, 0.18), shininess=0.55)
    # Fixed forward-facing OV2640 camera module & multi-element lens barrel looking straight ahead (+vy, clear of U14)!
    vb.add_box(cx_cam, 0.05 * P, 14.8, 8.6, 5.2, 8.2, (0.14, 0.15, 0.18), shininess=0.30)
    vb.add_segment((cx_cam, 0.05 * P + 2.4, 14.8), (cx_cam, 0.05 * P + 6.4, 14.8), 3.6, (0.10, 0.11, 0.13), shininess=0.45, n_sides=24)
    vb.add_segment((cx_cam, 0.05 * P + 6.4, 14.8), (cx_cam, 0.05 * P + 6.8, 14.8), 2.4, (0.08, 0.24, 0.44), specular=(0.88, 0.92, 0.98), shininess=0.92, n_sides=24)
    reg("ESP32_CAM_Socket", vb)

    # Navigation & Laser ToF Sensor Sockets (5-pin VL53L0X, 5-pin LSM6DS3, 4-pin HW-127 Compass)
    vb = VrmlBuilder()
    _add_zl262_female_socket_strip(vb, [(i * P, 0.0) for i in range(5)])
    vb.add_box(2.0 * P, -1.3, 9.2, 5 * P + 0.6, 9.2, 1.3, CLR_PCB_PURPLE, shininess=0.38)
    vb.add_box(2.0 * P, -1.6, 10.35, 4.4, 2.4, 1.0, CLR_IC_BLACK, shininess=0.35)
    vb.add_cylinder_z(2.0 * P - 1.1, -1.6, 10.85, 10.95, 0.55, CLR_GOLD, shininess=0.80, n_sides=14)
    vb.add_cylinder_z(2.0 * P + 1.1, -1.6, 10.85, 10.95, 0.55, CLR_GOLD, shininess=0.80, n_sides=14)
    reg("Header_1x5_ToF", vb)

    vb = VrmlBuilder()
    _add_zl262_female_socket_strip(vb, [(i * P, 0.0) for i in range(5)])
    vb.add_box(2.0 * P, -1.5, 9.2, 5 * P + 0.8, 9.6, 1.3, CLR_PCB_PURPLE, shininess=0.38)
    vb.add_box(2.0 * P, -2.0, 10.30, 3.2, 3.2, 0.9, CLR_IC_BLACK, shininess=0.35)
    reg("LSM6DS3_Socket_5P", vb)

    vb = VrmlBuilder()
    _add_zl262_female_socket_strip(vb, [(i * P, 0.0) for i in range(4)])
    vb.add_box(1.5 * P, -1.5, 9.2, 4 * P + 0.8, 9.6, 1.3, CLR_PCB_BLUE, shininess=0.38)
    vb.add_box(1.5 * P, -2.0, 10.30, 3.0, 3.0, 0.9, CLR_IC_BLACK, shininess=0.35)
    reg("Header_1x4_I2C", vb)

    # ESP32_C3_SuperMini_Transverse (2x8 ZL262 sockets at y=0 and y=-6*P, USB-C on left -X, ceramic antenna on right +X)
    vb = VrmlBuilder()
    _add_zl262_female_socket_strip(vb, [(i * P, 0.0) for i in range(8)])
    _add_zl262_female_socket_strip(vb, [(i * P, -6 * P) for i in range(8)])
    cx_c3, cy_c3 = 3.5 * P, -3.0 * P
    vb.add_box(cx_c3, cy_c3, 9.2, 22.5, 18.0, 1.4, CLR_IC_BLACK, shininess=0.36)
    vb.add_box(cx_c3 - 9.8, cy_c3, 10.7, 6.8, 8.9, 3.1, CLR_STEEL, specular=(0.78, 0.80, 0.84), shininess=0.78)
    vb.add_box(cx_c3 + 0.5, cy_c3, 10.35, 5.0, 5.0, 0.9, (0.16, 0.17, 0.20), shininess=0.32)
    vb.add_box(cx_c3 + 9.2, cy_c3 + 3.5, 10.4, 2.2, 5.2, 1.1, (0.78, 0.16, 0.14), shininess=0.35)
    reg("ESP32_C3_SuperMini_Transverse", vb)

    # 6. U1: INA226_Direct_8plus2 (Photo-realistic 20.0 x 20.5 mm blue PCB from boards12 scan:
    # 1x8 header at 12J..19J + 4 large Ø3.2 mm rings at (6*P, [0.5, 2.5, 4.5, 6.5]*P), with red 22 AWG leads from 15P/17P into 14.5P/16.5P!)
    vb = VrmlBuilder()
    for i in range(8):
        py = -i * P
        vb.add_box(0.0, py, 1.25, 2.50, 2.50, 2.50, CLR_IC_BLACK, shininess=0.18)
        vb.add_cylinder_z(0.0, py, 0.0, 5.2, 0.34, CLR_GOLD, shininess=0.78)
        _add_solder_joint_bottom(vb, 0.0, py, -2.15)
    cx_u1, cy_u1 = 7.50, -3.5 * P
    vb.add_box(cx_u1, cy_u1, 3.30, 20.0, 20.5, 1.55, CLR_PCB_BLUE, shininess=0.38)
    # 4 large Ø3.2 mm plated rings along x = 6*P (15.24 mm): MNT1 (0.5P), IN+ (2.5P), IN- (4.5P), MNT2 (6.5P)
    for k_ring in (0.5, 2.5, 4.5, 6.5):
        ry_v = -k_ring * P
        vb.add_ring_z(6 * P, ry_v, 3.30, 0.92, 1.65, 1.62, CLR_TIN, shininess=0.74, n_sides=18)
    # Feedthrough red AF-200 power leads rising from adjacent perfboard holes 15P (-3*P) -> 14.5P (-2.5*P) and 17P (-5*P) -> 16.5P (-4.5*P)
    for r_perf, r_mod in ((3.0, 2.5), (5.0, 4.5)):
        _add_solder_joint_bottom(vb, 6 * P, -r_perf * P, -2.15)
        vb.add_polyline(
            [(6 * P, -r_perf * P, -PCB_THICK_MM - 0.15), (6 * P, -r_perf * P, 1.10), (6 * P, -r_mod * P, 2.40), (6 * P, -r_mod * P, 4.35)],
            0.34, WIRE_STYLES["RED"][0], shininess=0.25,
        )
        vb.add_cone_z(6 * P, -r_mod * P, 4.05, 4.65, 1.25, 0.38, CLR_TIN, shininess=0.74)
    # Large R100 2512 shunt resistor centered between IN+ & IN-, MSOP-10 INA226 IC, A0/A1 jumper pads & 4 SMD passives
    vb.add_box(10.6, -3.5 * P, 4.65, 3.2, 6.4, 1.15, (0.10, 0.11, 0.13), shininess=0.25)
    vb.add_box(10.6, -3.5 * P + 2.7, 4.65, 3.24, 1.05, 1.18, CLR_TIN, shininess=0.74)
    vb.add_box(10.6, -3.5 * P - 2.7, 4.65, 3.24, 1.05, 1.18, CLR_TIN, shininess=0.74)
    vb.add_box(4.8, -1.6 * P, 4.55, 3.1, 3.1, 0.95, CLR_IC_BLACK, shininess=0.32)
    for k_rc in range(4):
        vb.add_box(4.8, -(3.2 + k_rc * 0.95) * P, 4.45, 2.1, 1.1, 0.65, (0.68, 0.54, 0.32), shininess=0.35)
    reg("INA226_Direct_8plus2", vb)

    # 7. U2: MX1508_Direct_8x8 (Photo-realistic 24.8 x 21.0 mm red PCB from boards12 scan:
    # 03D=+(0,0), 04D=-(0,-P), [05 empty], 06E..09E=IN1..4(P,-3P..-6P), 06K..09K=MOTOR(7P,-3P..-6P)!)
    vb = VrmlBuilder()
    mx_pins = [(0.0, 0.0), (0.0, -P)] + [(P, -r * P) for r in range(3, 7)] + [(7 * P, -r * P) for r in range(3, 7)]
    for px, py in mx_pins:
        vb.add_box(px, py, 1.25, 2.40, 2.40, 2.50, CLR_IC_BLACK, shininess=0.18)
        vb.add_cylinder_z(px, py, 0.0, 4.6, 0.34, CLR_GOLD, shininess=0.78)
        _add_solder_joint_bottom(vb, px, py, -2.15)
    cx_m, cy_m = 10.18, -3.0 * P  # spans x = [-2.4 .. +22.76] (25.16 mm), y = [+1.8 .. -17.04] (18.84..21.0 mm)
    vb.add_box(cx_m, cy_m, 3.30, 24.8, 20.8, 1.55, CLR_PCB_RED, shininess=0.38)
    # 2 mounting holes on MX1508 PCB
    for mhx, mhy in ((0.2, -2.0 * P), (6.0 * P, -6.2 * P)):
        vb.add_ring_z(mhx, mhy, 3.30, 1.20, 1.95, 1.62, CLR_TIN, shininess=0.72, n_sides=16)
    # Two SOIC-16 MX1508 H-bridge ICs + two real Ø6.3x5.4 mm silver SMD 100uF 16V electrolytic cans + D1 + R1!
    vb.add_box(11.4, -4.6 * P, 4.65, 9.9, 4.0, 1.25, CLR_IC_BLACK, shininess=0.30)
    vb.add_box(13.2, -1.5 * P, 4.65, 4.0, 9.9, 1.25, CLR_IC_BLACK, shininess=0.30)
    for scx, scy in ((4.8, -0.7 * P), (4.8, -3.3 * P)):
        vb.add_box(scx, scy, 4.35, 6.6, 6.6, 0.6, CLR_IC_BLACK, shininess=0.22)
        vb.add_cylinder_z(scx, scy, 4.65, 9.85, 3.15, CLR_STEEL, specular=(0.82, 0.84, 0.88), shininess=0.78, n_sides=22)
        vb.add_box(scx - 1.5, scy, 9.87, 1.3, 4.2, 0.08, CLR_IC_BLACK, shininess=0.15)
    vb.add_box(18.5, -0.8 * P, 4.55, 2.8, 1.6, 0.95, CLR_IC_BLACK, shininess=0.30)
    reg("MX1508_Direct_8x8", vb)

    for fp_name, nx_sp, left_rows, right_rows in (
        ("MX1508_Floor1_6x6", 5, (3, 4), (1, 2, 3, 4)),
        ("MX1508_Floor1_6x5", 4, (1, 2), (1, 2, 3, 4)),
    ):
        vb = VrmlBuilder()
        _add_zl262_female_socket_strip(vb, [(0.0, -r * P) for r in left_rows])
        _add_zl262_female_socket_strip(vb, [(nx_sp * P, -r * P) for r in right_rows])
        cx_m, cy_m = 0.5 * nx_sp * P, -2.5 * P
        vb.add_box(cx_m, cy_m, 9.2, nx_sp * P + 2.6, 5 * P + 2.4, 1.4, CLR_PCB_RED, shininess=0.38)
        reg(fp_name, vb)

    # 8. U4: Photo-realistic 17.0 x 36.8 mm MT3608 2A DC-DC Boost Module (3x13 holes = 5.08 x 30.48 mm, ZERO hole drilling!):
    # Helper builds the exact real MT3608 board (4 intact Ø2.0 mm oblong corner tabs, shielded "220" 7.3x7.3x4.5 mm drum inductor,
    # blue 3296W 9.5x4.8x5.0 mm trimmer with side-facing brass screw, SS34 diode, SOT23-6 MT3608 IC & SMD caps) at base height z_pcb!
    def _build_mt3608_deck(vb_m: VrmlBuilder, z_pcb: float) -> None:
        cx_mt, cy_mt = 1.0 * P, -6.0 * P  # pads at x=0 (D) & x=2*P (F), y=0 (row 12) & y=-12*P (row 24)
        vb_m.add_box(cx_mt, cy_mt, z_pcb + 0.80, 17.0, 36.8, 1.60, CLR_PCB_BLUE, shininess=0.38)
        # 4 silver oblong 3.2 x 4.4 mm plated corner tabs with intact Ø2.0 mm plated holes!
        for tx_p in (-0.95, 2 * P + 0.95):
            for ty_p in (0.45, -12 * P - 0.45):
                vb_m.add_box(tx_p, ty_p, z_pcb + 0.80, 3.3, 4.4, 1.66, CLR_TIN, shininess=0.72)
        for hx_p in (0.0, 2 * P):
            for hy_p in (0.0, -12 * P):
                vb_m.add_ring_z(hx_p, hy_p, z_pcb + 0.80, 0.88, 1.45, 1.70, CLR_TIN, shininess=0.76, n_sides=16)
        # Blue 3296W multi-turn trimmer (9.5 x 4.8 x 5.0 mm) near VOUT- with brass screw pointing toward -Y (row 11)
        vb_m.add_box(cx_mt - 1.8, -2.5 * P, z_pcb + 1.60 + 2.50, 9.5, 5.0, 5.0, (0.12, 0.44, 0.86), shininess=0.42)
        vb_m.add_segment((cx_mt - 5.2, -1.3 * P, z_pcb + 1.60 + 3.7), (cx_mt - 5.2, -0.85 * P, z_pcb + 1.60 + 3.7), 1.05, CLR_BRASS, shininess=0.80, n_sides=16)
        # SS34 SMA Schottky diode on right beside 3296W
        vb_m.add_box(cx_mt + 5.2, -2.5 * P, z_pcb + 1.60 + 1.10, 2.7, 4.6, 2.20, CLR_IC_BLACK, shininess=0.30)
        vb_m.add_box(cx_mt + 5.2, -1.85 * P, z_pcb + 1.60 + 1.12, 2.74, 0.8, 2.24, CLR_TIN, shininess=0.72)
        # Shielded "220" 7.3 x 7.3 x 4.5 mm power inductor in lower-right
        vb_m.add_box(cx_mt + 2.6, -7.6 * P, z_pcb + 1.60 + 2.25, 7.3, 7.3, 4.50, (0.20, 0.22, 0.25), shininess=0.34)
        vb_m.add_cylinder_z(cx_mt + 2.6, -7.6 * P, z_pcb + 1.60 + 4.45, z_pcb + 1.60 + 4.58, 3.1, (0.26, 0.28, 0.31), shininess=0.38, n_sides=20)
        # SOT23-6 MT3608 regulator IC + input/output 1206 MLCC capacitors + feedback resistors in lower-left
        vb_m.add_box(cx_mt - 4.2, -7.6 * P, z_pcb + 1.60 + 0.65, 2.9, 1.8, 1.25, CLR_IC_BLACK, shininess=0.30)
        for cy_mlcc in (-5.2 * P, -9.8 * P):
            vb_m.add_box(cx_mt - 4.0, cy_mlcc, z_pcb + 1.60 + 0.70, 3.2, 1.7, 1.35, (0.74, 0.56, 0.30), shininess=0.36)

    # Single flat U4 MT3608 (z_pcb = 1.80 mm -> top of 5mm pot at z = 8.40 mm, intact Ø2.0 mm holes, 4 header pins!)
    vb = VrmlBuilder()
    for px_l, py_l in ((0.0, 0.0), (2 * P, 0.0), (0.0, -12 * P), (2 * P, -12 * P)):
        _add_solder_joint_bottom(vb, px_l, py_l, -2.20)
        vb.add_cylinder_z(px_l, py_l, 0.0, 4.0, 0.38, CLR_GOLD, shininess=0.78)
    _build_mt3608_deck(vb, z_pcb=1.80)
    reg("MT3608_3x13", vb)

    # 9. Real Hitano ESX471M16B 470 uF 16V Low-ESR Radial Electrolytic (Ø10.0 x 13.0 mm, 5.08 mm 2-hole pitch: + at (0,0), - at (0,-2*P))
    vb = VrmlBuilder()
    for py_c in (0.0, -2 * P):
        vb.add_cylinder_z(0.0, py_c, 0.0, 1.2, 0.30, CLR_TIN, shininess=0.72)
        _add_solder_joint_bottom(vb, 0.0, py_c, -2.15)
    cy_10 = -1.0 * P
    vb.add_cylinder_z(0.0, cy_10, 0.60, 13.50, 4.95, CLR_CAP_NAVY, shininess=0.45, n_sides=28)
    vb.add_cylinder_z(0.0, cy_10, 13.50, 13.68, 4.45, CLR_TIN, specular=(0.78, 0.80, 0.84), shininess=0.80, n_sides=28)
    vb.add_box(0.0, cy_10 - 3.65, 7.05, 1.80, 2.75, 12.6, (0.86, 0.72, 0.24), shininess=0.40)  # Hitano gold-white minus stripe
    reg("Cap_El_10x13_P5.08", vb)

    # Smaller 2.54 mm pitch radial electrolytics (legacy / PoC)
    for fp_name, minus_dy in (("Cap_El_P2.54_PlusBot", -P), ("Cap_El_P2.54_PlusTop", P)):
        vb = VrmlBuilder()
        for py in (0.0, minus_dy):
            vb.add_cylinder_z(0.0, -py, 0.0, 1.4, 0.28, CLR_TIN)
            _add_solder_joint_bottom(vb, 0.0, -py, -2.1)
        cy_c = -0.5 * minus_dy
        vb.add_cylinder_z(0.0, cy_c, 1.2, 10.8, 2.75, CLR_CAP_NAVY, shininess=0.45)
        vb.add_cylinder_z(0.0, cy_c, 10.8, 10.98, 2.45, CLR_TIN, specular=(0.75, 0.77, 0.80), shininess=0.78)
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

    # 12b. Additional THT passives & automotive 5mm LEDs for Floor 2 & Front F1 3D renders
    # Compact 10 uF radial electrolytic capacitor (C8 on Floor 2)
    vb = VrmlBuilder()
    for py in (0.0, P):
        vb.add_cylinder_z(0.0, -py, 0.0, 1.2, 0.26, CLR_TIN)
        _add_solder_joint_bottom(vb, 0.0, -py, -2.1)
    vb.add_cylinder_z(0.0, -0.5 * P, 1.0, 7.2, 2.45, CLR_CAP_NAVY, shininess=0.45)
    vb.add_cylinder_z(0.0, -0.5 * P, 7.2, 7.35, 2.15, CLR_TIN, shininess=0.78)
    vb.add_box(0.0, -0.5 * P - 1.7, 4.1, 1.1, 1.4, 6.0, CLR_SILK_WHITE, shininess=0.35)
    reg("Cap_El_10uF_P2.54", vb)

    # Multilayer ceramic 100 nF capacitor (C9 on Floor 2, C2 on Front F1)
    vb = VrmlBuilder()
    for py in (0.0, P):
        vb.add_cylinder_z(0.0, -py, 0.0, 1.4, 0.25, CLR_TIN)
        _add_solder_joint_bottom(vb, 0.0, -py, -2.1)
    vb.add_box(0.0, -0.5 * P, 2.8, 1.9, 3.6, 3.2, (0.86, 0.64, 0.18), shininess=0.35)
    reg("Cap_Cer_P2.54", vb)

    # 2-hole vertical-grid axial resistor (Res_THT_V_P5.08: pins at (0,0) and (0, 2*P) -> vy=0..-2*P)
    vb = VrmlBuilder()
    z_rv = 2.4
    vb.add_polyline([(0.0, 0.0, 0.0), (0.0, 0.0, z_rv), (0.0, -0.8, z_rv)], 0.28, CLR_TIN, shininess=0.7)
    vb.add_polyline([(0.0, -2 * P, 0.0), (0.0, -2 * P, z_rv), (0.0, -2 * P + 0.8, z_rv)], 0.28, CLR_TIN, shininess=0.7)
    _add_solder_joint_bottom(vb, 0.0, 0.0, -2.1)
    _add_solder_joint_bottom(vb, 0.0, -2 * P, -2.1)
    vb.add_segment((0.0, -0.8, z_rv), (0.0, -2 * P + 0.8, z_rv), 0.98, CLR_RES_BLUE, shininess=0.40)
    for idx, bclr in enumerate([(0.52, 0.24, 0.08), (0.10, 0.10, 0.12), (0.84, 0.14, 0.12), (0.84, 0.68, 0.18)]):
        by = -1.35 - idx * 0.78
        vb.add_segment((0.0, by, z_rv), (0.0, by - 0.30, z_rv), 1.02, bclr, shininess=0.45)
    reg("Res_THT_V_P5.08", vb)

    # 5 mm forward-aimed automotive LEDs (LED_5mm_P2.54 white headlights & LED_5mm_Amber turn signals)
    for fp_led, lens_clr in (
        ("LED_5mm_P2.54", (0.88, 0.94, 1.00)),
        ("LED_5mm_Amber", (0.98, 0.56, 0.04)),
    ):
        vb = VrmlBuilder()
        for px in (0.0, P):
            _add_solder_joint_bottom(vb, px, 0.0, -2.1)
            vb.add_polyline([(px, 0.0, 0.0), (px, 0.0, 3.8), (px, 1.2, 3.8)], 0.28, CLR_TIN, shininess=0.72)
        cx_l = 0.5 * P
        vb.add_segment((cx_l, 1.0, 3.8), (cx_l, 1.8, 3.8), 2.85, lens_clr, specular=(0.85, 0.88, 0.92), shininess=0.82, transparency=0.18, n_sides=22)
        vb.add_segment((cx_l, 1.8, 3.8), (cx_l, 6.2, 3.8), 2.50, lens_clr, specular=(0.85, 0.88, 0.92), shininess=0.86, transparency=0.18, n_sides=22)
        vb.add_sphere(cx_l, 6.2, 3.8, 2.50, lens_clr, specular=(0.90, 0.92, 0.95), shininess=0.90, transparency=0.18, n_lon=20, n_lat=10)
        reg(fp_led, vb)

    return mapping


# ==============================================================================
# 3. Floor 1 SHR v2.0 Real-Dimension Solder Buses & 24 Pure-Bottom AF-200 Wires (`JW1..JW24`)
# ==============================================================================
FLOOR1_SOLDER_BUSES: List[Tuple[str, float, List[Tuple[float, str]]]] = [
    # Central Star GND spine along 2.54 mm hole centers on B.Cu (hits 21L = U19:GND and 01L = XP2:GND!)
    ("GND", 0.90, [(24, "L"), (1, "L")]),
    # Right-edge 2-pin battery J1:2 (17R) + C4- (23Q) -> row 24 -> 24L Star GND (clear around 23M..23N J2!)
    ("GND", 0.85, [(17, "R"), (24, "R"), (24, "Q"), (23, "Q")]),
    ("GND", 0.85, [(24, "Q"), (24, "L")]),
    # Right column Q filter returns: C5- (05Q) -> 05L, C1- (10Q) -> 10L, U1:GND (18J) -> 18L
    ("GND", 0.70, [(5, "Q"), (5, "L")]),
    ("GND", 0.70, [(10, "Q"), (10, "L")]),
    ("GND", 0.65, [(18, "J"), (18, "L")]),
    # XP1:1,2 (04A, 04B) + U2:GND (04D, avoiding 03D=V_SYS_DRV!) -> 02L Star GND
    ("GND", 0.75, [(4, "A"), (4, "B"), (2, "B"), (2, "E"), (2, "L")]),
    ("GND", 0.70, [(4, "D"), (4, "E"), (2, "E")]),
    # Single flat U4 MT3608 GND pins: VIN- (24D) <-> VOUT- (12D) -> 11D -> 11L Star GND!
    ("GND", 0.75, [(24, "D"), (12, "D"), (11, "D"), (11, "L")]),

    # Main battery +BAT: J1:1 (15R) -> feedthrough hole 15P -> U1:IN+ big hole at 14.5P!
    ("/+BAT",           0.90, [(15, "R"), (15, "P"), (14.5, "P")]),
    # Shunt output /V_SHUNT: U1:IN- big hole at 16.5P -> feedthrough hole 17P -> TP1 (20N) & C4+ (21Q, +1.3mm below U1)!
    ("/V_SHUNT",        0.85, [(16.5, "P"), (17, "P"), (20, "P"), (20, "N")]),
    ("/V_SHUNT",        0.85, [(20, "P"), (21, "P"), (21, "Q")]),
    # Output +5,00 В filter bridge: TP2 (03N) <-> C5+ (03Q), standing clear outside Ø10mm can C5!
    ("/+5V_LOGIC",      0.80, [(3, "N"), (3, "Q")]),
    # Short +3V3 solder bridge from U1:VS (19J) to shifted U19:VCC (21K)!
    ("/3V3_IO",         0.70, [(19, "J"), (20, "J"), (20, "K"), (21, "K")]),
]

# All 24 pure-bottom AF-200 wires JW1..JW24 in the strict 6-color inventory palette (RED, BLACK, YELLOW, BLUE, GREEN, WHITE):
FLOOR1_WIRE_SPECS: List[Tuple[str, str, str, List[Tuple[float, str | float]], List[Tuple[float, str | float]]]] = [
    # Single U4:VOUT+ (12F) -> TP2/C5+ (03N) -> XP2:2 (01M, +5V_CAM) & XP1:14 (10B, +5V_LOGIC)
    ("JW1",  "RED",    "BOT", [], [(3, "N"), (3, "M.4"), (12, "M.4"), (12, "F")]),
    ("JW2",  "RED",    "BOT", [], [(3, "N"), (1, "N.5"), (1, "M")]),
    ("JW3",  "RED",    "BOT", [], [(3, "N"), (3.5, "N"), (3.5, "M.8"), (10.6, "M.8"), (10.6, "B"), (10, "B")]),

    # UART bridge XP1:3..4 <-> XP2:3..4
    ("JW4",  "GREEN",  "BOT", [], [(5, "B"), (4.5, "B"), (4.5, "C.3"), (1.5, "C.3"), (1.5, "N"), (1, "N")]),
    ("JW5",  "BLUE",   "BOT", [], [(5, "A"), (5, "A.4"), (1.8, "A.4"), (1.8, "O"), (1, "O")]),

    # Motor B -> front steering M2 (J3 top at 01H..01I) & Motor A -> rear traction M1 (J2 bottom B.Cu at 23M..23N)
    ("JW6",  "YELLOW", "BOT", [], [(8, "K"), (8, "L.4"), (2.4, "L.4"), (2.4, "H"), (1, "H")]),
    ("JW7",  "WHITE",  "BOT", [], [(9, "K"), (9, "K.5"), (2.8, "K.5"), (2.8, "I"), (1, "I")]),
    ("JW8",  "YELLOW", "BOT", [], [(6, "K"), (6, "M.3"), (22.0, "M.3"), (22.0, "M"), (23, "M")]),
    ("JW9",  "WHITE",  "BOT", [], [(7, "K"), (7, "M.7"), (22.4, "M.7"), (22.4, "N"), (23, "N")]),

    # 3rd ground return from XP1:9 (08A) -> U4:VOUT- (12D) [BLACK AF-200]
    ("JW10", "BLACK",  "BOT", [], [(12, "D"), (11.4, "D"), (11.4, "B.4"), (8, "B.4"), (8, "A")]),

    # 4 PWM inputs of single MX1508 U2 (06E=IN1 DRV_IN1, 07E=IN2 DRV_IN2, 08E=IN3 STR_IN3, 09E=IN4 STR_IN4) [YELLOW AF-200]
    ("JW11", "YELLOW", "BOT", [], [(6, "A"), (5.5, "A"), (5.5, "C.3"), (9, "C.3"), (9, "E")]),
    ("JW12", "YELLOW", "BOT", [], [(6, "B"), (6, "D.2"), (8, "D.2"), (8, "E")]),
    ("JW13", "YELLOW", "BOT", [], [(7, "E"), (7.4, "E"), (7.4, "A"), (7, "A")]),
    ("JW14", "YELLOW", "BOT", [], [(7, "B"), (6.5, "B"), (6.5, "E"), (6, "E")]),

    # INA_ALERT [BLUE], I2C_SCL [BLUE], I2C_SDA [GREEN], 3V3_IO [RED] & Rear OLED U19 (21I=SDA, 21J=SCL)
    ("JW15", "BLUE",   "BOT", [], [(8, "B"), (8.5, "B"), (8.5, "E.4"), (15, "E.4"), (15, "J")]),
    ("JW16", "BLUE",   "BOT", [], [(16, "J"), (16, "G"), (11.2, "G"), (11.2, "C.3"), (9, "C.3"), (9, "A")]),
    ("JW17", "GREEN",  "BOT", [], [(17, "J"), (17, "G.5"), (11.6, "G.5"), (11.6, "B"), (9, "B")]),
    ("JW18", "RED",    "BOT", [], [(19, "J"), (19, "H"), (10.4, "H"), (10.4, "A"), (10, "A")]),
    ("JW19", "BLUE",   "BOT", [], [(16, "J"), (21, "J")]),
    ("JW20", "GREEN",  "BOT", [], [(17, "J"), (17, "I"), (21, "I")]),

    # +BAT sense to U1:VBS (14J), C4+ (21Q) -> U4:VIN+ (24F), and Kelvin motor branch 17P -> C1+ (08Q) -> U2:+ (03D)!
    ("JW21", "RED",    "BOT", [], [(15, "P"), (14, "P"), (14, "J")]),
    ("JW22", "RED",    "BOT", [], [(21, "Q"), (21, "P.4"), (22.0, "P.4"), (22.0, "F"), (24, "F")]),
    ("JW23", "RED",    "BOT", [], [(17, "P"), (17, "O.4"), (8, "O.4"), (8, "Q")]),
    ("JW24", "RED",    "BOT", [], [(8, "Q"), (7.4, "Q"), (7.4, "N.6"), (2.4, "N.6"), (2.4, "D"), (3, "D")]),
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
    for stale_mod in PRETTY_DIR.glob("Jumper_f1_*.kicad_mod"):
        stale_mod.unlink()
    for stale_wrl in SHAPES_DIR.glob("Jumper_f1_*.wrl"):
        stale_wrl.unlink()

    # 1. Compute all holes touched by component pins or B.Cu solder buses
    bus_holes: set[Tuple[int, int]] = set()
    bus_segments_xy: List[Tuple[float, Tuple[float, float], Tuple[float, float]]] = []
    for _, w_mm, pts in FLOOR1_SOLDER_BUSES:
        for (r1, c1), (r2, c2) in zip(pts, pts[1:]):
            ci1, ci2 = COL_LETTERS.index(c1), COL_LETTERS.index(c2)
            if isinstance(r1, int) and isinstance(r2, int):
                dr = 0 if r1 == r2 else (1 if r2 > r1 else -1)
                dc = 0 if ci1 == ci2 else (1 if ci2 > ci1 else -1)
                cr, cc = r1, ci1
                while True:
                    bus_holes.add((cr, cc))
                    if (cr, cc) == (r2, ci2):
                        break
                    cr += dr
                    cc += dc
            else:
                if isinstance(r1, int):
                    bus_holes.add((r1, ci1))
                if isinstance(r2, int):
                    bus_holes.add((r2, ci2))
            bus_segments_xy.append((w_mm, f1_rc_xy(r1, c1), f1_rc_xy(r2, c2)))

    comp_hole_set = {(r, COL_LETTERS.index(c)) for r, c in occupied_component_holes if isinstance(r, int)}
    # Exclude NPTH drill pads inside component courtyards so KiCad 11 DRC `npth_inside_courtyard` = 0!
    courtyard_boxes = [
        (3,  "A", 12, "B"),  # XP1 v2.0 14-pin IDC on left edge (04A..10B)
        (1,  "K", 2,  "P"),  # XP2 v2.0 4-pin right-angle socket (01L..01O)
        (1,  "G", 2,  "J"),  # J3 compact front steering motor pair (01H..01I)
        (2,  "C", 10, "M"),  # U2 real 21x25 mm MX1508 (03D..09K, overhang C..M)
        (11, "B", 24, "H"),  # Single flat U4 real 17x37 mm MT3608 (12D..24F)
        (11, "I", 20, "Q"),  # U1 real 20x20.5 mm INA226 (12J..19J + 14.5P/16.5P) + TP1 (20N)
        (2,  "N", 11, "R"),  # Ø10x13 mm C5 (03Q..05Q) + TP2 (03N) & C1 (08Q..10Q)
        (14, "Q", 18, "R"),  # Right-edge 2-pin battery J1 (15R..17R)
        (19, "N", 24, "R"),  # Ø10x13 mm C4 (21Q..23Q) + TP1 (20N)
        (21, "I", 24, "L"),  # Shifted U19 rear OLED (21I..24L)
        (22, "M", 24, "N"),  # J2 bottom-mounted rear motor pair (23M..23N)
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

    # Note: In v2.0, XP2 is a clean top-mounted 4-pin right-angle socket (`Conn_Bridge_4P_Fwd` at 01L..01O).
    # Bottom-mounted J2 (M1 rear traction motor 2P right-angle socket at 23M=M1+, 23N=M1- on B.Cu!)
    # is rendered directly in exact unflipped world space here so flip_items() never mirrors/shifts its 3D housing!
    vx_j2_m = 12.0 * P
    vx_j2_n = 13.0 * P
    cx_j2_v = 0.5 * (vx_j2_m + vx_j2_n)
    vy_j2_23 = -22.0 * P
    vb_pb.add_box(cx_j2_v, vy_j2_23 - 4.4, -PCB_THICK_MM - 2.15, 2 * P + 0.2, 8.4, 4.3, CLR_SHROUD, shininess=0.30)
    for vx_jp in (vx_j2_m, vx_j2_n):
        vb_pb.add_cone_z(vx_jp, vy_j2_23, 0.0, 0.42, 0.64, 0.24, solder_joint_rgb, specular=(0.82, 0.85, 0.88), shininess=0.72)
        vb_pb.add_polyline(
            [(vx_jp, vy_j2_23, 0.35), (vx_jp, vy_j2_23, -PCB_THICK_MM - 2.15), (vx_jp, vy_j2_23 - 8.2, -PCB_THICK_MM - 2.15)],
            0.32, CLR_GOLD, shininess=0.78,
        )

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
    for old_jw in PRETTY_DIR.glob("Jumper_f1_JW*.kicad_mod"):
        old_jw.unlink()
    for old_wrl in SHAPES_DIR.glob("Jumper_f1_JW*.wrl"):
        old_wrl.unlink()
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
        wire_r = 0.28 if clr_key == "RED" else 0.25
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


def build_perfboard_3d_carrier(
    name: str,
    ncols: int,
    nrows: int,
    tracks_3d: Sequence[Tuple[bool, float, float, float, float, str]] = (),
    vias_3d: Sequence[Tuple[float, float, str]] = (),
) -> None:
    """Build a 3D FR4 perfboard carrier (`Perfboard_FR4_Floor2`, `Perfboard_FR4_FrontF1`) with
    HASL tin rings, dual-sided 3D coordinate rulers, AND 3D solder buses & insulated hookup wires!
    """
    PRETTY_DIR.mkdir(parents=True, exist_ok=True)
    SHAPES_DIR.mkdir(parents=True, exist_ok=True)
    ox, oy = FLOOR1_COL_A_X, FLOOR1_ROW_1_Y
    vb_pb = VrmlBuilder()

    for ci in range(ncols):
        for r in range(1, nrows + 1):
            wx = round(ox + ci * P, 4)
            wy = round(oy + (r - 1) * P, 4)
            vx, vy = round(wx - ox, 4), -round(wy - oy, 4)
            vb_pb.add_ring_z(vx, vy, 0.015, 0.43, 0.76, 0.025, CLR_TIN, shininess=0.72, n_sides=14)
            vb_pb.add_cylinder_z(vx, vy, 0.005, 0.024, 0.42, (0.08, 0.10, 0.09), shininess=0.05, n_sides=12)
            vb_pb.add_ring_z(vx, vy, -PCB_THICK_MM - 0.015, 0.43, 0.76, 0.025, CLR_TIN, shininess=0.72, n_sides=14)
            vb_pb.add_cylinder_z(vx, vy, -PCB_THICK_MM - 0.024, -PCB_THICK_MM - 0.005, 0.42, (0.08, 0.10, 0.09), shininess=0.05, n_sides=12)

    def _net_3d_style(net_name: str, is_top_or_via: bool = False) -> Tuple[Tuple[float, float, float], float, float, float]:
        nn = net_name.upper()
        if nn == "GND":
            if is_top_or_via:
                return (WIRE_STYLES["BLACK"][0], -1.70, 0.22, 0.23)
            return ((0.50, 0.54, 0.59), -1.70, 0.20, 0.24)
        if any(k in nn for k in ("5V", "VIN", "+BAT", "V_SYS", "3V3")):
            return (WIRE_STYLES["RED"][0], -1.88, 0.26, 0.25)
        if any(k in nn for k in ("DRV_", "STR_", "BUZZER", "BZ1")):
            return (WIRE_STYLES["YELLOW"][0], -1.98, 0.30, 0.23)
        if any(k in nn for k in ("SCL", "INA_ALERT", "IMU_INT", "FRONT_RX", "CAM_TX0", "XP2-PAD4")):
            return (WIRE_STYLES["BLUE"][0], -2.05, 0.32, 0.23)
        if any(k in nn for k in ("SDA", "FRONT_TX", "CAM_RX0", "CAM_BOOT", "XP2-PAD3")):
            return (WIRE_STYLES["GREEN"][0], -2.11, 0.34, 0.23)
        return (WIRE_STYLES["WHITE"][0], -2.17, 0.36, 0.23)

    solder_tin_rgb = (0.52, 0.56, 0.61)
    for is_top, x1, y1, x2, y2, nname in tracks_3d:
        rgb_w, zb, zt, wrad = _net_3d_style(nname, is_top_or_via=is_top)
        zz = zt if is_top else zb
        p1 = (x1 - ox, -(y1 - oy), zz)
        p2 = (x2 - ox, -(y2 - oy), zz)
        shin = 0.70 if (nname.upper() == "GND" and not is_top) else 0.24
        vb_pb.add_segment(p1, p2, wrad, rgb_w, shininess=shin, cap_spheres=True, n_sides=12)

    for vx_w, vy_w, nname in vias_3d:
        rgb_w, zb, zt, wrad = _net_3d_style(nname, is_top_or_via=True)
        vx, vy = vx_w - ox, -(vy_w - oy)
        vb_pb.add_cone_z(vx, vy, 0.0, 0.30, 0.54, 0.22, solder_tin_rgb, specular=(0.80, 0.83, 0.86), shininess=0.70)
        vb_pb.add_cone_z(vx, vy, -PCB_THICK_MM, -PCB_THICK_MM - 0.30, 0.54, 0.22, solder_tin_rgb, specular=(0.80, 0.83, 0.86), shininess=0.70)
        vb_pb.add_segment((vx, vy, zb), (vx, vy, zt), wrad, rgb_w, shininess=0.26, cap_spheres=True, n_sides=12)

    bw = 50.0 if ncols == 18 else 40.0
    bh = 70.0 if nrows == 24 else 60.0
    cx_w = ox + (ncols - 1) * P / 2.0
    cy_w = oy + (nrows - 1) * P / 2.0
    ruler_bar_clr = (0.91, 0.90, 0.86)
    ruler_ink_clr = (0.16, 0.20, 0.26)
    z_bar = -0.80

    y_top_w = (cy_w - bh / 2.0) - 8.5
    y_bot_w = (cy_w + bh / 2.0) + 7.5
    for y_w in (y_top_w, y_bot_w):
        vy_b = -(y_w - oy)
        vb_pb.add_box(cx_w - ox, vy_b, z_bar, bw - 2.0, 3.0, 0.30, ruler_bar_clr, shininess=0.15)
        for ci in range(ncols):
            ch = COL_LETTERS[ci]
            vx_c = ci * P
            draw_vrml_label(vb_pb, ch, vx_c, vy_b, z_bar + 0.18, char_h=1.20, clr=ruler_ink_clr, mirror_x=False)
            draw_vrml_label(vb_pb, ch, vx_c, vy_b, z_bar - 0.18, char_h=1.20, clr=ruler_ink_clr, mirror_x=True)

    x_left_w = (cx_w - bw / 2.0) - (9.5 if ncols == 18 else 6.0)
    x_right_w = (cx_w + bw / 2.0) + (11.5 if ncols == 18 else 6.0)
    for x_w in (x_left_w, x_right_w):
        vx_b = x_w - ox
        vb_pb.add_box(vx_b, -(cy_w - oy), z_bar, 4.2, bh - 6.5, 0.30, ruler_bar_clr, shininess=0.15)
        for r in range(1, nrows + 1):
            vy_r = -((r - 1) * P)
            lbl = f"{r:02d}"
            draw_vrml_label(vb_pb, lbl, vx_b, vy_r, z_bar + 0.18, char_h=1.02, clr=ruler_ink_clr, mirror_x=False)
            draw_vrml_label(vb_pb, lbl, vx_b, vy_r, z_bar - 0.18, char_h=1.02, clr=ruler_ink_clr, mirror_x=True)

    pb_wrl = f"{name}.wrl"
    vb_pb.save(SHAPES_DIR / pb_wrl)
    pb_mod = "\n".join([
        f'(footprint "{name}"',
        '  (version 20241229)',
        '  (generator "cada_kicad11_libgen")',
        '  (generator_version "11.0")',
        '  (layer "F.Cu")',
        f'  (descr "{bw:.0f}x{bh:.0f} mm {ncols}x{nrows} FR4 perfboard 3D HASL & coordinate ruler carrier")',
        '  (attr board_only exclude_from_pos_files exclude_from_bom)',
        '  (property "Reference" "H**" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 0.8 0.8) (thickness 0.12))))',
        f'  (property "Value" "{name}" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 0.8 0.8) (thickness 0.12))))',
        f'  (model "{SHAPES_REL}/{pb_wrl}"',
        '    (offset (xyz 0 0 0))',
        f'    (scale (xyz {VRML_MM_SCALE} {VRML_MM_SCALE} {VRML_MM_SCALE}))',
        '    (rotate (xyz 0 0 0))',
        '  )',
        ')',
    ]) + "\n"
    (PRETTY_DIR / f"{name}.kicad_mod").write_text(pb_mod, encoding="utf-8")

