#!/usr/bin/env python3
"""Native KiCad 11 (kipy + kicad11-cli) Code-to-Schematic & Code-to-PCB generator for CaDA Car.

Run strictly with the KiCad 11 Python venv:
    /home/mfedchyk/opt/kicad-11/venv/bin/python schematics/generate_cada_kicad11.py
"""

from __future__ import annotations

import heapq
import math
import shutil
import sys
from pathlib import Path
from typing import Iterable

from kipy import KiCad, board_types
from kipy.annotation import AnnotationMatchMode, ForwardAnnotationSettings
from kipy.board_types import (
    BoardCircle,
    BoardItem,
    BoardLayer,
    BoardRectangle,
    BoardText,
    Track,
    Via,
)
from kipy.common_types import PageSettings
from kipy.geometry import Angle, Vector2
from kipy.proto.board import board_types_pb2
from kipy.proto.common.types import DocumentType, base_types_pb2
from kipy.proto.schematic.schematic_types_pb2 import (
    SchematicLabelSpinStyle,
    SchematicLineType,
    SchematicSymbolOrientation as SSO,
)
from kipy.schematic_types import (
    Junction,
    LocalLabel,
    NoConnectMarker,
    SchematicLine,
    SchematicSymbolInstance,
)
from kipy.util import from_mm, to_mm
from kipy.util import proto as kipy_proto

# ------------------------------------------------------------------------------
# Register KiCad 11 native Body3D (Extruded 3D Body) unpacking in kipy 0.10.0.dev0
# ------------------------------------------------------------------------------
class _Body3DShim(BoardItem):
    def __init__(self, proto=None):
        self._proto = proto if proto is not None else board_types_pb2.Body3D()


kipy_proto._any_urls["type.googleapis.com/kiapi.board.types.Body3D"] = board_types_pb2.Body3D
board_types._proto_to_object[board_types_pb2.Body3D] = _Body3DShim

# ------------------------------------------------------------------------------
# Paths & Constants
# ------------------------------------------------------------------------------
KICAD11_CLI = "/home/mfedchyk/.local/bin/kicad11-cli"
TEMPLATE_DIR = Path("/home/mfedchyk/opt/kicad-11/AppDir/share/kicad/template")
CONFIG_DIR = Path.home() / ".config" / "kicad" / "11.0"

ROOT = Path(__file__).resolve().parent
LIBS_DIR = ROOT / "libs"
P = 2.54  # 100 mil perfboard hole pitch
COL_LETTERS = "ABCDEFGHIJKLMNOPQR"


def ensure_global_lib_tables() -> None:
    """Guarantee global KiCad 11 sym-lib-table & fp-lib-table are populated."""
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    for table_name in ("sym-lib-table", "fp-lib-table"):
        dst = CONFIG_DIR / table_name
        src = TEMPLATE_DIR / table_name
        if (not dst.is_file() or dst.stat().st_size < 1024) and src.is_file():
            shutil.copy2(src, dst)


def write_project_lib_tables(proj_dir: Path) -> None:
    """Write project-local sym-lib-table & fp-lib-table pointing to ../libs/CadaCar.*."""
    proj_dir.mkdir(parents=True, exist_ok=True)
    (proj_dir / "sym-lib-table").write_text(
        '(sym_lib_table\n'
        '  (version 7)\n'
        '  (lib (name "CadaCar")(type "KiCad")(uri "${KIPRJMOD}/../libs/CadaCar.kicad_sym")(options "")(descr "CaDA Car symbols"))\n'
        ')\n',
        encoding="utf-8",
    )
    (proj_dir / "fp-lib-table").write_text(
        '(fp_lib_table\n'
        '  (version 7)\n'
        '  (lib (name "CadaCar")(type "KiCad")(uri "${KIPRJMOD}/../libs/CadaCar.pretty")(options "")(descr "CaDA Car perfboard footprints"))\n'
        ')\n',
        encoding="utf-8",
    )


def grid_mm(steps_100mil: int) -> float:
    return round(steps_100mil * 2.54, 4)


def pin_sheet_pos(inst: SchematicSymbolInstance, pin_number: str) -> Vector2:
    """Compute exact sheet position (nm Vector2) of a symbol pin on KiCad 11.0.0 kipy (+Y down)."""
    pin = next(p for p in inst.definition.pins if p.number == pin_number)
    lx, ly = pin.position.x, pin.position.y
    ori = inst.transform.orientation

    if ori in (SSO.SSO_0, SSO.SSO_UNKNOWN):
        rx, ry = lx, ly
    elif ori == SSO.SSO_90:
        rx, ry = ly, -lx
    elif ori == SSO.SSO_180:
        rx, ry = -lx, -ly
    elif ori == SSO.SSO_270:
        rx, ry = -ly, lx
    else:
        raise ValueError(f"Unsupported orientation: {ori}")

    if inst.transform.mirror_y:
        rx = -rx
    if inst.transform.mirror_x:
        ry = -ry

    return Vector2.from_xy(inst.position.x + rx, inst.position.y + ry)


def snap_v2(x_mm: float, y_mm: float) -> Vector2:
    """Snap mm coordinates to exact 1.27 mm (50 mil) Eeschema grid."""
    sx = round(round(x_mm / 1.27) * 1.27, 4)
    sy = round(round(y_mm / 1.27) * 1.27, 4)
    return Vector2.from_xy_mm(sx, sy)


# ==============================================================================
# Schematic Builder (strictly on 1.27 / 2.54 mm grid via kipy)
# ==============================================================================
class SchBuilder:
    def __init__(self, kicad: KiCad, sch_path: Path, paper: str = "A3") -> None:
        self.kicad = kicad
        self.sch_path = sch_path
        if sch_path.exists():
            sch_path.unlink()
        kicad.create_document(str(sch_path.resolve()), DocumentType.DOCTYPE_SCHEMATIC)
        kicad.load_all_libraries()
        kicad.wait_for_libraries(timeout_s=60.0)
        self.sch = kicad.get_schematic()
        ps = self.sch.get_page_settings()
        ps.page_size = f"PS_{paper}" if not paper.startswith("PS_") else paper
        self.sch.set_page_settings(ps)
        self._pwr_idx = 1
        self._pending: list = []
        self._pin_cache: dict[str, dict[str, Vector2]] = {}

    def pin(self, inst: SchematicSymbolInstance, pin_num: str) -> Vector2:
        ref = inst.reference
        if ref in self._pin_cache and pin_num in self._pin_cache[ref]:
            return self._pin_cache[ref][pin_num]
        return pin_sheet_pos(inst, pin_num)

    def place(
        self,
        lib_id: str,
        ref: str,
        val: str,
        x_mm: float,
        y_mm: float,
        *,
        fp: str = "",
        ori: int = SSO.SSO_0,
        exclude_from_board: bool = False,
    ) -> SchematicSymbolInstance:
        pos = snap_v2(x_mm, y_mm)
        inst = self.sch.place_symbol_from_library(lib_id, pos, orientation=ori, reference=ref)
        # Cache pin sheet positions BEFORE clearing definition (prevents KiCad 11.0.0 lib_id cloning on update_items!)
        self._pin_cache[ref] = {p.number: pin_sheet_pos(inst, p.number) for p in inst.definition.pins}
        inst.value = val
        if fp:
            inst.footprint_field.text.value = fp
        if exclude_from_board:
            inst.attributes.exclude_from_board = True
            inst.attributes.exclude_from_bill_of_materials = True
        inst.proto.ClearField("definition")
        self.sch.update_items([inst])
        return inst

    def place_power(self, lib_id: str, pos: Vector2, ori: int = SSO.SSO_0) -> SchematicSymbolInstance:
        ref = f"#PWR{self._pwr_idx:03d}" if "PWR_FLAG" not in lib_id else f"#FLG{self._pwr_idx:03d}"
        self._pwr_idx += 1
        return self.sch.place_symbol_from_library(lib_id, pos, orientation=ori, reference=ref)

    def wire(self, p1: Vector2, p2: Vector2) -> None:
        if p1.x == p2.x and p1.y == p2.y:
            return
        w = SchematicLine()
        w.type = SchematicLineType.SLT_WIRE
        w.start = p1
        w.end = p2
        self._pending.append(w)

    def wire_chain(self, pts: list[Vector2]) -> None:
        for a, b in zip(pts, pts[1:]):
            self.wire(a, b)

    def junction(self, pos: Vector2) -> None:
        j = Junction()
        j.position = pos
        self._pending.append(j)

    def label(self, name: str, pos: Vector2, spin: int = SchematicLabelSpinStyle.SLSS_LEFT) -> None:
        lbl = LocalLabel()
        lbl.text.value = name
        lbl.position = pos
        lbl.spin_style = spin
        self._pending.append(lbl)

    def stub_label(
        self,
        inst: SchematicSymbolInstance,
        pin_num: str,
        net_name: str,
        dx_mm: float = 5.08,
        dy_mm: float = 0.0,
    ) -> Vector2:
        p0 = self.pin(inst, pin_num)
        p1 = Vector2.from_xy(p0.x + from_mm(dx_mm), p0.y + from_mm(dy_mm))
        self.wire(p0, p1)
        spin = SchematicLabelSpinStyle.SLSS_RIGHT if dx_mm < 0 else SchematicLabelSpinStyle.SLSS_LEFT
        self.label(net_name, p1, spin=spin)
        return p1

    def stub_gnd(self, inst: SchematicSymbolInstance, pin_num: str, dx_mm: float = 0.0, dy_mm: float = 5.08) -> Vector2:
        p0 = self.pin(inst, pin_num)
        pts = [p0]
        if dx_mm != 0.0:
            pm = Vector2.from_xy(p0.x + from_mm(dx_mm), p0.y)
            pts.append(pm)
        else:
            pm = p0
        p1 = Vector2.from_xy(pm.x, pm.y + from_mm(dy_mm))
        pts.append(p1)
        self.wire_chain(pts)
        self.place_power("power:GND", p1)
        return p1

    def stub_power(self, inst: SchematicSymbolInstance, pin_num: str, pwr_sym: str, dx_mm: float = 0.0, dy_mm: float = -5.08) -> Vector2:
        p0 = self.pin(inst, pin_num)
        pts = [p0]
        if dx_mm != 0.0:
            pm = Vector2.from_xy(p0.x + from_mm(dx_mm), p0.y)
            pts.append(pm)
        else:
            pm = p0
        p1 = Vector2.from_xy(pm.x, pm.y + from_mm(dy_mm))
        pts.append(p1)
        self.wire_chain(pts)
        self.place_power(pwr_sym, p1)
        return p1

    def add_mounting_holes(self, x_mm: float, y_mm: float, count: int = 4) -> None:
        for i in range(count):
            self.place(
                "Mechanical:MountingHole",
                f"H{i + 1}",
                "M2.5",
                x_mm + i * 7.62,
                y_mm,
                fp="CadaCar:MountingHole_M2.5_FR4",
            )

    def nc(self, pos: Vector2) -> None:
        m = NoConnectMarker()
        m.position = pos
        self._pending.append(m)

    def finish(self) -> None:
        if self._pending:
            self.sch.create_items(self._pending)
            self._pending.clear()
        self.sch.save()


# ==============================================================================
# Perfboard 2.54 mm PCB Builder + 2-Layer Orthogonal A* Jumper Router
# ==============================================================================
class PerfboardBuilder:
    """Build a 2.54 mm FR4 perfboard PCB synchronized from schematic via Forward Annotation."""

    def __init__(self, kicad: KiCad, sch_builder: SchBuilder, pcb_path: Path, ncols: int, nrows: int) -> None:
        self.kicad = kicad
        self.sch = sch_builder.sch
        self.pcb_path = pcb_path
        self.ncols = ncols
        self.nrows = nrows
        self.col_a_x = 5.08
        self.row_1_y = 7.62

        # Exact board outline (50x70 mm for 18x24, 40x60 mm for 14x20)
        if ncols == 18 and nrows == 24:
            self.bw, self.bh = 50.0, 70.0
        elif ncols == 14 and nrows == 20:
            self.bw, self.bh = 40.0, 60.0
        else:
            self.bw, self.bh = (ncols + 2) * P, (nrows + 4) * P

        cx = self.col_a_x + (ncols - 1) * P / 2.0
        cy = self.row_1_y + (nrows - 1) * P / 2.0
        self.x_min = round(cx - self.bw / 2.0, 3)
        self.x_max = round(cx + self.bw / 2.0, 3)
        self.y_min = round(cy - self.bh / 2.0, 3)
        self.y_max = round(cy + self.bh / 2.0, 3)

        if pcb_path.exists():
            pcb_path.unlink()
        kicad.create_document(str(pcb_path.resolve()), DocumentType.DOCTYPE_PCB)
        kicad.load_all_libraries()
        kicad.wait_for_libraries(timeout_s=60.0)
        self.board = kicad.get_board()

        # Forward Annotation from schematic (AMM_UUID)
        fwd = ForwardAnnotationSettings()
        fwd.match_mode = AnnotationMatchMode.AMM_UUID
        fwd.update_footprints = True
        fwd.update_fields = True
        fwd.delete_extra_footprints = True
        res = kicad.update_board_from_schematic(fwd, board=self.board.document, schematic=self.sch.document)
        if res.error_count > 0:
            raise RuntimeError(f"Forward annotation failed for {pcb_path.name}:\n{res.report}")

        # Draw board outline & coordinate silkscreen on both sides
        self._draw_outline_and_grid_labels()

    def hole_xy(self, row: int, col: str) -> tuple[float, float]:
        ci = COL_LETTERS.index(col)
        return (round(self.col_a_x + ci * P, 4), round(self.row_1_y + (row - 1) * P, 4))

    def hole_v2(self, row: int, col: str) -> Vector2:
        x, y = self.hole_xy(row, col)
        return Vector2.from_xy_mm(x, y)

    def _make_text(self, txt: str, x_mm: float, y_mm: float, layer: int, size_mm: float = 0.85, mirrored: bool = False) -> BoardText:
        t = BoardText()
        t.value = txt
        t.position = Vector2.from_xy_mm(x_mm, y_mm)
        t.layer = layer
        t.attributes.size = Vector2.from_xy_mm(size_mm, size_mm)
        t.attributes.stroke_width = from_mm(0.14)
        t.attributes.mirrored = mirrored
        return t

    def _draw_outline_and_grid_labels(self) -> None:
        items: list = []
        rect = BoardRectangle()
        rect.top_left = Vector2.from_xy_mm(self.x_min, self.y_min)
        rect.bottom_right = Vector2.from_xy_mm(self.x_max, self.y_max)
        rect.layer = BoardLayer.BL_Edge_Cuts
        rect.attributes.stroke.width = from_mm(0.15)
        items.append(rect)

        # Column letters A..R / A..N & row numbers 01..24 placed cleanly OUTSIDE Edge.Cuts on F.Fab & B.Fab
        # so edge-mounted terminal blocks (J1/J2/J3/XS1/XS2) and IDC headers (XP1/XP2) never obscure coordinates!
        last_col = COL_LETTERS[self.ncols - 1]
        y_top_lbl = self.y_min - 1.35
        y_bot_lbl = self.y_max + 1.35
        for ci in range(self.ncols):
            ch = COL_LETTERS[ci]
            x = self.col_a_x + ci * P
            items.append(self._make_text(ch, x, y_top_lbl, BoardLayer.BL_F_Fab, 1.05, mirrored=False))
            items.append(self._make_text(ch, x, y_bot_lbl, BoardLayer.BL_F_Fab, 1.05, mirrored=False))
            items.append(self._make_text(ch, x, y_top_lbl, BoardLayer.BL_B_Fab, 1.05, mirrored=True))
            items.append(self._make_text(ch, x, y_bot_lbl, BoardLayer.BL_B_Fab, 1.05, mirrored=True))

        x_l_lbl = self.x_min - 1.55
        x_r_lbl = self.x_max + 1.55
        for r in range(1, self.nrows + 1):
            y = self.row_1_y + (r - 1) * P
            lbl = f"{r:02d}"
            items.append(self._make_text(lbl, x_l_lbl, y, BoardLayer.BL_F_Fab, 1.00, mirrored=False))
            items.append(self._make_text(lbl, x_r_lbl, y, BoardLayer.BL_F_Fab, 1.00, mirrored=False))
            items.append(self._make_text(lbl, x_l_lbl, y, BoardLayer.BL_B_Fab, 1.00, mirrored=True))
            items.append(self._make_text(lbl, x_r_lbl, y, BoardLayer.BL_B_Fab, 1.00, mirrored=True))

        # Full 2.54 mm FR4 perfboard hole matrix on both F.Fab and B.Fab so every (row, col) hole is visually anchored
        for ci in range(self.ncols):
            hx = self.col_a_x + ci * P
            for r in range(1, self.nrows + 1):
                hy = self.row_1_y + (r - 1) * P
                for lyr in (BoardLayer.BL_F_Fab, BoardLayer.BL_B_Fab):
                    c = BoardCircle()
                    c.center = Vector2.from_xy_mm(hx, hy)
                    c.radius_point = Vector2.from_xy_mm(hx + 0.38, hy)
                    c.layer = lyr
                    c.attributes.stroke.width = from_mm(0.05)
                    items.append(c)

        # Clear side & front/rear orientation banners placed safely beyond XP2/XP2_IN shrouded header overhangs
        xc = (self.x_min + self.x_max) / 2.0
        items.append(self._make_text(f"TOP (A -> {last_col})  |  FRONT", xc, self.y_min - 5.8, BoardLayer.BL_F_Fab, 1.40, mirrored=False))
        items.append(self._make_text(f"BOTTOM MIRRORED ({last_col} -> A)  |  FRONT", xc, self.y_min - 5.8, BoardLayer.BL_B_Fab, 1.35, mirrored=True))
        items.append(self._make_text("REAR", xc, self.y_max + 5.8, BoardLayer.BL_F_Fab, 1.30, mirrored=False))
        items.append(self._make_text("REAR", xc, self.y_max + 5.8, BoardLayer.BL_B_Fab, 1.30, mirrored=True))

        self.board.create_items(items)

    def place_footprints(
        self,
        placements: dict[str, tuple[int, str, float, bool]],
        *,
        hide_silk_refs: bool = False,
    ) -> None:
        """Place footprints at exact (row, col, angle_deg, flip_to_bottom) plus 4 corner M2.5 holes H1..H4."""
        fps = {fp.reference_field.text.value: fp for fp in self.board.get_footprints()}

        # Auto-place corner mounting holes H1..H4
        corners = [
            (self.x_min + 2.2, self.y_min + 2.2),
            (self.x_max - 2.2, self.y_min + 2.2),
            (self.x_min + 2.2, self.y_max - 2.2),
            (self.x_max - 2.2, self.y_max - 2.2),
        ]
        to_update = []
        to_flip = []
        for idx, (cx, cy) in enumerate(corners, start=1):
            href = f"H{idx}"
            if href in fps:
                fp = fps[href]
                fp.position = Vector2.from_xy_mm(cx, cy)
                fp.reference_field.visible = False
                fp.value_field.visible = False
                to_update.append(fp)

        for ref, (row, col, ang_deg, flip_bot) in placements.items():
            if ref not in fps:
                raise KeyError(f"Footprint {ref!r} not found on board! Available: {sorted(fps.keys())}")
            fp = fps[ref]
            fp.position = self.hole_v2(row, col)
            fp.orientation = Angle.from_degrees(ang_deg)
            if hide_silk_refs:
                # Move Reference to F.Fab so dense perfboard silkscreen stays DRC-clean
                fp.reference_field.layer = BoardLayer.BL_F_Fab
            to_update.append(fp)
            if flip_bot:
                to_flip.append(fp)

        if to_update:
            self.board.update_items(to_update)
        for fp in to_flip:
            self.board.flip_items(fp)

    def route_all_nets(
        self,
        *,
        manual_segments: list[tuple[str, int, float, list[tuple[float, float]]]] | None = None,
        power_nets: set[str] | None = None,
    ) -> None:
        """Route manual power buses + 2-layer orthogonal A* jumper router for 0 unrouted nets & 0 DRC violations."""
        power_nets = power_nets or {"GND", "V_SYS", "+BAT", "+5V_LOGIC", "+5V_CAM"}

        # Refresh footprints and pad positions after placement/flip
        fps = self.board.get_footprints()
        net_objs: dict[str, object] = {}
        pads_by_net: dict[str, list[tuple[float, float, object]]] = {}
        all_pads: list[tuple[float, float, str, float]] = []  # (x, y, net_name, radius_mm)

        for fp in fps:
            for pad in fp.definition.pads:
                px = to_mm(pad.position.x)
                py = to_mm(pad.position.y)
                nname = pad.net.name if pad.net else ""
                # Account for rectangular pad diagonal corner (sqrt(2)/2) so vias never violate 0.20 mm DRC clearance!
                if pad.padstack.copper_layers:
                    cl = pad.padstack.copper_layers[0]
                    sx, sy = to_mm(cl.size.x), to_mm(cl.size.y)
                    is_rect = (cl.shape == board_types.PadStackShape.PSS_RECTANGLE)
                    rad = math.hypot(sx, sy) / 2.0 if is_rect else max(sx, sy) / 2.0
                else:
                    rad = 0.9
                all_pads.append((px, py, nname, rad))
                if nname:
                    net_objs[nname] = pad.net
                    pads_by_net.setdefault(nname, []).append((px, py, pad))

        # Grid aligned EXACTLY to 2.54 mm hole pitch (STEP = P/8 = 0.3175 mm = 12.5 mil -> 4 parallel tracks per 2.54 mm!)
        STEP = P / 8.0
        gx0 = self.col_a_x - 8 * STEP   # 2.54 mm
        gy0 = self.row_1_y - 14 * STEP  # 3.175 mm
        nx = int(math.floor((self.x_max - 0.70 - gx0) / STEP)) + 1
        ny = int(math.floor((self.y_max - 0.70 - gy0) / STEP)) + 1

        def to_grid(x_mm: float, y_mm: float) -> tuple[int, int]:
            return (int(round((x_mm - gx0) / STEP)), int(round((y_mm - gy0) / STEP)))

        def to_mm_pt(gx: int, gy: int) -> tuple[float, float]:
            return (round(gx0 + gx * STEP, 4), round(gy0 + gy * STEP, 4))

        # Occupied grid cells per layer (0=B.Cu, 1=F.Cu): maps (layer, gx, gy) -> net_name
        occ: dict[tuple[int, int, int], str] = {}
        via_occ: dict[tuple[int, int], str] = {}

        # Block corner mounting holes (non-plated 2.7 mm drills) on BOTH layers
        corners = [
            (self.x_min + 2.2, self.y_min + 2.2),
            (self.x_max - 2.2, self.y_min + 2.2),
            (self.x_min + 2.2, self.y_max - 2.2),
            (self.x_max - 2.2, self.y_max - 2.2),
        ]
        for cx, cy in corners:
            cgx, cgy = to_grid(cx, cy)
            for dx in range(-4, 5):
                for dy in range(-4, 5):
                    if math.hypot(dx * STEP, dy * STEP) <= 2.2:
                        occ[(0, cgx + dx, cgy + dy)] = "__HOLE__"
                        occ[(1, cgx + dx, cgy + dy)] = "__HOLE__"
                        via_occ[(cgx + dx, cgy + dy)] = "__HOLE__"

        # Build pad keepout lookup: between 2.54 mm pads (rad ~0.82 mm), midpoint is 1.27 mm -> r_trk = rad + 0.34 (~1.16 mm < 1.27 mm!)
        pad_block: dict[tuple[int, int], set[str]] = {}
        pad_near: dict[tuple[int, int], set[str]] = {}
        via_pad_block: dict[tuple[int, int], set[str]] = {}
        for px, py, nname, rad in all_pads:
            pgx, pgy = to_grid(px, py)
            r_trk = rad + 0.35  # safe for 0.22..0.35 mm track + >=0.20 mm DRC clearance
            r_near = rad + 0.70
            r_via = rad + 0.68  # safe for 0.80 mm via (r=0.40) + >=0.20 mm DRC clearance
            rm = int(math.ceil(r_via / STEP))
            tag = nname if nname else "__UNCONN_PAD__"
            for dx in range(-rm, rm + 1):
                for dy in range(-rm, rm + 1):
                    gx, gy = pgx + dx, pgy + dy
                    if 0 <= gx < nx and 0 <= gy < ny:
                        d = math.hypot(gx0 + gx * STEP - px, gy0 + gy * STEP - py)
                        if d <= r_trk:
                            pad_block.setdefault((gx, gy), set()).add(tag)
                        if d <= r_near:
                            pad_near.setdefault((gx, gy), set()).add(tag)
                        if d <= r_via:
                            via_pad_block.setdefault((gx, gy), set()).add(tag)

        created_items: list = []

        def mark_segment(layer_idx: int, x1: float, y1: float, x2: float, y2: float, net_name: str, w_mm: float) -> None:
            dist = math.hypot(x2 - x1, y2 - y1)
            steps = max(1, int(math.ceil(dist / (STEP * 0.4))))
            # With STEP=0.3175 mm: buf = w/2 + 0.42 guarantees >= 0.22 mm clearance even between 0.35 mm & 0.22 mm tracks!
            buf_mm = w_mm / 2.0 + 0.34
            r_buf = int(math.ceil(buf_mm / STEP))
            for s in range(steps + 1):
                t = s / steps
                mx = x1 + (x2 - x1) * t
                my = y1 + (y2 - y1) * t
                cgx, cgy = to_grid(mx, my)
                for dx in range(-r_buf, r_buf + 1):
                    for dy in range(-r_buf, r_buf + 1):
                        if math.hypot(dx * STEP, dy * STEP) <= buf_mm:
                            key = (layer_idx, cgx + dx, cgy + dy)
                            if key not in occ:
                                occ[key] = net_name

        # 1. Place any explicit manual backbone segments first (e.g., Star GND bus bar on B.Cu)
        if manual_segments:
            for nname, layer_enum, w_mm, pts in manual_segments:
                if nname not in net_objs:
                    continue
                lidx = 0 if layer_enum == BoardLayer.BL_B_Cu else 1
                for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
                    trk = Track()
                    trk.layer = layer_enum
                    trk.width = from_mm(w_mm)
                    trk.start = Vector2.from_xy_mm(x1, y1)
                    trk.end = Vector2.from_xy_mm(x2, y2)
                    trk.net = net_objs[nname]
                    created_items.append(trk)
                    mark_segment(lidx, x1, y1, x2, y2, nname, w_mm)

        # Route short 2-pin point-to-point signals FIRST (clean fanout from XP1/ESP32), then multi-pin buses/power nets!
        # With automatic rip-up-and-prioritize retry (up to 6 passes) so dense 2x8 headers never get boxed in!
        ordered_nets = sorted(
            [n for n, plist in pads_by_net.items() if len(plist) >= 2],
            key=lambda n: (1 if n in power_nets else 0, len(pads_by_net[n]), n),
        )

        def can_step(lidx: int, gx: int, gy: int, net_name: str, goal_set: set[tuple[int, int]], start_pt: tuple[int, int]) -> bool:
            if not (0 <= gx < nx and 0 <= gy < ny):
                return False
            owner = occ.get((lidx, gx, gy))
            if owner is not None and owner != net_name:
                return False
            if (gx, gy) == start_pt or (gx, gy) in goal_set:
                return True
            pblock = pad_block.get((gx, gy))
            if pblock and any(t != net_name for t in pblock):
                return False
            return True

        def can_via(gx: int, gy: int, net_name: str) -> bool:
            vx, vy = to_mm_pt(gx, gy)
            if not (self.x_min + 1.15 <= vx <= self.x_max - 1.15 and self.y_min + 1.15 <= vy <= self.y_max - 1.15):
                return False
            vo = via_occ.get((gx, gy))
            if vo is not None and vo != net_name:
                return False
            vp = via_pad_block.get((gx, gy))
            if vp and any(t != net_name for t in vp):
                return False
            for dx in range(-2, 3):
                for dy in range(-2, 3):
                    if dx * dx + dy * dy > 5:
                        continue
                    for li in (0, 1):
                        o = occ.get((li, gx + dx, gy + dy))
                        if o is not None and o != net_name:
                            return False
            return True

        def astar_route(
            start_xy: tuple[float, float],
            target_states: set[tuple[int, int, int]],
            target_xys: list[tuple[float, float]],
            net_name: str,
            w_mm: float,
        ) -> list[tuple[int, int, int]]:
            sgx, sgy = to_grid(*start_xy)
            target_xy_cells = {(gx, gy) for _, gx, gy in target_states}
            t_list = list(target_xy_cells)

            def h(gx: int, gy: int) -> float:
                return min(abs(gx - tx) + abs(gy - ty) for tx, ty in t_list)

            pq: list[tuple[float, float, int, int, int, int]] = []
            best: dict[tuple[int, int, int], float] = {}
            parent: dict[tuple[int, int, int], tuple[int, int, int] | None] = {}

            for init_l, init_cost in ((0, 0.0), (1, 1.5)):
                st = (init_l, sgx, sgy)
                best[st] = init_cost
                parent[st] = None
                heapq.heappush(pq, (init_cost + h(sgx, sgy), init_cost, init_l, sgx, sgy, -1))

            dirs = [(1, 0, 0, 1.0), (-1, 0, 1, 1.0), (0, 1, 2, 1.0), (0, -1, 3, 1.0)]
            found_state = None
            expansions = 0
            while pq and expansions < 320000:
                f, g, lidx, gx, gy, pdir = heapq.heappop(pq)
                if g > best.get((lidx, gx, gy), 1e18) + 1e-9:
                    continue
                if (lidx, gx, gy) in target_states:
                    found_state = (lidx, gx, gy)
                    break
                expansions += 1

                for dx, dy, did, base_c in dirs:
                    ngx, ngy = gx + dx, gy + dy
                    if not can_step(lidx, ngx, ngy, net_name, target_xy_cells, (sgx, sgy)):
                        continue
                    hv_pen = (0.45 if dx != 0 else 0.0) if lidx == 0 else (0.45 if dy != 0 else 0.0)
                    step_cost = base_c + hv_pen + (0.20 if (pdir != -1 and pdir != did) else 0.0)
                    pn = pad_near.get((ngx, ngy))
                    if pn and any(t != net_name for t in pn):
                        step_cost += 4.5
                    if occ.get((lidx, ngx, ngy)) == net_name:
                        step_cost *= 0.35
                    ng = g + step_cost
                    nst = (lidx, ngx, ngy)
                    if ng < best.get(nst, 1e18):
                        best[nst] = ng
                        parent[nst] = (lidx, gx, gy)
                        heapq.heappush(pq, (ng + h(ngx, ngy), ng, lidx, ngx, ngy, did))

                other_l = 1 - lidx
                if (gx, gy) != (sgx, sgy) and can_via(gx, gy, net_name):
                    ng = g + 5.5
                    nst = (other_l, gx, gy)
                    if ng < best.get(nst, 1e18):
                        best[nst] = ng
                        parent[nst] = (lidx, gx, gy)
                        heapq.heappush(pq, (ng + h(gx, gy), ng, other_l, gx, gy, -1))

            if found_state is None:
                raise RuntimeError(f"Failed to route net {net_name!r} from {start_xy} to {target_xys[0]}")

            path: list[tuple[int, int, int]] = []
            cur: tuple[int, int, int] | None = found_state
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            path.reverse()
            return path

        manual_states: dict[str, set[tuple[int, int, int]]] = {}
        if manual_segments:
            for nname, layer_enum, w_mm, pts in manual_segments:
                lidx = 0 if layer_enum == BoardLayer.BL_B_Cu else 1
                st_set = manual_states.setdefault(nname, set())
                for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
                    dist = math.hypot(x2 - x1, y2 - y1)
                    steps = max(1, int(math.ceil(dist / STEP)))
                    for s in range(steps + 1):
                        t = s / steps
                        gx, gy = to_grid(x1 + (x2 - x1) * t, y1 + (y2 - y1) * t)
                        st_set.add((lidx, gx, gy))

        base_occ = dict(occ)
        base_via_occ = dict(via_occ)
        base_created = list(created_items)

        for attempt in range(8):
            occ.clear()
            occ.update(base_occ)
            via_occ.clear()
            via_occ.update(base_via_occ)
            created_items = list(base_created)
            failed_net: str | None = None

            for nname in ordered_nets:
                w_mm = 0.35 if nname in power_nets else 0.22
                pts = [(px, py) for px, py, _ in pads_by_net[nname]]
                uniq_pts: list[tuple[float, float]] = []
                for p in pts:
                    if not any(math.hypot(p[0] - q[0], p[1] - q[1]) < 0.05 for q in uniq_pts):
                        uniq_pts.append(p)
                if len(uniq_pts) < 2:
                    continue

                if nname in manual_states and manual_states[nname]:
                    connected = [to_mm_pt(gx, gy) for _, gx, gy in manual_states[nname]]
                    connected_states: set[tuple[int, int, int]] = set(manual_states[nname])
                    remaining = list(uniq_pts)
                else:
                    connected = [uniq_pts[0]]
                    g0x, g0y = to_grid(*uniq_pts[0])
                    connected_states = {(0, g0x, g0y), (1, g0x, g0y)}
                    remaining = uniq_pts[1:]

                try:
                    while remaining:
                        best_i = min(
                            range(len(remaining)),
                            key=lambda i: min(math.hypot(remaining[i][0] - c[0], remaining[i][1] - c[1]) for c in connected),
                        )
                        src = remaining.pop(best_i)
                        path = astar_route(src, connected_states, connected, nname, w_mm)

                        first_l, fgx, fgy = path[0]
                        fx, fy = to_mm_pt(fgx, fgy)
                        if math.hypot(src[0] - fx, src[1] - fy) > 0.01:
                            trk = Track()
                            trk.layer = BoardLayer.BL_B_Cu if first_l == 0 else BoardLayer.BL_F_Cu
                            trk.width = from_mm(w_mm)
                            trk.start = Vector2.from_xy_mm(src[0], src[1])
                            trk.end = Vector2.from_xy_mm(fx, fy)
                            trk.net = net_objs[nname]
                            created_items.append(trk)

                        run_start = path[0]
                        for idx in range(1, len(path)):
                            prev_l, pgx, pgy = path[idx - 1]
                            cur_l, cgx, cgy = path[idx]
                            if cur_l != prev_l:
                                if run_start != path[idx - 1]:
                                    rl, rgx, rgy = run_start
                                    sx, sy = to_mm_pt(rgx, rgy)
                                    ex, ey = to_mm_pt(pgx, pgy)
                                    trk = Track()
                                    trk.layer = BoardLayer.BL_B_Cu if rl == 0 else BoardLayer.BL_F_Cu
                                    trk.width = from_mm(w_mm)
                                    trk.start = Vector2.from_xy_mm(sx, sy)
                                    trk.end = Vector2.from_xy_mm(ex, ey)
                                    trk.net = net_objs[nname]
                                    created_items.append(trk)
                                    mark_segment(rl, sx, sy, ex, ey, nname, w_mm)
                                vx, vy = to_mm_pt(cgx, cgy)
                                via = Via()
                                via.position = Vector2.from_xy_mm(vx, vy)
                                via.diameter = from_mm(0.80)
                                via.drill_diameter = from_mm(0.40)
                                via.net = net_objs[nname]
                                created_items.append(via)
                                for dx in range(-3, 4):
                                    for dy in range(-3, 4):
                                        if math.hypot(dx * STEP, dy * STEP) <= 0.85:
                                            via_occ[(cgx + dx, cgy + dy)] = nname
                                            occ[(0, cgx + dx, cgy + dy)] = nname
                                            occ[(1, cgx + dx, cgy + dy)] = nname
                                run_start = path[idx]
                            else:
                                rl, rgx, rgy = run_start
                                if run_start != path[idx - 1]:
                                    pvx, pvy = pgx - rgx, pgy - rgy
                                    cvx, cvy = cgx - pgx, cgy - pgy
                                    if pvx * cvy != pvy * cvx or (pvx * cvx + pvy * cvy) < 0:
                                        sx, sy = to_mm_pt(rgx, rgy)
                                        ex, ey = to_mm_pt(pgx, pgy)
                                        trk = Track()
                                        trk.layer = BoardLayer.BL_B_Cu if rl == 0 else BoardLayer.BL_F_Cu
                                        trk.width = from_mm(w_mm)
                                        trk.start = Vector2.from_xy_mm(sx, sy)
                                        trk.end = Vector2.from_xy_mm(ex, ey)
                                        trk.net = net_objs[nname]
                                        created_items.append(trk)
                                        mark_segment(rl, sx, sy, ex, ey, nname, w_mm)
                                        run_start = path[idx - 1]

                        rl, rgx, rgy = run_start
                        el, egx, egy = path[-1]
                        if (rgx, rgy) != (egx, egy):
                            sx, sy = to_mm_pt(rgx, rgy)
                            ex, ey = to_mm_pt(egx, egy)
                            trk = Track()
                            trk.layer = BoardLayer.BL_B_Cu if rl == 0 else BoardLayer.BL_F_Cu
                            trk.width = from_mm(w_mm)
                            trk.start = Vector2.from_xy_mm(sx, sy)
                            trk.end = Vector2.from_xy_mm(ex, ey)
                            trk.net = net_objs[nname]
                            created_items.append(trk)
                            mark_segment(rl, sx, sy, ex, ey, nname, w_mm)

                        ex, ey = to_mm_pt(egx, egy)
                        for cx, cy in connected:
                            if to_grid(cx, cy) == (egx, egy) and math.hypot(cx - ex, cy - ey) > 0.01:
                                trk = Track()
                                trk.layer = BoardLayer.BL_B_Cu if el == 0 else BoardLayer.BL_F_Cu
                                trk.width = from_mm(w_mm)
                                trk.start = Vector2.from_xy_mm(ex, ey)
                                trk.end = Vector2.from_xy_mm(cx, cy)
                                trk.net = net_objs[nname]
                                created_items.append(trk)
                                break

                        connected.append(src)
                        sgx, sgy = to_grid(*src)
                        connected_states.add((0, sgx, sgy))
                        connected_states.add((1, sgx, sgy))
                        for lidx, gx, gy in path:
                            connected_states.add((lidx, gx, gy))
                except RuntimeError:
                    failed_net = nname
                    break

            if failed_net is None:
                break
            ordered_nets.remove(failed_net)
            ordered_nets.insert(0, failed_net)
        else:
            raise RuntimeError(f"Failed to route {self.pcb_path.name} after rip-up retries (last failed: {failed_net})")

        if created_items:
            self.board.create_items(created_items)
        self.board.save()


# ==============================================================================
# Project 1: Floor 1 — Power, Charging, INA226 & Dual MX1508 Drives (50x70 mm)
# ==============================================================================
def gen_floor1_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "floor1-power-drives"
    write_project_lib_tables(proj_dir)
    stem = "cada-floor1-power-drives-schematic"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(kicad, sch_path, paper="A3")

    # Off-board chassis components (GB1 battery, SA1 switch)
    gb1 = sb.place("Device:Battery", "GB1", "3S Ni-MH 3,6 V", 38.10, 106.68, exclude_from_board=True)
    p_gb_gnd = sb.stub_gnd(gb1, "2", dy_mm=7.62)
    sb.place_power("power:PWR_FLAG", p_gb_gnd)

    sa1 = sb.place("Switch:SW_SPDT", "SA1", "SA1 ON/OFF", 55.88, 91.44, exclude_from_board=True)
    p_gb_pos = sb.pin(gb1, "1")
    p_sa_com = sb.pin(sa1, "2")
    sb.wire_chain([p_gb_pos, Vector2.from_xy(p_gb_pos.x, p_sa_com.y), p_sa_com])
    sb.label("BAT_RAW", Vector2.from_xy(p_gb_pos.x + from_mm(2.54), p_sa_com.y))

    # On-board 3-pin J1 / J_BAT (DG301-5.0-3P12 on right edge 19Q..23R: 1=+BAT, 2=GND1, 3=GND2 bridged!)
    j_bat = sb.place("CadaCar:Conn_3Pin_Bat", "J1", "J_BAT DG301-5.0-3P12", 55.88, 121.92, fp="CadaCar:DG301_5.0_3P_Right")
    sb.stub_label(j_bat, "1", "+BAT", dx_mm=5.08)
    p_g1 = sb.pin(j_bat, "2")
    p_g2 = sb.pin(j_bat, "3")
    gx = p_g1.x + from_mm(5.08)
    sb.wire_chain([p_g1, Vector2.from_xy(gx, p_g1.y), Vector2.from_xy(gx, p_g2.y), p_g2])
    sb.junction(Vector2.from_xy(gx, p_g2.y))
    p_g_bot = Vector2.from_xy(gx, p_g2.y + from_mm(7.62))
    sb.wire(Vector2.from_xy(gx, p_g2.y), p_g_bot)
    sb.place_power("power:GND", p_g_bot)

    # XS1 (J_CHG rear edge 23I..24J)
    xs1 = sb.place("CadaCar:Conn_2Pin_R", "XS1", "J_CHG (3,6 V)", 55.88, 144.78, fp="CadaCar:DC308_2.54_2P_Rear")
    p_sa_off = sb.pin(sa1, "3")
    p_xs1_p = sb.pin(xs1, "1")
    sb.wire_chain([p_sa_off, Vector2.from_xy(p_xs1_p.x + from_mm(7.62), p_sa_off.y),
                   Vector2.from_xy(p_xs1_p.x + from_mm(7.62), p_xs1_p.y), p_xs1_p])
    sb.stub_gnd(xs1, "2", dx_mm=5.08, dy_mm=5.08)

    # U1: INA226 (0x41)
    u1 = sb.place("CadaCar:INA226_0x41", "U1", "INA226 (0x41)", 104.14, 96.52, fp="CadaCar:INA226_Compact_6x4")
    p_sa_on = sb.pin(sa1, "1")
    p_u1_inp = sb.pin(u1, "1")
    p_u1_vbus = sb.pin(u1, "2")
    j_x = p_u1_inp.x - from_mm(5.08)
    sb.wire_chain([p_sa_on, Vector2.from_xy(j_x, p_sa_on.y), Vector2.from_xy(j_x, p_u1_inp.y), p_u1_inp])
    sb.junction(Vector2.from_xy(j_x, p_u1_inp.y))
    sb.wire_chain([Vector2.from_xy(j_x, p_u1_inp.y), Vector2.from_xy(j_x, p_u1_vbus.y), p_u1_vbus])
    sb.label("+BAT", Vector2.from_xy(j_x - from_mm(5.08), p_sa_on.y))
    sb.stub_power(u1, "3", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_gnd(u1, "4", dx_mm=-5.08, dy_mm=7.62)
    sb.stub_label(u1, "6", "I2C_SDA", dx_mm=7.62)
    sb.stub_label(u1, "7", "I2C_SCL", dx_mm=7.62)
    sb.stub_label(u1, "8", "INA_ALERT", dx_mm=7.62)

    p_u1_inm = sb.pin(u1, "5")
    vsys_x = p_u1_inm.x + from_mm(15.24)
    p_vsys = Vector2.from_xy(vsys_x, p_u1_inm.y)
    sb.wire(p_u1_inm, p_vsys)
    sb.junction(p_vsys)
    sb.place_power("power:PWR_FLAG", p_vsys)
    p_vsys_end = Vector2.from_xy(vsys_x + from_mm(7.62), p_u1_inm.y)
    sb.wire(p_vsys, p_vsys_end)
    sb.label("V_SYS", p_vsys_end)
    tp1 = sb.place("Connector:TestPoint", "TP1", "TP1_VSYS", to_mm(p_u1_inm.x) + 7.62, to_mm(p_u1_inm.y) - 5.08, fp="CadaCar:TestPoint_1P_2.54")
    p_tp1 = sb.pin(tp1, "1")
    sb.wire(p_tp1, Vector2.from_xy(p_tp1.x, p_u1_inm.y))
    sb.junction(Vector2.from_xy(p_tp1.x, p_u1_inm.y))

    # XS2 (J_WPT) -> VD1 (1N5819) -> R1 (3.33 Ohm) -> V_SYS
    xs2 = sb.place("CadaCar:Conn_2Pin_R", "XS2", "J_WPT (5 V)", 55.88, 60.96, fp="CadaCar:DT166_5.0_2P_Rear_WPT")
    sb.stub_gnd(xs2, "2", dx_mm=5.08, dy_mm=5.08)
    vd1 = sb.place("Device:D_Schottky", "VD1", "1N5819", 83.82, 58.42, fp="CadaCar:Diode_DO41_H_P5.08", ori=SSO.SSO_180)
    r1 = sb.place("Device:R", "R1", "3,33 Ом", 106.68, 58.42, fp="CadaCar:Res_THT_H_P7.62", ori=SSO.SSO_90)
    sb.wire(sb.pin(xs2, "1"), sb.pin(vd1, "2"))
    sb.wire(sb.pin(vd1, "1"), sb.pin(r1, "1"))
    p_r1_2 = sb.pin(r1, "2")
    sb.wire_chain([p_r1_2, Vector2.from_xy(vsys_x, p_r1_2.y), p_vsys])

    # C1 (470 uF) + U2 (MX1508 #1 traction) + J2 (M1)
    c1 = sb.place("Device:C_Polarized", "C1", "470 мкФ", 160.02, 68.58, fp="CadaCar:Cap_El_P2.54_PlusBot")
    sb.stub_label(c1, "1", "V_SYS", dx_mm=0.0, dy_mm=-5.08)
    sb.stub_gnd(c1, "2", dy_mm=5.08)

    u2 = sb.place("CadaCar:MX1508_DualPar", "U2", "MX1508 #1 (Тяга)", 203.20, 66.04, fp="CadaCar:MX1508_Floor1_6x6")
    sb.stub_label(u2, "1", "V_SYS", dx_mm=-7.62)
    sb.stub_label(u2, "2", "DRV_IN1", dx_mm=-7.62)
    sb.stub_label(u2, "3", "DRV_IN2", dx_mm=-7.62)
    sb.stub_gnd(u2, "4", dx_mm=-5.08, dy_mm=5.08)

    j_m1 = sb.place("CadaCar:Conn_2Pin_L", "J2", "M1 (260SC)", 246.38, 66.04, fp="CadaCar:DT166_5.0_2P_Rear")
    sb.wire_chain([sb.pin(u2, "5"), Vector2.from_xy(sb.pin(j_m1, "1").x, sb.pin(u2, "5").y), sb.pin(j_m1, "1")])
    sb.wire_chain([sb.pin(u2, "6"), Vector2.from_xy(sb.pin(j_m1, "2").x, sb.pin(u2, "6").y), sb.pin(j_m1, "2")])

    # U3 (MX1508 #2 steering) + J3 (M2)
    u3 = sb.place("CadaCar:MX1508_Steer", "U3", "MX1508 #2 (Кермо)", 203.20, 114.30, fp="CadaCar:MX1508_Floor1_6x5")
    sb.stub_label(u3, "1", "V_SYS", dx_mm=-7.62)
    sb.stub_label(u3, "2", "STR_IN3", dx_mm=-7.62)
    sb.stub_label(u3, "3", "STR_IN4", dx_mm=-7.62)
    sb.stub_gnd(u3, "4", dx_mm=-5.08, dy_mm=5.08)

    j_m2 = sb.place("CadaCar:Conn_2Pin_L", "J3", "M2 (F130)", 246.38, 114.30, fp="CadaCar:DT166_5.0_2P_Left")
    sb.wire_chain([sb.pin(u3, "5"), Vector2.from_xy(sb.pin(j_m2, "1").x, sb.pin(u3, "5").y), sb.pin(j_m2, "1")])
    sb.wire_chain([sb.pin(u3, "6"), Vector2.from_xy(sb.pin(j_m2, "2").x, sb.pin(u3, "6").y), sb.pin(j_m2, "2")])

    # U4 (MT3608 #1 +5V_LOGIC) + C4, C5 + TP2 (pin 3 VOUT+ is already power_out -> no PWR_FLAG needed!)
    u4 = sb.place("CadaCar:MT3608_Boost", "U4", "MT3608 #1 (5,00 В)", 198.12, 165.10, fp="CadaCar:MT3608_6x4")
    c4 = sb.place("Device:C_Polarized", "C4", "470 мкФ", 167.64, 170.18, fp="CadaCar:Cap_El_P2.54_PlusBot")
    c5 = sb.place("Device:C_Polarized", "C5", "470 мкФ", 228.60, 170.18, fp="CadaCar:Cap_El_P2.54_PlusTop")
    sb.stub_label(u4, "1", "V_SYS", dx_mm=-7.62)
    sb.stub_label(c4, "1", "V_SYS", dx_mm=0.0, dy_mm=-5.08)
    sb.stub_gnd(c4, "2", dy_mm=5.08)
    sb.stub_gnd(u4, "2", dx_mm=-5.08, dy_mm=7.62)
    sb.stub_gnd(u4, "4", dx_mm=5.08, dy_mm=7.62)
    sb.stub_label(u4, "3", "+5V_LOGIC", dx_mm=10.16)
    sb.stub_label(c5, "1", "+5V_LOGIC", dx_mm=0.0, dy_mm=-5.08)
    sb.stub_gnd(c5, "2", dy_mm=5.08)
    tp2 = sb.place("Connector:TestPoint", "TP2", "TP2_5V_LOG", 241.30, 160.02, fp="CadaCar:TestPoint_1P_2.54")
    sb.stub_label(tp2, "1", "+5V_LOGIC", dx_mm=5.08)

    # U5 (MT3608 #2 +5V_CAM) + C6, C7 + TP3
    u5 = sb.place("CadaCar:MT3608_Boost", "U5", "MT3608 #2 (5,00 В)", 198.12, 218.44, fp="CadaCar:MT3608_5x4")
    c6 = sb.place("Device:C_Polarized", "C6", "470 мкФ", 167.64, 223.52, fp="CadaCar:Cap_El_P2.54_PlusTop")
    c7 = sb.place("Device:C_Polarized", "C7", "470 мкФ", 228.60, 223.52, fp="CadaCar:Cap_El_P2.54_PlusBot")
    sb.stub_label(u5, "1", "V_SYS", dx_mm=-7.62)
    sb.stub_label(c6, "1", "V_SYS", dx_mm=0.0, dy_mm=-5.08)
    sb.stub_gnd(c6, "2", dy_mm=5.08)
    sb.stub_gnd(u5, "2", dx_mm=-5.08, dy_mm=7.62)
    sb.stub_gnd(u5, "4", dx_mm=5.08, dy_mm=7.62)
    sb.stub_label(u5, "3", "+5V_CAM", dx_mm=10.16)
    sb.stub_label(c7, "1", "+5V_CAM", dx_mm=0.0, dy_mm=-5.08)
    sb.stub_gnd(c7, "2", dy_mm=5.08)
    tp3 = sb.place("Connector:TestPoint", "TP3", "TP3_5V_CAM", 241.30, 213.36, fp="CadaCar:TestPoint_1P_2.54")
    sb.stub_label(tp3, "1", "+5V_CAM", dx_mm=5.08)

    # XP1 (IDC 2x8 right edge 03Q..10R)
    xp1 = sb.place("CadaCar:Conn_J_STACK_16P", "XP1", "ZL231-16KG", 342.90, 96.52, fp="CadaCar:IDC_RA_2x8_ZL231_16KG")
    sb.stub_gnd(xp1, "1", dx_mm=-5.08, dy_mm=0.0)
    for pnum, net in [
        ("2", "HL1_CTRL"), ("3", "SR505_OUT"), ("4", "CAM_SERVO"), ("5", "CAM_RX"),
        ("6", "CAM_TX"), ("7", "XSHUT_FRONT"), ("8", "STR_IN4"), ("9", "STR_IN3"),
        ("10", "DRV_IN2"), ("11", "DRV_IN1"), ("12", "INA_ALERT"), ("13", "I2C_SCL"),
        ("14", "I2C_SDA"), ("16", "+5V_LOGIC"),
    ]:
        sb.stub_label(xp1, pnum, net, dx_mm=-7.62)
    p_3v3 = sb.stub_power(xp1, "15", "power:+3V3", dx_mm=-7.62, dy_mm=0.0)
    sb.place_power("power:PWR_FLAG", p_3v3)

    # XP2 (IDC 2x7 bottom front edge 01J..02P)
    xp2 = sb.place("CadaCar:Conn_J_NOSE_14P", "XP2", "ZL231-14KG", 342.90, 193.04, fp="CadaCar:IDC_RA_2x7_ZL231_14KG_M1")
    sb.stub_gnd(xp2, "1", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_gnd(xp2, "14", dx_mm=-5.08, dy_mm=5.08)
    for pnum, net in [
        ("2", "CAM_TX"), ("3", "CAM_RX"), ("4", "CAM_SERVO"), ("5", "HL1_CTRL"),
        ("6", "XSHUT_FRONT"), ("7", "I2C_SDA"), ("8", "I2C_SCL"), ("10", "SR505_OUT"),
        ("11", "+5V_LOGIC"), ("12", "+5V_CAM"), ("13", "+5V_CAM"),
    ]:
        sb.stub_label(xp2, pnum, net, dx_mm=-7.62)
    sb.stub_power(xp2, "9", "power:+3V3", dx_mm=-7.62, dy_mm=0.0)

    # 4 corner M2.5 mounting holes
    sb.add_mounting_holes(38.10, 238.76, 4)
    sb.finish()

    # Synchronize and build 50x70 mm perfboard PCB (18x24 holes A..R x 01..24)
    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=18, nrows=24)
    pb.place_footprints(
        {
            "XP1": (3, "Q", 0.0, False),
            "XP2": (2, "P", 0.0, True),       # Flipped to B.Cu! Pin 1 -> 02P, Pin 14 -> 01J, mouth forward (-Y)
            "J1": (19, "R", 0.0, False),      # 3-pin J_BAT DG301-5.0-3P12 right edge: 19R, 21R, 23R
            "J3": (11, "A", 0.0, False),      # 2-pin M2 DT-166 left edge: 11A, 13A
            "J2": (24, "E", 0.0, False),      # 2-pin M1 DT-166 rear edge: 24E, 24G
            "XS1": (24, "I", 0.0, False),     # 2-pin DC308 rear edge: 24I, 24J
            "XS2": (24, "M", 0.0, False),     # 2-pin WPT rear edge: 24M, 24O
            "VD1": (21, "M", 0.0, False),     # 21M anode .. 21O cathode
            "R1": (19, "M", 0.0, False),      # 19M..19P ballast
            "U1": (12, "N", 0.0, False),      # INA226 12N..17Q
            "C1": (22, "K", 0.0, False),      # 22K (+), 21K (-)
            "U2": (15, "F", 0.0, False),      # MX1508 #1 traction 15F..20K
            "U3": (5, "G", 0.0, False),       # MX1508 #2 steering 05G..10K
            "U4": (16, "A", 0.0, False),      # MT3608 #1 logic 16A..21D
            "C4": (23, "A", 0.0, False),      # 23A (+), 22A (-)
            "C5": (14, "D", 0.0, False),      # 14D (+), 15D (-)
            "U5": (4, "A", 0.0, False),       # MT3608 #2 cam 04A..08D
            "C6": (9, "D", 0.0, False),       # 09D (+), 10D (-)
            "C7": (3, "A", 0.0, False),       # 03A (+), 02A (-)
            "TP1": (18, "M", 0.0, False),
            "TP2": (13, "E", 0.0, False),
            "TP3": (1, "C", 0.0, False),
        },
        hide_silk_refs=True,
    )

    # Explicit Star GND backbone (03L..23L on B.Cu, stopping cleanly at 03L clear of 02L=+3V3!) + J_BAT 21R<->23R bridge
    manual = [
        ("GND", BoardLayer.BL_B_Cu, 0.80, [pb.hole_xy(23, "L"), pb.hole_xy(3, "L")]),
        ("GND", BoardLayer.BL_B_Cu, 0.80, [pb.hole_xy(21, "R"), pb.hole_xy(23, "R"), pb.hole_xy(23, "L")]),
    ]
    pb.route_all_nets(manual_segments=manual)
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


# ==============================================================================
# Project 2: Floor 2 — Central ESP32 Controller & Full Sensor Deck (50x70 mm)
# ==============================================================================
def gen_floor2_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "floor2-esp32-sensors"
    write_project_lib_tables(proj_dir)
    stem = "cada-floor2-esp32-sensors-schematic"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(kicad, sch_path, paper="A3")

    # XP1 (IDC 2x8 right edge 03Q..10R)
    xp1 = sb.place("CadaCar:Conn_J_STACK_16P", "XP1", "ZL231-16KG", 48.26, 127.00, fp="CadaCar:IDC_RA_2x8_ZL231_16KG")
    p_gnd_x = sb.stub_gnd(xp1, "1", dx_mm=-12.70, dy_mm=-2.54)
    sb.place_power("power:PWR_FLAG", p_gnd_x)
    for pnum, net in [
        ("2", "HL1_CTRL"), ("3", "SR505_OUT"), ("4", "CAM_SERVO"), ("5", "CAM_RX"),
        ("6", "CAM_TX"), ("7", "XSHUT_FRONT"), ("8", "STR_IN4"), ("9", "STR_IN3"),
        ("10", "DRV_IN2"), ("11", "DRV_IN1"), ("12", "INA_ALERT"), ("13", "I2C_SCL"),
        ("14", "I2C_SDA"), ("16", "+5V_LOGIC"),
    ]:
        sb.stub_label(xp1, pnum, net, dx_mm=-7.62)
    sb.stub_power(xp1, "15", "power:+3V3", dx_mm=-7.62, dy_mm=0.0)
    p_5v_flag = Vector2.from_xy(sb.pin(xp1, "16").x - from_mm(7.62), sb.pin(xp1, "16").y)
    sb.place_power("power:PWR_FLAG", p_5v_flag)

    # JP1 (JP_VIN service jumper) between +5V_LOGIC and ESP32 VIN
    jp1 = sb.place("Jumper:Jumper_2_Bridged", "JP1", "JP_VIN", 132.08, 101.60, fp="CadaCar:Jumper_1x2_V")
    sb.stub_label(jp1, "1", "+5V_LOGIC", dx_mm=-5.08)
    p_jp2 = sb.stub_label(jp1, "2", "ESP_VIN", dx_mm=5.08)
    sb.place_power("power:PWR_FLAG", p_jp2)

    # U6: ESP32 30-Pin Host Controller (transverse 13C..23Q)
    u6 = sb.place("CadaCar:ESP32_30Pin_Host", "U6", "ESP32-DOWD-V3", 198.12, 134.62, fp="CadaCar:ESP32_30Pin_Transverse")
    sb.stub_label(u6, "L15", "ESP_VIN", dx_mm=-7.62)
    sb.stub_label(u6, "L2", "MIC_OUT", dx_mm=-7.62)
    sb.stub_label(u6, "L3", "WHEEL_HALL", dx_mm=-7.62)
    sb.stub_label(u6, "L4", "INA_ALERT", dx_mm=-7.62)
    sb.stub_label(u6, "L5", "RCWL_OUT", dx_mm=-7.62)
    sb.stub_label(u6, "L6", "SR505_OUT", dx_mm=-7.62)
    sb.stub_label(u6, "L8", "DRV_IN1", dx_mm=-7.62)
    sb.stub_label(u6, "L9", "DRV_IN2", dx_mm=-7.62)
    sb.stub_label(u6, "L10", "STR_IN3", dx_mm=-7.62)
    sb.stub_label(u6, "L7", "STR_IN4", dx_mm=-7.62)
    sb.stub_label(u6, "L11", "CAM_SERVO", dx_mm=-7.62)
    sb.stub_label(u6, "L13", "IMU_INT1", dx_mm=-7.62)
    sb.stub_gnd(u6, "L14", dx_mm=-5.08, dy_mm=5.08)

    sb.stub_power(u6, "R15", "power:+3V3", dx_mm=7.62, dy_mm=0.0)
    sb.stub_label(u6, "R2", "I2C_SCL", dx_mm=7.62)
    sb.stub_label(u6, "R5", "I2C_SDA", dx_mm=7.62)
    sb.stub_label(u6, "R7", "XSHUT_FRONT", dx_mm=7.62)
    sb.stub_label(u6, "R6", "XSHUT_REAR", dx_mm=7.62)
    sb.stub_label(u6, "R11", "APDS_INT", dx_mm=7.62)
    sb.stub_label(u6, "R1", "HL1_CTRL", dx_mm=7.62)
    sb.stub_label(u6, "R9", "CAM_TX", dx_mm=7.62)
    sb.stub_label(u6, "R10", "CAM_RX", dx_mm=7.62)

    # C8 (10 uF) + C9 (100 nF) + TP4 on +3V3 near 23C/23D
    c8 = sb.place("Device:C_Polarized", "C8", "10 мкФ", 254.00, 106.68, fp="CadaCar:Cap_El_P2.54_PlusTop")
    c9 = sb.place("Device:C", "C9", "100 нФ", 266.70, 106.68, fp="CadaCar:Cap_Cer_P2.54")
    sb.stub_power(c8, "1", "power:+3V3", dy_mm=-5.08)
    sb.stub_gnd(c8, "2", dy_mm=5.08)
    sb.stub_power(c9, "1", "power:+3V3", dy_mm=-5.08)
    sb.stub_gnd(c9, "2", dy_mm=5.08)
    tp4 = sb.place("Connector:TestPoint", "TP4", "TP4_3V3", 279.40, 101.60, fp="CadaCar:TestPoint_1P_2.54")
    sb.stub_power(tp4, "1", "power:+3V3", dy_mm=5.08)

    # R2 (10k pull-up for WHEEL_HALL) & R3 (10k pull-up for INA_ALERT)
    r2 = sb.place("Device:R", "R2", "10 кОм", 119.38, 129.54, fp="CadaCar:Res_THT_V_P5.08")
    sb.stub_power(r2, "1", "power:+3V3", dy_mm=-5.08)
    sb.stub_label(r2, "2", "WHEEL_HALL", dx_mm=5.08)

    r3 = sb.place("Device:R", "R3", "10 кОм", 139.70, 129.54, fp="CadaCar:Res_THT_V_P5.08")
    sb.stub_power(r3, "1", "power:+3V3", dy_mm=-5.08)
    sb.stub_label(r3, "2", "INA_ALERT", dx_mm=5.08)

    # Left analog/digital sensors: U7 (MAX4466), U8 (SS41F Hall), U9 (RCWL-0516)
    u7 = sb.place("CadaCar:GY_MAX4466", "U7", "MAX4466", 119.38, 165.10, fp="CadaCar:Header_1x3_Sensor_H")
    sb.stub_power(u7, "1", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_gnd(u7, "2", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_label(u7, "3", "MIC_OUT", dx_mm=7.62)

    u8 = sb.place("CadaCar:SS41F_Hall", "U8", "SS41F", 119.38, 193.04, fp="CadaCar:Header_1x3_Sensor_H")
    sb.stub_label(u8, "1", "+5V_LOGIC", dx_mm=-7.62)
    sb.stub_gnd(u8, "2", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_label(u8, "3", "WHEEL_HALL", dx_mm=7.62)

    u9 = sb.place("CadaCar:RCWL_0516", "U9", "RCWL-0516", 119.38, 220.98, fp="CadaCar:Header_1x3_Sensor_H")
    sb.stub_label(u9, "1", "+5V_LOGIC", dx_mm=-7.62)
    sb.stub_gnd(u9, "2", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_label(u9, "3", "RCWL_OUT", dx_mm=7.62)

    # Six I2C sensors (U10..U15)
    for ref, lib, val, fp_name, y_mm, pin4_net in [
        ("U10", "CadaCar:I2C_Sensor_5P", "LSM6DS3 (0x6A)", "CadaCar:Header_1x5_ToF", 55.88, "IMU_INT1"),
        ("U12", "CadaCar:I2C_Sensor_5P", "APDS-9960 (0x39)", "CadaCar:Header_1x5_ToF", 83.82, "APDS_INT"),
        ("U14", "CadaCar:VL53L0X_ToF", "VL53L0X_F (0x30)", "CadaCar:Header_1x5_ToF", 142.24, "XSHUT_FRONT"),
        ("U15", "CadaCar:VL53L0X_ToF", "VL53L0X_R (0x31)", "CadaCar:Header_1x5_ToF", 170.18, "XSHUT_REAR"),
    ]:
        u = sb.place(lib, ref, val, 335.28, y_mm, fp=fp_name)
        sb.stub_power(u, "1", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
        sb.stub_label(u, "2", "I2C_SCL", dx_mm=-7.62)
        sb.stub_label(u, "3", "I2C_SDA", dx_mm=-7.62)
        sb.stub_label(u, "4", pin4_net, dx_mm=-7.62)
        sb.stub_gnd(u, "5", dx_mm=-5.08, dy_mm=5.08)

    for ref, val, y_mm in [
        ("U11", "HW-127 (0x0D)", 198.12),
        ("U13", "HDC1080 (0x40)", 226.06),
    ]:
        u = sb.place("CadaCar:I2C_Sensor_4P", ref, val, 335.28, y_mm, fp="CadaCar:Header_1x4_I2C")
        sb.stub_power(u, "1", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
        sb.stub_label(u, "2", "I2C_SCL", dx_mm=-7.62)
        sb.stub_label(u, "3", "I2C_SDA", dx_mm=-7.62)
        sb.stub_gnd(u, "4", dx_mm=-5.08, dy_mm=5.08)

    sb.add_mounting_holes(38.10, 246.38, 4)
    sb.finish()

    # Build 50x70 mm perfboard PCB (Floor 2 — NO power screw terminals, keep-out 14R..22R!)
    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=18, nrows=24)
    pb.place_footprints(
        {
            "XP1": (3, "Q", 0.0, False),
            "U6": (13, "C", 0.0, False),      # Transverse ESP32 13C..23Q
            "C8": (23, "A", 0.0, False),      # 23A..24A
            "C9": (23, "B", 0.0, False),      # 23B..24B
            "TP4": (21, "A", 0.0, False),
            "U14": (1, "A", 0.0, False),      # J_VL_FRONT 01A..01E
            "U12": (1, "L", 0.0, False),      # APDS-9960 01L..01P
            "U11": (4, "A", 0.0, False),      # HW-127 04A..04D
            "U7": (4, "F", 0.0, False),       # MAX4466 04F..04H
            "U10": (4, "J", 0.0, False),      # LSM6DS3 04J..04N
            "R3": (7, "P", 0.0, False),       # 10k pull-up INA_ALERT 07P..09P
            "U15": (8, "A", 0.0, False),      # J_VL_REAR 08A..08E
            "U8": (10, "F", 0.0, False),      # J_HALL 10F..10H
            "R2": (7, "G", 0.0, False),       # 10k pull-up WHEEL_HALL 07G..09G
            "U9": (8, "I", 0.0, False),       # J_RCWL 08I..08K
            "JP1": (8, "L", 0.0, False),      # JP_VIN 08L..09L
            "U13": (10, "M", 0.0, False),     # J_HDC1080 10M..10P
        },
        hide_silk_refs=True,
    )
    pb.route_all_nets(power_nets={"GND", "+3V3", "+5V_LOGIC", "ESP_VIN"})
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


# ==============================================================================
# Project 3: PoC Main Stack M1 — Lower Power Board (50x70 mm, 1x MX1508 Solder)
# ==============================================================================
def gen_poc_main_m1_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "poc-main-m1"
    write_project_lib_tables(proj_dir)
    stem = "cada-poc-main-m1"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(kicad, sch_path, paper="A3")

    # Off-board GB1 + SA1
    gb1 = sb.place("Device:Battery", "GB1", "3S Ni-MH 3,6 V", 38.10, 106.68, exclude_from_board=True)
    p_gbg = sb.stub_gnd(gb1, "2", dy_mm=7.62)
    sb.place_power("power:PWR_FLAG", p_gbg)
    sa1 = sb.place("Switch:SW_SPDT", "SA1", "SA1 SPDT", 55.88, 91.44, exclude_from_board=True)
    sb.wire_chain([sb.pin(gb1, "1"), Vector2.from_xy(sb.pin(gb1, "1").x, sb.pin(sa1, "2").y), sb.pin(sa1, "2")])
    sb.label("BAT_RAW", Vector2.from_xy(sb.pin(gb1, "1").x + from_mm(2.54), sb.pin(sa1, "2").y))

    # 3-pin J1 / J_BAT (DG301-5.0-3P12 right edge 19Q..23R)
    j1 = sb.place("CadaCar:Conn_3Pin_Bat", "J1", "J_BAT DG301-5.0-3P12", 55.88, 121.92, fp="CadaCar:DG301_5.0_3P_Right")
    sb.stub_label(j1, "1", "+BAT", dx_mm=5.08)
    p_g1, p_g2 = sb.pin(j1, "2"), sb.pin(j1, "3")
    gx = p_g1.x + from_mm(5.08)
    sb.wire_chain([p_g1, Vector2.from_xy(gx, p_g1.y), Vector2.from_xy(gx, p_g2.y), p_g2])
    sb.junction(Vector2.from_xy(gx, p_g2.y))
    sb.wire(Vector2.from_xy(gx, p_g2.y), Vector2.from_xy(gx, p_g2.y + from_mm(7.62)))
    sb.place_power("power:GND", Vector2.from_xy(gx, p_g2.y + from_mm(7.62)))

    # XS1 (J_CHG rear edge 23M..24N)
    xs1 = sb.place("CadaCar:Conn_2Pin_R", "XS1", "J_CHG (OFF)", 55.88, 144.78, fp="CadaCar:DC308_2.54_2P_Rear_Rev")
    sb.wire_chain([sb.pin(sa1, "3"), Vector2.from_xy(sb.pin(xs1, "1").x + from_mm(7.62), sb.pin(sa1, "3").y),
                   Vector2.from_xy(sb.pin(xs1, "1").x + from_mm(7.62), sb.pin(xs1, "1").y), sb.pin(xs1, "1")])
    sb.stub_gnd(xs1, "2", dx_mm=5.08, dy_mm=5.08)

    # U1: INA226 (0x41) in ZL262 1x8 socket (11K..18R)
    u1 = sb.place("CadaCar:INA226_0x41", "U1", "INA226 (0x41)", 104.14, 96.52, fp="CadaCar:INA226_CJMCU226_8x8")
    p_sa_on, p_inp, p_vbus = sb.pin(sa1, "1"), sb.pin(u1, "1"), sb.pin(u1, "2")
    jx = p_inp.x - from_mm(5.08)
    sb.wire_chain([p_sa_on, Vector2.from_xy(jx, p_sa_on.y), Vector2.from_xy(jx, p_inp.y), p_inp])
    sb.junction(Vector2.from_xy(jx, p_inp.y))
    sb.wire_chain([Vector2.from_xy(jx, p_inp.y), Vector2.from_xy(jx, p_vbus.y), p_vbus])
    sb.label("+BAT", Vector2.from_xy(jx - from_mm(5.08), p_sa_on.y))
    sb.stub_power(u1, "3", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_gnd(u1, "4", dx_mm=-5.08, dy_mm=7.62)
    sb.stub_label(u1, "6", "I2C_SDA", dx_mm=7.62)
    sb.stub_label(u1, "7", "I2C_SCL", dx_mm=7.62)
    sb.stub_label(u1, "8", "INA_ALERT", dx_mm=7.62)
    p_vsys = sb.stub_label(u1, "5", "V_SYS", dx_mm=12.70)
    sb.place_power("power:PWR_FLAG", p_vsys)

    # U3: MX1508 (2-channel Solder) + C3 + J2 (M1) + J3 (M2)
    c3 = sb.place("Device:C_Polarized", "C3", "470 мкФ", 152.40, 88.90, fp="CadaCar:Cap_El_P2.54_PlusBot")
    sb.stub_label(c3, "1", "V_SYS", dy_mm=-5.08)
    sb.stub_gnd(c3, "2", dy_mm=5.08)

    u3 = sb.place("CadaCar:MX1508_PoC_Bench", "U3", "MX1508 (Солдер)", 203.20, 96.52, fp="CadaCar:MX1508_PoC_8x9")
    sb.stub_label(u3, "1", "V_SYS", dx_mm=-7.62)
    sb.stub_label(u3, "2", "DRV_IN1", dx_mm=-7.62)
    sb.stub_label(u3, "3", "DRV_IN2", dx_mm=-7.62)
    sb.stub_label(u3, "4", "STR_IN3", dx_mm=-7.62)
    sb.stub_label(u3, "5", "STR_IN4", dx_mm=-7.62)
    sb.stub_gnd(u3, "6", dx_mm=-5.08, dy_mm=5.08)

    j2 = sb.place("CadaCar:Conn_2Pin_L", "J2", "J_M1 (260SC)", 254.00, 86.36, fp="CadaCar:DT166_5.0_2P_Rear")
    j3 = sb.place("CadaCar:Conn_2Pin_L", "J3", "J_M2 (F130)", 254.00, 106.68, fp="CadaCar:DT166_5.0_2P_Left")
    sb.wire_chain([sb.pin(u3, "7"), Vector2.from_xy(sb.pin(j2, "1").x, sb.pin(u3, "7").y), sb.pin(j2, "1")])
    sb.wire_chain([sb.pin(u3, "8"), Vector2.from_xy(sb.pin(j2, "2").x, sb.pin(u3, "8").y), sb.pin(j2, "2")])
    sb.wire_chain([sb.pin(u3, "9"), Vector2.from_xy(sb.pin(j3, "1").x, sb.pin(u3, "9").y), sb.pin(j3, "1")])
    sb.wire_chain([sb.pin(u3, "10"), Vector2.from_xy(sb.pin(j3, "2").x, sb.pin(u3, "10").y), sb.pin(j3, "2")])

    # U4 (MT3608 #1 +5V_LOGIC) + C1, C2
    u4 = sb.place("CadaCar:MT3608_Boost", "U4", "MT3608 #1 (5,00 В)", 198.12, 165.10, fp="CadaCar:MT3608_6x5")
    c1 = sb.place("Device:C_Polarized", "C1", "470 мкФ", 167.64, 170.18, fp="CadaCar:Cap_El_P2.54_PlusBot")
    c2 = sb.place("Device:C_Polarized", "C2", "470 мкФ", 228.60, 170.18, fp="CadaCar:Cap_El_P2.54_PlusTop")
    sb.stub_label(u4, "1", "V_SYS", dx_mm=-7.62)
    sb.stub_label(c1, "1", "V_SYS", dy_mm=-5.08)
    sb.stub_gnd(c1, "2", dy_mm=5.08)
    sb.stub_gnd(u4, "2", dx_mm=-5.08, dy_mm=7.62)
    sb.stub_gnd(u4, "4", dx_mm=5.08, dy_mm=7.62)
    sb.stub_label(u4, "3", "+5V_LOGIC", dx_mm=10.16)
    sb.stub_label(c2, "1", "+5V_LOGIC", dy_mm=-5.08)
    sb.stub_gnd(c2, "2", dy_mm=5.08)

    # U5 (MT3608 #2 +5V_CAM) + C6, C7 + TP3
    u5 = sb.place("CadaCar:MT3608_Boost", "U5", "MT3608 #2 (5,00 В)", 198.12, 218.44, fp="CadaCar:MT3608_6x5")
    c6 = sb.place("Device:C_Polarized", "C6", "470 мкФ", 167.64, 223.52, fp="CadaCar:Cap_El_P2.54_PlusTop")
    c7 = sb.place("Device:C_Polarized", "C7", "470 мкФ", 228.60, 223.52, fp="CadaCar:Cap_El_P2.54_PlusBot")
    sb.stub_label(u5, "1", "V_SYS", dx_mm=-7.62)
    sb.stub_label(c6, "1", "V_SYS", dy_mm=-5.08)
    sb.stub_gnd(c6, "2", dy_mm=5.08)
    sb.stub_gnd(u5, "2", dx_mm=-5.08, dy_mm=7.62)
    sb.stub_gnd(u5, "4", dx_mm=5.08, dy_mm=7.62)
    sb.stub_label(u5, "3", "+5V_CAM", dx_mm=10.16)
    sb.stub_label(c7, "1", "+5V_CAM", dy_mm=-5.08)
    sb.stub_gnd(c7, "2", dy_mm=5.08)
    tp3 = sb.place("Connector:TestPoint", "TP3", "TP3_5V_CAM", 241.30, 213.36, fp="CadaCar:TestPoint_1P_2.54")
    sb.stub_label(tp3, "1", "+5V_CAM", dx_mm=5.08)

    # XP1 (03Q..10R) & XP2 (01J..02P bottom)
    xp1 = sb.place("CadaCar:Conn_J_STACK_16P", "XP1", "ZL231-16KG", 342.90, 96.52, fp="CadaCar:IDC_RA_2x8_ZL231_16KG")
    sb.stub_gnd(xp1, "1", dx_mm=-5.08, dy_mm=0.0)
    for pnum, net in [
        ("2", "HL1_CTRL"), ("3", "SR505_OUT"), ("4", "CAM_SERVO"), ("5", "CAM_RX"),
        ("6", "CAM_TX"), ("7", "XSHUT_FRONT"), ("8", "STR_IN4"), ("9", "STR_IN3"),
        ("10", "DRV_IN2"), ("11", "DRV_IN1"), ("12", "INA_ALERT"), ("13", "I2C_SCL"),
        ("14", "I2C_SDA"), ("16", "+5V_LOGIC"),
    ]:
        sb.stub_label(xp1, pnum, net, dx_mm=-7.62)
    p3 = sb.stub_power(xp1, "15", "power:+3V3", dx_mm=-7.62, dy_mm=0.0)
    sb.place_power("power:PWR_FLAG", p3)

    xp2 = sb.place("CadaCar:Conn_J_NOSE_14P", "XP2", "ZL231-14KG", 342.90, 193.04, fp="CadaCar:IDC_RA_2x7_ZL231_14KG_M1")
    sb.stub_gnd(xp2, "1", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_gnd(xp2, "14", dx_mm=-5.08, dy_mm=5.08)
    for pnum, net in [
        ("2", "CAM_TX"), ("3", "CAM_RX"), ("4", "CAM_SERVO"), ("5", "HL1_CTRL"),
        ("6", "XSHUT_FRONT"), ("7", "I2C_SDA"), ("8", "I2C_SCL"), ("10", "SR505_OUT"),
        ("11", "+5V_LOGIC"), ("12", "+5V_CAM"), ("13", "+5V_CAM"),
    ]:
        sb.stub_label(xp2, pnum, net, dx_mm=-7.62)
    sb.stub_power(xp2, "9", "power:+3V3", dx_mm=-7.62, dy_mm=0.0)

    sb.add_mounting_holes(38.10, 238.76, 4)
    sb.finish()

    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=18, nrows=24)
    pb.place_footprints(
        {
            "XP1": (3, "Q", 0.0, False),
            "XP2": (2, "P", 0.0, True),       # B.Cu front edge 01J..02P
            "J1": (19, "R", 0.0, False),      # 3-pin DG301-5.0-3P12 right edge 19Q..23R
            "J3": (11, "A", 0.0, False),      # J_M2 F130 mid-left edge 11A..13B
            "J2": (24, "G", 0.0, False),      # J_M1 260SC rear edge 23G..24I
            "XS1": (24, "M", 0.0, False),     # XS1 CHG rear edge 23M..24N
            "U1": (11, "K", 0.0, False),      # INA226 8x8 in ZL262 socket 11K..18R
            "U3": (3, "G", 0.0, False),       # MX1508 (Solder) 03G..10O
            "C3": (15, "I", 0.0, False),      # 15I+, 14I-
            "U4": (16, "A", 0.0, False),      # MT3608 #1 16A..21E
            "C1": (23, "B", 0.0, False),      # 23B+, 22B-
            "C2": (14, "D", 0.0, False),      # 14D+, 15D-
            "U5": (3, "A", 0.0, False),       # MT3608 #2 03A..08E
            "C6": (9, "D", 0.0, False),       # 09D+, 10D-
            "C7": (2, "B", 0.0, False),       # 02B+, 01B-
            "TP3": (1, "D", 0.0, False),
        },
        hide_silk_refs=True,
    )
    manual = [
        ("GND", BoardLayer.BL_B_Cu, 0.80, [pb.hole_xy(23, "F"), pb.hole_xy(1, "F")]),
        ("GND", BoardLayer.BL_B_Cu, 0.80, [pb.hole_xy(21, "R"), pb.hole_xy(23, "R"), pb.hole_xy(23, "F")]),
    ]
    pb.route_all_nets(manual_segments=manual)
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


# ==============================================================================
# Project 4: PoC Main Stack M2 — Upper Compute Board (50x70 mm, ESP32 + OLED)
# ==============================================================================
def gen_poc_main_m2_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "poc-main-m2"
    write_project_lib_tables(proj_dir)
    stem = "cada-poc-main-m2"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(kicad, sch_path, paper="A3")

    xp1 = sb.place("CadaCar:Conn_J_STACK_16P", "XP1", "ZL231-16KG", 55.88, 127.00, fp="CadaCar:IDC_RA_2x8_ZL231_16KG")
    p_g = sb.stub_gnd(xp1, "1", dx_mm=-12.70, dy_mm=-2.54)
    sb.place_power("power:PWR_FLAG", p_g)
    for pnum, net in [
        ("2", "HL1_CTRL"), ("3", "SR505_OUT"), ("4", "CAM_SERVO"), ("5", "CAM_RX"),
        ("6", "CAM_TX"), ("7", "XSHUT_FRONT"), ("8", "STR_IN4"), ("9", "STR_IN3"),
        ("10", "DRV_IN2"), ("11", "DRV_IN1"), ("12", "INA_ALERT"), ("13", "I2C_SCL"),
        ("14", "I2C_SDA"), ("16", "+5V_LOGIC"),
    ]:
        sb.stub_label(xp1, pnum, net, dx_mm=-7.62)
    sb.stub_power(xp1, "15", "power:+3V3", dx_mm=-7.62, dy_mm=0.0)
    sb.place_power("power:PWR_FLAG", Vector2.from_xy(sb.pin(xp1, "16").x - from_mm(7.62), sb.pin(xp1, "16").y))

    jp1 = sb.place("Jumper:Jumper_2_Bridged", "JP1", "JP_VIN", 132.08, 101.60, fp="CadaCar:Jumper_1x2_V")
    sb.stub_label(jp1, "1", "+5V_LOGIC", dx_mm=-5.08)
    p_jp2 = sb.stub_label(jp1, "2", "ESP_VIN", dx_mm=5.08)
    sb.place_power("power:PWR_FLAG", p_jp2)

    u2 = sb.place("CadaCar:ESP32_30Pin_Host", "U2", "ESP32-DOWD-V3", 203.20, 134.62, fp="CadaCar:ESP32_30Pin_Transverse")
    sb.stub_label(u2, "L15", "ESP_VIN", dx_mm=-7.62)
    for unused_p in ("L2", "L3", "L5", "L13", "R6", "R11"):
        sb.nc(sb.pin(u2, unused_p))
    sb.stub_label(u2, "L4", "INA_ALERT", dx_mm=-7.62)
    sb.stub_label(u2, "L6", "SR505_OUT", dx_mm=-7.62)
    sb.stub_label(u2, "L8", "DRV_IN1", dx_mm=-7.62)
    sb.stub_label(u2, "L9", "DRV_IN2", dx_mm=-7.62)
    sb.stub_label(u2, "L10", "STR_IN3", dx_mm=-7.62)
    sb.stub_label(u2, "L7", "STR_IN4", dx_mm=-7.62)
    sb.stub_label(u2, "L11", "CAM_SERVO", dx_mm=-7.62)
    sb.stub_gnd(u2, "L14", dx_mm=-5.08, dy_mm=5.08)

    sb.stub_power(u2, "R15", "power:+3V3", dx_mm=7.62, dy_mm=0.0)
    sb.stub_label(u2, "R2", "I2C_SCL", dx_mm=7.62)
    sb.stub_label(u2, "R5", "I2C_SDA", dx_mm=7.62)
    sb.stub_label(u2, "R7", "XSHUT_FRONT", dx_mm=7.62)
    sb.stub_label(u2, "R1", "HL1_CTRL", dx_mm=7.62)
    sb.stub_label(u2, "R9", "CAM_TX", dx_mm=7.62)
    sb.stub_label(u2, "R10", "CAM_RX", dx_mm=7.62)

    r1 = sb.place("Device:R", "R1", "10 кОм", 139.70, 134.62, fp="CadaCar:Res_THT_V_P5.08")
    sb.stub_power(r1, "1", "power:+3V3", dy_mm=-5.08)
    sb.stub_label(r1, "2", "INA_ALERT", dx_mm=5.08)

    c4 = sb.place("Device:C_Polarized", "C4", "10 мкФ", 266.70, 106.68, fp="CadaCar:Cap_El_P2.54_PlusTop")
    c5 = sb.place("Device:C", "C5", "100 нФ", 279.40, 106.68, fp="CadaCar:Cap_Cer_P2.54")
    sb.stub_power(c4, "1", "power:+3V3", dy_mm=-5.08)
    sb.stub_gnd(c4, "2", dy_mm=5.08)
    sb.stub_power(c5, "1", "power:+3V3", dy_mm=-5.08)
    sb.stub_gnd(c5, "2", dy_mm=5.08)

    u5 = sb.place("CadaCar:OLED_SSD1306_4P", "U5", "OLED 0,96\" (0x3C)", 325.12, 127.00, fp="CadaCar:OLED_096_SSD1306_4P")
    sb.stub_gnd(u5, "1", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_power(u5, "2", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_label(u5, "3", "I2C_SCL", dx_mm=-7.62)
    sb.stub_label(u5, "4", "I2C_SDA", dx_mm=-7.62)

    sb.add_mounting_holes(38.10, 226.06, 4)
    sb.finish()

    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=18, nrows=24)
    pb.place_footprints(
        {
            "XP1": (3, "Q", 0.0, False),
            "U2": (13, "C", 0.0, False),
            "U5": (2, "C", 0.0, False),       # OLED 02C..02F (body 01A..11I)
            "JP1": (8, "K", 0.0, False),      # JP_VIN 08K..09K
            "R1": (7, "N", 0.0, False),       # 10k pull-up 07N..09N
            "C4": (23, "A", 0.0, False),
            "C5": (23, "B", 0.0, False),
        },
        hide_silk_refs=True,
    )
    pb.route_all_nets(power_nets={"GND", "+3V3", "+5V_LOGIC", "ESP_VIN"})
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


# ==============================================================================
# Project 5: Front Stack F1 — Lower Sensor Board (40x60 mm, 14x20 holes)
# ==============================================================================
def gen_front_f1_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "front-f1-sensors"
    write_project_lib_tables(proj_dir)
    stem = "cada-front-f1-sensors"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(kicad, sch_path, paper="A4")

    xp2_in = sb.place("CadaCar:Conn_J_NOSE_14P_IN", "XP2", "XP2_IN ZL231-14KG", 53.34, 101.60, fp="CadaCar:IDC_RA_2x7_ZL231_14KG_F1")
    p_g1 = sb.stub_gnd(xp2_in, "1", dx_mm=5.08, dy_mm=0.0)
    sb.place_power("power:PWR_FLAG", p_g1)
    sb.stub_gnd(xp2_in, "14", dx_mm=5.08, dy_mm=5.08)
    for pnum, net in [
        ("2", "+5V_CAM"), ("3", "+5V_CAM"), ("4", "+5V_LOGIC"), ("5", "SR505_OUT"),
        ("7", "I2C_SCL"), ("8", "I2C_SDA"), ("9", "XSHUT_FRONT"), ("10", "HL1_CTRL"),
        ("11", "CAM_SERVO"), ("12", "CAM_RX"), ("13", "CAM_TX"),
    ]:
        sb.stub_label(xp2_in, pnum, net, dx_mm=7.62)
    sb.place_power("power:PWR_FLAG", Vector2.from_xy(sb.pin(xp2_in, "4").x + from_mm(7.62), sb.pin(xp2_in, "4").y))
    p3 = sb.stub_power(xp2_in, "6", "power:+3V3", dx_mm=7.62, dy_mm=0.0)
    sb.place_power("power:PWR_FLAG", p3)

    # XF1 (10M..14N top right edge)
    xf1 = sb.place("CadaCar:Conn_J_FRONT_10P", "XF1", "ZL231-10KG", 238.76, 101.60, fp="CadaCar:IDC_RA_2x5_ZL231_10KG")
    sb.stub_gnd(xf1, "1", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_gnd(xf1, "10", dx_mm=-5.08, dy_mm=5.08)
    for pnum, net in [
        ("2", "CAM_SERVO"), ("3", "+5V_LOGIC"), ("5", "I2C_SCL"), ("6", "I2C_SDA"),
        ("7", "CAM_TX"), ("8", "CAM_RX"), ("9", "+5V_CAM"),
    ]:
        sb.stub_label(xf1, pnum, net, dx_mm=-7.62)
    sb.stub_power(xf1, "4", "power:+3V3", dx_mm=-7.62, dy_mm=0.0)

    # U14: VL53L0X front ToF (01E..01I)
    u14 = sb.place("CadaCar:VL53L0X_ToF", "U14", "VL53L0X (0x30)", 149.86, 55.88, fp="CadaCar:Header_1x5_ToF")
    sb.stub_power(u14, "1", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_label(u14, "2", "I2C_SCL", dx_mm=-7.62)
    sb.stub_label(u14, "3", "I2C_SDA", dx_mm=-7.62)
    sb.stub_label(u14, "4", "XSHUT_FRONT", dx_mm=-7.62)
    sb.stub_gnd(u14, "5", dx_mm=-5.08, dy_mm=5.08)

    # U17: SR-505 PIR sensor (07A..09B)
    u17 = sb.place("CadaCar:SR505_PIR", "U17", "SR-505 PIR", 149.86, 99.06, fp="CadaCar:Header_1x3_SR505_V")
    sb.stub_label(u17, "1", "+5V_LOGIC", dx_mm=-7.62)
    sb.stub_label(u17, "2", "SR505_OUT", dx_mm=7.62)
    sb.stub_gnd(u17, "3", dx_mm=-5.08, dy_mm=5.08)

    # Headlights HL1 (left) + HL2 (right) via R4 = 330 Ohm
    r4 = sb.place("Device:R", "R4", "330 Ом", 129.54, 142.24, fp="CadaCar:Res_THT_V_P5.08", ori=SSO.SSO_90)
    sb.stub_label(r4, "1", "HL1_CTRL", dx_mm=-5.08)
    p_r4_2 = sb.pin(r4, "2")
    hl1 = sb.place("Device:LED", "HL1", "HL1-L", 154.94, 134.62, fp="CadaCar:LED_5mm_P2.54", ori=SSO.SSO_180)
    hl2 = sb.place("Device:LED", "HL2", "HL2-R", 154.94, 149.86, fp="CadaCar:LED_5mm_P2.54", ori=SSO.SSO_180)
    jx = p_r4_2.x + from_mm(5.08)
    sb.wire(p_r4_2, Vector2.from_xy(jx, p_r4_2.y))
    sb.junction(Vector2.from_xy(jx, p_r4_2.y))
    sb.wire_chain([Vector2.from_xy(jx, p_r4_2.y), Vector2.from_xy(jx, sb.pin(hl1, "2").y), sb.pin(hl1, "2")])
    sb.wire_chain([Vector2.from_xy(jx, p_r4_2.y), Vector2.from_xy(jx, sb.pin(hl2, "2").y), sb.pin(hl2, "2")])
    sb.stub_gnd(hl1, "1", dx_mm=5.08, dy_mm=5.08)
    sb.stub_gnd(hl2, "1", dx_mm=5.08, dy_mm=5.08)

    # C1 (C_F1 100 uF buffer on +5V_LOGIC)
    cf1 = sb.place("Device:C_Polarized", "C1", "100 мкФ", 129.54, 175.26, fp="CadaCar:Cap_El_P2.54_PlusBot")
    sb.stub_label(cf1, "1", "+5V_LOGIC", dy_mm=-5.08)
    sb.stub_gnd(cf1, "2", dy_mm=5.08)

    sb.add_mounting_holes(38.10, 185.42, 4)
    sb.finish()

    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=14, nrows=20)
    pb.place_footprints(
        {
            "XP2": (19, "D", 0.0, True),      # Flipped to B.Cu! Pin 1 -> 19D, Pin 14 -> 20J, mouth rear (+Y)
            "XF1": (10, "M", 0.0, False),     # Top right edge 10M..14N
            "U14": (1, "E", 0.0, False),      # VL53L0X 01E..01I
            "U17": (7, "A", 0.0, False),      # SR-505 07A..09A
            "HL1": (2, "A", 0.0, False),      # HL1-L 02A..02B
            "HL2": (2, "L", 0.0, False),      # HL1-R 02L..02M
            "R4": (5, "K", 0.0, False),       # R4 330 Ohm 05K..07K
            "C1": (16, "A", 0.0, False),      # C_F1 16A+, 15A-
        },
        hide_silk_refs=True,
    )
    manual = [
        ("GND", BoardLayer.BL_B_Cu, 0.70, [pb.hole_xy(19, "C"), pb.hole_xy(4, "C")]),
    ]
    pb.route_all_nets(manual_segments=manual)
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


# ==============================================================================
# Project 6: Front Stack F2 — Upper Optical Board (40x60 mm, ESP32-CAM + SG90)
# ==============================================================================
def gen_front_f2_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "front-f2-camera"
    write_project_lib_tables(proj_dir)
    stem = "cada-front-f2-camera"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(kicad, sch_path, paper="A4")

    xf1 = sb.place("CadaCar:Conn_J_FRONT_10P", "XF1", "ZL231-10KG", 53.34, 101.60, fp="CadaCar:IDC_RA_2x5_ZL231_10KG")
    p_g = sb.stub_gnd(xf1, "1", dx_mm=-5.08, dy_mm=0.0)
    sb.place_power("power:PWR_FLAG", p_g)
    sb.stub_gnd(xf1, "10", dx_mm=-5.08, dy_mm=5.08)
    sb.nc(sb.pin(xf1, "3"))  # +5V_LOGIC unused on F2
    for pnum, net in [
        ("2", "CAM_SERVO"), ("5", "I2C_SCL"), ("6", "I2C_SDA"),
        ("7", "CAM_TX"), ("8", "CAM_RX"), ("9", "+5V_CAM"),
    ]:
        sb.stub_label(xf1, pnum, net, dx_mm=-7.62)
    sb.place_power("power:PWR_FLAG", Vector2.from_xy(sb.pin(xf1, "9").x - from_mm(7.62), sb.pin(xf1, "9").y))
    p3 = sb.stub_power(xf1, "4", "power:+3V3", dx_mm=-7.62, dy_mm=0.0)
    sb.place_power("power:PWR_FLAG", p3)

    # UART protection resistors R5, R6 (330 Ohm) -> U16: ESP32-CAM
    r5 = sb.place("Device:R", "R5", "330 Ом", 132.08, 86.36, fp="CadaCar:Res_THT_H_P7.62", ori=SSO.SSO_90)
    r6 = sb.place("Device:R", "R6", "330 Ом", 132.08, 96.52, fp="CadaCar:Res_THT_H_P7.62", ori=SSO.SSO_90)
    sb.stub_label(r5, "1", "CAM_TX", dx_mm=-5.08)
    sb.stub_label(r6, "1", "CAM_RX", dx_mm=-5.08)

    u16 = sb.place("CadaCar:ESP32_CAM_OV2640", "U16", "ESP32-CAM", 190.50, 91.44, fp="CadaCar:ESP32_CAM_Socket")
    sb.stub_label(u16, "1", "+5V_CAM", dx_mm=-7.62)
    sb.wire_chain([sb.pin(r5, "2"), Vector2.from_xy(sb.pin(r5, "2").x + from_mm(7.62), sb.pin(r5, "2").y),
                   Vector2.from_xy(sb.pin(r5, "2").x + from_mm(7.62), sb.pin(u16, "2").y), sb.pin(u16, "2")])
    sb.wire_chain([sb.pin(r6, "2"), Vector2.from_xy(sb.pin(r6, "2").x + from_mm(7.62), sb.pin(r6, "2").y),
                   Vector2.from_xy(sb.pin(r6, "2").x + from_mm(7.62), sb.pin(u16, "3").y), sb.pin(u16, "3")])
    sb.stub_gnd(u16, "4", dx_mm=-5.08, dy_mm=5.08)

    # C1 (C_CAM 470 uF buffer right next to 5V/GND of ESP32-CAM)
    ccam = sb.place("Device:C_Polarized", "C1", "470 мкФ", 142.24, 58.42, fp="CadaCar:Cap_El_P2.54_PlusBot")
    sb.stub_label(ccam, "1", "+5V_CAM", dy_mm=-5.08)
    sb.stub_gnd(ccam, "2", dy_mm=5.08)

    # M3: SG90 pan/tilt servo header (01F..01H)
    m3 = sb.place("CadaCar:SG90_Servo", "M3", "J_SG90", 190.50, 134.62, fp="CadaCar:Header_1x3_SG90")
    sb.stub_gnd(m3, "1", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_label(m3, "2", "+5V_CAM", dx_mm=-7.62)
    sb.stub_label(m3, "3", "CAM_SERVO", dx_mm=-7.62)

    # J1: J_OLED_NOSE optional I2C reserve (20C..20F)
    j_ol = sb.place("CadaCar:OLED_SSD1306_4P", "J1", "J_OLED_NOSE", 190.50, 165.10, fp="CadaCar:Header_1x4_I2C")
    sb.stub_gnd(j_ol, "1", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_power(j_ol, "2", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_label(j_ol, "3", "I2C_SCL", dx_mm=-7.62)
    sb.stub_label(j_ol, "4", "I2C_SDA", dx_mm=-7.62)

    sb.add_mounting_holes(38.10, 185.42, 4)
    sb.finish()

    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=14, nrows=20)
    pb.place_footprints(
        {
            "XF1": (10, "M", 0.0, False),     # Top right edge 10M..14N
            "U16": (8, "B", 0.0, False),      # ESP32-CAM 08B..15K (body 03B..18L)
            "C1": (15, "A", 0.0, False),      # C_CAM 15A+, 14A-
            "M3": (1, "F", 0.0, False),       # J_SG90 01F..01H
            "R5": (19, "H", 0.0, False),      # R5 19H..19K
            "R6": (20, "H", 0.0, False),      # R6 20H..20K
            "J1": (20, "C", 0.0, False),      # J_OLED_NOSE 20C..20F
        },
        hide_silk_refs=True,
    )
    pb.route_all_nets(power_nets={"GND", "+5V_CAM", "+3V3"})
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


# ==============================================================================
# Project 7: Stock Chassis Schematic (OEM SY-C51001R-DL — schematic only)
# ==============================================================================
def gen_stock_chassis_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "stock-chassis"
    write_project_lib_tables(proj_dir)
    sch_path = proj_dir / "cada-stock-chassis-schematic.kicad_sch"

    sb = SchBuilder(kicad, sch_path, paper="A4")
    gb1 = sb.place("Device:Battery", "GB1", "3S Ni-MH 3,6 V", 45.72, 104.14)
    p_gbg = sb.stub_gnd(gb1, "2", dy_mm=7.62)
    sb.place_power("power:PWR_FLAG", p_gbg)

    sa1 = sb.place("Switch:SW_SPDT", "SA1", "SA1 ON/OFF", 76.20, 88.90)
    sb.wire_chain([sb.pin(gb1, "1"), Vector2.from_xy(sb.pin(gb1, "1").x, sb.pin(sa1, "2").y), sb.pin(sa1, "2")])
    sb.nc(sb.pin(sa1, "3"))

    a1 = sb.place("CadaCar:OEM_SY_C51001R_DL", "A1", "SY-C51001R-DL (2,4 ГГц)", 142.24, 96.52)
    sb.wire(sb.pin(sa1, "1"), sb.pin(a1, "1"))
    sb.place_power("power:PWR_FLAG", Vector2.from_xy(sb.pin(sa1, "1").x + from_mm(7.62), sb.pin(sa1, "1").y))
    sb.stub_gnd(a1, "2", dx_mm=-7.62, dy_mm=7.62)

    m1 = sb.place("Motor:Motor_DC", "M1", "260SC (Тяга)", 236.22, 86.36)
    c1 = sb.place("Device:C", "C1", "100 нФ (104)", 208.28, 86.36)
    p_m1_1, p_m1_2 = sb.pin(m1, "1"), sb.pin(m1, "2")
    p_a3, p_a4 = sb.pin(a1, "3"), sb.pin(a1, "4")
    sb.wire_chain([p_a3, Vector2.from_xy(p_a3.x + from_mm(10.16), p_a3.y),
                   Vector2.from_xy(p_a3.x + from_mm(10.16), p_m1_1.y), p_m1_1])
    sb.wire_chain([p_a4, Vector2.from_xy(p_a4.x + from_mm(10.16), p_a4.y),
                   Vector2.from_xy(p_a4.x + from_mm(10.16), p_m1_2.y), p_m1_2])
    sb.wire(sb.pin(c1, "1"), Vector2.from_xy(sb.pin(c1, "1").x, p_m1_1.y))
    sb.wire(sb.pin(c1, "2"), Vector2.from_xy(sb.pin(c1, "2").x, p_m1_2.y))
    sb.junction(Vector2.from_xy(sb.pin(c1, "1").x, p_m1_1.y))
    sb.junction(Vector2.from_xy(sb.pin(c1, "2").x, p_m1_2.y))

    m2 = sb.place("Motor:Motor_DC", "M2", "F130 (Кермо)", 236.22, 106.68)
    c2 = sb.place("Device:C", "C2", "100 нФ (104)", 208.28, 106.68)
    p_m2_1, p_m2_2 = sb.pin(m2, "1"), sb.pin(m2, "2")
    p_a5, p_a6 = sb.pin(a1, "5"), sb.pin(a1, "6")
    sb.wire_chain([p_a5, Vector2.from_xy(p_a5.x + from_mm(10.16), p_a5.y),
                   Vector2.from_xy(p_a5.x + from_mm(10.16), p_m2_1.y), p_m2_1])
    sb.wire_chain([p_a6, Vector2.from_xy(p_a6.x + from_mm(10.16), p_a6.y),
                   Vector2.from_xy(p_a6.x + from_mm(10.16), p_m2_2.y), p_m2_2])
    sb.wire(sb.pin(c2, "1"), Vector2.from_xy(sb.pin(c2, "1").x, p_m2_1.y))
    sb.wire(sb.pin(c2, "2"), Vector2.from_xy(sb.pin(c2, "2").x, p_m2_2.y))
    sb.junction(Vector2.from_xy(sb.pin(c2, "1").x, p_m2_1.y))
    sb.junction(Vector2.from_xy(sb.pin(c2, "2").x, p_m2_2.y))

    sb.finish()
    print(f"[OK] Built KiCad 11 schematic: {proj_dir.name}")


# ==============================================================================
# Project 8: PoC-1 Bench Schematic (USB-C ESP32 + INA226 + MX1508)
# ==============================================================================
def gen_poc_bench_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "poc-bench"
    write_project_lib_tables(proj_dir)
    sch_path = proj_dir / "cada-poc-bench-schematic.kicad_sch"

    sb = SchBuilder(kicad, sch_path, paper="A3")
    gb1 = sb.place("Device:Battery", "GB1", "3S Ni-MH 3,6 V", 45.72, 104.14)
    p_gbg = sb.stub_gnd(gb1, "2", dy_mm=7.62)
    sb.place_power("power:PWR_FLAG", p_gbg)
    sa1 = sb.place("Switch:SW_SPDT", "SA1", "SA1 ON/OFF", 76.20, 88.90)
    sb.wire_chain([sb.pin(gb1, "1"), Vector2.from_xy(sb.pin(gb1, "1").x, sb.pin(sa1, "2").y), sb.pin(sa1, "2")])
    sb.nc(sb.pin(sa1, "3"))

    u1 = sb.place("CadaCar:INA226_0x41", "U1", "INA226 (0x40/0x41)", 129.54, 93.98)
    p_sa_on, p_inp, p_vbus = sb.pin(sa1, "1"), sb.pin(u1, "1"), sb.pin(u1, "2")
    jx = p_inp.x - from_mm(5.08)
    sb.wire_chain([p_sa_on, Vector2.from_xy(jx, p_sa_on.y), Vector2.from_xy(jx, p_inp.y), p_inp])
    sb.junction(Vector2.from_xy(jx, p_inp.y))
    sb.wire_chain([Vector2.from_xy(jx, p_inp.y), Vector2.from_xy(jx, p_vbus.y), p_vbus])
    sb.stub_power(u1, "3", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_gnd(u1, "4", dx_mm=-5.08, dy_mm=7.62)
    sb.stub_label(u1, "6", "I2C_SDA", dx_mm=7.62)
    sb.stub_label(u1, "7", "I2C_SCL", dx_mm=7.62)
    sb.nc(sb.pin(u1, "8"))
    p_vsys = sb.stub_label(u1, "5", "V_SYS", dx_mm=10.16)
    sb.place_power("power:PWR_FLAG", p_vsys)

    xs1 = sb.place("CadaCar:Conn_2Pin_R", "XS1", "USB Type-C (5 V)", 55.88, 172.72)
    sb.stub_gnd(xs1, "2", dx_mm=5.08, dy_mm=5.08)

    u2 = sb.place("CadaCar:ESP32_PoC_Bench", "U2", "ESP32 (Terminal Adapter)", 129.54, 185.42)
    sb.wire_chain([sb.pin(xs1, "1"), Vector2.from_xy(sb.pin(u2, "1").x, sb.pin(xs1, "1").y), sb.pin(u2, "1")])
    sb.place_power("power:PWR_FLAG", Vector2.from_xy(sb.pin(xs1, "1").x + from_mm(5.08), sb.pin(xs1, "1").y))
    sb.stub_gnd(u2, "3", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_power(u2, "2", "power:+3V3", dx_mm=7.62, dy_mm=0.0)
    sb.stub_label(u2, "5", "I2C_SCL", dx_mm=7.62)
    sb.stub_label(u2, "4", "I2C_SDA", dx_mm=7.62)
    sb.stub_label(u2, "6", "DRV_IN1", dx_mm=7.62)
    sb.stub_label(u2, "7", "DRV_IN2", dx_mm=7.62)
    sb.stub_label(u2, "8", "STR_IN3", dx_mm=7.62)
    sb.stub_label(u2, "9", "STR_IN4", dx_mm=7.62)

    u3 = sb.place("CadaCar:MX1508_PoC_Bench", "U3", "MX1508 (2 канали)", 254.00, 152.40)
    sb.stub_label(u3, "1", "V_SYS", dx_mm=-7.62)
    sb.stub_label(u3, "2", "DRV_IN1", dx_mm=-7.62)
    sb.stub_label(u3, "3", "DRV_IN2", dx_mm=-7.62)
    sb.stub_label(u3, "4", "STR_IN3", dx_mm=-7.62)
    sb.stub_label(u3, "5", "STR_IN4", dx_mm=-7.62)
    sb.stub_gnd(u3, "6", dx_mm=-5.08, dy_mm=5.08)

    m1 = sb.place("Motor:Motor_DC", "M1", "260SC (Тяга)", 335.28, 144.78)
    c1 = sb.place("Device:C", "C1", "100 нФ", 307.34, 144.78)
    sb.wire_chain([sb.pin(u3, "7"), Vector2.from_xy(sb.pin(m1, "1").x, sb.pin(u3, "7").y), sb.pin(m1, "1")])
    sb.wire_chain([sb.pin(u3, "8"), Vector2.from_xy(sb.pin(m1, "2").x, sb.pin(u3, "8").y), sb.pin(m1, "2")])
    sb.wire(sb.pin(c1, "1"), Vector2.from_xy(sb.pin(c1, "1").x, sb.pin(u3, "7").y))
    sb.wire(sb.pin(c1, "2"), Vector2.from_xy(sb.pin(c1, "2").x, sb.pin(u3, "8").y))
    sb.junction(Vector2.from_xy(sb.pin(c1, "1").x, sb.pin(u3, "7").y))
    sb.junction(Vector2.from_xy(sb.pin(c1, "2").x, sb.pin(u3, "8").y))

    m2 = sb.place("Motor:Motor_DC", "M2", "F130 (Кермо)", 335.28, 165.10)
    c2 = sb.place("Device:C", "C2", "100 нФ", 307.34, 165.10)
    sb.wire_chain([sb.pin(u3, "9"), Vector2.from_xy(sb.pin(m2, "1").x, sb.pin(u3, "9").y), sb.pin(m2, "1")])
    sb.wire_chain([sb.pin(u3, "10"), Vector2.from_xy(sb.pin(m2, "2").x, sb.pin(u3, "10").y), sb.pin(m2, "2")])
    sb.wire(sb.pin(c2, "1"), Vector2.from_xy(sb.pin(c2, "1").x, sb.pin(u3, "9").y))
    sb.wire(sb.pin(c2, "2"), Vector2.from_xy(sb.pin(c2, "2").x, sb.pin(u3, "10").y))
    sb.junction(Vector2.from_xy(sb.pin(c2, "1").x, sb.pin(u3, "9").y))
    sb.junction(Vector2.from_xy(sb.pin(c2, "2").x, sb.pin(u3, "10").y))

    sb.finish()
    print(f"[OK] Built KiCad 11 schematic: {proj_dir.name}")


# ==============================================================================
# Project 9: PoC Autonomous Power Schematic (with 3-pin J_BAT DG301-5.0-3P12)
# ==============================================================================
def gen_poc_autonomous_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "poc-autonomous"
    write_project_lib_tables(proj_dir)
    sch_path = proj_dir / "cada-poc-autonomous-schematic.kicad_sch"

    sb = SchBuilder(kicad, sch_path, paper="A3")
    gb1 = sb.place("Device:Battery", "GB1", "3S Ni-MH 3,6 V", 38.10, 96.52)
    p_gbg = sb.stub_gnd(gb1, "2", dy_mm=7.62)
    sb.place_power("power:PWR_FLAG", p_gbg)
    sa1 = sb.place("Switch:SW_SPDT", "SA1", "SA1 SPDT", 58.42, 78.74)
    sb.wire_chain([sb.pin(gb1, "1"), Vector2.from_xy(sb.pin(gb1, "1").x, sb.pin(sa1, "2").y), sb.pin(sa1, "2")])

    j1 = sb.place("CadaCar:Conn_3Pin_Bat", "J1", "J_BAT DG301-5.0-3P12", 55.88, 109.22)
    sb.stub_label(j1, "1", "+BAT", dx_mm=5.08)
    p_g1, p_g2 = sb.pin(j1, "2"), sb.pin(j1, "3")
    gx = p_g1.x + from_mm(5.08)
    sb.wire_chain([p_g1, Vector2.from_xy(gx, p_g1.y), Vector2.from_xy(gx, p_g2.y), p_g2])
    sb.junction(Vector2.from_xy(gx, p_g2.y))
    sb.wire(Vector2.from_xy(gx, p_g2.y), Vector2.from_xy(gx, p_g2.y + from_mm(7.62)))
    sb.place_power("power:GND", Vector2.from_xy(gx, p_g2.y + from_mm(7.62)))

    xs1 = sb.place("CadaCar:Conn_2Pin_R", "XS1", "J_CHG (OFF)", 55.88, 134.62)
    sb.wire_chain([sb.pin(sa1, "3"), Vector2.from_xy(sb.pin(xs1, "1").x + from_mm(7.62), sb.pin(sa1, "3").y),
                   Vector2.from_xy(sb.pin(xs1, "1").x + from_mm(7.62), sb.pin(xs1, "1").y), sb.pin(xs1, "1")])
    sb.stub_gnd(xs1, "2", dx_mm=5.08, dy_mm=5.08)

    u1 = sb.place("CadaCar:INA226_0x41", "U1", "INA226 (0x41, A0->VS)", 109.22, 83.82)
    p_sa_on, p_inp, p_vbus = sb.pin(sa1, "1"), sb.pin(u1, "1"), sb.pin(u1, "2")
    jx = p_inp.x - from_mm(5.08)
    sb.wire_chain([p_sa_on, Vector2.from_xy(jx, p_sa_on.y), Vector2.from_xy(jx, p_inp.y), p_inp])
    sb.junction(Vector2.from_xy(jx, p_inp.y))
    sb.wire_chain([Vector2.from_xy(jx, p_inp.y), Vector2.from_xy(jx, p_vbus.y), p_vbus])
    sb.label("+BAT", Vector2.from_xy(jx - from_mm(5.08), p_sa_on.y))
    sb.stub_power(u1, "3", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_gnd(u1, "4", dx_mm=-5.08, dy_mm=7.62)
    sb.stub_label(u1, "6", "I2C_SDA", dx_mm=7.62)
    sb.stub_label(u1, "7", "I2C_SCL", dx_mm=7.62)
    sb.stub_label(u1, "8", "INA_ALERT", dx_mm=7.62)
    p_vsys = sb.stub_label(u1, "5", "V_SYS", dx_mm=12.70)
    sb.place_power("power:PWR_FLAG", p_vsys)

    u4 = sb.place("CadaCar:MT3608_Boost", "U4", "MT3608 (5,00 В)", 93.98, 172.72)
    c1 = sb.place("Device:C_Polarized", "C1", "470 мкФ", 63.50, 177.80)
    c2 = sb.place("Device:C_Polarized", "C2", "470 мкФ", 124.46, 177.80)
    sb.stub_label(u4, "1", "V_SYS", dx_mm=-7.62)
    sb.stub_label(c1, "1", "V_SYS", dy_mm=-5.08)
    sb.stub_gnd(c1, "2", dy_mm=5.08)
    sb.stub_gnd(u4, "2", dx_mm=-5.08, dy_mm=7.62)
    sb.stub_gnd(u4, "4", dx_mm=5.08, dy_mm=7.62)
    sb.stub_label(u4, "3", "+5V_LOGIC", dx_mm=7.62)
    sb.stub_label(c2, "1", "+5V_LOGIC", dy_mm=-5.08)
    sb.stub_gnd(c2, "2", dy_mm=5.08)

    jp1 = sb.place("Jumper:Jumper_2_Bridged", "JP1", "JP_VIN", 152.40, 165.10)
    sb.stub_label(jp1, "1", "+5V_LOGIC", dx_mm=-5.08)
    p_jp2 = sb.stub_label(jp1, "2", "ESP_VIN", dx_mm=5.08)
    sb.place_power("power:PWR_FLAG", p_jp2)

    u2 = sb.place("CadaCar:ESP32_PoC_Auto", "U2", "ESP32 (SoftAP Wi-Fi)", 198.12, 182.88)
    sb.stub_label(u2, "1", "ESP_VIN", dx_mm=-7.62)
    sb.stub_label(u2, "2", "INA_ALERT", dx_mm=-7.62)
    sb.stub_gnd(u2, "3", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_power(u2, "4", "power:+3V3", dx_mm=7.62, dy_mm=0.0)
    sb.stub_label(u2, "5", "I2C_SCL", dx_mm=7.62)
    sb.stub_label(u2, "6", "I2C_SDA", dx_mm=7.62)
    sb.stub_label(u2, "7", "DRV_IN1", dx_mm=7.62)
    sb.stub_label(u2, "8", "DRV_IN2", dx_mm=7.62)
    sb.stub_label(u2, "9", "STR_IN3", dx_mm=7.62)
    sb.stub_label(u2, "10", "STR_IN4", dx_mm=7.62)

    r1 = sb.place("Device:R", "R1", "10 кОм", 154.94, 185.42)
    sb.stub_power(r1, "1", "power:+3V3", dy_mm=-5.08)
    sb.stub_label(r1, "2", "INA_ALERT", dx_mm=5.08)

    u5 = sb.place("CadaCar:OLED_SSD1306_4P", "U5", "OLED SSD1306 (0x3C)", 254.00, 83.82)
    sb.stub_gnd(u5, "1", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_power(u5, "2", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_label(u5, "3", "I2C_SCL", dx_mm=-7.62)
    sb.stub_label(u5, "4", "I2C_SDA", dx_mm=-7.62)

    c4 = sb.place("Device:C_Polarized", "C4", "10 мкФ", 254.00, 144.78)
    c5 = sb.place("Device:C", "C5", "100 нФ", 266.70, 144.78)
    sb.stub_power(c4, "1", "power:+3V3", dy_mm=-5.08)
    sb.stub_gnd(c4, "2", dy_mm=5.08)
    sb.stub_power(c5, "1", "power:+3V3", dy_mm=-5.08)
    sb.stub_gnd(c5, "2", dy_mm=5.08)

    c3 = sb.place("Device:C_Polarized", "C3", "470 мкФ", 287.02, 165.10)
    sb.stub_label(c3, "1", "V_SYS", dy_mm=-5.08)
    sb.stub_gnd(c3, "2", dy_mm=5.08)

    u3 = sb.place("CadaCar:MX1508_PoC_Bench", "U3", "MX1508 (2 канали)", 320.04, 187.96)
    sb.stub_label(u3, "1", "V_SYS", dx_mm=-7.62)
    sb.stub_label(u3, "2", "DRV_IN1", dx_mm=-7.62)
    sb.stub_label(u3, "3", "DRV_IN2", dx_mm=-7.62)
    sb.stub_label(u3, "4", "STR_IN3", dx_mm=-7.62)
    sb.stub_label(u3, "5", "STR_IN4", dx_mm=-7.62)
    sb.stub_gnd(u3, "6", dx_mm=-5.08, dy_mm=5.08)

    m1 = sb.place("Motor:Motor_DC", "M1", "260SC (Тяга)", 375.92, 180.34)
    m2 = sb.place("Motor:Motor_DC", "M2", "F130 (Кермо)", 375.92, 200.66)
    sb.wire_chain([sb.pin(u3, "7"), Vector2.from_xy(sb.pin(m1, "1").x, sb.pin(u3, "7").y), sb.pin(m1, "1")])
    sb.wire_chain([sb.pin(u3, "8"), Vector2.from_xy(sb.pin(m1, "2").x, sb.pin(u3, "8").y), sb.pin(m1, "2")])
    sb.wire_chain([sb.pin(u3, "9"), Vector2.from_xy(sb.pin(m2, "1").x, sb.pin(u3, "9").y), sb.pin(m2, "1")])
    sb.wire_chain([sb.pin(u3, "10"), Vector2.from_xy(sb.pin(m2, "2").x, sb.pin(u3, "10").y), sb.pin(m2, "2")])

    sb.finish()
    print(f"[OK] Built KiCad 11 schematic: {proj_dir.name}")


PROJECTS = [
    ("floor1-power-drives", gen_floor1_project),
    ("floor2-esp32-sensors", gen_floor2_project),
    ("poc-main-m1", gen_poc_main_m1_project),
    ("poc-main-m2", gen_poc_main_m2_project),
    ("front-f1-sensors", gen_front_f1_project),
    ("front-f2-camera", gen_front_f2_project),
    ("stock-chassis", gen_stock_chassis_project),
    ("poc-bench", gen_poc_bench_project),
    ("poc-autonomous", gen_poc_autonomous_project),
]


def main() -> None:
    ensure_global_lib_tables()
    selected = set(sys.argv[1:]) if len(sys.argv) > 1 else None
    for name, builder in PROJECTS:
        if selected and name not in selected:
            continue
        with KiCad(headless=True, kicad_cli_path=KICAD11_CLI, timeout_ms=30000) as kicad:
            assert kicad.check_version()
            builder(kicad)


if __name__ == "__main__":
    main()
