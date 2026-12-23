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

from vrml_cadacar import FLOOR1_SOLDER_BUSES, build_floor1_perfboard_and_jumpers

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
from kipy.common_types import PageSettings, TitleBlockInfo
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
    def __init__(self, kicad: KiCad, sch_path: Path, paper: str = "A3", title: str = "") -> None:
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
        tb = TitleBlockInfo()
        tb.title = title or sch_path.stem
        tb.date = "2026-04-20"
        tb.revision = "1.1"
        tb.company = "CaDA Automotive DIY Project"
        self.sch.set_title_block(tb)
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

    def place_jw(self, jw_ref: str, jw_fp: str, x_mm: float, y_mm: float, *, ori: int = SSO.SSO_0, pwr_drv: bool = False) -> SchematicSymbolInstance:
        sym_id = "CadaCar:WireJumper_Pwr" if pwr_drv else "CadaCar:WireJumper"
        inst = self.place(sym_id, jw_ref, jw_ref, x_mm, y_mm, fp=jw_fp, ori=ori)
        inst.reference_field.visible = False
        inst.value_field.visible = False
        inst.proto.ClearField("definition")
        self.sch.update_items([inst])
        return inst

    def stub_jw_label(
        self,
        inst: SchematicSymbolInstance,
        pin_num: str,
        jw_ref: str,
        jw_fp: str,
        net_name: str,
        *,
        dx_mm: float = -10.16,
        dy_mm: float = 0.0,
        pwr_drv: bool = False,
    ) -> Vector2:
        """Inline `WireJumper` stub: `Pin 2` on component pin, `Pin 1` on `net_name` label."""
        p0 = self.pin(inst, pin_num)
        x0, y0 = to_mm(p0.x), to_mm(p0.y)
        if dy_mm != 0.0 and dx_mm == 0.0:
            ori = SSO.SSO_270 if dy_mm < 0 else SSO.SSO_90
            s_dir = -1.0 if dy_mm < 0 else 1.0
            jw = self.place_jw(jw_ref, jw_fp, x0, y0 + s_dir * 3.81, ori=ori, pwr_drv=pwr_drv)
            p_end = Vector2.from_xy(p0.x, p0.y + from_mm(s_dir * max(abs(dy_mm), 7.62)))
            self.wire(p0, self.pin(jw, "2"))
            self.wire(self.pin(jw, "1"), p_end)
            self.label(net_name, p_end, spin=SchematicLabelSpinStyle.SLSS_LEFT)
            return p_end
        ori = SSO.SSO_0 if dx_mm < 0 else SSO.SSO_180
        s_dir = -1.0 if dx_mm < 0 else 1.0
        jw = self.place_jw(jw_ref, jw_fp, x0 + s_dir * 3.81, y0, ori=ori, pwr_drv=pwr_drv)
        p_end = Vector2.from_xy(p0.x + from_mm(s_dir * max(abs(dx_mm), 7.62)), p0.y)
        self.wire(p0, self.pin(jw, "2"))
        self.wire(self.pin(jw, "1"), p_end)
        spin = SchematicLabelSpinStyle.SLSS_RIGHT if dx_mm < 0 else SchematicLabelSpinStyle.SLSS_LEFT
        self.label(net_name, p_end, spin=spin)
        return p_end

    def stub_jw_power(
        self,
        inst: SchematicSymbolInstance,
        pin_num: str,
        jw_ref: str,
        jw_fp: str,
        pwr_sym: str,
        *,
        dx_mm: float = 0.0,
        dy_mm: float = 0.0,
        pwr_drv: bool = False,
    ) -> Vector2:
        """Inline `WireJumper` stub: `Pin 2` on component pin, `Pin 1` on power symbol (`GND` / `+3V3`)."""
        p0 = self.pin(inst, pin_num)
        x0, y0 = to_mm(p0.x), to_mm(p0.y)
        if dy_mm != 0.0:
            pm = Vector2.from_xy(p0.x + from_mm(dx_mm), p0.y) if dx_mm != 0.0 else p0
            if dx_mm != 0.0:
                self.wire(p0, pm)
            xm, ym = to_mm(pm.x), to_mm(pm.y)
            s_dir = 1.0 if dy_mm > 0 else -1.0
            ori = SSO.SSO_90 if dy_mm > 0 else SSO.SSO_270
            jw = self.place_jw(jw_ref, jw_fp, xm, ym + s_dir * 3.81, ori=ori, pwr_drv=pwr_drv)
            p_end = Vector2.from_xy(pm.x, pm.y + from_mm(s_dir * max(abs(dy_mm), 7.62)))
            self.wire(pm, self.pin(jw, "2"))
            self.wire(self.pin(jw, "1"), p_end)
            self.place_power(pwr_sym, p_end)
            return p_end
        s_dir = -1.0 if dx_mm < 0 else 1.0
        ori = SSO.SSO_0 if dx_mm < 0 else SSO.SSO_180
        jw = self.place_jw(jw_ref, jw_fp, x0 + s_dir * 3.81, y0, ori=ori, pwr_drv=pwr_drv)
        p_end = Vector2.from_xy(p0.x + from_mm(s_dir * max(abs(dx_mm), 7.62)), p0.y)
        self.wire(p0, self.pin(jw, "2"))
        self.wire(self.pin(jw, "1"), p_end)
        self.place_power(pwr_sym, p_end)
        return p_end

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

        # Column letters A..R / A..N & row numbers 01..24 placed cleanly OUTSIDE Edge.Cuts and connector overhangs
        last_col = COL_LETTERS[self.ncols - 1]
        y_top_lbl = self.y_min - 5.2
        y_bot_lbl = self.y_max + 2.8
        for ci in range(self.ncols):
            ch = COL_LETTERS[ci]
            x = self.col_a_x + ci * P
            items.append(self._make_text(ch, x, y_top_lbl, BoardLayer.BL_F_Fab, 1.05, mirrored=False))
            items.append(self._make_text(ch, x, y_bot_lbl, BoardLayer.BL_F_Fab, 1.05, mirrored=False))
            items.append(self._make_text(ch, x, y_top_lbl, BoardLayer.BL_B_Fab, 1.05, mirrored=True))
            items.append(self._make_text(ch, x, y_bot_lbl, BoardLayer.BL_B_Fab, 1.05, mirrored=True))

        x_l_lbl = self.x_min - 6.5
        x_r_lbl = self.x_max + 7.2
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
        items.append(self._make_text(f"TOP (A -> {last_col})  |  FRONT", xc, self.y_min - 8.6, BoardLayer.BL_F_Fab, 1.35, mirrored=False))
        items.append(self._make_text(f"BOTTOM MIRRORED ({last_col} -> A)  |  FRONT", xc, self.y_min - 8.6, BoardLayer.BL_B_Fab, 1.30, mirrored=True))
        items.append(self._make_text("REAR", xc, self.y_max + 6.8, BoardLayer.BL_F_Fab, 1.30, mirrored=False))
        items.append(self._make_text("REAR", xc, self.y_max + 6.8, BoardLayer.BL_B_Fab, 1.30, mirrored=True))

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
            # Keep assembly views crisp: show ONLY concise Reference designators, never verbose Values/nomenclature
            fp.value_field.visible = False
            if hide_silk_refs:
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

        # Grid aligned EXACTLY to 2.54 mm hole pitch (STEP = P/8 = 0.3175 mm)
        # Both offsets are multiples of 8 so EVERY FR4 hole has gx % 8 == 0 and gy % 8 == 0,
        # and mid-corridors between hole rows/cols sit cleanly at % 8 == 4 (1.27 mm from every hole)!
        STEP = P / 8.0
        gx0 = self.col_a_x - 8 * STEP   # 2.54 mm
        gy0 = self.row_1_y - 16 * STEP  # 2.54 mm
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

        # Physical 2.54 mm FR4 perfboard hole matrix: EVERY layer-change Via MUST land on an unoccupied FR4 hole!
        pad_hole_cells: set[tuple[int, int]] = {to_grid(px, py) for px, py, _, _ in all_pads}
        free_hole_cells: set[tuple[int, int]] = {
            to_grid(*self.hole_xy(r, COL_LETTERS[ci]))
            for ci in range(self.ncols)
            for r in range(1, self.nrows + 1)
        } - pad_hole_cells

        # Build pad keepout lookup: between 2.54 mm pads (rad ~0.82 mm), midpoint is 1.27 mm -> r_trk = rad + 0.34 (~1.16 mm < 1.27 mm!)
        pad_block: dict[tuple[int, int], set[str]] = {}
        pad_near: dict[tuple[int, int], set[str]] = {}
        via_pad_block: dict[tuple[int, int], set[str]] = {}
        for px, py, nname, rad in all_pads:
            pgx, pgy = to_grid(px, py)
            r_trk = rad + 0.35  # safe for 0.22..0.35 mm track + >=0.20 mm DRC clearance
            r_near = rad + 0.70
            r_via = rad + 0.72  # safe for 1.00 mm perfboard hole via (r=0.50) + >=0.20 mm DRC clearance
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
            # STRICT PERFBOARD INVARIANT: every F.Cu <-> B.Cu transition MUST pass through an unoccupied 2.54 mm FR4 hole!
            if (gx, gy) not in free_hole_cells:
                return False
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
            while pq and expansions < 500000:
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
                    # Route transit tracks along clean mid-corridors (%8==4) between FR4 hole rows/cols
                    # so unoccupied 2.54 mm holes (%8==0) remain free for through-hole Via transitions!
                    axis_rem = (ngy % 8) if dx != 0 else (ngx % 8)
                    grid_pen = 0.0 if axis_rem == 4 else (0.12 if axis_rem in (2, 6) else 0.30)
                    step_cost = base_c + hv_pen + grid_pen + (0.25 if (pdir != -1 and pdir != did) else 0.0)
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
                    ng = g + 9.0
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

        for attempt in range(16):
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
                                # Standard 2.54 mm FR4 perfboard hole jumper transition (centered exactly on a free hole!)
                                via.diameter = from_mm(1.00)
                                via.drill_diameter = from_mm(0.55)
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

    def route_solder_buses(self, solder_buses: list[tuple[str, float, list[tuple[int, str]]]]) -> None:
        """Route straight collinear 22 AWG tinned solder buses strictly along 2.54 mm hole centers on B.Cu."""
        fps = self.board.get_footprints()
        net_by_name = {n.name: n for n in self.board.get_nets()}
        pad_net_at_rc: dict[tuple[int, str], object] = {}
        comp_pad_rcs: set[tuple[int, str]] = set()

        for fp in fps:
            ref = fp.reference_field.text.value
            if ref.startswith(("JW", "H")):
                continue
            for pad in fp.definition.pads:
                px, py = to_mm(pad.position.x), to_mm(pad.position.y)
                ci = round((px - self.col_a_x) / P)
                ri = round((py - self.row_1_y) / P) + 1
                if 0 <= ci < self.ncols and 1 <= ri <= self.nrows:
                    rc_key = (ri, COL_LETTERS[ci])
                    comp_pad_rcs.add(rc_key)
                    if pad.net and pad.net.name:
                        pad_net_at_rc[rc_key] = pad.net

        items: list = []
        for net_hint, w_mm, pts in solder_buses:
            net_obj = net_by_name.get(net_hint)
            if net_obj is None:
                for pt in pts:
                    if pt in pad_net_at_rc:
                        net_obj = pad_net_at_rc[pt]
                        break
            if net_obj is None:
                raise RuntimeError(f"Could not resolve net for solder bus {net_hint!r} at {pts}")

            for (r1, c1), (r2, c2) in zip(pts, pts[1:]):
                trk = Track()
                trk.layer = BoardLayer.BL_B_Cu
                trk.width = from_mm(w_mm)
                trk.start = self.hole_v2(r1, c1)
                trk.end = self.hole_v2(r2, c2)
                trk.net = net_obj
                items.append(trk)

        if items:
            self.board.create_items(items)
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

    occupied_f1_holes = (
        [(r, c) for r in range(4, 11) for c in ("A", "B")]  # XP1 14P (04A..10B)
        + [(1, "L"), (1, "M"), (1, "N"), (1, "O")]          # XP2 4P
        + [(1, "H"), (1, "I")]                              # J3 M2 (01H..01I)
        + [(15, "R"), (17, "R"), (19, "R"), (21, "R"), (22, "R")]  # J1 + XS1 right edge
        + [(24, "M"), (24, "O"), (23, "E"), (23, "F")]      # XS2 + J2 M1 rear
        + [(21, "H"), (21, "I"), (21, "J"), (21, "K")]      # U19 rear OLED
        + [(24, "B"), (24, "C"), (24, "D"), (23, "C"), (22, "B"), (23, "B"), (22, "D"), (23, "D")]  # J4, J5, R7, R8
        + [(22, "M"), (22, "O"), (20, "M"), (20, "P"), (20, "Q")]  # VD1, R1, TP1
        + [(r, "J") for r in range(12, 20)] + [(15, "P"), (17, "P")]  # U1 INA226_Direct_8plus2
        + [(3, "D"), (4, "D"), (3, "C"), (2, "C")]          # U2 +/GND & C1
        + [(r, "E") for r in range(7, 11)] + [(r, "K") for r in range(7, 11)]  # U2 IN1..4 & Motor A/B
        + [(14, "B"), (14, "D"), (19, "B"), (19, "D"), (20, "A"), (21, "A"), (12, "C"), (13, "C"), (12, "B")]  # U4, C4, C5, TP2
        + [(4, "O"), (4, "Q"), (8, "O"), (8, "Q"), (8, "M"), (7, "M"), (3, "P"), (2, "P"), (3, "O")]  # U5, C6, C7, TP3
    )
    jws = build_floor1_perfboard_and_jumpers(occupied_f1_holes)

    sb = SchBuilder(
        kicad,
        sch_path,
        paper="A4",
        title="CaDA v2.0 - Плата 1 (Силова)",
    )

    # Sync 3D FR4 perfboard carrier (HASL rings, 3D silkscreen A..R/01..24, 3D tinned solder buses)
    sb.place("CadaCar:Mechanical_Sync", "H5", "FR4_Floor1", 20.32, 177.80, fp="CadaCar:Perfboard_FR4_Floor1")

    # Off-board chassis components (GB1 at y=83.82, SA1 at y=58.42 -> 25 mm vertical separation, XS1 at x=43.18!)
    gb1 = sb.place("Device:Battery", "GB1", "3S Ni-MH", 15.24, 83.82, exclude_from_board=True)
    p_gb_2 = sb.pin(gb1, "2")
    p_gb_mid = Vector2.from_xy(p_gb_2.x, p_gb_2.y + from_mm(8.89))
    p_gb_gnd = Vector2.from_xy(p_gb_2.x, p_gb_2.y + from_mm(12.70))
    p_gb_flg = Vector2.from_xy(p_gb_2.x + from_mm(7.62), p_gb_2.y + from_mm(6.35))
    sb.wire(p_gb_2, p_gb_gnd)
    sb.wire_chain([p_gb_mid, Vector2.from_xy(p_gb_flg.x, p_gb_mid.y), p_gb_flg])
    sb.junction(p_gb_mid)
    sb.place_power("power:GND", p_gb_gnd)
    sb.place_power("power:PWR_FLAG", p_gb_flg)

    sa1 = sb.place("Switch:SW_SPDT", "SA1", "SA1 ON/OFF", 40.64, 58.42, exclude_from_board=True)
    p_gb_pos = sb.pin(gb1, "1")
    p_sa_com = sb.pin(sa1, "2")
    sb.wire_chain([p_gb_pos, Vector2.from_xy(p_gb_pos.x, p_sa_com.y), p_sa_com])
    sb.label("BAT_RAW", Vector2.from_xy(p_gb_pos.x + from_mm(2.54), p_sa_com.y), spin=SchematicLabelSpinStyle.SLSS_RIGHT)

    # XS1 (J_CHG right edge 20R..21R) placed at x=43.18, y=91.44
    xs1 = sb.place("CadaCar:Conn_2Pin_R", "XS1", "J_CHG (3,6 В)", 43.18, 91.44, fp="CadaCar:DC308_2.54_2P_Right")
    p_sa_off = sb.pin(sa1, "3")
    p_xs1_p = sb.pin(xs1, "1")
    sb.wire_chain([p_sa_off, Vector2.from_xy(p_xs1_p.x + from_mm(2.54), p_sa_off.y),
                   Vector2.from_xy(p_xs1_p.x + from_mm(2.54), p_xs1_p.y), p_xs1_p])
    sb.stub_gnd(xs1, "2", dx_mm=5.08, dy_mm=5.08)

    # On-board 3-pin J1 / J_BAT (DG301-5.0-3P12 on right edge 13R, 15R, 17R: 1=+BAT, 2=GND1, 3=GND2 bridged!)
    j_bat = sb.place("CadaCar:Conn_3Pin_Bat", "J1", "J_BAT DG301-5.0-3P12", 43.18, 119.38, fp="CadaCar:DG301_5.0_3P_Right")
    p_jbat_1 = sb.pin(j_bat, "1")
    p_jbat_end = Vector2.from_xy(p_jbat_1.x + from_mm(7.62), p_jbat_1.y)
    sb.wire(p_jbat_1, p_jbat_end)
    sb.label("+BAT", p_jbat_end, spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    p_g1 = sb.pin(j_bat, "2")
    p_g2 = sb.pin(j_bat, "3")
    gx = p_g1.x + from_mm(5.08)
    sb.wire_chain([p_g1, Vector2.from_xy(gx, p_g1.y), Vector2.from_xy(gx, p_g2.y), p_g2])
    sb.junction(Vector2.from_xy(gx, p_g2.y))
    p_g_bot = Vector2.from_xy(gx, p_g2.y + from_mm(5.08))
    sb.wire(Vector2.from_xy(gx, p_g2.y), p_g_bot)
    sb.place_power("power:GND", p_g_bot)

    # U1: INA226 (0x41, direct-soldered 8-pin header 10K..17K + 2 shunt pins 13Q=IN+, 15Q=IN- 6 cols apart!)
    u1 = sb.place("CadaCar:INA226_0x41", "U1", "INA226 (0x41)", 83.82, 68.58, fp="CadaCar:INA226_Direct_8plus2")
    p_sa_on = sb.pin(sa1, "1")
    p_u1_inp = sb.pin(u1, "1")
    p_u1_vbus = sb.pin(u1, "2")
    j_x = p_u1_inp.x - from_mm(7.62)
    sb.wire_chain([p_sa_on, Vector2.from_xy(j_x, p_sa_on.y), Vector2.from_xy(j_x, p_u1_inp.y), p_u1_inp])
    sb.junction(Vector2.from_xy(j_x, p_u1_inp.y))
    jw17 = sb.place_jw("JW17", jws["JW17"][0], to_mm(j_x) + 3.81, to_mm(p_u1_vbus.y), ori=SSO.SSO_0)
    sb.wire_chain([Vector2.from_xy(j_x, p_u1_inp.y), Vector2.from_xy(j_x, p_u1_vbus.y), sb.pin(jw17, "1")])
    sb.wire(sb.pin(jw17, "2"), p_u1_vbus)
    sb.label("+BAT", Vector2.from_xy(j_x - from_mm(2.54), p_sa_on.y))

    sb.stub_label(u1, "3", "3V3_IO", dx_mm=-7.62)
    sb.stub_gnd(u1, "4", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_label(u1, "6", "I2C_SDA", dx_mm=7.62)
    sb.stub_label(u1, "7", "I2C_SCL", dx_mm=7.62)
    sb.stub_jw_label(u1, "8", "JW12", jws["JW12"][0], "INA_ALERT", dx_mm=7.62)

    p_u1_inm = sb.pin(u1, "5")
    vsys_x = p_u1_inm.x + from_mm(7.62)
    p_vsys = Vector2.from_xy(vsys_x, p_u1_inm.y)
    sb.wire(p_u1_inm, p_vsys)
    sb.junction(p_vsys)
    sb.label("V_SHUNT", p_vsys, spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    jw19 = sb.place_jw("JW19", jws["JW19"][0], to_mm(vsys_x) + 3.81, to_mm(p_u1_inm.y), ori=SSO.SSO_0)
    sb.wire(p_vsys, sb.pin(jw19, "1"))
    p_vsys_main = Vector2.from_xy(vsys_x + from_mm(8.89), p_u1_inm.y)
    sb.wire(sb.pin(jw19, "2"), p_vsys_main)
    sb.junction(p_vsys_main)
    p_vsys_flg = Vector2.from_xy(p_vsys_main.x, p_vsys_main.y - from_mm(2.54))
    sb.wire(p_vsys_main, p_vsys_flg)
    sb.place_power("power:PWR_FLAG", p_vsys_flg)
    p_vsys_end = Vector2.from_xy(vsys_x + from_mm(13.97), p_u1_inm.y)
    sb.wire(p_vsys_main, p_vsys_end)
    sb.label("V_SYS", p_vsys_end, spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    tp1 = sb.place("Connector:TestPoint", "TP1", "V_SYS", to_mm(p_u1_inm.x) + 3.81, to_mm(p_u1_inm.y) - 6.35, fp="CadaCar:TestPoint_1P_2.54")
    tp1.value_field.visible = False
    tp1.proto.ClearField("definition")
    sb.sch.update_items([tp1])
    p_tp1 = sb.pin(tp1, "1")
    sb.wire(p_tp1, Vector2.from_xy(p_tp1.x, p_u1_inm.y))
    sb.junction(Vector2.from_xy(p_tp1.x, p_u1_inm.y))

    # XS2 (J_WPT) -> JW18 -> VD1 (1N5819) -> R1 (3.33 Ohm) -> V_SYS shunt hub
    xs2 = sb.place("CadaCar:Conn_2Pin_R", "XS2", "J_WPT (5 V)", 40.64, 38.10, fp="CadaCar:DT166_5.0_2P_Rear_WPT")
    sb.stub_gnd(xs2, "2", dx_mm=5.08, dy_mm=5.08)
    vd1 = sb.place("Device:D_Schottky", "VD1", "1N5819", 68.58, 35.56, fp="CadaCar:Diode_DO41_H_P5.08", ori=SSO.SSO_180)
    r1 = sb.place("CadaCar:R_H", "R1", "3,33 Ом", 86.36, 35.56, fp="CadaCar:Res_THT_H_P7.62", ori=SSO.SSO_0)
    jw18 = sb.place_jw("JW18", jws["JW18"][0], 57.15, 35.56, ori=SSO.SSO_0)
    sb.wire(sb.pin(xs2, "1"), sb.pin(jw18, "1"))
    sb.wire(sb.pin(jw18, "2"), sb.pin(vd1, "2"))
    sb.wire(sb.pin(vd1, "1"), sb.pin(r1, "1"))
    p_r1_2 = sb.pin(r1, "2")
    sb.wire_chain([p_r1_2, Vector2.from_xy(vsys_x, p_r1_2.y), p_vsys])

    # C1 (470 uF at 03C+/02C-) + U2 (single direct-soldered MX1508 at 03D..10K: Ch A -> J2 M1, Ch B -> J3 M2!)
    c1 = sb.place("Device:C_Polarized", "C1", "470 мкФ", 119.38, 45.72, fp="CadaCar:Cap_El_P2.54_PlusBot")
    sb.stub_gnd(c1, "2", dy_mm=5.08)

    u2 = sb.place("CadaCar:MX1508_PoC_Bench", "U2", "MX1508 (A:M1, B:M2)", 157.48, 53.34, fp="CadaCar:MX1508_Direct_8x8")
    p_u2_vdd = sb.pin(u2, "1")
    p_c1_p = sb.pin(c1, "1")
    p_c1_j = Vector2.from_xy(p_c1_p.x, p_u2_vdd.y)
    sb.wire_chain([p_c1_p, p_c1_j, p_u2_vdd])
    sb.junction(p_c1_j)
    jw20 = sb.place_jw("JW20", jws["JW20"][0], to_mm(p_c1_p.x) - 3.81, to_mm(p_u2_vdd.y), ori=SSO.SSO_0, pwr_drv=True)
    sb.wire(p_c1_j, sb.pin(jw20, "2"))
    p_jw20_lbl = Vector2.from_xy(p_c1_p.x - from_mm(7.62), p_u2_vdd.y)
    sb.wire(sb.pin(jw20, "1"), p_jw20_lbl)
    sb.label("V_SYS", p_jw20_lbl, spin=SchematicLabelSpinStyle.SLSS_RIGHT)

    p_c1_br_j = Vector2.from_xy(p_c1_p.x + from_mm(3.81), p_u2_vdd.y)
    sb.junction(p_c1_br_j)
    p_c1_br = Vector2.from_xy(p_c1_br_j.x, p_u2_vdd.y - from_mm(3.81))
    sb.wire(p_c1_br_j, p_c1_br)
    sb.label("V_U2", p_c1_br, spin=SchematicLabelSpinStyle.SLSS_RIGHT)

    sb.stub_jw_label(u2, "2", "JW9", jws["JW9"][0], "DRV_IN1", dx_mm=-7.62)
    sb.stub_label(u2, "3", "DRV_IN2", dx_mm=-7.62)
    sb.stub_jw_label(u2, "4", "JW8", jws["JW8"][0], "STR_IN3", dx_mm=-7.62)
    sb.stub_jw_label(u2, "5", "JW7", jws["JW7"][0], "STR_IN4", dx_mm=-7.62)
    sb.stub_gnd(u2, "6", dx_mm=-5.08, dy_mm=5.08)

    j_m1 = sb.place("CadaCar:Conn_2Pin_L", "J2", "M1 (ZL263/211)", 198.12, 43.18, fp="CadaCar:Conn_Motor_2P_Rear")
    jw24 = sb.place_jw("JW24", jws["JW24"][0], 181.61, to_mm(sb.pin(u2, "7").y), ori=SSO.SSO_0)
    sb.wire(sb.pin(u2, "7"), sb.pin(jw24, "1"))
    sb.wire_chain([sb.pin(jw24, "2"), Vector2.from_xy(sb.pin(j_m1, "1").x, sb.pin(u2, "7").y), sb.pin(j_m1, "1")])
    jw25 = sb.place_jw("JW25", jws["JW25"][0], 181.61, to_mm(sb.pin(u2, "8").y), ori=SSO.SSO_0)
    sb.wire(sb.pin(u2, "8"), sb.pin(jw25, "1"))
    sb.wire_chain([sb.pin(jw25, "2"), Vector2.from_xy(sb.pin(j_m1, "2").x, sb.pin(u2, "8").y), sb.pin(j_m1, "2")])

    j_m2 = sb.place("CadaCar:Conn_2Pin_L", "J3", "M2 (ZL263/211)", 198.12, 63.50, fp="CadaCar:Conn_Motor_2P_Fwd")
    jw4 = sb.place_jw("JW4", jws["JW4"][0], 181.61, to_mm(sb.pin(u2, "9").y), ori=SSO.SSO_0)
    sb.wire(sb.pin(u2, "9"), sb.pin(jw4, "1"))
    sb.wire_chain([sb.pin(jw4, "2"), Vector2.from_xy(sb.pin(j_m2, "1").x, sb.pin(u2, "9").y), sb.pin(j_m2, "1")])
    jw5 = sb.place_jw("JW5", jws["JW5"][0], 181.61, to_mm(sb.pin(u2, "10").y), ori=SSO.SSO_0)
    sb.wire(sb.pin(u2, "10"), sb.pin(jw5, "1"))
    sb.wire_chain([sb.pin(jw5, "2"), Vector2.from_xy(sb.pin(j_m2, "2").x, sb.pin(u2, "10").y), sb.pin(j_m2, "2")])

    # U4 (MT3608 #1 +5V_LOGIC at 14A..19D) + C4 (20A/21A), C5 (12C/13C) + TP2 (12B)
    u4 = sb.place("CadaCar:MT3608_Boost", "U4", "MT3608 #1 (5,00 В)", 157.48, 101.60, fp="CadaCar:MT3608_6x4")
    c4 = sb.place("Device:C_Polarized", "C4", "470 мкФ", 124.46, 106.68, fp="CadaCar:Cap_El_P2.54_PlusTop")
    c5 = sb.place("Device:C_Polarized", "C5", "470 мкФ", 185.42, 109.22, fp="CadaCar:Cap_El_P2.54_PlusTop")
    p_u4_in = sb.pin(u4, "1")
    p_c4_1 = sb.pin(c4, "1")
    p_c4_j = Vector2.from_xy(p_c4_1.x, p_u4_in.y)
    sb.wire(p_c4_j, p_u4_in)
    sb.wire(p_c4_j, p_c4_1)
    sb.junction(p_c4_j)
    sb.label("V_U4", p_c4_j, spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    jw27 = sb.place_jw("JW27", jws["JW27"][0], to_mm(p_c4_1.x) - 3.81, to_mm(p_u4_in.y), ori=SSO.SSO_0, pwr_drv=True)
    sb.wire(p_c4_j, sb.pin(jw27, "2"))
    p_jw27_lbl = Vector2.from_xy(p_c4_1.x - from_mm(7.62), p_u4_in.y)
    sb.wire(sb.pin(jw27, "1"), p_jw27_lbl)
    sb.label("V_U2", p_jw27_lbl, spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    sb.stub_gnd(c4, "2", dy_mm=6.35)
    sb.stub_gnd(u4, "2", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_gnd(u4, "4", dx_mm=5.08, dy_mm=5.08)
    p_u4_out = sb.pin(u4, "3")
    p_c5_1 = sb.pin(c5, "1")
    p_c5_j = Vector2.from_xy(p_c5_1.x, p_u4_out.y)
    p_u4_end = Vector2.from_xy(p_c5_1.x + from_mm(12.70), p_u4_out.y)
    sb.wire(p_u4_out, p_u4_end)
    sb.wire(p_c5_j, p_c5_1)
    sb.junction(p_c5_j)
    sb.label("+5V_LOGIC", p_u4_end, spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    tp2 = sb.place("Connector:TestPoint", "TP2", "+5V_LOGIC", to_mm(p_c5_1.x) + 6.35, to_mm(p_u4_out.y) - 6.35, fp="CadaCar:TestPoint_1P_2.54")
    tp2.value_field.visible = False
    tp2.proto.ClearField("definition")
    sb.sch.update_items([tp2])
    sb.wire(sb.pin(tp2, "1"), Vector2.from_xy(sb.pin(tp2, "1").x, p_u4_out.y))
    sb.junction(Vector2.from_xy(sb.pin(tp2, "1").x, p_u4_out.y))
    sb.stub_gnd(c5, "2", dy_mm=6.35)

    # U5 (MT3608 #2 +5V_CAM at 04N..08Q) + C6 (08M/07M), C7 (03P/02P) + TP3 (03O)
    u5 = sb.place("CadaCar:MT3608_Boost", "U5", "MT3608 #2 (5,00 В)", 167.64, 139.70, fp="CadaCar:MT3608_5x4")
    c6 = sb.place("Device:C_Polarized", "C6", "470 мкФ", 132.08, 144.78, fp="CadaCar:Cap_El_P2.54_PlusBot")
    c7 = sb.place("Device:C_Polarized", "C7", "470 мкФ", 195.58, 144.78, fp="CadaCar:Cap_El_P2.54_PlusBot")
    p_u5_in = sb.pin(u5, "1")
    p_c6_1 = sb.pin(c6, "1")
    p_c6_j = Vector2.from_xy(p_c6_1.x, p_u5_in.y)
    p_u5_in_lbl = Vector2.from_xy(p_c6_1.x - from_mm(7.62), p_u5_in.y)
    sb.wire(p_u5_in_lbl, p_u5_in)
    sb.wire(p_c6_j, p_c6_1)
    sb.junction(p_c6_j)
    sb.label("V_SYS", p_u5_in_lbl, spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    sb.stub_gnd(c6, "2", dy_mm=8.89)
    sb.stub_gnd(u5, "2", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_gnd(u5, "4", dx_mm=5.08, dy_mm=5.08)
    p_u5_out = sb.pin(u5, "3")
    p_c7_1 = sb.pin(c7, "1")
    p_c7_j = Vector2.from_xy(p_c7_1.x, p_u5_out.y)
    p_u5_end = Vector2.from_xy(p_c7_1.x + from_mm(12.70), p_u5_out.y)
    sb.wire(p_u5_out, p_u4_end if False else p_u5_end)
    sb.wire(p_c7_j, p_c7_1)
    sb.junction(p_c7_j)
    sb.label("+5V_CAM", p_u5_end, spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    tp3 = sb.place("Connector:TestPoint", "TP3", "+5V_CAM", to_mm(p_c7_1.x) + 6.35, to_mm(p_u5_out.y) - 6.35, fp="CadaCar:TestPoint_1P_2.54")
    tp3.value_field.visible = False
    tp3.proto.ClearField("definition")
    sb.sch.update_items([tp3])
    sb.wire(sb.pin(tp3, "1"), Vector2.from_xy(sb.pin(tp3, "1").x, p_u5_out.y))
    sb.junction(Vector2.from_xy(sb.pin(tp3, "1").x, p_u5_out.y))
    sb.stub_gnd(c7, "2", dy_mm=8.89)

    # Clean standalone 3V3_IO rail PWR_FLAG tie in open upper-right margin
    p_3v3_flg = Vector2.from_xy_mm(228.60, 20.32)
    p_3v3_mid = Vector2.from_xy_mm(228.60, 22.86)
    p_3v3_lbl = Vector2.from_xy_mm(233.68, 22.86)
    sb.wire_chain([p_3v3_flg, p_3v3_mid, p_3v3_lbl])
    sb.place_power("power:PWR_FLAG", p_3v3_flg)
    sb.label("3V3_IO", p_3v3_lbl, spin=SchematicLabelSpinStyle.SLSS_RIGHT)

    # XP1 (IDC 2x7 ZL231-14KG on LEFT edge 04A..10B, mouth facing -X, 1-to-1 with Floor 2!)
    xp1 = sb.place("CadaCar:Conn_J_STACK_14P", "XP1", "ZL231-14KG", 271.78, 55.88, fp="CadaCar:IDC_RA_2x7_ZL231_14KG_Left")
    p_xp1_1 = sb.pin(xp1, "1")
    p_xp1_2 = sb.pin(xp1, "2")
    gx_xp1 = p_xp1_1.x - from_mm(20.32)
    sb.wire_chain([p_xp1_1, Vector2.from_xy(gx_xp1, p_xp1_1.y), Vector2.from_xy(gx_xp1, p_xp1_2.y), p_xp1_2])
    sb.junction(Vector2.from_xy(gx_xp1, p_xp1_2.y))
    p_xp1_gnd = Vector2.from_xy(gx_xp1 - from_mm(5.08), p_xp1_2.y + from_mm(2.54))
    sb.wire_chain([Vector2.from_xy(gx_xp1, p_xp1_2.y), Vector2.from_xy(p_xp1_gnd.x, p_xp1_2.y), p_xp1_gnd])
    sb.place_power("power:GND", p_xp1_gnd)
    for pnum, net in [
        ("3", "FRONT_RX"), ("4", "FRONT_TX"), ("5", "STR_IN4"), ("6", "STR_IN3"),
        ("8", "DRV_IN1"), ("9", "TAIL_STOP_CTRL"), ("10", "INA_ALERT"),
    ]:
        sb.stub_label(xp1, pnum, net, dx_mm=-15.24)
    sb.stub_jw_label(xp1, "7",  "JW10", jws["JW10"][0], "DRV_IN2",   dx_mm=-15.24)
    sb.stub_jw_label(xp1, "11", "JW13", jws["JW13"][0], "I2C_SCL",   dx_mm=-15.24)
    sb.stub_jw_label(xp1, "12", "JW14", jws["JW14"][0], "I2C_SDA",   dx_mm=-15.24)
    sb.stub_jw_label(xp1, "13", "JW15", jws["JW15"][0], "3V3_IO",    dx_mm=-15.24)
    sb.stub_jw_label(xp1, "14", "JW16", jws["JW16"][0], "+5V_LOGIC", dx_mm=-15.24)

    # XP2 v2.0 (4-pin right-angle bridge socket 01L..01O on top F.Cu, facing forward):
    xp2 = sb.place("CadaCar:Conn_Bridge_4P_L", "XP2", "ZL263-4SG / XH-4P", 271.78, 119.38, fp="CadaCar:Conn_Bridge_4P_Fwd")
    sb.stub_gnd(xp2, "1", dx_mm=-20.32, dy_mm=2.54)
    sb.stub_jw_label(xp2, "2", "JW1", jws["JW1"][0], "+5V_CAM", dx_mm=-15.24)
    sb.stub_jw_label(xp2, "3", "JW2", jws["JW2"][0], "FRONT_TX", dx_mm=-15.24)
    sb.stub_jw_label(xp2, "4", "JW3", jws["JW3"][0], "FRONT_RX", dx_mm=-15.24)

    # U19: Vertical Rear-Facing 0.96" OLED SSD1306 (0x3C) via ZL263-4SG at 21H(SDA)..21K(GND)!
    u19 = sb.place("CadaCar:OLED_SSD1306_4P", "U19", 'OLED 0,96" (0x3C)', 271.78, 160.02, fp="CadaCar:OLED_096_Rear_ZL263_4P")
    sb.stub_gnd(u19, "1", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_jw_label(u19, "2", "JW22", jws["JW22"][0], "3V3_IO",  dx_mm=-15.24, pwr_drv=True)
    sb.stub_jw_label(u19, "3", "JW23", jws["JW23"][0], "I2C_SCL", dx_mm=-15.24)
    sb.stub_jw_label(u19, "4", "JW26", jws["JW26"][0], "I2C_SDA", dx_mm=-15.24)

    # Rear lighting header J4 (24B..24D): TAIL_STOP_CTRL arrives from XP1:9 via JW6 -> J5 (23C) -> R7 -> J4!
    j5 = sb.place("CadaCar:TestPoint_R", "J5", "TAIL_STOP", 35.56, 144.78, fp="CadaCar:TestPoint_1P_2.54")
    j5.proto.fields_autoplaced = False
    j5.reference_field.allow_auto_place = False
    j5.reference_field.text.position = Vector2.from_xy_mm(33.02, 141.48)
    j5.proto.ClearField("definition")
    sb.sch.update_items([j5])
    r7 = sb.place("CadaCar:R_H", "R7", "330 Ом", 63.50, 144.78, fp="CadaCar:Res_THT_V_P2.54", ori=SSO.SSO_0)
    r8 = sb.place("CadaCar:R_H", "R8", "100 Ом", 63.50, 160.02, fp="CadaCar:Res_THT_V_P2.54", ori=SSO.SSO_0)
    j4 = sb.place("Connector_Generic:Conn_01x03", "J4", "J_REAR_LIGHT", 99.06, 152.40, fp="CadaCar:Header_1x3_Rear_Light")
    p_j5 = sb.pin(j5, "1")
    p_tail_j = Vector2.from_xy_mm(to_mm(p_j5.x) + 3.81, to_mm(p_j5.y))
    sb.wire(p_j5, sb.pin(r7, "1"))
    sb.junction(p_tail_j)
    jw6 = sb.place_jw("JW6", jws["JW6"][0], to_mm(p_tail_j.x), to_mm(p_tail_j.y) - 6.35, ori=SSO.SSO_270)
    sb.wire(p_tail_j, sb.pin(jw6, "2"))
    p_tail_lbl = Vector2.from_xy_mm(to_mm(p_tail_j.x), to_mm(p_tail_j.y) - 11.43)
    sb.wire(sb.pin(jw6, "1"), p_tail_lbl)
    sb.label("TAIL_STOP_CTRL", p_tail_lbl, spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    sb.stub_jw_label(r8, "1", "JW11", jws["JW11"][0], "DRV_IN2", dx_mm=-10.16)
    p_j4_1 = sb.pin(j4, "1")
    p_j4_3 = sb.pin(j4, "3")
    sb.wire_chain([sb.pin(r7, "2"), Vector2.from_xy_mm(91.44, to_mm(sb.pin(r7, "2").y)), Vector2.from_xy_mm(91.44, to_mm(p_j4_1.y)), p_j4_1])
    sb.label("TAIL_RED", Vector2.from_xy_mm(71.12, to_mm(sb.pin(r7, "2").y)), spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    sb.wire_chain([sb.pin(r8, "2"), Vector2.from_xy_mm(91.44, to_mm(sb.pin(r8, "2").y)), Vector2.from_xy_mm(91.44, to_mm(p_j4_3.y)), p_j4_3])
    sb.label("REV_WHT", Vector2.from_xy_mm(71.12, to_mm(sb.pin(r8, "2").y)), spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    p_j4_2 = sb.pin(j4, "2")
    jw21 = sb.place_jw("JW21", jws["JW21"][0], to_mm(p_j4_2.x) - 5.08, to_mm(p_j4_2.y), ori=SSO.SSO_180)
    p_j4_gnd = Vector2.from_xy_mm(to_mm(p_j4_2.x) - 10.16, to_mm(p_j4_2.y) + 1.27)
    sb.wire(p_j4_2, sb.pin(jw21, "1"))
    sb.wire_chain([sb.pin(jw21, "2"), Vector2.from_xy_mm(to_mm(p_j4_2.x) - 10.16, to_mm(p_j4_2.y)), p_j4_gnd])
    sb.place_power("power:GND", p_j4_gnd)

    # 4 corner M2.5 mounting holes
    sb.add_mounting_holes(27.94, 177.80, 4)
    sb.finish()

    # Synchronize and build 50x70 mm perfboard PCB (18x24 holes A..R x 01..24)
    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=18, nrows=24)
    placements: dict[str, tuple[int, str, float, bool]] = {
        "H5":  (1,  "A", 0.0, False),
        "XP1": (4,  "A", 0.0, False),     # Left-edge 14P IDC 04A..10B, mouth facing -X!
        "XP2": (1,  "L", 0.0, False),     # Front-edge 4P right-angle socket 01L..01O, mouth forward -Y!
        "J3":  (1,  "H", 0.0, False),     # Front-edge 2P steering motor pair 01H..01I, mouth forward -Y!
        "J1":  (15, "R", 0.0, False),     # Right-edge main battery 15R(+BAT), 17R(GND1), 19R(GND2)
        "XS1": (21, "R", 0.0, False),     # Right-edge manual charge 21R(GND), 22R(CHG+)
        "J4":  (24, "B", 0.0, False),
        "J5":  (23, "C", 0.0, False),
        "R7":  (22, "B", 0.0, False),
        "R8":  (22, "D", 0.0, False),
        "J2":  (23, "E", 0.0, False),     # Rear 2P traction motor pair 23E(M1+), 23F(M1-)
        "U19": (21, "H", 0.0, False),     # Vertical rear-facing OLED 21H(SDA)..21K(GND), covers 22H..24K
        "XS2": (24, "M", 0.0, False),
        "VD1": (22, "M", 0.0, False),
        "R1":  (20, "M", 0.0, False),
        "TP1": (20, "Q", 0.0, False),     # V_SYS probe point
        "U1":  (12, "J", 0.0, False),     # Direct-soldered INA226 (12J..19J + 15P=IN+, 17P=IN-)
        "C1":  (3,  "C", 0.0, False),     # 03C(+)/02C(-)
        "U2":  (3,  "D", 0.0, False),     # Direct-soldered single MX1508 (03D..10K: Ch A->M1, Ch B->M2)
        "U4":  (14, "A", 0.0, False),     # MT3608 #1 +5V_LOGIC (14A..19D)
        "C4":  (20, "A", 0.0, False),     # 20A(+)/21A(-)
        "C5":  (12, "C", 0.0, False),     # 12C(+)/13C(-)
        "TP2": (12, "B", 0.0, False),     # +5V_LOGIC probe point
        "U5":  (4,  "N", 0.0, False),     # MT3608 #2 +5V_CAM (04N..08Q)
        "C6":  (8,  "M", 0.0, False),     # 08M(+)/07M(-)
        "C7":  (3,  "P", 0.0, False),     # 03P(+)/02P(-)
        "TP3": (3,  "O", 0.0, False),     # +5V_CAM probe point
    }
    for jw_ref, (_, (jr, jc)) in jws.items():
        placements[jw_ref] = (jr, jc, 0.0, False)

    pb.place_footprints(placements, hide_silk_refs=True)

    # Hide baked-in default footprint References on Floor 1 and place 26 verified zero-overlap callouts
    f1_fps = pb.board.get_footprints()
    for fp in f1_fps:
        fp.reference_field.visible = False
    pb.board.update_items(f1_fps)

    def rc_mm(r_f: float, c_f: float) -> tuple[float, float]:
        return (round(pb.col_a_x + c_f * P, 3), round(pb.row_1_y + (r_f - 1.0) * P, 3))

    f1_callouts = [
        ("XP1", (7.00, -1.55),  (7.00, -1.55),  1.00),
        ("XP2", (-1.45, 12.50), (-1.45, 12.50), 1.00),
        ("J3",  (-1.45, 7.50),  (-1.45, 7.50),  0.92),
        ("U2",  (6.50,  6.50),  (6.50,  6.50),  1.00),
        ("U5",  (6.00,  14.50), (6.00,  14.50), 1.00),
        ("U1",  (15.50, 12.50), (15.50, 12.50), 1.00),
        ("U4",  (16.50, 1.50),  (16.50, 1.50),  1.00),
        ("U19", (25.35, 8.50),  (25.35, 8.50),  0.92),
        ("J1",  (17.00, 18.35), (17.00, 18.35), 0.90),
        ("XS1", (21.50, 18.35), (21.50, 18.35), 0.88),
        ("J4",  (25.35, 2.00),  (25.45, 2.00),  0.88),
        ("J2",  (25.35, 4.50),  (25.35, 4.50),  0.88),
        ("XS2", (25.35, 13.00), (25.35, 13.00), 0.88),
        ("TP3", (1.95,  14.00), (1.95,  14.00), 0.82),
        ("C7",  (2.50,  16.25), (2.50,  16.25), 0.82),
        ("C6",  (7.50,  11.15), (7.50,  11.15), 0.82),
        ("C1",  (0.95,  2.00),  (0.95,  2.00),  0.82),
        ("TP2", (12.20, -0.92), (12.20, -0.92), 0.82),
        ("C5",  (12.50, 3.35),  (12.50, 3.35),  0.82),
        ("C4",  (20.50, -0.92), (20.50, -0.92), 0.82),
        ("TP1", (22.15, 15.65), (22.15, 15.65), 0.82),
        ("R1",  (20.00, 13.50), (20.90, 13.50), 0.82),
        ("VD1", (21.10, 13.00), (22.05, 11.20), 0.82),
        ("J5",  (21.20, 2.00),  (23.65, 2.00),  0.78),
        ("R7",  (22.50, 0.25),  (22.45, 0.25),  0.78),
        ("R8",  (22.50, 3.68),  (22.45, 3.68),  0.78),
    ]
    lbl_items = []
    for cref, (tr, tc), (br, bc), fsz in f1_callouts:
        tx, ty = rc_mm(tr, tc)
        bx, by = rc_mm(br, bc)
        t_top = pb._make_text(cref, tx, ty, BoardLayer.BL_User_3, fsz, mirrored=False)
        t_top.attributes.stroke_width = from_mm(0.195)
        t_bot = pb._make_text(cref, bx, by, BoardLayer.BL_User_4, fsz, mirrored=True)
        t_bot.attributes.stroke_width = from_mm(0.195)
        lbl_items.append(t_top)
        lbl_items.append(t_bot)
    pb.board.create_items(lbl_items)

    pb.route_solder_buses(FLOOR1_SOLDER_BUSES)

    # Strip static `(fp_text user "${REFERENCE}" ...)` inside Floor 1 PCB using exact balanced-paren scan
    pcb_txt = pcb_path.read_text(encoding="utf-8")
    needle = '(fp_text user "${REFERENCE}"'
    out_chunks = []
    pos_i = 0
    while True:
        idx = pcb_txt.find(needle, pos_i)
        if idx < 0:
            out_chunks.append(pcb_txt[pos_i:])
            break
        # Trim leading newline/tabs right before `(fp_text`
        cut_start = idx
        while cut_start > pos_i and pcb_txt[cut_start - 1] in (" ", "\t"):
            cut_start -= 1
        if cut_start > pos_i and pcb_txt[cut_start - 1] == "\n":
            cut_start -= 1
        out_chunks.append(pcb_txt[pos_i:cut_start])
        depth = 0
        in_q = False
        j = idx
        while j < len(pcb_txt):
            ch = pcb_txt[j]
            if ch == '"' and (j == 0 or pcb_txt[j - 1] != "\\"):
                in_q = not in_q
            elif not in_q:
                if ch == "(":
                    depth += 1
                elif ch == ")":
                    depth -= 1
                    if depth == 0:
                        j += 1
                        break
            j += 1
        pos_i = j
    pcb_path.write_text("".join(out_chunks), encoding="utf-8")
    print(f"[OK] Built KiCad 11 project (real solder buses + 27 3D hookup wires): {proj_dir.name}")


# ==============================================================================
# Project 2: Floor 2 v2.0 — Central ESP32 Controller & Local I2C Deck (50x70 mm)
# ==============================================================================
def gen_floor2_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "floor2-esp32-sensors"
    write_project_lib_tables(proj_dir)
    stem = "cada-floor2-esp32-sensors-schematic"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(
        kicad,
        sch_path,
        paper="A4",
        title="CaDA v2.0 - Плата 2 (ESP32)",
    )

    # XP1 (IDC 2x7 ZL231-14KG on LEFT edge 04A..10B, directly above Floor 1's XP1 04A..10B!)
    xp1 = sb.place("CadaCar:Conn_J_STACK_14P", "XP1", "ZL231-14KG", 53.34, 88.90, fp="CadaCar:IDC_RA_2x7_ZL231_14KG_Left")
    p_xp1_1 = sb.pin(xp1, "1")
    p_xp1_2 = sb.pin(xp1, "2")
    p_xp1_g1 = Vector2.from_xy(p_xp1_1.x - from_mm(7.62), p_xp1_1.y)
    p_xp1_g1b = Vector2.from_xy(p_xp1_1.x - from_mm(7.62), p_xp1_2.y)
    p_xp1_g2 = Vector2.from_xy(p_xp1_1.x - from_mm(7.62), p_xp1_1.y - from_mm(10.16))
    p_xp1_g3 = Vector2.from_xy(p_xp1_1.x - from_mm(15.24), p_xp1_1.y - from_mm(10.16))
    p_xp1_g4 = Vector2.from_xy(p_xp1_1.x - from_mm(15.24), p_xp1_1.y - from_mm(7.62))
    sb.wire_chain([p_xp1_2, p_xp1_g1b, p_xp1_g1, p_xp1_g2, p_xp1_g3, p_xp1_g4])
    sb.wire(p_xp1_1, p_xp1_g1)
    sb.junction(p_xp1_g1)
    sb.place_power("power:GND", p_xp1_g4)
    p_xp1_gf = Vector2.from_xy(p_xp1_1.x - from_mm(10.16), p_xp1_1.y - from_mm(12.70))
    sb.wire(Vector2.from_xy(p_xp1_gf.x, p_xp1_g2.y), p_xp1_gf)
    sb.junction(Vector2.from_xy(p_xp1_gf.x, p_xp1_g2.y))
    sb.place_power("power:PWR_FLAG", p_xp1_gf)
    for pnum, net in [
        ("3", "FRONT_RX"), ("4", "FRONT_TX"), ("5", "STR_IN4"), ("6", "STR_IN3"),
        ("7", "DRV_IN2"), ("8", "DRV_IN1"), ("9", "TAIL_STOP_CTRL"),
        ("10", "INA_ALERT"), ("11", "I2C_SCL"), ("12", "I2C_SDA"), ("14", "+5V_LOGIC"),
    ]:
        sb.stub_label(xp1, pnum, net, dx_mm=-17.78)
    p_xp1_13 = sb.pin(xp1, "13")
    p_3v3_a = Vector2.from_xy(p_xp1_13.x - from_mm(25.40), p_xp1_13.y)
    p_3v3_b = Vector2.from_xy(p_xp1_13.x - from_mm(25.40), p_xp1_13.y + from_mm(7.62))
    sb.wire_chain([p_xp1_13, p_3v3_a, p_3v3_b])
    sb.place_power("power:+3V3", p_3v3_b)

    # JP1 (JP_VIN service jumper) between +5V_LOGIC and ESP32 VIN
    jp1 = sb.place("Jumper:Jumper_2_Bridged", "JP1", "JP_VIN", 91.44, 48.26, fp="CadaCar:Jumper_1x2_V")
    p_jp1_in = sb.stub_label(jp1, "1", "+5V_LOGIC", dx_mm=-7.62)
    p_jp1_flg = Vector2.from_xy(p_jp1_in.x, p_jp1_in.y - from_mm(2.54))
    sb.wire(p_jp1_in, p_jp1_flg)
    sb.place_power("power:PWR_FLAG", p_jp1_flg)
    p_jp2 = sb.stub_label(jp1, "2", "ESP_VIN", dx_mm=7.62)
    p_jp2_flg = Vector2.from_xy(p_jp2.x, p_jp2.y - from_mm(2.54))
    sb.wire(p_jp2, p_jp2_flg)
    sb.place_power("power:PWR_FLAG", p_jp2_flg)

    # U6: ESP32 30-Pin Host Controller (transverse 13C..23Q; L6, L11, R7, R1 freed in v2.0!)
    u6 = sb.place("CadaCar:ESP32_30Pin_Host", "U6", "ESP32-DOWD-V3", 152.40, 101.60, fp="CadaCar:ESP32_30Pin_Transverse")
    sb.stub_label(u6, "L15", "ESP_VIN", dx_mm=-10.16)
    sb.stub_label(u6, "L2", "MIC_OUT", dx_mm=-10.16)
    sb.stub_label(u6, "L3", "WHEEL_HALL", dx_mm=-10.16)
    sb.stub_label(u6, "L4", "INA_ALERT", dx_mm=-10.16)
    sb.stub_label(u6, "L5", "RCWL_OUT", dx_mm=-10.16)
    sb.nc(sb.pin(u6, "L6"))
    sb.stub_label(u6, "L8", "DRV_IN1", dx_mm=-10.16)
    sb.stub_label(u6, "L9", "DRV_IN2", dx_mm=-10.16)
    sb.stub_label(u6, "L10", "STR_IN3", dx_mm=-10.16)
    sb.stub_label(u6, "L7", "STR_IN4", dx_mm=-10.16)
    sb.nc(sb.pin(u6, "L11"))
    sb.stub_label(u6, "L13", "IMU_INT1", dx_mm=-10.16)
    sb.stub_gnd(u6, "L14", dx_mm=-7.62, dy_mm=5.08)

    sb.stub_power(u6, "R15", "power:+3V3", dx_mm=7.62, dy_mm=0.0)
    sb.stub_label(u6, "R2", "I2C_SCL", dx_mm=10.16)
    sb.stub_label(u6, "R5", "I2C_SDA", dx_mm=10.16)
    sb.nc(sb.pin(u6, "R7"))
    sb.stub_label(u6, "R6", "XSHUT_REAR", dx_mm=10.16)
    sb.stub_label(u6, "R8", "TAIL_STOP_CTRL", dx_mm=10.16)
    sb.stub_label(u6, "R11", "APDS_INT", dx_mm=10.16)
    sb.nc(sb.pin(u6, "R1"))
    sb.stub_label(u6, "R9", "FRONT_TX", dx_mm=10.16)
    sb.stub_label(u6, "R10", "FRONT_RX", dx_mm=10.16)
    sb.stub_gnd(u6, "R14", dx_mm=7.62, dy_mm=5.08)

    # C8 (10 uF) + C9 (100 nF) + TP4 on +3V3 near 23C/23D
    c8 = sb.place("Device:C_Polarized", "C8", "10 мкФ", 180.34, 35.56, fp="CadaCar:Cap_El_P2.54_PlusTop")
    c9 = sb.place("Device:C", "C9", "100 нФ", 193.04, 35.56, fp="CadaCar:Cap_Cer_P2.54")
    sb.stub_power(c8, "1", "power:+3V3", dy_mm=-2.54)
    sb.stub_gnd(c8, "2", dy_mm=2.54)
    sb.stub_power(c9, "1", "power:+3V3", dy_mm=-2.54)
    sb.stub_gnd(c9, "2", dy_mm=2.54)
    tp4 = sb.place("Connector:TestPoint", "TP4", "TP4_3V3", 205.74, 33.02, fp="CadaCar:TestPoint_1P_2.54")
    sb.stub_power(tp4, "1", "power:+3V3", dy_mm=5.08)

    # R2 (10k pull-up for WHEEL_HALL) & R3 (10k pull-up for INA_ALERT)
    r2 = sb.place("Device:R", "R2", "10 кОм", 81.28, 78.74, fp="CadaCar:Res_THT_V_P5.08")
    sb.stub_power(r2, "1", "power:+3V3", dy_mm=-2.54)
    sb.stub_label(r2, "2", "WHEEL_HALL", dx_mm=5.08)

    r3 = sb.place("Device:R", "R3", "10 кОм", 101.60, 78.74, fp="CadaCar:Res_THT_V_P5.08")
    sb.stub_power(r3, "1", "power:+3V3", dy_mm=-2.54)
    sb.stub_label(r3, "2", "INA_ALERT", dx_mm=5.08)

    # Left analog/digital sensors: U7 (MAX4466), U8 (SS41F Hall), U9 (RCWL-0516)
    u7 = sb.place("CadaCar:GY_MAX4466", "U7", "MAX4466", 83.82, 109.22, fp="CadaCar:Header_1x3_Sensor_H")
    sb.stub_power(u7, "1", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_gnd(u7, "2", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_label(u7, "3", "MIC_OUT", dx_mm=5.08)

    u8 = sb.place("CadaCar:SS41F_Hall", "U8", "SS41F", 83.82, 132.08, fp="CadaCar:Header_1x3_Sensor_H")
    sb.stub_label(u8, "1", "+5V_LOGIC", dx_mm=-5.08)
    sb.stub_gnd(u8, "2", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_label(u8, "3", "WHEEL_HALL", dx_mm=5.08)

    u9 = sb.place("CadaCar:RCWL_0516", "U9", "RCWL-0516", 83.82, 154.94, fp="CadaCar:Header_1x3_Sensor_H")
    sb.stub_label(u9, "1", "+5V_LOGIC", dx_mm=-5.08)
    sb.stub_gnd(u9, "2", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_label(u9, "3", "RCWL_OUT", dx_mm=5.08)

    # Local upper-deck I2C modules (5-pin: U10 LSM6DS3, U12 APDS-9960, U15 VL53L0X_R; 4-pin: U11 HW-127, U13 HDC1080)
    # Note: U19 (0.96" OLED) is mounted vertically rear-facing on Floor 1 (21H..21K)!
    for ref, lib, val, fp_name, y_mm, pin4_net in [
        ("U10", "CadaCar:I2C_Sensor_5P", "LSM6DS3 (0x6A)", "CadaCar:Header_1x5_ToF", 33.02, "IMU_INT1"),
        ("U12", "CadaCar:I2C_Sensor_5P", "APDS-9960 (0x39)", "CadaCar:Header_1x5_ToF", 60.96, "APDS_INT"),
        ("U15", "CadaCar:VL53L0X_ToF", "VL53L0X_R (0x31)", "CadaCar:Header_1x5_ToF", 88.90, "XSHUT_REAR"),
    ]:
        u = sb.place(lib, ref, val, 248.92, y_mm, fp=fp_name)
        sb.stub_power(u, "1", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
        sb.stub_label(u, "2", "I2C_SCL", dx_mm=-5.08)
        sb.stub_label(u, "3", "I2C_SDA", dx_mm=-5.08)
        sb.stub_label(u, "4", pin4_net, dx_mm=-5.08)
        sb.stub_gnd(u, "5", dx_mm=-5.08, dy_mm=5.08)

    for ref, val, y_mm in [
        ("U11", "HW-127 (0x0D)", 121.92),
        ("U13", "HDC1080 (0x40)", 149.86),
    ]:
        u = sb.place("CadaCar:I2C_Sensor_4P", ref, val, 248.92, y_mm, fp="CadaCar:Header_1x4_I2C")
        sb.stub_power(u, "1", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
        sb.stub_label(u, "2", "I2C_SCL", dx_mm=-5.08)
        sb.stub_label(u, "3", "I2C_SDA", dx_mm=-5.08)
        sb.stub_gnd(u, "4", dx_mm=-5.08, dy_mm=5.08)

    sb.add_mounting_holes(27.94, 175.26, 4)
    sb.finish()

    # Build 50x70 mm perfboard PCB (Floor 2 — XP1 at 04A..10B directly above Floor 1; U6 ESP32 at 13C..23Q, USB left, antenna right!)
    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=18, nrows=24)
    pb.place_footprints(
        {
            "XP1": (4,  "A", 0.0, False),     # 14P IDC 04A..10B on left edge, directly above Floor 1!
            "U6":  (13, "C", 0.0, False),     # Transverse ESP32 13C..13Q & 23C..23Q (USB left, antenna right)
            "C8":  (23, "A", 0.0, True),      # 23A..24A mounted on B.Cu (under ESP32 52x29 mm body)
            "C9":  (23, "B", 0.0, True),      # 23B..24B mounted on B.Cu (under ESP32 52x29 mm body)
            "TP4": (12, "D", 0.0, False),     # Open multimeter test point clear of XP1 and ESP32
            "U11": (1,  "D", 0.0, False),     # HW-127 compass 01D..01G
            "U12": (1,  "L", 0.0, False),     # APDS-9960 01L..01P
            "U7":  (4,  "E", 0.0, False),     # MAX4466 04E..04G
            "U10": (4,  "J", 0.0, False),     # LSM6DS3 04J..04N
            "R3":  (4,  "Q", 0.0, False),     # 10k pull-up INA_ALERT 04Q..06Q
            "U15": (7,  "D", 0.0, False),     # J_VL_REAR 07D..07H
            "U9":  (7,  "J", 0.0, False),     # J_RCWL 07J..07L
            "R2":  (7,  "N", 0.0, False),     # 10k pull-up WHEEL_HALL 07N..09N
            "JP1": (8,  "P", 0.0, False),     # JP_VIN 08P..09P
            "U8":  (10, "E", 0.0, False),     # J_HALL 10E..10G
            "U13": (10, "J", 0.0, False),     # J_HDC1080 10J..10M
        },
        hide_silk_refs=True,
    )
    pb.route_all_nets(power_nets={"GND", "+3V3", "+5V_LOGIC", "ESP_VIN"})
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


# ==============================================================================
# Project 5: Front Stack F1 v2.0 — ESP32-C3 SuperMini, VL53L0X, SR-505 & Lights
# ==============================================================================
def gen_front_f1_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "front-f1-sensors"
    write_project_lib_tables(proj_dir)
    stem = "cada-front-f1-sensors"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(
        kicad,
        sch_path,
        paper="A4",
        title="CaDA v2.0 - Плата F1 (ESP32-C3)",
    )

    # XP2_IN (4-pin right-angle bridge socket 20G..20J on top F.Cu, facing rear):
    # 1=GND, 2=+5V_CAM, 3=FRONT_TX (from main ESP32), 4=FRONT_RX (to main ESP32)
    xp2_in = sb.place("CadaCar:Conn_Bridge_4P_R", "XP2", "ZL263-4SG / XH-4P", 38.10, 60.96, fp="CadaCar:Conn_Bridge_4P_Rear")
    p_x1 = sb.pin(xp2_in, "1")
    p_x1_a = Vector2.from_xy(p_x1.x + from_mm(5.08), p_x1.y)
    p_x1_b = Vector2.from_xy(p_x1.x + from_mm(5.08), p_x1.y - from_mm(10.16))
    p_x1_c = Vector2.from_xy(p_x1.x + from_mm(15.24), p_x1.y - from_mm(10.16))
    p_x1_g = Vector2.from_xy(p_x1.x + from_mm(15.24), p_x1.y - from_mm(7.62))
    sb.wire_chain([p_x1, p_x1_a, p_x1_b, p_x1_c, p_x1_g])
    sb.place_power("power:GND", p_x1_g)
    p_x1_flg = Vector2.from_xy(p_x1.x + from_mm(10.16), p_x1.y - from_mm(12.70))
    sb.wire(Vector2.from_xy(p_x1_flg.x, p_x1_b.y), p_x1_flg)
    sb.junction(Vector2.from_xy(p_x1_flg.x, p_x1_b.y))
    sb.place_power("power:PWR_FLAG", p_x1_flg)
    sb.stub_label(xp2_in, "2", "+5V_CAM", dx_mm=12.70)

    # 330 Ohm series UART protection resistors R9, R10 right at XP2_IN (spaced 12.7 mm vertically!)
    r9 = sb.place("CadaCar:R_H", "R9", "330 Ом", 71.12, to_mm(sb.pin(xp2_in, "3").y), fp="CadaCar:Res_THT_V_P5.08", ori=SSO.SSO_0)
    r10 = sb.place("CadaCar:R_H", "R10", "330 Ом", 71.12, to_mm(sb.pin(xp2_in, "4").y) + 10.16, fp="CadaCar:Res_THT_V_P5.08", ori=SSO.SSO_0)
    sb.wire(sb.pin(xp2_in, "3"), sb.pin(r9, "1"))
    sb.stub_label(r9, "2", "C3_RX0", dx_mm=7.62)
    sb.wire_chain([
        sb.pin(xp2_in, "4"),
        Vector2.from_xy_mm(55.88, to_mm(sb.pin(xp2_in, "4").y)),
        Vector2.from_xy_mm(55.88, to_mm(sb.pin(r10, "1").y)),
        sb.pin(r10, "1"),
    ])
    sb.stub_label(r10, "2", "C3_TX0", dx_mm=7.62)

    # Hold-up Schottky diode filter (+5V_CAM -> VD2 1N5819 -> +5V_F1 + C1 470 uF -> JP2 -> ESP_C3_VIN)
    vd2 = sb.place("Device:D_Schottky", "VD2", "1N5819", 45.72, 106.68, fp="CadaCar:Diode_DO41_H_P5.08", ori=SSO.SSO_180)
    sb.stub_label(vd2, "2", "+5V_CAM", dx_mm=-7.62)
    cf1 = sb.place("Device:C_Polarized", "C1", "470 мкФ", 63.50, 114.30, fp="CadaCar:Cap_El_P2.54_PlusBot")
    jp2 = sb.place("Jumper:Jumper_2_Bridged", "JP2", "JP_C3_5V", 81.28, 106.68, fp="CadaCar:Jumper_1x2_V")
    p_vd2_k = sb.pin(vd2, "1")
    p_c1_j = Vector2.from_xy(sb.pin(cf1, "1").x, p_vd2_k.y)
    sb.wire(p_vd2_k, sb.pin(jp2, "1"))
    sb.wire(p_c1_j, sb.pin(cf1, "1"))
    sb.junction(p_c1_j)
    p_f1_flg = Vector2.from_xy(p_c1_j.x, p_c1_j.y - from_mm(2.54))
    sb.wire(p_c1_j, p_f1_flg)
    sb.place_power("power:PWR_FLAG", p_f1_flg)
    sb.label("+5V_F1", Vector2.from_xy(p_c1_j.x + from_mm(2.54), p_c1_j.y), spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    sb.stub_gnd(cf1, "2", dy_mm=5.08)
    p_c3_vin = sb.stub_label(jp2, "2", "ESP_C3_VIN", dx_mm=7.62)
    sb.place_power("power:PWR_FLAG", p_c3_vin)

    # U17: SR-505 PIR sensor (powered from filtered +5V_F1!)
    u17 = sb.place("CadaCar:SR505_PIR", "U17", "SR-505 PIR", 48.26, 152.40, fp="CadaCar:Header_1x3_SR505_V")
    sb.stub_label(u17, "1", "+5V_F1", dx_mm=-7.62)
    sb.stub_label(u17, "2", "SR505_OUT", dx_mm=7.62)
    sb.stub_gnd(u17, "3", dx_mm=-5.08, dy_mm=5.08)

    # U18: ESP32-C3 SuperMini (transverse 09C..15J, Wi-Fi/BLE disabled in firmware -> ~20 mA)
    u18 = sb.place("CadaCar:ESP32_C3_SuperMini", "U18", "ESP32-C3 SuperMini", 144.78, 91.44, fp="CadaCar:ESP32_C3_SuperMini_Transverse")
    sb.stub_label(u18, "T1", "ESP_C3_VIN", dx_mm=-7.62)
    sb.stub_label(u18, "T5", "SR505_OUT", dx_mm=-7.62)
    sb.stub_label(u18, "B7", "C3_RX0", dx_mm=-7.62)
    sb.stub_label(u18, "B8", "C3_TX0", dx_mm=-7.62)
    sb.stub_gnd(u18, "T2", dx_mm=-5.08, dy_mm=5.08)

    sb.stub_power(u18, "T3", "power:+3V3", dx_mm=5.08, dy_mm=0.0)
    sb.stub_label(u18, "B5", "NOSE_SCL", dx_mm=7.62)
    sb.stub_label(u18, "B4", "NOSE_SDA", dx_mm=7.62)
    sb.stub_label(u18, "B2", "XSHUT_F", dx_mm=7.62)
    sb.stub_label(u18, "B6", "HL1_CTRL", dx_mm=7.62)
    sb.stub_label(u18, "B3", "CAM_SERVO", dx_mm=7.62)
    sb.stub_label(u18, "T7", "CAM_TX", dx_mm=7.62)
    sb.stub_label(u18, "T8", "CAM_RX", dx_mm=7.62)

    # Local 3.3V decoupling capacitor C2 (100 nF) + dedicated I2C pull-ups R11, R12 (10 kOhm) for deterministic GPIO9/GPIO8 boot!
    c2 = sb.place("Device:C", "C2", "100 нФ", 177.80, 40.64, fp="CadaCar:Cap_Cer_P2.54")
    sb.stub_power(c2, "1", "power:+3V3", dy_mm=-2.54)
    sb.stub_gnd(c2, "2", dy_mm=2.54)

    r11 = sb.place("Device:R", "R11", "10 кОм", 193.04, 38.10, fp="CadaCar:Res_THT_V_P5.08")
    sb.stub_power(r11, "1", "power:+3V3", dy_mm=-2.54)
    p_r11_b = Vector2.from_xy(sb.pin(r11, "2").x, sb.pin(r11, "2").y + from_mm(3.81))
    p_r11_c = Vector2.from_xy(p_r11_b.x + from_mm(5.08), p_r11_b.y)
    sb.wire_chain([sb.pin(r11, "2"), p_r11_b, p_r11_c])
    sb.label("NOSE_SCL", p_r11_c, spin=SchematicLabelSpinStyle.SLSS_RIGHT)

    r12 = sb.place("Device:R", "R12", "10 кОм", 218.44, 38.10, fp="CadaCar:Res_THT_V_P5.08")
    sb.stub_power(r12, "1", "power:+3V3", dy_mm=-2.54)
    p_r12_b = Vector2.from_xy(sb.pin(r12, "2").x, sb.pin(r12, "2").y + from_mm(3.81))
    p_r12_c = Vector2.from_xy(p_r12_b.x + from_mm(5.08), p_r12_b.y)
    sb.wire_chain([sb.pin(r12, "2"), p_r12_b, p_r12_c])
    sb.label("NOSE_SDA", p_r12_c, spin=SchematicLabelSpinStyle.SLSS_RIGHT)

    # U14: VL53L0X #1 front ToF on dedicated local I2C bus (default address 0x29!)
    u14 = sb.place("CadaCar:VL53L0X_ToF", "U14", "VL53L0X (0x29)", 256.54, 45.72, fp="CadaCar:Header_1x5_ToF")
    sb.stub_power(u14, "1", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_label(u14, "2", "NOSE_SCL", dx_mm=-10.16)
    sb.stub_label(u14, "3", "NOSE_SDA", dx_mm=-10.16)
    sb.stub_label(u14, "4", "XSHUT_F", dx_mm=-10.16)
    sb.stub_gnd(u14, "5", dx_mm=-5.08, dy_mm=5.08)

    # XF1 v2.0 (5-pin right-edge inter-floor header 10N..14N to F2)
    xf1 = sb.place("CadaCar:Conn_Front_5P", "XF1", "ZL263-5SG / XH-5P", 254.00, 96.52, fp="CadaCar:Conn_Front_5P_Right")
    p_xf1_1 = sb.pin(xf1, "1")
    p_xf1_a = Vector2.from_xy(p_xf1_1.x - from_mm(5.08), p_xf1_1.y)
    p_xf1_b = Vector2.from_xy(p_xf1_1.x - from_mm(5.08), p_xf1_1.y - from_mm(10.16))
    p_xf1_c = Vector2.from_xy(p_xf1_1.x - from_mm(15.24), p_xf1_1.y - from_mm(10.16))
    p_xf1_g = Vector2.from_xy(p_xf1_1.x - from_mm(15.24), p_xf1_1.y - from_mm(7.62))
    sb.wire_chain([p_xf1_1, p_xf1_a, p_xf1_b, p_xf1_c, p_xf1_g])
    sb.place_power("power:GND", p_xf1_g)
    for pnum, net in [
        ("2", "CAM_SERVO"), ("3", "+5V_CAM"), ("4", "CAM_TX"), ("5", "CAM_RX"),
    ]:
        sb.stub_label(xf1, pnum, net, dx_mm=-12.70)

    # Headlights HL1 (left) + HL2 (right) via R4 = 330 Ohm (PWM from C3 GPIO10!)
    r4 = sb.place("CadaCar:R_H", "R4", "330 Ом", 213.36, 142.24, fp="CadaCar:Res_THT_V_P5.08", ori=SSO.SSO_0)
    sb.stub_label(r4, "1", "HL1_CTRL", dx_mm=-10.16)
    p_r4_2 = sb.pin(r4, "2")
    hl1 = sb.place("Device:LED", "HL1", "HL1-L", 243.84, 134.62, fp="CadaCar:LED_5mm_P2.54", ori=SSO.SSO_180)
    hl2 = sb.place("Device:LED", "HL2", "HL2-R", 243.84, 149.86, fp="CadaCar:LED_5mm_P2.54", ori=SSO.SSO_180)
    jx = p_r4_2.x + from_mm(5.08)
    sb.wire(p_r4_2, Vector2.from_xy(jx, p_r4_2.y))
    sb.junction(Vector2.from_xy(jx, p_r4_2.y))
    sb.wire_chain([Vector2.from_xy(jx, p_r4_2.y), Vector2.from_xy(jx, sb.pin(hl1, "2").y), sb.pin(hl1, "2")])
    sb.wire_chain([Vector2.from_xy(jx, p_r4_2.y), Vector2.from_xy(jx, sb.pin(hl2, "2").y), sb.pin(hl2, "2")])
    sb.stub_gnd(hl1, "1", dx_mm=5.08, dy_mm=5.08)
    sb.stub_gnd(hl2, "1", dx_mm=5.08, dy_mm=5.08)

    sb.add_mounting_holes(38.10, 177.80, 4)
    sb.finish()

    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=14, nrows=20)
    pb.place_footprints(
        {
            "XP2": (20, "G", 0.0, False),     # Top F.Cu 4-pin right-angle socket 20G..20J, mouth rear (+Y)!
            "XF1": (10, "N", 0.0, False),     # Top right edge 5-pin socket 10N..14N, mouth right (+X)!
            "U18": (9, "C", 0.0, False),      # ESP32-C3 SuperMini transverse 09C..09J & 15C..15J (USB-C left!)
            "JP2": (7, "C", 0.0, False),      # Service jumper JP_C3_5V 07C..08C
            "C2":  (7, "F", 0.0, False),      # 100 nF +3V3 decoupling 07F..08F (1 empty col away from JP2!)
            "R11": (5, "H", 0.0, False),      # 10k pull-up NOSE_SCL 05H..07H
            "R12": (5, "J", 0.0, False),      # 10k pull-up NOSE_SDA 05J..07J
            "VD2": (18, "D", 0.0, False),     # Schottky 1N5819 18D (Anode +5V_CAM) .. 18F (Cathode +5V_F1)
            "C1":  (18, "B", 0.0, False),     # 470 uF hold-up cap 18B (+5V_F1) / 17B (GND)
            "R9":  (17, "H", 0.0, False),     # 330 Ohm FRONT_TX 17H..19H (1 empty col away from R10!)
            "R10": (17, "J", 0.0, False),     # 330 Ohm FRONT_RX 17J..19J
            "U14": (1, "E", 0.0, False),      # VL53L0X #1 01E..01I
            "U17": (4, "A", 0.0, False),      # SR-505 PIR 04A..06A (clear of JP2!)
            "HL1": (2, "A", 0.0, False),      # HL1-L 02A..02B
            "HL2": (2, "L", 0.0, False),      # HL2-R 02L..02M
            "R4":  (5, "L", 0.0, False),      # R4 330 Ohm 05L..07L
        },
        hide_silk_refs=True,
    )
    pb.route_all_nets(power_nets={"GND", "+5V_CAM", "+5V_F1", "ESP_C3_VIN", "+3V3"})
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


# ==============================================================================
# Project 6: Front Stack F2 v2.0 — Upper Optical Board (40x60 mm, ESP32-CAM + SG90)
# ==============================================================================
def gen_front_f2_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "front-f2-camera"
    write_project_lib_tables(proj_dir)
    stem = "cada-front-f2-camera"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(
        kicad,
        sch_path,
        paper="A4",
        title="CaDA v2.0 - Плата F2 (ESP32-CAM)",
    )

    xf1 = sb.place("CadaCar:Conn_Front_5P", "XF1", "ZL263-5SG / XH-5P", 63.50, 101.60, fp="CadaCar:Conn_Front_5P_Right")
    p_f2_1 = sb.pin(xf1, "1")
    p_f2_a = Vector2.from_xy(p_f2_1.x - from_mm(5.08), p_f2_1.y)
    p_f2_b = Vector2.from_xy(p_f2_1.x - from_mm(5.08), p_f2_1.y - from_mm(10.16))
    p_f2_c = Vector2.from_xy(p_f2_1.x - from_mm(15.24), p_f2_1.y - from_mm(10.16))
    p_f2_g = Vector2.from_xy(p_f2_1.x - from_mm(15.24), p_f2_1.y - from_mm(7.62))
    sb.wire_chain([p_f2_1, p_f2_a, p_f2_b, p_f2_c, p_f2_g])
    sb.place_power("power:GND", p_f2_g)
    p_f2_flg = Vector2.from_xy(p_f2_1.x - from_mm(10.16), p_f2_1.y - from_mm(12.70))
    sb.wire(Vector2.from_xy(p_f2_flg.x, p_f2_b.y), p_f2_flg)
    sb.junction(Vector2.from_xy(p_f2_flg.x, p_f2_b.y))
    sb.place_power("power:PWR_FLAG", p_f2_flg)
    for pnum, net in [
        ("2", "CAM_SERVO"), ("3", "+5V_CAM"), ("4", "CAM_TX"), ("5", "CAM_RX"),
    ]:
        sb.stub_label(xf1, pnum, net, dx_mm=-12.70)

    # UART protection resistors R5, R6 (330 Ohm) -> U16: ESP32-CAM
    r5 = sb.place("CadaCar:R_H", "R5", "330 Ом", 132.08, 88.90, fp="CadaCar:Res_THT_H_P7.62", ori=SSO.SSO_0)
    r6 = sb.place("CadaCar:R_H", "R6", "330 Ом", 132.08, 99.06, fp="CadaCar:Res_THT_H_P7.62", ori=SSO.SSO_0)
    sb.stub_label(r5, "1", "CAM_TX", dx_mm=-7.62)
    sb.stub_label(r6, "1", "CAM_RX", dx_mm=-7.62)

    u16 = sb.place("CadaCar:ESP32_CAM_OV2640", "U16", "ESP32-CAM", 190.50, 91.44, fp="CadaCar:ESP32_CAM_Socket")
    sb.stub_label(u16, "1", "+5V_CAM", dx_mm=-7.62)
    sb.wire_chain([sb.pin(r5, "2"), Vector2.from_xy(sb.pin(r5, "2").x + from_mm(7.62), sb.pin(r5, "2").y),
                   Vector2.from_xy(sb.pin(r5, "2").x + from_mm(7.62), sb.pin(u16, "2").y), sb.pin(u16, "2")])
    sb.wire_chain([sb.pin(r6, "2"), Vector2.from_xy(sb.pin(r6, "2").x + from_mm(7.62), sb.pin(r6, "2").y),
                   Vector2.from_xy(sb.pin(r6, "2").x + from_mm(7.62), sb.pin(u16, "3").y), sb.pin(u16, "3")])
    sb.stub_gnd(u16, "4", dx_mm=-5.08, dy_mm=5.08)

    # C1 (C_CAM 470 uF buffer right next to 5V/GND of ESP32-CAM)
    ccam = sb.place("Device:C_Polarized", "C1", "470 мкФ", 142.24, 58.42, fp="CadaCar:Cap_El_P2.54_PlusBot")
    p_ccam_5v = sb.stub_label(ccam, "1", "+5V_CAM", dy_mm=-5.08)
    sb.place_power("power:PWR_FLAG", p_ccam_5v)
    sb.stub_gnd(ccam, "2", dy_mm=5.08)

    # M3: SG90 pan/tilt servo header (01F..01H)
    m3 = sb.place("CadaCar:SG90_Servo", "M3", "J_SG90", 190.50, 134.62, fp="CadaCar:Header_1x3_SG90")
    sb.stub_gnd(m3, "1", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_label(m3, "2", "+5V_CAM", dx_mm=-7.62)
    sb.stub_label(m3, "3", "CAM_SERVO", dx_mm=-7.62)

    sb.add_mounting_holes(38.10, 177.80, 4)
    sb.finish()

    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=14, nrows=20)
    pb.place_footprints(
        {
            "XF1": (10, "N", 0.0, False),     # Top right edge 5-pin socket 10N..14N
            "U16": (8, "B", 0.0, False),      # ESP32-CAM 08B..15K (body 03B..18L)
            "C1":  (15, "A", 0.0, False),     # C_CAM 15A+, 14A- (outside U16 courtyard!)
            "M3":  (1, "F", 0.0, False),      # J_SG90 01F..01H
            "R5":  (19, "H", 0.0, False),     # R5 19H..19K
            "R6":  (20, "H", 0.0, False),     # R6 20H..20K
        },
        hide_silk_refs=True,
    )
    pb.route_all_nets(power_nets={"GND", "+5V_CAM"})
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

    sb = SchBuilder(kicad, sch_path, paper="A4")
    gb1 = sb.place("Device:Battery", "GB1", "3S Ni-MH 3,6 V", 27.94, 71.12)
    p_gbg = sb.stub_gnd(gb1, "2", dy_mm=5.08)
    sb.place_power("power:PWR_FLAG", p_gbg)
    sa1 = sb.place("Switch:SW_SPDT", "SA1", "SA1 ON/OFF", 53.34, 55.88)
    sb.wire_chain([sb.pin(gb1, "1"), Vector2.from_xy(sb.pin(gb1, "1").x, sb.pin(sa1, "2").y), sb.pin(sa1, "2")])
    sb.nc(sb.pin(sa1, "3"))

    u1 = sb.place("CadaCar:INA226_0x41", "U1", "INA226 (0x40/0x41)", 99.06, 60.96)
    p_sa_on, p_inp, p_vbus = sb.pin(sa1, "1"), sb.pin(u1, "1"), sb.pin(u1, "2")
    jx = p_inp.x - from_mm(5.08)
    sb.wire_chain([p_sa_on, Vector2.from_xy(jx, p_sa_on.y), Vector2.from_xy(jx, p_inp.y), p_inp])
    sb.junction(Vector2.from_xy(jx, p_inp.y))
    sb.wire_chain([Vector2.from_xy(jx, p_inp.y), Vector2.from_xy(jx, p_vbus.y), p_vbus])
    sb.stub_power(u1, "3", "power:+3V3", dx_mm=-5.08, dy_mm=0.0)
    sb.stub_gnd(u1, "4", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_label(u1, "6", "I2C_SDA", dx_mm=5.08)
    sb.stub_label(u1, "7", "I2C_SCL", dx_mm=5.08)
    sb.nc(sb.pin(u1, "8"))
    p_vsys = sb.stub_label(u1, "5", "V_SYS", dx_mm=7.62)
    sb.place_power("power:PWR_FLAG", p_vsys)

    xs1 = sb.place("CadaCar:Conn_2Pin_R", "XS1", "USB Type-C (5 V)", 35.56, 134.62)
    sb.stub_gnd(xs1, "2", dx_mm=5.08, dy_mm=5.08)

    u2 = sb.place("CadaCar:ESP32_PoC_Bench", "U2", "ESP32 (Terminal Adapter)", 99.06, 144.78)
    sb.wire_chain([sb.pin(xs1, "1"), Vector2.from_xy(sb.pin(u2, "1").x, sb.pin(xs1, "1").y), sb.pin(u2, "1")])
    sb.place_power("power:PWR_FLAG", Vector2.from_xy(sb.pin(xs1, "1").x + from_mm(5.08), sb.pin(xs1, "1").y))
    sb.stub_gnd(u2, "3", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_power(u2, "2", "power:+3V3", dx_mm=5.08, dy_mm=0.0)
    sb.stub_label(u2, "5", "I2C_SCL", dx_mm=5.08)
    sb.stub_label(u2, "4", "I2C_SDA", dx_mm=5.08)
    sb.stub_label(u2, "6", "DRV_IN1", dx_mm=5.08)
    sb.stub_label(u2, "7", "DRV_IN2", dx_mm=5.08)
    sb.stub_label(u2, "8", "STR_IN3", dx_mm=5.08)
    sb.stub_label(u2, "9", "STR_IN4", dx_mm=5.08)

    u3 = sb.place("CadaCar:MX1508_PoC_Bench", "U3", "MX1508 (2 канали)", 193.04, 114.30)
    sb.stub_label(u3, "1", "V_SYS", dx_mm=-5.08)
    sb.stub_label(u3, "2", "DRV_IN1", dx_mm=-5.08)
    sb.stub_label(u3, "3", "DRV_IN2", dx_mm=-5.08)
    sb.stub_label(u3, "4", "STR_IN3", dx_mm=-5.08)
    sb.stub_label(u3, "5", "STR_IN4", dx_mm=-5.08)
    sb.stub_gnd(u3, "6", dx_mm=-5.08, dy_mm=5.08)

    m1 = sb.place("Motor:Motor_DC", "M1", "260SC (Тяга)", 261.62, 106.68)
    c1 = sb.place("Device:C", "C1", "100 нФ", 236.22, 106.68)
    sb.wire_chain([sb.pin(u3, "7"), Vector2.from_xy(sb.pin(m1, "1").x, sb.pin(u3, "7").y), sb.pin(m1, "1")])
    sb.wire_chain([sb.pin(u3, "8"), Vector2.from_xy(sb.pin(m1, "2").x, sb.pin(u3, "8").y), sb.pin(m1, "2")])
    sb.wire(sb.pin(c1, "1"), Vector2.from_xy(sb.pin(c1, "1").x, sb.pin(u3, "7").y))
    sb.wire(sb.pin(c1, "2"), Vector2.from_xy(sb.pin(c1, "2").x, sb.pin(u3, "8").y))
    sb.junction(Vector2.from_xy(sb.pin(c1, "1").x, sb.pin(u3, "7").y))
    sb.junction(Vector2.from_xy(sb.pin(c1, "2").x, sb.pin(u3, "8").y))

    m2 = sb.place("Motor:Motor_DC", "M2", "F130 (Кермо)", 261.62, 127.00)
    c2 = sb.place("Device:C", "C2", "100 нФ", 236.22, 127.00)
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


PROJECTS = [
    ("stock-chassis", gen_stock_chassis_project),
    ("poc-bench", gen_poc_bench_project),
    ("floor2-esp32-sensors", gen_floor2_project),
    ("floor1-power-drives", gen_floor1_project),
    ("front-f2-camera", gen_front_f2_project),
    ("front-f1-sensors", gen_front_f1_project),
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
