#!/usr/bin/env python3
"""Native KiCad 11 (kipy + kicad11-cli) Code-to-Schematic & Code-to-PCB generator for CaDA Car.

Run strictly with the KiCad 11 Python venv:
    /home/mfedchyk/opt/kicad-11/venv/bin/python schematics/generate_cada_kicad11.py
"""

from __future__ import annotations

import heapq
import json
import math
import shutil
import sys
from pathlib import Path
from typing import Iterable

from vrml_cadacar import (
    FLOOR1_COL_A_X,
    FLOOR1_ROW_1_Y,
    FLOOR1_SOLDER_BUSES,
    FLOOR1_WIRE_SPECS,
    build_floor1_perfboard_and_jumpers,
    build_perfboard_3d_carrier,
)

from kipy import KiCad, board_types
from kipy.annotation import AnnotationMatchMode, ForwardAnnotationSettings
from kipy.board_types import (
    BoardCircle,
    BoardItem,
    BoardLayer,
    BoardRectangle,
    BoardSegment,
    BoardText,
    Track,
    Via,
)
from kipy.common_types import PageSettings, TitleBlockInfo
from kipy.geometry import Angle, Vector2
from kipy.proto.board import board_types_pb2
from kipy.proto.common.types import DocumentType, StrokeLineStyle, base_types_pb2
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
    SchematicText,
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

# A4 board sheet: left panel = physical board (top view), right panel = mirrored bottom view.
BOTTOM_PANEL_CENTER_X = 208.28

# One graphic layer per AF-200 wire colour (closest hue in the default KiCad theme).
WIRE_LAYERS = {
    "RED": (BoardLayer.BL_User_9, "червоний"),
    "YELLOW": (BoardLayer.BL_Eco2_User, "жовтий"),
    "BLUE": (BoardLayer.BL_User_6, "синій"),
    "GREEN": (BoardLayer.BL_Eco1_User, "зелений"),
    "BLACK": (BoardLayer.BL_User_5, "чорний (сірим)"),
    "WHITE": (BoardLayer.BL_User_5, "білий (сірим)"),
}

PERFBOARD_PROJECTS = ("mb1-power-drives", "mb2-esp32-sensors", "fb1-sensors", "fb2-camera")
LAYER_PRESET_NAME = "CaDA: вигляд зверху + знизу"
# PCB_LAYER_ID bits: F.Cu, F.Mask, F.SilkS, Dwgs, Cmts, Eco1, Eco2, Edge.Cuts, F.Fab, User.1, User.3, User.5..9
SHEET_VISIBLE_LAYERS = (0, 1, 5, 17, 19, 21, 23, 25, 35, 39, 43, 47, 49, 51, 53, 55)


def net_wire_style(net_name: str) -> tuple[float, str]:
    """(2D track width mm, AF-200 colour) for a net."""
    nn = net_name.upper()
    if nn == "GND":
        return 0.35, "BLACK"
    if any(k in nn for k in ("5V", "VIN", "+BAT", "V_SYS", "3V3")):
        return 0.34, "RED"
    if any(k in nn for k in ("DRV_", "STR_", "BUZZER", "BZ1")):
        return 0.26, "YELLOW"
    if any(k in nn for k in ("SCL", "INA_ALERT", "IMU_INT", "FRONT_RX", "CAM_TX0", "XP2-PAD4")):
        return 0.24, "BLUE"
    if any(k in nn for k in ("SDA", "FRONT_TX", "CAM_RX0", "CAM_BOOT", "XP2-PAD3")):
        return 0.22, "GREEN"
    return 0.28, "WHITE"  # automotive lighting & XSHUT


def configure_board_view(proj_dir: Path) -> None:
    """Show only the top side of the physical board plus the bottom-view drawing layers."""
    mask = f"{sum(1 << bit for bit in SHEET_VISIBLE_LAYERS):032x}"
    mask = "_".join(mask[i:i + 8] for i in range(0, 32, 8))
    for pro_path in proj_dir.glob("*.kicad_pro"):
        pro = json.loads(pro_path.read_text(encoding="utf-8"))
        pro["board"]["layer_presets"] = [{
            "activeLayer": 0,
            "flipBoard": False,
            "layers": list(SHEET_VISIBLE_LAYERS),
            "name": LAYER_PRESET_NAME,
        }]
        pro_path.write_text(json.dumps(pro, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

        prl_path = pro_path.with_suffix(".kicad_prl")
        prl = json.loads(prl_path.read_text(encoding="utf-8"))
        view = prl["board"]
        view["visible_layers"] = mask
        view["visible_items"] = [i for i in view["visible_items"] if i != "footprints_back"]
        view["active_layer"] = 0
        view["active_layer_preset"] = LAYER_PRESET_NAME
        prl_path.write_text(json.dumps(prl, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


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
    def __init__(
        self,
        kicad: KiCad,
        sch_path: Path,
        paper: str = "A4",
        title: str = "",
        sheet_num: str = "1/1",
        doc_type: str = "Схема електрична принципова",
    ) -> None:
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
        tb.date = "2026-12-25"
        tb.revision = "v2.0"
        tb.company = "CaDA Rover (SHR v2.0) — Микола Федчик"
        tb.proto.comment1 = sheet_num
        tb.proto.comment2 = doc_type
        self.sch.set_title_block(tb)
        self._pwr_idx = 1
        self._pending: list = []
        self._raw_sexpr: list[str] = []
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
        inst.reference_field.text.attributes.font_name = "DejaVu Sans"
        inst.value_field.text.attributes.font_name = "DejaVu Sans"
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

    def move_value(self, inst: SchematicSymbolInstance, dx_mm: float, dy_mm: float) -> None:
        """Offset the Value text from the symbol origin (keeps LED names clear of the emission arrows)."""
        inst.value_field.text.position = Vector2.from_xy(inst.position.x + from_mm(dx_mm), inst.position.y + from_mm(dy_mm))
        inst.proto.ClearField("definition")
        self.sch.update_items([inst])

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
        lbl.text.attributes.font_name = "DejaVu Sans"
        lbl.text.attributes.size = Vector2.from_xy_mm(1.20, 1.20)
        lbl.position = pos
        lbl.spin_style = spin
        self._pending.append(lbl)

    def dashed_box(self, x0_mm: float, y0_mm: float, x1_mm: float, y1_mm: float) -> None:
        corners = [
            Vector2.from_xy_mm(x0_mm, y0_mm),
            Vector2.from_xy_mm(x1_mm, y0_mm),
            Vector2.from_xy_mm(x1_mm, y1_mm),
            Vector2.from_xy_mm(x0_mm, y1_mm),
            Vector2.from_xy_mm(x0_mm, y0_mm),
        ]
        for a, b in zip(corners, corners[1:]):
            ln = SchematicLine()
            ln.type = SchematicLineType.SLT_GRAPHIC
            ln.start = a
            ln.end = b
            ln.stroke.style = StrokeLineStyle.SLS_DASH
            ln.stroke.width = from_mm(0.18)
            self._pending.append(ln)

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

    def place_jw(
        self, jw_ref: str, jw_fp: str, x_mm: float, y_mm: float, *,
        ori: int = SSO.SSO_0, pwr_drv: bool = False, pwr_drv_pin1: bool = False,
    ) -> SchematicSymbolInstance:
        sym_id = "CadaCar:WireJumper_Pwr" if pwr_drv else "CadaCar:WireJumper"
        if pwr_drv_pin1:
            sym_id = "CadaCar:WireJumper_Pwr1"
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

    def note_text(self, x: float, y: float, text: str, size: float = 1.40, bold: bool = False) -> None:
        t = SchematicText()
        t.text.value = text
        t.position = Vector2.from_xy_mm(x, y)
        t.text.attributes.font_name = "DejaVu Sans"
        t.text.attributes.size = Vector2.from_xy_mm(size, size)
        t.text.attributes.bold = bold
        self._pending.append(t)

    def finish(self) -> None:
        if self._pending:
            self.sch.create_items(self._pending)
            self._pending.clear()
        self.sch.save()
        # Bind compact Ukrainian project worksheet (.kicad_wks) and semicircular hop-overs in .kicad_pro!
        for pro_path in self.sch_path.parent.glob("*.kicad_pro"):
            pro_txt = pro_path.read_text(encoding="utf-8")
            pro_txt = pro_txt.replace(
                '"page_layout_descr_file": ""',
                '"page_layout_descr_file": "../libs/cada_titleblock.kicad_wks"',
            ).replace(
                '"hop_over_size_choice": 0',
                '"hop_over_size_choice": 2',
            )
            pro_path.write_text(pro_txt, encoding="utf-8")


# ==============================================================================
# Perfboard 2.54 mm PCB Builder + 2-Layer Orthogonal A* Jumper Router
# ==============================================================================
BOARD_FLOORS = {
    "MB1": "Middle Board, Floor 1", "MB2": "Middle Board, Floor 2",
    "FB1": "Front Board, Floor 1", "FB2": "Front Board, Floor 2",
}
BOARD_SHEETS = {"MB1": "1/4", "MB2": "2/4", "FB1": "3/4", "FB2": "4/4"}


class PerfboardBuilder:
    """Build a 2.54 mm FR4 perfboard PCB synchronized from schematic via Forward Annotation."""

    def __init__(self, kicad: KiCad, sch_builder: SchBuilder, pcb_path: Path, ncols: int, nrows: int, board_code: str = "") -> None:
        self.kicad = kicad
        self.sch = sch_builder.sch
        self.pcb_path = pcb_path
        self.ncols = ncols
        self.nrows = nrows
        self.board_code = board_code
        self.col_a_x = FLOOR1_COL_A_X
        self.row_1_y = FLOOR1_ROW_1_Y
        if ncols == 14:  # centre the smaller 40x60 board in the same left panel
            self.col_a_x += 2 * P
            self.row_1_y += 2 * P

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
        self.board = kicad.get_board()  # new boards default to A4 paper

        tb = TitleBlockInfo()
        tb.title = f"Плата {board_code} ({BOARD_FLOORS[board_code]}): вигляд зверху (ліворуч) і знизу (праворуч)"
        tb.date = "2026-12-25"
        tb.revision = "v2.0"
        tb.company = "CaDA Rover (SHR v2.0) — Микола Федчик"
        tb.proto.comment1 = BOARD_SHEETS[board_code]
        tb.proto.comment2 = "Схема електрична монтажна"
        self.board.set_title_block_info(tb)

        enabled = set(self.board.get_enabled_layers())
        enabled.update(lyr for lyr, _ in WIRE_LAYERS.values())
        non_copper = sorted(enabled - {BoardLayer.BL_F_Cu, BoardLayer.BL_B_Cu})
        self.board.set_enabled_layers(2, non_copper)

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
        t.attributes.font_name = "DejaVu Sans"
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
        pfx = f"{self.board_code}  |  " if self.board_code else ""
        items.append(self._make_text(f"{pfx}TOP (A -> {last_col})  |  FRONT", xc, self.y_min - 8.6, BoardLayer.BL_F_Fab, 1.35, mirrored=False))
        items.append(self._make_text(f"{pfx}BOTTOM MIRRORED ({last_col} -> A)  |  FRONT", xc, self.y_min - 8.6, BoardLayer.BL_B_Fab, 1.30, mirrored=True))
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
        keepout_rects: list[tuple[float, float, float, float]] | None = None,
        frozen_routes: Path | None = None,
    ) -> None:
        """Route manual power buses + 2-layer orthogonal A* jumper router for 0 unrouted nets & 0 DRC violations.

        `frozen_routes` is a JSON list of already soldered wiring, kept verbatim so that later placement
        changes do not reshuffle it: [net, "B"|"F", x1, y1, x2, y2] or [net, "via", x, y] in mm.
        """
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

        # Block RF antenna keep-out rectangles on BOTH layers (F.Cu and B.Cu)
        if keepout_rects:
            for kx0, ky0, kx1, ky1 in keepout_rects:
                gx_a, gy_a = to_grid(kx0, ky0)
                gx_b, gy_b = to_grid(kx1, ky1)
                for gx in range(max(0, min(gx_a, gx_b)), min(nx - 1, max(gx_a, gx_b)) + 1):
                    for gy in range(max(0, min(gy_a, gy_b)), min(ny - 1, max(gy_a, gy_b)) + 1):
                        occ[(0, gx, gy)] = "__ANT_KEEPOUT__"
                        occ[(1, gx, gy)] = "__ANT_KEEPOUT__"
                        via_occ[(gx, gy)] = "__ANT_KEEPOUT__"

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

        # Pads already reached by soldered wiring; only the remaining pads of those nets get new wires.
        frozen_ends: dict[str, list[tuple[float, float]]] = {}
        for nname, kind, *c in json.loads(frozen_routes.read_text()) if frozen_routes else []:
            if kind == "via":
                via = Via()
                via.position = Vector2.from_xy_mm(*c)
                via.diameter = from_mm(1.00)
                via.drill_diameter = from_mm(0.55)
                via.net = net_objs[nname]
                created_items.append(via)
                cgx, cgy = to_grid(*c)
                for dx in range(-3, 4):
                    for dy in range(-3, 4):
                        if math.hypot(dx * STEP, dy * STEP) <= 0.85:
                            via_occ[(cgx + dx, cgy + dy)] = nname
                            occ[(0, cgx + dx, cgy + dy)] = nname
                            occ[(1, cgx + dx, cgy + dy)] = nname
                continue
            x1, y1, x2, y2 = c
            w_mm = net_wire_style(nname)[0]
            trk = Track()
            trk.layer = BoardLayer.BL_B_Cu if kind == "B" else BoardLayer.BL_F_Cu
            trk.width = from_mm(w_mm)
            trk.start = Vector2.from_xy_mm(x1, y1)
            trk.end = Vector2.from_xy_mm(x2, y2)
            trk.net = net_objs[nname]
            created_items.append(trk)
            mark_segment(0 if kind == "B" else 1, x1, y1, x2, y2, nname, w_mm)
            frozen_ends.setdefault(nname, []).extend([(x1, y1), (x2, y2)])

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
                w_mm = net_wire_style(nname)[0]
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
                elif nname in frozen_ends:
                    remaining = [
                        p for p in uniq_pts
                        if not any(math.hypot(p[0] - q[0], p[1] - q[1]) < 0.05 for q in frozen_ends[nname])
                    ]
                    connected = [p for p in uniq_pts if p not in remaining]
                    connected_states = {(lidx, *to_grid(*p)) for p in connected for lidx in (0, 1)}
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

        self._last_routed_items = list(created_items)
        if created_items:
            self.board.create_items(created_items)
        self.board.save()

    def export_3d_wiring_to_carrier(self, carrier_name: str) -> None:
        """Export all routed B.Cu / F.Cu tracks & through-hole jumper vias into the board's `.wrl` 3D carrier."""
        tracks_3d: list[tuple[bool, float, float, float, float, str]] = []
        vias_3d: list[tuple[float, float, str]] = []
        for it in getattr(self, "_last_routed_items", []):
            if isinstance(it, Track):
                is_top = (it.layer == BoardLayer.BL_F_Cu)
                nname = it.net.name if it.net else ""
                tracks_3d.append((
                    is_top,
                    to_mm(it.start.x),
                    to_mm(it.start.y),
                    to_mm(it.end.x),
                    to_mm(it.end.y),
                    nname,
                ))
            elif isinstance(it, Via):
                nname = it.net.name if it.net else ""
                vias_3d.append((to_mm(it.position.x), to_mm(it.position.y), nname))
        build_perfboard_3d_carrier(
            carrier_name, self.ncols, self.nrows, tracks_3d, vias_3d, origin=(self.col_a_x, self.row_1_y)
        )

    def build_mirrored_bottom_panel_on_sheet(
        self,
        x_right_center_mm: float = BOTTOM_PANEL_CENTER_X,
        callouts: list[tuple[str, float, float, float]] | None = None,
    ) -> None:
        """Redraw the bottom view, mirrored left-right, beside the board on documentation layers only.

        `callouts` are (ref, x, y, size) in board (top view) coordinates; by default the
        footprints' own reference field positions are used.
        """
        x_left_center = (self.x_min + self.x_max) / 2.0
        dwg = BoardLayer.BL_Dwgs_User
        items: list = []

        def mx(x_mm: float) -> float:
            return round(x_right_center_mm + x_left_center - x_mm, 4)

        def segment(x1: float, y1: float, x2: float, y2: float, layer: int, width: float, dashed: bool = False) -> None:
            s = BoardSegment()
            s.start = Vector2.from_xy_mm(mx(x1), y1)
            s.end = Vector2.from_xy_mm(mx(x2), y2)
            s.layer = layer
            s.attributes.stroke.width = from_mm(width)
            s.attributes.stroke.style = StrokeLineStyle.SLS_DASH if dashed else StrokeLineStyle.SLS_SOLID
            items.append(s)

        def box(x1: float, y1: float, x2: float, y2: float, layer: int, width: float, dashed: bool = False) -> None:
            for a, b, c, d in ((x1, y1, x2, y1), (x2, y1, x2, y2), (x2, y2, x1, y2), (x1, y2, x1, y1)):
                segment(a, b, c, d, layer, width, dashed)

        def circle(x: float, y: float, radius: float, layer: int, width: float, dashed: bool = False) -> None:
            c = BoardCircle()
            c.center = Vector2.from_xy_mm(mx(x), y)
            c.radius_point = Vector2.from_xy_mm(mx(x) + radius, y)
            c.layer = layer
            c.attributes.stroke.width = from_mm(width)
            c.attributes.stroke.style = StrokeLineStyle.SLS_DASH if dashed else StrokeLineStyle.SLS_SOLID
            items.append(c)

        def text(txt: str, x: float, y: float, size: float, layer: int = dwg, bold: bool = False) -> None:
            t = self._make_text(txt, x, y, layer, size)
            t.attributes.bold = bold
            t.attributes.stroke_width = from_mm(0.26 if bold else 0.16)
            items.append(t)

        # Outline, hole matrix and coordinate rulers
        box(self.x_min, self.y_min, self.x_max, self.y_max, dwg, 0.30)
        for ci in range(self.ncols):
            x = self.col_a_x + ci * P
            for r in range(1, self.nrows + 1):
                circle(x, self.row_1_y + (r - 1) * P, 0.38, dwg, 0.05)
            for y in (self.y_min - 5.2, self.y_max + 2.8):
                text(COL_LETTERS[ci], mx(x), y, 1.05)
        for r in range(1, self.nrows + 1):
            for x in (self.x_min - 6.5, self.x_max + 6.5):
                text(f"{r:02d}", x_right_center_mm + x - x_left_center, self.row_1_y + (r - 1) * P, 1.00)

        # Component bodies (dashed = on the far, top side) and pads
        jumper_colors = {spec[0]: spec[1] for spec in FLOOR1_WIRE_SPECS} if self.board_code == "MB1" else {}
        own_callouts: list[tuple[str, float, float, float]] = []
        for fp in self.board.get_footprints():
            ref = fp.reference_field.text.value
            if ref in jumper_colors:
                layer = WIRE_LAYERS[jumper_colors[ref]][0]
                for shp in fp.definition.shapes:
                    if shp.layer != BoardLayer.BL_User_2:
                        continue
                    width = to_mm(shp.attributes.stroke.width)
                    if isinstance(shp, BoardSegment):
                        segment(to_mm(shp.start.x), to_mm(shp.start.y), to_mm(shp.end.x), to_mm(shp.end.y), layer, width)
                    elif isinstance(shp, BoardCircle):
                        radius = math.hypot(to_mm(shp.radius_point.x - shp.center.x), to_mm(shp.radius_point.y - shp.center.y))
                        circle(to_mm(shp.center.x), to_mm(shp.center.y), radius, layer, width)
                continue

            on_bottom = fp.layer == BoardLayer.BL_B_Cu
            body_layer = BoardLayer.BL_B_Fab if on_bottom else BoardLayer.BL_F_Fab
            width = 0.25 if on_bottom else 0.15
            for shp in fp.definition.shapes:
                if ref.startswith("H") or shp.layer != body_layer:
                    continue
                if isinstance(shp, BoardSegment):
                    segment(to_mm(shp.start.x), to_mm(shp.start.y), to_mm(shp.end.x), to_mm(shp.end.y), dwg, width, not on_bottom)
                elif isinstance(shp, BoardRectangle):
                    box(to_mm(shp.top_left.x), to_mm(shp.top_left.y), to_mm(shp.bottom_right.x), to_mm(shp.bottom_right.y), dwg, width, not on_bottom)
                elif isinstance(shp, BoardCircle):
                    radius = math.hypot(to_mm(shp.radius_point.x - shp.center.x), to_mm(shp.radius_point.y - shp.center.y))
                    circle(to_mm(shp.center.x), to_mm(shp.center.y), radius, dwg, width, not on_bottom)
                else:
                    raise TypeError(f"Unhandled {type(shp).__name__} on {ref} fab layer")

            for pad in fp.definition.pads:
                if not pad.padstack.copper_layers:
                    continue
                cl = pad.padstack.copper_layers[0]
                px, py = to_mm(pad.position.x), to_mm(pad.position.y)
                sx, sy = to_mm(cl.size.x), to_mm(cl.size.y)
                if round(pad.padstack.angle.degrees) % 180 == 90:
                    sx, sy = sy, sx
                if cl.shape == board_types.PadStackShape.PSS_RECTANGLE:
                    box(px - sx / 2, py - sy / 2, px + sx / 2, py + sy / 2, dwg, 0.15)
                else:
                    circle(px, py, max(sx, sy) / 2, dwg, 0.15)

            if not ref.startswith(("H", "JW")):
                field = fp.reference_field.text
                own_callouts.append((ref, to_mm(field.position.x), to_mm(field.position.y), 1.0))

        for ref, x, y, size in callouts if callouts is not None else own_callouts:
            text(ref, mx(x), y, size, bold=True)

        # Bottom-side solder buses and AF-200 runs
        used_colors = set(jumper_colors.values())

        def copper_layer(net_name: str) -> int:
            if self.board_code == "MB1" or net_name == "GND":
                return BoardLayer.BL_Cmts_User
            color = net_wire_style(net_name)[1]
            used_colors.add(color)
            return WIRE_LAYERS[color][0]

        for trk in self.board.get_tracks():
            if trk.layer == BoardLayer.BL_B_Cu:
                segment(
                    to_mm(trk.start.x), to_mm(trk.start.y), to_mm(trk.end.x), to_mm(trk.end.y),
                    copper_layer(trk.net.name), to_mm(trk.width),
                )
        for via in self.board.get_vias():
            circle(to_mm(via.position.x), to_mm(via.position.y), 0.50, copper_layer(via.net.name), 0.20)

        # Panel headings and wire colour key
        last_col = COL_LETTERS[self.ncols - 1]
        x_top, x_bot = x_left_center, x_right_center_mm
        text(f"А. Вигляд зверху — бік елементів (колонки A → {last_col})", x_top, self.y_min - 12.5, 1.6, bold=True)
        text("Б. Вигляд знизу — бік паяння і провідників", x_bot, self.y_min - 15.5, 1.6, bold=True)
        text(f"(колонки {last_col} → A)", x_bot, self.y_min - 12.5, 1.6, bold=True)
        text("FRONT", x_bot, self.y_min - 8.6, 1.30)
        text("REAR", x_bot, self.y_max + 6.8, 1.30)
        text("Паяні шини (товсті лінії) — Cmts.User", x_bot, self.y_max + 11.0, 1.2, BoardLayer.BL_Cmts_User)
        key = [c for c in ("RED", "YELLOW", "BLUE", "GREEN", "BLACK", "WHITE") if c in used_colors]
        for i, color in enumerate(key):
            layer, name = WIRE_LAYERS[color]
            x = x_bot - 18.0 + 36.0 * (i % 2)
            text(f"— AF-200 {name}", x, self.y_max + 14.0 + 2.8 * (i // 2), 1.2, layer)

        self.board.create_items(items)
        self.board.save()

    def route_solder_buses(self, solder_buses: list[tuple[str, float, list[tuple[float, str]]]]) -> None:
        """Route straight collinear 22 AWG tinned solder buses along 2.54 mm hole centers (plus INA226 0.5P shunt pads) on B.Cu."""
        fps = self.board.get_footprints()
        net_by_name = {n.name: n for n in self.board.get_nets()}
        pad_net_at_rc: dict[tuple[float, str], object] = {}

        for fp in fps:
            ref = fp.reference_field.text.value
            if ref.startswith(("JW", "H")):
                continue
            for pad in fp.definition.pads:
                px, py = to_mm(pad.position.x), to_mm(pad.position.y)
                ci = round((px - self.col_a_x) / P)
                r_exact = round((py - self.row_1_y) / P + 1.0, 2)
                if 0 <= ci < self.ncols and 0.5 <= r_exact <= self.nrows + 0.5:
                    if pad.net and pad.net.name:
                        pad_net_at_rc[(r_exact, COL_LETTERS[ci])] = pad.net
                        if abs(r_exact - round(r_exact)) < 0.02:
                            pad_net_at_rc[(int(round(r_exact)), COL_LETTERS[ci])] = pad.net

        items: list = []
        for net_hint, w_mm, pts in solder_buses:
            net_obj = net_by_name.get(net_hint)
            if net_obj is None:
                for pt in pts:
                    if pt in pad_net_at_rc:
                        net_obj = pad_net_at_rc[pt]
                        break
                    pt_f = (round(float(pt[0]), 2), pt[1])
                    if pt_f in pad_net_at_rc:
                        net_obj = pad_net_at_rc[pt_f]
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
# Project 1: Board MB1 (Middle Board, Floor 1) — Power, INA226, Right-Edge MX1508 & Flat MT3608
# ==============================================================================
def gen_mb1_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "mb1-power-drives"
    write_project_lib_tables(proj_dir)
    stem = "cada-mb1-power-drives"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    occupied_f1_holes = (
        [(r, c) for r in range(6, 11) for c in ("A", "B")]  # XP1 10P (06A..10B)
        + [(13, "R"), (14, "R")]                            # J1 top-side right-angle battery header (13R=GND, 14R=+BAT)
        + [(20, "N"), (21, "Q"), (23, "Q")]                 # TP1 (20N) & Ø10x13 mm C4 MT3608 input buffer (21Q+/23Q-)
        + [(r, "L") for r in range(12, 20)] + [(16, "R")]      # U1 INA226 (12L..19L + IN- at 16R)
        + [(3, "J"), (4, "J")]                              # U2 MX1508 at right edge (03J=+, 04J=-; row 05 empty!)
        + [(r, "K") for r in range(6, 10)] + [(r, "Q") for r in range(6, 10)]  # U2 IN1..4 (06K..09K) & J2/J3 in the Motor A/B holes (06Q..09Q)
        + [(12, "D"), (12, "G"), (24, "D"), (24, "G")]      # Single flat U4 MT3608 on 4 header pins (no drilling!)
        + [(2, "G"), (4, "G")]                              # Ø10x13 mm C1 MX1508 motor buffer (02G+/04G-) right next to 03J/04J!
        + [(7, "C"), (7, "F"), (9, "F")]                    # TP2 (07C) & Ø10x13 mm C5 +5,00 В output filter (07F+/09F-) above U4!
    )
    jws = build_floor1_perfboard_and_jumpers(occupied_f1_holes)

    sb = SchBuilder(
        kicad,
        sch_path,
        paper="A4",
        title="Плата MB1 (Middle Board, Floor 1): ввід 3S Ni-MH, INA226, MX1508 і MT3608",
        sheet_num="1/4",
    )

    # Sync 3D FR4 perfboard carrier (lower-left, clear of border & title block)
    sb.place("CadaCar:Mechanical_Sync", "H5", "FR4_MB1", 22.86, 175.26, fp="CadaCar:Perfboard_FR4_MB1")

    # 1. Off-board chassis battery pack GB1 + switch SA1 -> header J1 on MB1 right edge (14R/13R)
    sb.dashed_box(16.51, 77.47, 48.26, 132.08)
    sb.note_text(32.38, 82.55, "Поза платою MB1 (шасі)", size=1.18, bold=True)

    gb1 = sb.place("Device:Battery", "GB1", "3S Ni-MH", 22.86, 111.76, exclude_from_board=True)
    sa1 = sb.place("Switch:SW_SPDT", "SA1", "SA1 ON/OFF", 38.10, 96.52, exclude_from_board=True)
    p_gb_pos = sb.pin(gb1, "1")
    p_gb_neg = sb.pin(gb1, "2")
    p_sa_com = sb.pin(sa1, "2")
    p_sa_on = sb.pin(sa1, "1")
    sb.wire_chain([p_gb_pos, Vector2.from_xy(p_gb_pos.x, p_sa_com.y), p_sa_com])
    sb.label("BAT_RAW", Vector2.from_xy(p_gb_pos.x + from_mm(1.27), p_sa_com.y - from_mm(0.0)), spin=SchematicLabelSpinStyle.SLSS_RIGHT)
    sb.nc(sb.pin(sa1, "3"))

    # Right-angle header J1 (14R=+BAT, 13R=GND), mounted on F.Cu at the board boundary
    j_bat = sb.place("CadaCar:Conn_2Pin_Bat", "J1", "ZL211-2P", 55.88, 101.60, fp="CadaCar:ZL211_2P_Right_Bat")
    p_j1_pos = sb.pin(j_bat, "1")
    p_j1_gnd = sb.pin(j_bat, "2")

    sb.wire_chain([p_sa_on, Vector2.from_xy_mm(45.72, to_mm(p_sa_on.y)), Vector2.from_xy_mm(45.72, to_mm(p_j1_pos.y)), p_j1_pos])
    sb.junction(p_j1_pos)

    sb.wire_chain([p_gb_neg, Vector2.from_xy(p_gb_neg.x, from_mm(121.92)), Vector2.from_xy_mm(45.72, 121.92), Vector2.from_xy_mm(45.72, to_mm(p_j1_gnd.y)), p_j1_gnd])
    sb.junction(p_j1_gnd)
    p_j1_g_bot = Vector2.from_xy_mm(66.04, 121.92)
    sb.wire_chain([p_j1_gnd, Vector2.from_xy_mm(66.04, to_mm(p_j1_gnd.y)), p_j1_g_bot])
    sb.place_power("power:GND", p_j1_g_bot)

    # 2. U1: Real INA226 (20x20.5 mm, 12L..19L + 14R=IN+, 16R=IN-)
    u1 = sb.place("CadaCar:INA226_0x41", "U1", "INA226 (0x41)", 96.52, 106.68, fp="CadaCar:INA226_Direct_8plus2")
    p_u1_inp = sb.pin(u1, "1")
    p_u1_vbus = sb.pin(u1, "2")
    sb.wire(p_j1_pos, p_u1_inp)
    sb.label("+BAT", Vector2.from_xy_mm(74.93, to_mm(p_u1_inp.y)))

    p_vbs_j = Vector2.from_xy_mm(72.39, to_mm(p_u1_inp.y))
    jw12 = sb.place_jw("JW12", jws["JW12"][0], 76.20, to_mm(p_u1_vbus.y), ori=SSO.SSO_0)
    sb.wire_chain([p_vbs_j, Vector2.from_xy_mm(72.39, to_mm(p_u1_vbus.y)), sb.pin(jw12, "1")])
    sb.junction(p_vbs_j)
    sb.wire(sb.pin(jw12, "2"), p_u1_vbus)

    sb.stub_gnd(u1, "4", dx_mm=-3.81, dy_mm=5.08)

    # Kelvin Star Node V_SHUNT from U1:5 (IN-) -> TP1 (V_SYS) + C4 (470 uF Ø10x13 at 21Q/23Q)
    p_u1_inm = sb.pin(u1, "5")
    y_vsh = 81.28
    sb.wire_chain([p_u1_inm, Vector2.from_xy_mm(114.30, to_mm(p_u1_inm.y)), Vector2.from_xy_mm(114.30, y_vsh), Vector2.from_xy_mm(124.46, y_vsh)])
    tp1 = sb.place("Connector:TestPoint", "TP1", "V_SYS", 118.11, y_vsh - 6.35, fp="CadaCar:TestPoint_1P_2.54")
    tp1.value_field.visible = False
    tp1.proto.ClearField("definition")
    sb.sch.update_items([tp1])
    sb.wire(sb.pin(tp1, "1"), Vector2.from_xy(sb.pin(tp1, "1").x, from_mm(y_vsh)))
    sb.junction(Vector2.from_xy(sb.pin(tp1, "1").x, from_mm(y_vsh)))

    c4 = sb.place("Device:C_Polarized", "C4", "470 мкФ", 124.46, 88.90, fp="CadaCar:Cap_El_10x13_P5.08")
    p_c4_1 = sb.pin(c4, "1")
    p_vsh_star = Vector2.from_xy(p_c4_1.x, from_mm(y_vsh))
    sb.wire(p_vsh_star, p_c4_1)
    sb.junction(p_vsh_star)
    sb.stub_gnd(c4, "2", dy_mm=2.54)
    sb.label("V_SHUNT", Vector2.from_xy_mm(114.30, 60.96))

    # 3. Kelvin Branch #2 (UP): V_SHUNT -> JW14 -> C1 (470 uF) -> U2 (MX1508 right-edge 03J..09Q) -> J2, J3
    u2 = sb.place("CadaCar:MX1508_PoC_Bench", "U2", "MX1508 (03J..09Q)", 167.64, 43.18, fp="CadaCar:MX1508_Direct_8x8")
    p_u2_vdd = sb.pin(u2, "1")
    c1 = sb.place("Device:C_Polarized", "C1", "470 мкФ", 124.46, to_mm(p_u2_vdd.y) + 7.62, fp="CadaCar:Cap_El_10x13_P5.08")
    sb.stub_gnd(c1, "2", dy_mm=2.54)
    p_c1_1 = sb.pin(c1, "1")
    p_c1_j = Vector2.from_xy(p_c1_1.x, p_u2_vdd.y)
    jw14 = sb.place_jw("JW14", jws["JW14"][0], 119.38, to_mm(p_u2_vdd.y), ori=SSO.SSO_0, pwr_drv=True)
    sb.wire_chain([Vector2.from_xy_mm(114.30, y_vsh), Vector2.from_xy_mm(114.30, to_mm(p_u2_vdd.y)), sb.pin(jw14, "1")])
    sb.junction(Vector2.from_xy_mm(114.30, y_vsh))
    sb.wire(sb.pin(jw14, "2"), p_u2_vdd)
    sb.wire(p_c1_j, p_c1_1)
    sb.junction(p_c1_j)
    sb.stub_gnd(u2, "6", dx_mm=-3.81, dy_mm=5.08)

    # Reversible H-bridge: the connectors and off-board motors carry no fixed (+)/(-).
    for jref, mref, mval, pins, nets, y_mm, x_mm in (
        ("J2", "M1", "260SC (Тяга)", ("7", "8"), ("M1_A (±)", "M1_B (∓)"), 35.56, 193.04),
        ("J3", "M2", "F130 (Кермо)", ("9", "10"), ("M2_A (±)", "M2_B (∓)"), 50.80, 213.36),
    ):
        rows = "06Q..07Q" if jref == "J2" else "08Q..09Q"
        jm = sb.place("CadaCar:Conn_2Pin_Motor_Inline", jref, f"{mref} ({rows} B.Cu)", x_mm, y_mm, fp="CadaCar:Conn_Motor_2P_Right_Bot")
        motor = sb.place("CadaCar:Motor_DC_Bi", mref, mval, 248.92, y_mm, exclude_from_board=True)
        for u2_pin, pin_num, net in zip(pins, ("1", "2"), nets):
            p_j = sb.pin(jm, pin_num)
            sb.wire(sb.pin(u2, u2_pin), p_j)
            sb.wire(p_j, sb.pin(motor, pin_num))
            sb.junction(p_j)
            sb.label(net, Vector2.from_xy_mm(234.95, to_mm(p_j.y)))
    sb.dashed_box(236.22, 20.32, 279.40, 60.96)
    sb.note_text(257.81, 24.13, "Поза платою MB1 (шасі)", size=1.18, bold=True)

    # 4. Kelvin Branch #1 (DOWN): V_SHUNT -> JW13 -> V_U4 -> Single Flat MT3608 U4 (12D..24G) + C5 + TP2
    u4 = sb.place("CadaCar:MT3608_Boost", "U4", "MT3608 (+5,00 В)", 157.48, 157.48, fp="CadaCar:MT3608_3x13")
    p_u4_in = sb.pin(u4, "1")
    jw13 = sb.place_jw("JW13", jws["JW13"][0], 138.43, to_mm(p_u4_in.y), ori=SSO.SSO_0, pwr_drv=True)
    sb.wire_chain([p_vsh_star, Vector2.from_xy_mm(133.35, y_vsh), Vector2.from_xy_mm(133.35, to_mm(p_u4_in.y)), sb.pin(jw13, "1")])
    sb.wire(sb.pin(jw13, "2"), p_u4_in)
    sb.label("V_U4", sb.pin(jw13, "2"))
    sb.stub_gnd(u4, "2", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_gnd(u4, "4", dx_mm=5.08, dy_mm=5.08)

    p_u4_out = sb.pin(u4, "3")
    jw1 = sb.place_jw("JW1", jws["JW1"][0], 177.80, to_mm(p_u4_out.y), ori=SSO.SSO_180, pwr_drv=False)
    sb.wire(p_u4_out, sb.pin(jw1, "2"))
    c5 = sb.place("Device:C_Polarized", "C5", "470 мкФ", 187.96, 161.29, fp="CadaCar:Cap_El_10x13_P5.08")
    p_c5_1 = sb.pin(c5, "1")
    p_c5_j = Vector2.from_xy(p_c5_1.x, p_u4_out.y)
    sb.wire(p_c5_j, p_c5_1)
    sb.junction(p_c5_j)
    sb.stub_gnd(c5, "2", dy_mm=3.81)

    tp2 = sb.place("Connector:TestPoint", "TP2", "+5V_LOGIC", 195.58, to_mm(p_u4_out.y) - 6.35, fp="CadaCar:TestPoint_1P_2.54")
    tp2.value_field.visible = False
    tp2.proto.ClearField("definition")
    sb.sch.update_items([tp2])
    sb.wire(sb.pin(tp2, "1"), Vector2.from_xy(sb.pin(tp2, "1").x, p_u4_out.y))
    sb.junction(Vector2.from_xy(sb.pin(tp2, "1").x, p_u4_out.y))

    sb.wire_chain([sb.pin(jw1, "1"), Vector2.from_xy_mm(195.58, to_mm(p_u4_out.y))])
    sb.label("+5V_LOGIC", Vector2.from_xy_mm(195.58, to_mm(p_u4_out.y)), spin=SchematicLabelSpinStyle.SLSS_RIGHT)

    # 5. XP1 (10P IDC ZL231-10KG on LEFT edge 06A..10B -> all pins continuously wired across sheet!)
    xp1 = sb.place("CadaCar:Conn_J_STACK_10P", "XP1", "ZL231-10KG (до Плати MB2)", 259.08, 106.68, fp="CadaCar:IDC_RA_2x5_ZL231_10KG_Left")

    # JW2 leaves U4:VOUT+ (12G) ahead of JW1, exactly as soldered, and runs to XP1:10
    p_xp_5v = sb.pin(xp1, "10")
    jw2 = sb.place_jw("JW2", jws["JW2"][0], 236.22, to_mm(p_xp_5v.y), ori=SSO.SSO_0)
    p_tap = Vector2.from_xy_mm(172.72, to_mm(p_u4_out.y))
    y_trunk = to_mm(p_u4_out.y) - 17.78
    sb.wire_chain([p_tap, Vector2.from_xy_mm(172.72, y_trunk), Vector2.from_xy_mm(231.14, y_trunk), Vector2.from_xy_mm(231.14, to_mm(p_xp_5v.y)), sb.pin(jw2, "1")])
    sb.junction(p_tap)
    sb.label("+5V_OUT", Vector2.from_xy_mm(208.28, y_trunk))
    sb.wire(sb.pin(jw2, "2"), p_xp_5v)

    # Continuous 3V3_IO trunk from U1:3 (VCC) directly into JW11 -> XP1:9!
    p_u1_3v3 = sb.pin(u1, "3")
    p_xp_3v3 = sb.pin(xp1, "9")
    y_3v3_bus = 132.08
    jw11 = sb.place_jw("JW11", jws["JW11"][0], 236.22, to_mm(p_xp_3v3.y), ori=SSO.SSO_0, pwr_drv_pin1=True)
    sb.wire_chain([
        p_u1_3v3,
        Vector2.from_xy_mm(76.20, to_mm(p_u1_3v3.y)),
        Vector2.from_xy_mm(76.20, y_3v3_bus),
        Vector2.from_xy_mm(227.33, y_3v3_bus),
        Vector2.from_xy_mm(227.33, to_mm(p_xp_3v3.y)),
        sb.pin(jw11, "1"),
    ])
    sb.wire(sb.pin(jw11, "2"), p_xp_3v3)
    sb.label("3V3_IO", Vector2.from_xy_mm(165.10, y_3v3_bus))

    # Continuous 4-wire PWM bus from U2:2..5 (DRV_IN1..STR_IN4) directly into XP1:4..1!
    pwm_routes = [
        ("2", "4", "JW7", SSO.SSO_180, "DRV_IN1", 147.32, 72.39, 218.44),
        ("3", "3", "JW6", SSO.SSO_0,   "DRV_IN2", 144.78, 76.20, 220.98),
        ("4", "2", "JW5", SSO.SSO_180, "STR_IN3", 142.24, 80.01, 223.52),
        ("5", "1", "JW4", SSO.SSO_180, "STR_IN4", 139.70, 83.82, 226.06),
    ]
    for u2_p, xp_p, jw_r, jw_ori, net_lbl, x_l, y_m, x_r in pwm_routes:
        pu = sb.pin(u2, u2_p)
        px = sb.pin(xp1, xp_p)
        jwi = sb.place_jw(jw_r, jws[jw_r][0], 175.26, y_m, ori=jw_ori)
        left_pin = "2" if jw_ori == SSO.SSO_180 else "1"
        right_pin = "1" if jw_ori == SSO.SSO_180 else "2"
        sb.wire_chain([pu, Vector2.from_xy_mm(x_l, to_mm(pu.y)), Vector2.from_xy_mm(x_l, y_m), sb.pin(jwi, left_pin)])
        sb.wire_chain([sb.pin(jwi, right_pin), Vector2.from_xy_mm(x_r, y_m), Vector2.from_xy_mm(x_r, to_mm(px.y)), px])
        sb.label(net_lbl, Vector2.from_xy_mm(184.15, y_m))

    # XP1:5 (single central ground JW3 -> GND, placed cleanly in open gap above I2C!)
    p_xp_gnd = sb.pin(xp1, "5")
    jw3 = sb.place_jw("JW3", jws["JW3"][0], 234.95, to_mm(p_xp_gnd.y), ori=SSO.SSO_0)
    sb.wire(sb.pin(jw3, "2"), p_xp_gnd)
    sb.wire_chain([sb.pin(jw3, "1"), Vector2.from_xy_mm(212.09, to_mm(p_xp_gnd.y)), Vector2.from_xy_mm(212.09, 95.25), Vector2.from_xy_mm(208.28, 95.25), Vector2.from_xy_mm(208.28, 97.79)])
    sb.place_power("power:GND", Vector2.from_xy_mm(208.28, 97.79))

    # Continuous I2C + INA_ALERT 3-wire bus from U1:6..8 directly into XP1:8..6!
    p_u1_ale = sb.pin(u1, "8")
    p_u1_scl = sb.pin(u1, "7")
    p_u1_sda = sb.pin(u1, "6")
    p_xp_ale = sb.pin(xp1, "6")
    p_xp_scl = sb.pin(xp1, "7")
    p_xp_sda = sb.pin(xp1, "8")

    jw8  = sb.place_jw("JW8",  jws["JW8"][0],  175.26, to_mm(p_xp_ale.y), ori=SSO.SSO_180)
    jw9  = sb.place_jw("JW9",  jws["JW9"][0],  175.26, to_mm(p_xp_scl.y), ori=SSO.SSO_0)
    jw10 = sb.place_jw("JW10", jws["JW10"][0], 175.26, to_mm(p_xp_sda.y), ori=SSO.SSO_0)

    sb.wire_chain([p_u1_ale, Vector2.from_xy_mm(139.70, to_mm(p_u1_ale.y)), Vector2.from_xy_mm(139.70, to_mm(p_xp_ale.y)), sb.pin(jw8, "2")])
    sb.wire(sb.pin(jw8, "1"), p_xp_ale)
    sb.label("INA_ALERT", Vector2.from_xy_mm(184.15, to_mm(p_xp_ale.y)))

    sb.wire_chain([p_u1_scl, Vector2.from_xy_mm(143.51, to_mm(p_u1_scl.y)), Vector2.from_xy_mm(143.51, to_mm(p_xp_scl.y)), sb.pin(jw9, "1")])
    sb.wire(sb.pin(jw9, "2"), p_xp_scl)
    sb.label("I2C_SCL", Vector2.from_xy_mm(184.15, to_mm(p_xp_scl.y)))

    sb.wire_chain([p_u1_sda, Vector2.from_xy_mm(147.32, to_mm(p_u1_sda.y)), Vector2.from_xy_mm(147.32, to_mm(p_xp_sda.y)), sb.pin(jw10, "1")])
    sb.wire(sb.pin(jw10, "2"), p_xp_sda)
    sb.label("I2C_SDA", Vector2.from_xy_mm(184.15, to_mm(p_xp_sda.y)))

    sb.note_text(182.0, 125.73, "Шина I²C 400 кГц та ALE (ESP32 ↔ XP1:6..8 ↔ U1)", size=1.18, bold=True)

    # 4 corner M2.5 mounting holes (cleanly in lower-left away from title block!)
    sb.add_mounting_holes(30.48, 175.26, 4)
    sb.finish()

    # Synchronize and build 50x70 mm perfboard PCB MB1 (18x24 holes A..R x 01..24)
    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=18, nrows=24, board_code="MB1")
    placements: dict[str, tuple[int, str, float, bool]] = {
        "H5":  (1,  "A", 0.0, False),
        "XP1": (6,  "A", 0.0, False),     # Left-edge 10P IDC 06A..10B, mouth facing -X!
        "J2":  (6,  "Q", 0.0, True),      # Bottom-mounted (B.Cu!) M1 rear motor pair, legs in U2 MOTOR_A holes 06Q, 07Q
        "J3":  (8,  "Q", 0.0, True),      # Bottom-mounted (B.Cu!) M2 front motor pair, legs in U2 MOTOR_B holes 08Q, 09Q
        "J1":  (14, "R", 0.0, False),     # Top-side right-angle battery header: 14R(+BAT), 13R(GND)
        "TP1": (20, "N", 0.0, False),     # V_SYS probe point at 20N (clear outside Ø10mm C4!)
        "U1":  (12, "L", 0.0, False),     # Real 20x20.5 mm INA226 (12L..19L + 14R=IN+, 16R=IN-)
        "C4":  (21, "Q", 0.0, False),     # Hitano 470 uF Ø10x13 mm MT3608 input buffer at 21Q(+)/23Q(-) (center 22Q)
        "U2":  (3,  "J", 0.0, False),     # Real 21x25 mm MX1508 at right edge (03J=+, 04J=-, [05 empty], 06K..09K=IN1..4, 06Q..09Q=MOTOR)
        "U4":  (12, "D", 0.0, False),     # Single flat 17x37 mm MT3608 on 4 pins (12D=VOUT-, 12G=VOUT+, 24D=VIN-, 24G=VIN+)
        "C1":  (2,  "G", 0.0, False),     # Hitano 470 uF Ø10x13 mm MX1508 motor buffer at 02G(+)/04G(-) right beside 03J/04J!
        "C5":  (7,  "F", 0.0, False),     # Hitano 470 uF Ø10x13 mm +5,00 В output filter at 07F(+)/09F(-) right above U4!
        "TP2": (7,  "C", 0.0, False),     # +5,00 В probe point at 07C (clear left of Ø10mm C5!)
    }
    for jw_ref, (_, (jr, jc)) in jws.items():
        placements[jw_ref] = (jr, jc, 0.0, False)

    pb.place_footprints(placements, hide_silk_refs=True)

    # Hide baked-in default footprint References on MB1 and place clean zero-overlap callouts
    f1_fps = pb.board.get_footprints()
    for fp in f1_fps:
        fp.reference_field.visible = False
        if fp.reference_field.text.value == "U1":  # 12L-14R and 13L-16R are joined by the module copper
            fp.definition.jumpers.duplicate_names_are_jumpered = True
    pb.board.update_items(f1_fps)

    def rc_mm(r_f: float, c_f: float) -> tuple[float, float]:
        return (round(pb.col_a_x + c_f * P, 3), round(pb.row_1_y + (r_f - 1.0) * P, 3))

    f1_callouts = [
        ("XP1", (8.00, -1.55),  (8.00, -1.55),  1.00),
        ("U2",  (6.00,  12.50), (6.00,  12.50), 1.00),
        ("J2",  (6.50,  18.45), (6.50,  18.45), 0.88),
        ("J3",  (8.50,  18.45), (8.50,  18.45), 0.88),
        ("C1",  (3.00,  6.00),  (3.00,  6.00),  0.88),
        ("TP2", (7.00,  2.15),  (7.00,  2.15),  0.82),
        ("C5",  (8.00,  5.00),  (8.00,  5.00),  0.88),
        ("U4",  (18.00, 4.00),  (18.00, 4.00),  1.00),
        ("U1",  (15.50, 14.20), (15.50, 14.20), 1.00),
        ("J1",  (12.00, 18.45), (12.00, 18.45), 0.90),
        ("TP1", (20.00, 12.10), (20.00, 12.10), 0.82),
        ("C4",  (22.00, 16.00), (22.00, 16.00), 0.88),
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
    pb.build_mirrored_bottom_panel_on_sheet(
        callouts=[(cref, *rc_mm(br, bc), fsz) for cref, _, (br, bc), fsz in f1_callouts]
    )

    # Strip static `(fp_text user "${REFERENCE}" ...)` inside MB1 PCB using exact balanced-paren scan
    pcb_txt = pcb_path.read_text(encoding="utf-8")
    needle = '(fp_text user "${REFERENCE}"'
    out_chunks = []
    pos_i = 0
    while True:
        idx = pcb_txt.find(needle, pos_i)
        if idx < 0:
            out_chunks.append(pcb_txt[pos_i:])
            break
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
    print(f"[OK] Built KiCad 11 project (MB1 solder buses + 14 3D hookup wires): {proj_dir.name}")


# ==============================================================================
# Project 2: Board MB2 (Middle Board, Floor 2) — ESP32, I2C (Nav + OLED), XP2 Bridge, Buzzer & Rear Lights
# ==============================================================================
def gen_mb2_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "mb2-esp32-sensors"
    write_project_lib_tables(proj_dir)
    stem = "cada-mb2-esp32-sensors"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(
        kicad,
        sch_path,
        paper="A4",
        title="Плата MB2 (Middle Board, Floor 2): ESP32, шина I²C (навігація + OLED), міст XP2 і світло",
        sheet_num="2/4",
    )

    # Sync 3D FR4 perfboard carrier (lower-left, clear of border & title block)
    sb.place("CadaCar:Mechanical_Sync", "H5", "FR4_MB2", 22.86, 175.26, fp="CadaCar:Perfboard_FR4_MB2")

    # 1. XP1 (10P IDC ZL231-10KG on LEFT edge 06A..10B -> right-facing symbol facing U6 ESP32 directly!)
    xp1 = sb.place("CadaCar:Conn_J_STACK_10P_R", "XP1", "ZL231-10KG (від Плати MB1)", 35.56, 99.06, fp="CadaCar:IDC_RA_2x5_ZL231_10KG_Left")
    p_xp1_gnd = sb.pin(xp1, "5")
    gx_xp1 = p_xp1_gnd.x + from_mm(3.81)
    y_gnd_top = sb.pin(xp1, "1").y - from_mm(8.89)
    y_gnd_sym = sb.pin(xp1, "1").y - from_mm(6.35)
    sb.wire_chain([
        p_xp1_gnd,
        Vector2.from_xy(gx_xp1, p_xp1_gnd.y),
        Vector2.from_xy(gx_xp1, y_gnd_top),
        Vector2.from_xy(gx_xp1 + from_mm(7.62), y_gnd_top),
        Vector2.from_xy(gx_xp1 + from_mm(7.62), y_gnd_sym),
    ])
    sb.place_power("power:GND", Vector2.from_xy(gx_xp1 + from_mm(7.62), y_gnd_sym))

    # XP1:9 (+3V3_IO feed down to MB1 U1 INA226)
    p_xp1_3v3 = sb.pin(xp1, "9")
    sb.wire_chain([p_xp1_3v3, Vector2.from_xy_mm(58.42, to_mm(p_xp1_3v3.y)), Vector2.from_xy_mm(58.42, to_mm(p_xp1_3v3.y) + 6.35)])
    sb.place_power("power:+3V3", Vector2.from_xy_mm(58.42, to_mm(p_xp1_3v3.y) + 6.35), ori=SSO.SSO_180)

    # 2. U6: ESP32 30-Pin Host Controller (transverse 13C..23Q)
    u6 = sb.place("CadaCar:ESP32_30Pin_Host", "U6", "ESP32-DOWD-V3", 132.08, 99.06, fp="CadaCar:ESP32_30Pin_Transverse")
    sb.stub_gnd(u6, "L14", dx_mm=-5.08, dy_mm=5.08)
    sb.stub_gnd(u6, "R14", dx_mm=5.08, dy_mm=5.08)
    y_radar_bus = 140.97
    x_radar_up = 219.71

    # Continuous +5V_LOGIC rail from XP1:10 -> top bus -> JP1 (JP_VIN) -> ESP_VIN -> U6:L15 AND right to XP2:2!
    p_xp_5v = sb.pin(xp1, "10")
    p_u6_vin = sb.pin(u6, "L15")
    jp1 = sb.place("Jumper:Jumper_2_Bridged", "JP1", "JP_VIN", 74.93, 66.04, fp="CadaCar:Jumper_1x2_V")
    y_5v_top = 16.51
    x_jp1_in = to_mm(sb.pin(jp1, "1").x) - 5.08
    sb.wire_chain([
        p_xp_5v,
        Vector2.from_xy_mm(54.61, to_mm(p_xp_5v.y)),
        Vector2.from_xy_mm(54.61, 125.73),
        Vector2.from_xy_mm(15.24, 125.73),
        Vector2.from_xy_mm(15.24, y_5v_top),
        Vector2.from_xy_mm(x_jp1_in, y_5v_top),
        Vector2.from_xy_mm(x_jp1_in, to_mm(sb.pin(jp1, "1").y)),
        sb.pin(jp1, "1"),
    ])
    sb.junction(Vector2.from_xy_mm(x_jp1_in, y_5v_top))
    sb.label("+5V_LOGIC", Vector2.from_xy_mm(30.48, y_5v_top))

    sb.wire_chain([sb.pin(jp1, "2"), Vector2.from_xy_mm(82.55, to_mm(sb.pin(jp1, "2").y)), Vector2.from_xy_mm(82.55, to_mm(p_u6_vin.y)), p_u6_vin])
    p_evin_flg_j = Vector2.from_xy_mm(85.09, to_mm(p_u6_vin.y))
    sb.wire(p_evin_flg_j, Vector2.from_xy_mm(85.09, to_mm(p_u6_vin.y) - 3.81))
    sb.junction(p_evin_flg_j)
    sb.place_power("power:PWR_FLAG", Vector2.from_xy_mm(85.09, to_mm(p_u6_vin.y) - 3.81))
    sb.label("ESP_VIN", Vector2.from_xy_mm(95.25, to_mm(p_u6_vin.y)))

    # Continuous INA_ALERT wire from XP1:6 -> R3 (10k pull-up, clean CadaCar:R_V above ESP_VIN!) -> U6:L4!
    p_xp_ale = sb.pin(xp1, "6")
    p_u6_ale = sb.pin(u6, "L4")
    r3 = sb.place("CadaCar:R_V", "R3", "10 кОм", 97.79, 60.96, fp="CadaCar:Res_THT_V_P5.08")
    sb.stub_power(r3, "1", "power:+3V3", dy_mm=-2.54)
    sb.wire_chain([p_xp_ale, Vector2.from_xy_mm(71.12, to_mm(p_xp_ale.y)), Vector2.from_xy_mm(71.12, to_mm(p_u6_ale.y)), p_u6_ale])
    sb.wire(sb.pin(r3, "2"), Vector2.from_xy(sb.pin(r3, "2").x, p_u6_ale.y))
    sb.junction(Vector2.from_xy(sb.pin(r3, "2").x, p_u6_ale.y))
    sb.label("INA_ALERT", Vector2.from_xy_mm(86.36, to_mm(p_u6_ale.y)))

    # Continuous 4-wire PWM bus directly between XP1:4..1 and U6:L8..L7!
    mb2_pwm_map = [
        ("4", "L8",  "DRV_IN1", 81.28),
        ("3", "L9",  "DRV_IN2", 78.74),
        ("2", "L10", "STR_IN3", 76.20),
        ("1", "L7",  "STR_IN4", 73.66),
    ]
    for xp_p, u6_p, net_lbl, x_step in mb2_pwm_map:
        px = sb.pin(xp1, xp_p)
        pu = sb.pin(u6, u6_p)
        sb.wire_chain([px, Vector2.from_xy_mm(x_step, to_mm(px.y)), Vector2.from_xy_mm(x_step, to_mm(pu.y)), pu])
        sb.label(net_lbl, Vector2.from_xy_mm(95.25, to_mm(pu.y)))

    # SHR-14 Passive Piezo Buzzer BZ1 (1-4 kHz audio only) wired continuously from U6:L6 (clear left of x=101.60!)
    r2 = sb.place("CadaCar:R_H", "R2", "100 Ом", 68.58, 157.48, fp="CadaCar:Res_THT_V_P5.08", ori=SSO.SSO_0)
    bz1 = sb.place("CadaCar:Buzzer_Passive_2P", "BZ1", "Piezo 1-4 кГц", 88.90, 160.02, fp="CadaCar:Buzzer_Piezo_D12_P5.08")
    p_u6_bz = sb.pin(u6, "L6")
    sb.wire_chain([p_u6_bz, Vector2.from_xy_mm(62.23, to_mm(p_u6_bz.y)), Vector2.from_xy_mm(62.23, to_mm(sb.pin(r2, "1").y)), sb.pin(r2, "1")])
    sb.label("BUZZER_PWM", Vector2.from_xy_mm(95.25, to_mm(p_u6_bz.y)))
    sb.wire(sb.pin(r2, "2"), sb.pin(bz1, "1"))
    sb.stub_gnd(bz1, "2", dx_mm=-3.81, dy_mm=3.81)

    # Local +3V3 bus connecting U6:R15 -> C8 (10 uF) + C9 (100 nF) + TP4
    c8 = sb.place("Device:C_Polarized", "C8", "10 мкФ", 121.92, 40.64, fp="CadaCar:Cap_El_10uF_P2.54")
    c9 = sb.place("Device:C", "C9", "100 нФ", 134.62, 40.64, fp="CadaCar:Cap_Cer_P2.54")
    tp4 = sb.place("Connector:TestPoint", "TP4", "TP4_3V3", 147.32, 43.18, fp="CadaCar:TestPoint_1P_2.54", ori=SSO.SSO_180)
    tp4.value_field.visible = False
    tp4.proto.ClearField("definition")
    sb.sch.update_items([tp4])
    y_3v3_cap = 33.02
    p_u6_3v3 = sb.pin(u6, "R15")
    sb.wire_chain([Vector2.from_xy(sb.pin(c8, "1").x, from_mm(y_3v3_cap)), Vector2.from_xy_mm(160.02, y_3v3_cap), Vector2.from_xy_mm(160.02, to_mm(p_u6_3v3.y)), p_u6_3v3])
    sb.wire(Vector2.from_xy(sb.pin(c8, "1").x, from_mm(y_3v3_cap)), sb.pin(c8, "1"))
    sb.wire(Vector2.from_xy(sb.pin(c9, "1").x, from_mm(y_3v3_cap)), sb.pin(c9, "1"))
    sb.junction(Vector2.from_xy(sb.pin(c9, "1").x, from_mm(y_3v3_cap)))
    sb.wire(Vector2.from_xy(sb.pin(tp4, "1").x, from_mm(y_3v3_cap)), sb.pin(tp4, "1"))
    sb.junction(Vector2.from_xy(sb.pin(tp4, "1").x, from_mm(y_3v3_cap)))
    sb.wire(Vector2.from_xy_mm(140.97, y_3v3_cap), Vector2.from_xy_mm(140.97, y_3v3_cap - 2.54))
    sb.junction(Vector2.from_xy_mm(140.97, y_3v3_cap))
    sb.place_power("power:+3V3", Vector2.from_xy_mm(140.97, y_3v3_cap - 2.54))
    sb.stub_gnd(c8, "2", dy_mm=2.54)
    sb.stub_gnd(c9, "2", dy_mm=2.54)

    # 3. UNIFIED CONTINUOUS I2C BUS TRUNK ON MB2: XP1:7..8 <-> U6:R2/R5 <-> U10, U7, U15 & U19 (OLED)!
    u10 = sb.place("CadaCar:LSM6DS3_IMU",     "U10", "LSM6DS3 (0x6A)",     256.54, 30.48,  fp="CadaCar:LSM6DS3_Socket_7P5P")
    u7  = sb.place("CadaCar:HW127_Compass",   "U7",  "HW-127 (0x1E/0x0D)", 256.54, 55.88,  fp="CadaCar:Header_1x5_I2C")
    u15 = sb.place("CadaCar:VL53L0X_ToF",     "U15", "VL53L0X_R (0x31)",   256.54, 80.01,  fp="CadaCar:Header_1x6_ToF_Offboard")
    u19 = sb.place("CadaCar:OLED_SSD1306_4P", "U19", 'OLED 0,96" (0x3C)',  256.54, 101.60, fp="CadaCar:OLED_096_Rear_ZL263_4P")

    sb.stub_power(u10, "2", "power:+3V3", dx_mm=-3.81, dy_mm=-2.54)
    sb.stub_gnd(u10, "3", dx_mm=-3.81, dy_mm=2.54)
    sb.stub_power(u10, "6", "power:+3V3", dx_mm=3.81, dy_mm=-2.54)  # CS high = I2C mode
    sb.stub_gnd(u10, "7", dx_mm=3.81, dy_mm=2.54)  # SAO low = address 0x6A
    for num in ("1", "8", "9", "11", "12"):
        sb.nc(sb.pin(u10, num))
    sb.stub_power(u7, "1", "power:+3V3", dx_mm=-3.81, dy_mm=-2.54)
    sb.stub_gnd(u7, "2", dx_mm=-3.81, dy_mm=2.54)
    sb.nc(sb.pin(u7, "5"))
    sb.stub_power(u15, "1", "power:+3V3", dx_mm=-3.81, dy_mm=-2.54)
    p_g15 = Vector2.from_xy(sb.pin(u15, "2").x - from_mm(3.81), sb.pin(u15, "2").y)
    sb.wire(sb.pin(u15, "2"), p_g15)
    sb.place_power("power:GND", p_g15, ori=SSO.SSO_270)  # sideways: U19 +3V3 sits right below
    sb.nc(sb.pin(u15, "5"))
    sb.stub_power(u19, "2", "power:+3V3", dx_mm=-3.81, dy_mm=-2.54)
    sb.stub_gnd(u19, "1", dx_mm=-3.81, dy_mm=2.54)

    # Continuous IMU_INT1 from U6:L13 -> U10:10 & XSHUT_REAR from U6:R6 -> U15:6!
    p_u6_int = sb.pin(u6, "L13")
    p_u10_int = sb.pin(u10, "10")
    sb.wire_chain([
        p_u6_int,
        Vector2.from_xy_mm(104.14, to_mm(p_u6_int.y)),
        Vector2.from_xy_mm(104.14, 22.86),
        Vector2.from_xy_mm(228.60, 22.86),
        Vector2.from_xy_mm(228.60, to_mm(p_u10_int.y)),
        p_u10_int,
    ])
    sb.label("IMU_INT1", Vector2.from_xy_mm(180.34, 22.86))

    p_u6_xsh = sb.pin(u6, "R6")
    p_u15_xsh = sb.pin(u15, "6")
    sb.wire_chain([p_u6_xsh, Vector2.from_xy_mm(204.47, to_mm(p_u6_xsh.y)), Vector2.from_xy_mm(204.47, to_mm(p_u15_xsh.y)), p_u15_xsh])
    sb.label("XSHUT_REAR", Vector2.from_xy_mm(170.18, to_mm(p_u6_xsh.y)))

    x_scl_bus, x_sda_bus = from_mm(213.36), from_mm(217.17)
    p_u6_scl, p_u6_sda = sb.pin(u6, "R2"), sb.pin(u6, "R5")
    p_xp_scl, p_xp_sda = sb.pin(xp1, "7"), sb.pin(xp1, "8")
    scl_pins = [sb.pin(u10, "4"), sb.pin(u7, "3"), sb.pin(u15, "3"), sb.pin(u19, "3")]
    sda_pins = [sb.pin(u10, "5"), sb.pin(u7, "4"), sb.pin(u15, "4"), sb.pin(u19, "4")]

    y_scl_bot, y_sda_bot = from_mm(134.62), from_mm(137.16)
    sb.wire_chain([p_xp_scl, Vector2.from_xy_mm(71.12, to_mm(p_xp_scl.y)), Vector2.from_xy(from_mm(71.12), y_scl_bot), Vector2.from_xy(x_scl_bus, y_scl_bot), Vector2.from_xy(x_scl_bus, scl_pins[0].y)])
    sb.wire_chain([p_xp_sda, Vector2.from_xy_mm(67.31, to_mm(p_xp_sda.y)), Vector2.from_xy(from_mm(67.31), y_sda_bot), Vector2.from_xy(x_sda_bus, y_sda_bot), Vector2.from_xy(x_sda_bus, sda_pins[0].y)])

    sb.wire(p_u6_scl, Vector2.from_xy(x_scl_bus, p_u6_scl.y))
    sb.junction(Vector2.from_xy(x_scl_bus, p_u6_scl.y))
    sb.label("I2C_SCL", Vector2.from_xy_mm(170.18, to_mm(p_u6_scl.y)))
    sb.wire(p_u6_sda, Vector2.from_xy(x_sda_bus, p_u6_sda.y))
    sb.junction(Vector2.from_xy(x_sda_bus, p_u6_sda.y))
    sb.label("I2C_SDA", Vector2.from_xy_mm(170.18, to_mm(p_u6_sda.y)))

    for idx_i, sp in enumerate(scl_pins):
        sb.wire(Vector2.from_xy(x_scl_bus, sp.y), sp)
        if idx_i > 0:
            sb.junction(Vector2.from_xy(x_scl_bus, sp.y))
    for idx_i, dp in enumerate(sda_pins):
        sb.wire(Vector2.from_xy(x_sda_bus, dp.y), dp)
        if idx_i > 0:
            sb.junction(Vector2.from_xy(x_sda_bus, dp.y))

    sb.note_text(175.0, 26.8, "Основна шина I²C 400 кГц (ESP32 ↔ U10, U7, U15, U19 + XP1:7..8)", size=1.12, bold=True)

    # 4. XP2 on MB2 front edge (01M..01Q): UART2 (U6:R9/R10), +5V_LOGIC and RADAR_OUT (U6:L5 = GPIO35) with FB1!
    xp2 = sb.place("CadaCar:Conn_Bridge_5P_L", "XP2", "ZL263-5SG (01M..01Q до FB1)", 256.54, 124.46, fp="CadaCar:Conn_Bridge_5P_Fwd")
    p_g1 = sb.pin(xp2, "1")
    p_g1_top = Vector2.from_xy(p_g1.x - from_mm(3.81), p_g1.y - from_mm(2.54))
    sb.wire_chain([p_g1, Vector2.from_xy(p_g1_top.x, p_g1.y), p_g1_top])
    sb.place_power("power:GND", p_g1_top, ori=SSO.SSO_180)
    p_xp2_5v = sb.pin(xp2, "2")
    sb.wire_chain([Vector2.from_xy_mm(x_jp1_in, y_5v_top), Vector2.from_xy_mm(233.68, y_5v_top), Vector2.from_xy_mm(233.68, to_mm(p_xp2_5v.y)), p_xp2_5v])

    p_u6_tx, p_u6_rx = sb.pin(u6, "R9"), sb.pin(u6, "R10")
    p_xp2_tx, p_xp2_rx = sb.pin(xp2, "3"), sb.pin(xp2, "4")
    sb.wire_chain([p_u6_tx, Vector2.from_xy_mm(226.06, to_mm(p_u6_tx.y)), Vector2.from_xy_mm(226.06, to_mm(p_xp2_tx.y)), p_xp2_tx])
    sb.label("FRONT_TX", Vector2.from_xy_mm(170.18, to_mm(p_u6_tx.y)))
    sb.wire_chain([p_u6_rx, Vector2.from_xy_mm(222.25, to_mm(p_u6_rx.y)), Vector2.from_xy_mm(222.25, to_mm(p_xp2_rx.y)), p_xp2_rx])
    sb.label("FRONT_RX", Vector2.from_xy_mm(170.18, to_mm(p_u6_rx.y)))

    p_u6_radar, p_xp2_radar = sb.pin(u6, "L5"), sb.pin(xp2, "5")
    sb.wire_chain([
        p_u6_radar,
        Vector2.from_xy_mm(96.52, to_mm(p_u6_radar.y)),
        Vector2.from_xy_mm(96.52, y_radar_bus),
        Vector2.from_xy_mm(x_radar_up, y_radar_bus),
        Vector2.from_xy_mm(x_radar_up, to_mm(p_xp2_radar.y)),
        p_xp2_radar,
    ])
    sb.label("RADAR_OUT", Vector2.from_xy_mm(170.18, y_radar_bus))

    # 5. SHR-13 rear lighting: U6 -> R4..R7 -> inline J4 -> off-board HL5..HL8, common GND back through J4:1
    j4 = sb.place("CadaCar:Conn_Rear_Light_5P_Inline", "J4", "J_REAR 24M..24Q", 228.60, 157.48, fp="CadaCar:Header_1x5_Rear_Light")
    p_j4_1 = sb.pin(j4, "1")
    p_gnd = Vector2.from_xy_mm(224.79, to_mm(p_j4_1.y))
    sb.wire(p_j4_1, p_gnd)
    sb.place_power("power:GND", p_gnd, ori=SSO.SSO_270)

    rear_res_specs = [
        ("R4", "220 Ом", "R8",  "TAIL_STOP_CTRL", "TAIL_STOP", "2", 193.04),
        ("R5", "100 Ом", "R7",  "REV_LIGHT_CTRL", "REV_WHT",   "3", 190.50),
        ("R6", "220 Ом", "L11", "TURN_RL_CTRL",   "TURN_RL",   "4", 102.87),
        ("R7", "220 Ом", "R1",  "TURN_RR_CTRL",   "TURN_RR",   "5", 187.96),
    ]
    for rref, rval, u6_pin, rnet, out_net, jpin, x_drop in rear_res_specs:
        pj = sb.pin(j4, jpin)
        rr = sb.place("CadaCar:R_H", rref, rval, 208.28, to_mm(pj.y), fp="CadaCar:Res_THT_V_P10.16", ori=SSO.SSO_0)
        pu_ctrl = sb.pin(u6, u6_pin)
        pr1 = sb.pin(rr, "1")
        sb.wire_chain([pu_ctrl, Vector2.from_xy_mm(x_drop, to_mm(pu_ctrl.y)), Vector2.from_xy_mm(x_drop, to_mm(pr1.y)), pr1])
        lbl_x = 172.72 if u6_pin.startswith("R") else 140.00
        lbl_y = to_mm(pu_ctrl.y) if u6_pin.startswith("R") else to_mm(pr1.y)
        sb.label(rnet, Vector2.from_xy_mm(lbl_x, lbl_y))
        pr2 = sb.pin(rr, "2")
        sb.wire(pr2, pj)
        sb.label(out_net, Vector2.from_xy(pr2.x + from_mm(1.27), pr2.y), spin=SchematicLabelSpinStyle.SLSS_RIGHT)

    # Off-board rear LEDs (chassis tail) — drawn for wiring clarity only, not placed on the PCB.
    sb.dashed_box(237.49, 137.16, 284.48, 182.88)
    sb.note_text(260.99, 139.70, "Поза платою MB2 (корма шасі)", size=1.20, bold=True)
    x_cathode_bus = 271.78
    cathode_pts = []
    for href, hval, jpin in [
        ("HL5", "STOP/TAIL (Черв.)", "2"),
        ("HL6", "REV (Білий)", "3"),
        ("HL7", "TURN-RL (Жовт.)", "4"),
        ("HL8", "TURN-RR (Жовт.)", "5"),
    ]:
        pj = sb.pin(j4, jpin)
        hl = sb.place("Device:LED", href, hval, 261.62, to_mm(pj.y), ori=SSO.SSO_180, exclude_from_board=True)
        sb.move_value(hl, -12.70, -2.03)
        sb.wire(pj, sb.pin(hl, "2"))
        pk = sb.pin(hl, "1")
        tap = Vector2.from_xy_mm(x_cathode_bus, to_mm(pk.y))
        sb.wire(pk, tap)
        cathode_pts.append(tap)
    for tap in cathode_pts[:-1]:
        sb.junction(tap)
    sb.wire_chain([*reversed(cathode_pts), Vector2.from_xy_mm(x_cathode_bus, to_mm(p_j4_1.y)), p_j4_1])

    sb.add_mounting_holes(30.48, 175.26, 4)
    sb.finish()

    # Build 50x70 mm perfboard PCB MB2 (XP2 at 01M..01Q, U6 ESP32 at 13C..23Q, U19 OLED at 24H..24K, J4 at 24M..24Q!)
    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=18, nrows=24, board_code="MB2")
    pb.place_footprints(
        {
            "H5":  (1,  "A", 0.0, False),
            "XP1": (6,  "A", 0.0, False),     # 10P IDC 06A..10B on left edge, directly above MB1!
            "XP2": (1,  "M", 0.0, False),     # 5P bridge socket 01M..01Q on front edge to Front Board FB1!
            "U6":  (13, "C", 0.0, False),     # Transverse ESP32 13C..13Q & 23C..23Q (USB left, antenna right)
            "U19": (24, "H", 0.0, False),     # Rear OLED 0.96" (27x27 mm) at 24H(GND), 24I(+3V3), 24J(SCL), 24K(SDA)!
            "C8":  (10, "C", 0.0, False),     # 10 uF +3V3 filter on top F.Cu (10C+/11C-, clear of XP1 ear!)
            "C9":  (10, "D", 0.0, False),     # 100 nF +3V3 ceramic on top F.Cu (10D/11D)
            "JP1": (6,  "D", 0.0, False),     # JP_VIN service jumper 06D..07D
            "TP4": (11, "F", 0.0, False),     # Open +3V3 multimeter test point
            "R3":  (8,  "F", 0.0, False),     # 10k pull-up INA_ALERT 08F..10F
            "U7":  (1,  "C", 0.0, False),     # HW-127 compass 01C(VCC)..01G(DRDY), body towards row 05
            "U15": (24, "B", 0.0, False),     # Pin header 24B(VIN)..24G(XSHUT) for the off-board rear VL53L0X
            "U10": (1,  "H", 0.0, False),     # LSM6DS3 long row 01H(VIN)..07H(SAO), short row 02L..06L
            "BZ1": (16, "I", 180.0, False),   # Piezo buzzer under the ESP32: 16I(+), 16G(GND)
            "R2":  (14, "L", 0.0, False),     # 100 Ohm buzzer series resistor 14L..16L
            "R4":  (18, "N", 0.0, False),     # 220 Ohm TAIL_STOP 18N..22N, lying under the ESP32 above J4
            "R5":  (18, "O", 0.0, False),     # 100 Ohm REV_WHT 18O..22O
            "R6":  (18, "P", 0.0, False),     # 220 Ohm TURN_RL 18P..22P
            "R7":  (18, "Q", 0.0, False),     # 220 Ohm TURN_RR 18Q..22Q
            "J4":  (24, "M", 0.0, False),     # 5P rear automotive light header 24M..24Q (rear edge)
        },
        hide_silk_refs=True,
    )
    xr_ant, yr14 = pb.hole_xy(14, "R")
    _, yr22 = pb.hole_xy(22, "R")
    pb.route_all_nets(
        power_nets={"GND", "+3V3", "+5V_LOGIC", "ESP_VIN"},
        keepout_rects=[(xr_ant - 1.1, yr14 - 1.2, pb.x_max, yr22 + 1.2)],
        frozen_routes=proj_dir / "frozen-routes.json",
    )
    pb.export_3d_wiring_to_carrier("Perfboard_FR4_MB2")
    pb.build_mirrored_bottom_panel_on_sheet()
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


# ==============================================================================
# Project 3: Board FB1 (Front Board, Floor 1) — RCWL-0516 radar, VL53L0X, headlights & turn signals
# ==============================================================================
def gen_fb1_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "fb1-sensors"
    write_project_lib_tables(proj_dir)
    stem = "cada-fb1-sensors"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    sb = SchBuilder(
        kicad,
        sch_path,
        paper="A4",
        title="Плата FB1 (Front Board, Floor 1): радар RCWL-0516, далекомір VL53L0X і фари",
        sheet_num="3/4",
    )

    # Sync 3D FR4 perfboard carrier (40x60 mm, 14x20 holes A..N x 01..20)
    sb.place("CadaCar:Mechanical_Sync", "H5", "FR4_FB1", 22.86, 175.26, fp="CadaCar:Perfboard_FR4_FB1")

    # XF1 (ZL231-10KG, 08A..12B) is on the left of the sheet; its pins face right toward every consumer.
    xf1 = sb.place("CadaCar:Conn_XF1_10P_R", "XF1", "ZL231-10KG (шлейф → FB2)", 40.64, 106.68, fp="CadaCar:IDC_RA_2x5_ZL231_10KG_Left")

    # Front lighting: XF1:1..3 rise in separate columns (outer pin -> inner column) so they never cross.
    r4_f = sb.place("CadaCar:R_H", "R4", "100 Ом", 208.28, 30.48, fp="CadaCar:Res_THT_V_P2.54", ori=SSO.SSO_0)
    r5_f = sb.place("CadaCar:R_H", "R5", "100 Ом", 208.28, 43.18, fp="CadaCar:Res_THT_V_P2.54", ori=SSO.SSO_0)
    r7_f = sb.place("CadaCar:R_H", "R7", "220 Ом", 208.28, 58.42, fp="CadaCar:Res_THT_V_P2.54", ori=SSO.SSO_0)
    r8_f = sb.place("CadaCar:R_H", "R8", "220 Ом", 208.28, 71.12, fp="CadaCar:Res_THT_V_P2.54", ori=SSO.SSO_0)
    for xf_pin, rr, x_col, net in [
        ("1", r4_f, 68.58, "HEAD_CTRL"),
        ("2", r7_f, 71.12, "TURN_FL_CTRL"),
        ("3", r8_f, 73.66, "TURN_FR_CTRL"),
    ]:
        p0, pr = sb.pin(xf1, xf_pin), sb.pin(rr, "1")
        sb.wire_chain([p0, Vector2.from_xy_mm(x_col, to_mm(p0.y)), Vector2.from_xy_mm(x_col, to_mm(pr.y)), pr])
        sb.label(net, Vector2.from_xy_mm(175.26, to_mm(pr.y)))
    p_r5 = sb.pin(r5_f, "1")
    sb.wire(Vector2.from_xy_mm(68.58, to_mm(p_r5.y)), p_r5)
    sb.junction(Vector2.from_xy_mm(68.58, to_mm(p_r5.y)))

    for rl_i, lref, lval, lfp in [
        (r4_f, "HL1", "HL1-L (Білий)",   "CadaCar:LED_5mm_P2.54"),
        (r5_f, "HL2", "HL2-R (Білий)",   "CadaCar:LED_5mm_P2.54"),
        (r7_f, "HL3", "TURN-FL (Жовт.)", "CadaCar:LED_5mm_Amber"),
        (r8_f, "HL4", "TURN-FR (Жовт.)", "CadaCar:LED_5mm_Amber"),
    ]:
        hl = sb.place("Device:LED", lref, lval, 241.30, to_mm(sb.pin(rl_i, "2").y), fp=lfp, ori=SSO.SSO_180)
        sb.move_value(hl, -11.43, -2.03)
        sb.wire(sb.pin(rl_i, "2"), sb.pin(hl, "2"))
        sb.stub_gnd(hl, "1", dx_mm=5.08, dy_mm=3.81)

    # XF1:4 GND and XF1:7 +3V3 (supplied by the ESP32-CAM LDO on FB2) end right at the connector.
    p_gnd = Vector2.from_xy_mm(63.50, to_mm(sb.pin(xf1, "4").y))
    sb.wire(sb.pin(xf1, "4"), p_gnd)
    sb.place_power("power:GND", p_gnd, ori=SSO.SSO_90)
    p_3v3 = Vector2.from_xy_mm(63.50, to_mm(sb.pin(xf1, "7").y))
    sb.wire(sb.pin(xf1, "7"), p_3v3)
    sb.place_power("power:+3V3", p_3v3, ori=SSO.SSO_270)

    # Nose I2C: C2, pull-ups R11..R13 and U14 VL53L0X
    c2 = sb.place("Device:C", "C2", "100 нФ", 167.64, 93.98, fp="CadaCar:Cap_Cer_P2.54")
    sb.stub_power(c2, "1", "power:+3V3", dy_mm=-2.54)
    sb.stub_gnd(c2, "2", dy_mm=2.54)
    r11 = sb.place("CadaCar:R_V", "R11", "10 кОм", 193.04, 93.98, fp="CadaCar:Res_THT_V_P2.54")
    r12 = sb.place("CadaCar:R_V", "R12", "10 кОм", 210.82, 93.98, fp="CadaCar:Res_THT_V_P2.54")
    r13 = sb.place("CadaCar:R_V", "R13", "10 кОм", 228.60, 93.98, fp="CadaCar:Res_THT_V_P2.54")
    for rp in (r11, r12, r13):
        sb.stub_power(rp, "1", "power:+3V3", dy_mm=-2.54)
    u14 = sb.place("CadaCar:VL53L0X_ToF", "U14", "VL53L0X (0x29)", 261.62, 106.68, fp="CadaCar:ToF_Socket_6P_RA_Fwd")
    sb.stub_power(u14, "1", "power:+3V3", dx_mm=-3.81, dy_mm=-2.54)
    sb.stub_gnd(u14, "2", dx_mm=-3.81, dy_mm=2.54)
    sb.nc(sb.pin(u14, "5"))

    p_scl, p_sda = sb.pin(xf1, "5"), sb.pin(xf1, "6")
    p_u14_scl, p_u14_sda, p_u14_xsh = sb.pin(u14, "3"), sb.pin(u14, "4"), sb.pin(u14, "6")
    sb.wire(p_scl, p_u14_scl)
    sb.wire_chain([p_sda, Vector2.from_xy_mm(182.88, to_mm(p_sda.y)), Vector2.from_xy_mm(182.88, to_mm(p_u14_sda.y)), p_u14_sda])
    for rp, y_net in ((r11, p_u14_scl.y), (r12, p_u14_sda.y)):
        j = Vector2.from_xy(sb.pin(rp, "2").x, y_net)
        sb.wire(sb.pin(rp, "2"), j)
        sb.junction(j)
    sb.wire_chain([sb.pin(r13, "2"), Vector2.from_xy(sb.pin(r13, "2").x, p_u14_xsh.y), p_u14_xsh])
    sb.label("NOSE_SCL", Vector2.from_xy_mm(91.44, to_mm(p_scl.y)))
    sb.label("NOSE_SDA", Vector2.from_xy_mm(91.44, to_mm(p_sda.y)))
    sb.label("XSHUT_F", Vector2.from_xy_mm(231.14, to_mm(p_u14_xsh.y)))
    sb.note_text(205.0, 81.3, "Носова шина I²C (XF1 ← ESP32-CAM ↔ U14 VL53L0X)", size=1.20, bold=True)

    # XP2 (5-pin rear socket 20F..20J to MB2), UART protection R9/R10 and +5V_CAM
    xp2 = sb.place("CadaCar:Conn_Bridge_5P_R", "XP2", "ZL263-5SG (20F..20J → MB2)", 264.16, 134.62, fp="CadaCar:Conn_Bridge_5P_Rear")
    # Reference beside the box: above it would collide with the U14 value.
    xp2.reference_field.text.position = Vector2.from_xy_mm(281.94, 121.92)
    xp2.proto.ClearField("definition")
    sb.sch.update_items([xp2])
    p_g1 = Vector2.from_xy_mm(243.84, to_mm(sb.pin(xp2, "1").y))
    sb.wire(sb.pin(xp2, "1"), p_g1)
    sb.place_power("power:GND", p_g1, ori=SSO.SSO_270)

    p_5v, p_xp2_5v = sb.pin(xf1, "10"), sb.pin(xp2, "2")
    sb.wire(p_5v, p_xp2_5v)
    sb.label("+5V_CAM", Vector2.from_xy_mm(91.44, to_mm(p_5v.y)))

    for xf_pin, xp_pin, rref, x_col, net_cam, net_front in [
        ("8", "3", "R9",  72.39, "CAM_RX0", "FRONT_TX"),
        ("9", "4", "R10", 69.85, "CAM_TX0", "FRONT_RX"),
    ]:
        p_xp = sb.pin(xp2, xp_pin)
        rr = sb.place("CadaCar:R_H", rref, "330 Ом", 180.34, to_mm(p_xp.y), fp="CadaCar:Res_THT_V_P2.54", ori=SSO.SSO_0)
        p0, pr1 = sb.pin(xf1, xf_pin), sb.pin(rr, "1")
        sb.wire_chain([p0, Vector2.from_xy_mm(x_col, to_mm(p0.y)), Vector2.from_xy_mm(x_col, to_mm(pr1.y)), pr1])
        sb.wire(sb.pin(rr, "2"), p_xp)
        sb.label(net_cam, Vector2.from_xy_mm(91.44, to_mm(pr1.y)))
        sb.label(net_front, Vector2.from_xy_mm(195.58, to_mm(p_xp.y)))

    # U9 RCWL-0516 Doppler radar: VIN from +5V_CAM, 3,3 V OUT -> XP2:5 -> ESP32 GPIO35 on MB2
    u9 = sb.place("CadaCar:RCWL_0516_5P", "U9", "RCWL-0516", 147.32, 160.02, fp="CadaCar:Header_1x5_RCWL0516")
    sb.nc(sb.pin(u9, "1"))
    sb.nc(sb.pin(u9, "5"))
    p_vin = sb.pin(u9, "4")
    j_5v = Vector2.from_xy_mm(119.38, to_mm(p_5v.y))
    sb.wire_chain([j_5v, Vector2.from_xy_mm(119.38, to_mm(p_vin.y)), p_vin])
    sb.junction(j_5v)
    sb.stub_gnd(u9, "2", dx_mm=-3.81, dy_mm=2.54)
    p_out, p_xp2_radar = sb.pin(u9, "3"), sb.pin(xp2, "5")
    sb.wire_chain([p_out, Vector2.from_xy_mm(238.76, to_mm(p_out.y)), Vector2.from_xy_mm(238.76, to_mm(p_xp2_radar.y)), p_xp2_radar])
    sb.label("RADAR_OUT", Vector2.from_xy_mm(170.18, to_mm(p_out.y)))
    sb.note_text(147.32, 177.8, "Доплерівський радар (OUT 3,3 В → XP2:5 → GPIO35)", size=1.20, bold=True)

    sb.add_mounting_holes(30.48, 175.26, 4)
    sb.finish()

    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=14, nrows=20, board_code="FB1")
    pb.place_footprints(
        {
            "H5":  (1,  "A", 0.0, False),
            "U14": (1,  "E", 0.0, False),     # VL53L0X #1 right-angle socket 01E(VIN)..01J(XSHUT), looks forward
            "HL3": (2,  "A", 0.0, False),     # Outer-left amber turn signal 02A..02B
            "HL1": (2,  "C", 0.0, False),     # Inner-left white headlight 02C..02D
            "HL2": (2,  "K", 0.0, False),     # Inner-right white headlight 02K..02L
            "HL4": (2,  "M", 0.0, False),     # Outer-right amber turn signal 02M..02N
            "R7":  (4,  "A", 0.0, False),     # 220 Ohm HL3 04A..05A (clear of XF1 shroud)
            "R4":  (4,  "B", 0.0, False),     # 100 Ohm HL1 04B..05B
            "R11": (5,  "E", 0.0, False),     # 10k pull-up NOSE_SCL 05E..06E
            "R12": (5,  "G", 0.0, False),     # 10k pull-up NOSE_SDA 05G..06G
            "R13": (5,  "I", 0.0, False),     # 10k pull-up XSHUT_F 05I..06I
            "R5":  (5,  "M", 0.0, False),     # 100 Ohm HL2 05M..06M
            "R8":  (5,  "N", 0.0, False),     # 220 Ohm HL4 05N..06N
            "C2":  (7,  "E", 0.0, False),     # 100 nF +3V3 decoupling 07E..08E
            "XF1": (8,  "A", 0.0, False),     # 10P IDC 08A..12B on left edge, directly below FB2 XF1
            "U9":  (11, "C", 0.0, False),     # RCWL-0516 header 11C..15C, antenna end overhangs right edge
            "R9":  (17, "F", 0.0, False),     # 330 Ohm FRONT_TX -> CAM_RX0 17F..18F
            "R10": (17, "G", 0.0, False),     # 330 Ohm FRONT_RX <- CAM_TX0 17G..18G
            "XP2": (20, "F", 0.0, False),     # 5P right-angle socket 20F..20J, mouth rear (+Y)
        },
        hide_silk_refs=True,
    )
    pb.route_all_nets(power_nets={"GND", "+5V_CAM", "+3V3"})
    pb.export_3d_wiring_to_carrier("Perfboard_FR4_FB1")
    pb.build_mirrored_bottom_panel_on_sheet()
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


# ==============================================================================
# Project 4: Board FB2 (Front Board, Floor 2) — AI-Thinker ESP32-CAM
# ==============================================================================
def gen_fb2_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "fb2-camera"
    write_project_lib_tables(proj_dir)
    stem = "cada-fb2-camera"
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"
    pro_path = proj_dir / f"{stem}.kicad_pro"
    if not pro_path.exists():  # new project: reuse FB1 design rules and view settings
        for ext in ("kicad_pro", "kicad_prl"):
            src = ROOT / "fb1-sensors" / f"cada-fb1-sensors.{ext}"
            if src.is_file():
                (proj_dir / f"{stem}.{ext}").write_text(
                    src.read_text(encoding="utf-8").replace("cada-fb1-sensors", stem), encoding="utf-8"
                )

    sb = SchBuilder(
        kicad,
        sch_path,
        paper="A4",
        title="Плата FB2 (Front Board, Floor 2): камера ESP32-CAM і шлейф XF1",
        sheet_num="4/4",
    )

    sb.place("CadaCar:Mechanical_Sync", "H5", "FR4_FB2", 22.86, 175.26, fp="CadaCar:Perfboard_FR4_FB2")

    u16 = sb.place("CadaCar:ESP32_CAM_Nose", "U16", "ESP32-CAM (OV2640)", 134.62, 96.52, fp="CadaCar:ESP32_CAM_Socket")
    xf1 = sb.place("CadaCar:Conn_XF1_10P_L", "XF1", "ZL231-10KG (шлейф ← FB1)", 223.52, 106.68, fp="CadaCar:IDC_RA_2x5_ZL231_10KG_Left")

    for u_pin, xf_pin, net in [
        ("IO15", "5", "NOSE_SCL"), ("IO13", "6", "NOSE_SDA"), ("IO14", "1", "HEAD_CTRL"),
        ("IO12", "2", "TURN_FL_CTRL"), ("IO2", "3", "TURN_FR_CTRL"),
    ]:
        pu = sb.pin(u16, u_pin)
        sb.wire(pu, sb.pin(xf1, xf_pin))
        sb.label(net, Vector2.from_xy_mm(170.18, to_mm(pu.y)))

    p_3v3, p_xf_3v3 = sb.pin(u16, "3V3"), sb.pin(xf1, "7")
    sb.wire(p_3v3, p_xf_3v3)
    j_3v3 = Vector2.from_xy_mm(175.26, to_mm(p_3v3.y))
    p_3v3_sym = Vector2.from_xy_mm(175.26, to_mm(p_3v3.y) - 2.54)
    sb.wire(j_3v3, p_3v3_sym)
    sb.junction(j_3v3)
    sb.place_power("power:+3V3", p_3v3_sym)
    c2 = sb.place("Device:C", "C2", "100 нФ", 190.50, 60.96, fp="CadaCar:Cap_Cer_P2.54")
    sb.stub_power(c2, "1", "power:+3V3", dy_mm=-2.54)
    sb.stub_gnd(c2, "2", dy_mm=2.54)

    p_gnd4 = Vector2.from_xy_mm(200.66, to_mm(sb.pin(xf1, "4").y))
    sb.wire(sb.pin(xf1, "4"), p_gnd4)
    sb.place_power("power:GND", p_gnd4, ori=SSO.SSO_270)

    # Camera-side pins run below U16; the higher the pin, the further right it drops (no crossings).
    for u_pin, xf_pin, x_col, net in [
        ("5V", "10", 88.90, "+5V_CAM"), ("U0R", "8", 93.98, "CAM_RX0"), ("U0T", "9", 99.06, "CAM_TX0"),
    ]:
        pu, pxf = sb.pin(u16, u_pin), sb.pin(xf1, xf_pin)
        sb.wire_chain([pu, Vector2.from_xy_mm(x_col, to_mm(pu.y)), Vector2.from_xy_mm(x_col, to_mm(pxf.y)), pxf])
        sb.label(net, Vector2.from_xy_mm(170.18, to_mm(pxf.y)))

    c1 = sb.place("Device:C_Polarized", "C1", "470 мкФ", 76.20, 127.00, fp="CadaCar:Cap_El_10x13_P5.08")
    j_5v = Vector2.from_xy_mm(88.90, 121.92)
    p_c1 = sb.pin(c1, "1")
    sb.wire_chain([j_5v, Vector2.from_xy_mm(76.20, 121.92), p_c1])
    sb.junction(j_5v)
    sb.stub_gnd(c1, "2", dy_mm=2.54)

    # JP2 firmware-flash jumper IO0 <-> GND
    p_io0 = sb.pin(u16, "IO0")
    jp2 = sb.place("Connector_Generic:Conn_01x02", "JP2", "JP_BOOT (IO0)", 50.80, to_mm(p_io0.y), fp="CadaCar:Jumper_1x2_V", ori=SSO.SSO_180)
    p_j1, p_j2 = sb.pin(jp2, "1"), sb.pin(jp2, "2")
    sb.wire_chain([p_j1, Vector2.from_xy_mm(63.50, to_mm(p_j1.y)), Vector2.from_xy_mm(63.50, to_mm(p_io0.y)), p_io0])
    sb.label("CAM_BOOT", Vector2.from_xy_mm(66.04, to_mm(p_io0.y)))
    p_gj = Vector2.from_xy_mm(to_mm(p_j2.x) + 2.54, to_mm(p_j2.y) - 2.54)
    sb.wire_chain([p_j2, Vector2.from_xy(p_gj.x, p_j2.y), p_gj])
    sb.place_power("power:GND", p_gj, ori=SSO.SSO_180)

    p_g0, p_g1, p_g2 = sb.pin(u16, "G0"), sb.pin(u16, "G1"), sb.pin(u16, "G2")
    gx_cam = p_g0.x - from_mm(5.08)
    sb.wire_chain([p_g0, Vector2.from_xy(gx_cam, p_g0.y), Vector2.from_xy(gx_cam, p_g1.y),
                   Vector2.from_xy(gx_cam, p_g2.y), Vector2.from_xy(gx_cam, p_g2.y + from_mm(5.08))])
    for pg in (p_g1, p_g2):
        sb.wire(pg, Vector2.from_xy(gx_cam, pg.y))
        sb.junction(Vector2.from_xy(gx_cam, pg.y))
    sb.place_power("power:GND", Vector2.from_xy(gx_cam, p_g2.y + from_mm(5.08)))

    sb.note_text(223.52, 147.32, "Шлейф AWP-10 1-в-1 з XF1 плати FB1 (08A..12B)", size=1.20, bold=True)

    sb.add_mounting_holes(30.48, 175.26, 4)
    sb.finish()

    pb = PerfboardBuilder(kicad, sb, pcb_path, ncols=14, nrows=20, board_code="FB2")
    pb.place_footprints(
        {
            "H5":  (1,  "A", 0.0, False),
            "XF1": (8,  "A", 0.0, False),     # 10P IDC 08A..12B, directly above FB1 XF1
            "U16": (4,  "D", 0.0, False),     # ESP32-CAM sockets 04D..11D & 04M..11M, lens forward -Y
            "C2":  (12, "D", 0.0, False),     # 100 nF next to U16 3V3 (11D)
            "JP2": (15, "B", 0.0, False),     # Firmware flash jumper JP_BOOT 15B(IO0)..16B(GND)
            "C1":  (17, "L", 0.0, False),     # 470 uF Low-ESR camera TX buffer 17L(+)/19L(-)
        },
        hide_silk_refs=True,
    )
    xe_ant, yr12 = pb.hole_xy(12, "E")
    xl_ant, yr15 = pb.hole_xy(15, "L")
    pb.route_all_nets(
        power_nets={"GND", "+5V_CAM", "+3V3"},
        keepout_rects=[(xe_ant - 0.5, yr12 - 0.5, xl_ant + 0.5, yr15 + 0.5)],
    )
    pb.export_3d_wiring_to_carrier("Perfboard_FR4_FB2")
    pb.build_mirrored_bottom_panel_on_sheet()
    print(f"[OK] Built KiCad 11 project: {proj_dir.name}")


def wire_motor_with_cap(sb, src1: Vector2, src2: Vector2, motor, cap, x_rise: int) -> None:
    """Run both motor leads wide enough apart for the suppression capacitor to sit between them."""
    centre_y = (sb.pin(motor, "1").y + sb.pin(motor, "2").y) // 2
    for src, num, side in ((src1, "1", -1), (src2, "2", 1)):
        pin = sb.pin(motor, num)
        y_line = centre_y + side * from_mm(5.08)
        x_turn = pin.x - from_mm(2.54)
        sb.wire_chain([
            src, Vector2.from_xy(x_rise, src.y), Vector2.from_xy(x_rise, y_line),
            Vector2.from_xy(x_turn, y_line), Vector2.from_xy(x_turn, pin.y), pin,
        ])
        tap = Vector2.from_xy(sb.pin(cap, num).x, y_line)
        sb.wire(sb.pin(cap, num), tap)
        sb.junction(tap)


# ==============================================================================
# Project 7: Stock Chassis Schematic (OEM SY-C51001R-DL — schematic only)
# ==============================================================================
def gen_stock_chassis_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "stock-chassis"
    write_project_lib_tables(proj_dir)
    sch_path = proj_dir / "cada-stock-chassis-schematic.kicad_sch"

    sb = SchBuilder(
        kicad,
        sch_path,
        paper="A4",
        title="Початковий стан шасі CaDA C51304W (штатна плата SY-C51001R-DL)",
        sheet_num="1/1",
        doc_type="Довідкова принципова схема",
    )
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

    m1 = sb.place("CadaCar:Motor_DC_Bi", "M1", "260SC (Тяга)", 236.22, 86.36)
    c1 = sb.place("Device:C", "C1", "100 нФ (104)", 208.28, 86.36)
    x_rise = sb.pin(a1, "3").x + from_mm(10.16)
    wire_motor_with_cap(sb, sb.pin(a1, "3"), sb.pin(a1, "4"), m1, c1, x_rise)

    m2 = sb.place("CadaCar:Motor_DC_Bi", "M2", "F130 (Кермо)", 236.22, 106.68)
    c2 = sb.place("Device:C", "C2", "100 нФ (104)", 208.28, 106.68)
    wire_motor_with_cap(sb, sb.pin(a1, "5"), sb.pin(a1, "6"), m2, c2, x_rise)

    sb.finish()
    print(f"[OK] Built KiCad 11 schematic: {proj_dir.name}")


# ==============================================================================
# Project 8: PoC-1 Bench Schematic (USB-C ESP32 + INA226 + MX1508)
# ==============================================================================
def gen_poc_bench_project(kicad: KiCad) -> None:
    proj_dir = ROOT / "poc-bench"
    write_project_lib_tables(proj_dir)
    sch_path = proj_dir / "cada-poc-bench-schematic.kicad_sch"

    sb = SchBuilder(
        kicad,
        sch_path,
        paper="A4",
        title="Настільний стенд PoC-1: перевірка ESP32, INA226 та MX1508 по Wi-Fi",
        sheet_num="1/1",
        doc_type="Стендова принципова схема",
    )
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

    # Explicit continuous vertical I2C bus connecting U2 (ESP32) <-> U1 (INA226)!
    sb.wire_chain([sb.pin(u1, "7"), Vector2.from_xy_mm(132.08, to_mm(sb.pin(u1, "7").y)), Vector2.from_xy_mm(132.08, to_mm(sb.pin(u2, "5").y)), sb.pin(u2, "5")])
    sb.label("I2C_SCL", Vector2.from_xy_mm(132.08, 101.60))
    sb.wire_chain([sb.pin(u1, "6"), Vector2.from_xy_mm(128.27, to_mm(sb.pin(u1, "6").y)), Vector2.from_xy_mm(128.27, to_mm(sb.pin(u2, "4").y)), sb.pin(u2, "4")])
    sb.label("I2C_SDA", Vector2.from_xy_mm(128.27, 106.68))

    u3 = sb.place("CadaCar:MX1508_PoC_Bench", "U3", "MX1508 (2 канали)", 185.42, 114.30)
    sb.wire_chain([p_vsys, Vector2.from_xy_mm(162.56, to_mm(p_vsys.y)), Vector2.from_xy_mm(162.56, to_mm(sb.pin(u3, "1").y)), sb.pin(u3, "1")])

    for u2_p, u3_p, pnet, x_turn in [
        ("6", "2", "DRV_IN1", 154.94),
        ("7", "3", "DRV_IN2", 151.13),
        ("8", "4", "STR_IN3", 147.32),
        ("9", "5", "STR_IN4", 143.51),
    ]:
        pu2, pu3 = sb.pin(u2, u2_p), sb.pin(u3, u3_p)
        sb.wire_chain([pu2, Vector2.from_xy_mm(x_turn, to_mm(pu2.y)), Vector2.from_xy_mm(x_turn, to_mm(pu3.y)), pu3])
        sb.label(pnet, Vector2.from_xy_mm(162.56, to_mm(pu3.y)))
    sb.stub_gnd(u3, "6", dx_mm=-5.08, dy_mm=5.08)

    m1 = sb.place("CadaCar:Motor_DC_Bi", "M1", "260SC (Тяга)", 251.46, 106.68)
    c1 = sb.place("Device:C", "C1", "100 нФ", 226.06, 106.68)
    wire_motor_with_cap(sb, sb.pin(u3, "7"), sb.pin(u3, "8"), m1, c1, from_mm(208.28))

    m2 = sb.place("CadaCar:Motor_DC_Bi", "M2", "F130 (Кермо)", 251.46, 121.92)
    c2 = sb.place("Device:C", "C2", "100 нФ", 226.06, 121.92)
    wire_motor_with_cap(sb, sb.pin(u3, "9"), sb.pin(u3, "10"), m2, c2, from_mm(208.28))

    sb.finish()
    print(f"[OK] Built KiCad 11 schematic: {proj_dir.name}")


# ==============================================================================
# Project 9: PoC Autonomous Power Schematic (with 3-pin J_BAT DG301-5.0-3P12)


PROJECTS = [
    ("stock-chassis", gen_stock_chassis_project),
    ("poc-bench", gen_poc_bench_project),
    ("mb1-power-drives", gen_mb1_project),
    ("mb2-esp32-sensors", gen_mb2_project),
    ("fb1-sensors", gen_fb1_project),
    ("fb2-camera", gen_fb2_project),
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
        for pro_path in (ROOT / name).glob("*.kicad_pro"):
            pro_txt = pro_path.read_text(encoding="utf-8")
            pro_txt = pro_txt.replace(
                '"page_layout_descr_file": ""',
                '"page_layout_descr_file": "../libs/cada_titleblock.kicad_wks"',
            ).replace(
                '"hop_over_size_choice": 0',
                '"hop_over_size_choice": 2',
            )
            pro_path.write_text(pro_txt, encoding="utf-8")
        if name in PERFBOARD_PROJECTS:
            configure_board_view(ROOT / name)


if __name__ == "__main__":
    main()
