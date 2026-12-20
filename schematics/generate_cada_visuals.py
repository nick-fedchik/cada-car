#!/usr/bin/env python3
"""Генератор принципових електричних схем KiCad 10 (ERC-clean) та монтажних карт FR4 70x50 мм (300 DPI) для проєкту CaDA Car."""

import re
import subprocess
import uuid
from pathlib import Path
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from PIL import Image, ImageOps

plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

REPO_DIR = Path("/home/mfedchyk/github.com/nick-fedchik/cada-car")
SCHEM_DIR = REPO_DIR / "schematics"
LIBS_DIR = SCHEM_DIR / "libs"
IMG_DIR = REPO_DIR / "docs" / "img"


def det_uuid(seed: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"nick-fedchik-cada-car-{seed}"))


def make_box_symbol(name: str, ref_prefix: str, w_mm: float, h_mm: float, pins: list[tuple]) -> str:
    hw = round(w_mm / 2.0, 3)
    hh = round(h_mm / 2.0, 3)
    pin_lines = []
    for num, label, etype, side, off in pins:
        if side == "L":
            px, py, ang = round(-hw - 2.54, 3), round(off, 3), 0
        elif side == "R":
            px, py, ang = round(hw + 2.54, 3), round(off, 3), 180
        elif side == "T":
            px, py, ang = round(off, 3), round(hh + 2.54, 3), 270
        elif side == "B":
            px, py, ang = round(off, 3), round(-hh - 2.54, 3), 90
        else:
            raise ValueError(side)
        pin_lines.append(
            f'\t\t\t(pin {etype} line (at {px} {py} {ang}) (length 2.54)\n'
            f'\t\t\t\t(name "{label}" (effects (font (size 1.27 1.27))))\n'
            f'\t\t\t\t(number "{num}" (effects (font (size 1.27 1.27))))\n'
            f'\t\t\t)'
        )
    pins_str = "\n".join(pin_lines)
    return f"""\t(symbol "{name}"
\t\t(pin_numbers (hide yes))
\t\t(pin_names (offset 1.016))
\t\t(exclude_from_sim no)
\t\t(in_bom yes)
\t\t(on_board yes)
\t\t(property "Reference" "{ref_prefix}" (at 0 {round(hh + 2.54, 3)} 0) (effects (font (size 1.27 1.27))))
\t\t(property "Value" "{name}" (at 0 {round(-hh - 2.54, 3)} 0) (effects (font (size 1.27 1.27))))
\t\t(property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))
\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))
\t\t(symbol "{name}_0_1"
\t\t\t(rectangle (start {-hw} {hh}) (end {hw} {-hh})
\t\t\t\t(stroke (width 0.254) (type default))
\t\t\t\t(fill (type background))
\t\t\t)
\t\t)
\t\t(symbol "{name}_1_1"
{pins_str}
\t\t)
\t\t(embedded_fonts no)
\t)"""


def build_cadacar_lib():
    symbols = []

    # 1. INA226 Current & Voltage Monitor (0x41, A0->VS)
    symbols.append(make_box_symbol(
        "INA226_0x41", "U", 25.40, 22.86,
        [
            ("1", "IN+", "passive", "L", 7.62),
            ("2", "VBUS", "input", "L", 2.54),
            ("3", "VCC (3V3)", "power_in", "L", -2.54),
            ("4", "GND", "power_in", "L", -7.62),
            ("5", "IN-", "passive", "R", 7.62),
            ("6", "SDA", "bidirectional", "R", 2.54),
            ("7", "SCL", "input", "R", -2.54),
            ("8", "ALE", "open_collector", "R", -7.62),
        ],
    ))

    # 2. MT3608 Boost Converter (5.00 V)
    symbols.append(make_box_symbol(
        "MT3608_Boost", "U", 22.86, 15.24,
        [
            ("1", "VIN+", "power_in", "L", 3.81),
            ("2", "VIN-", "power_in", "L", -3.81),
            ("3", "VOUT+", "power_out", "R", 3.81),
            ("4", "VOUT-", "power_in", "R", -3.81),
        ],
    ))

    # 3. MX1508 Dual H-Bridge (Parallel Traction Mode 3.0 A)
    symbols.append(make_box_symbol(
        "MX1508_DualPar", "U", 27.94, 22.86,
        [
            ("1", "VDD (+)", "power_in", "L", 7.62),
            ("2", "IN1+IN3", "input", "L", 2.54),
            ("3", "IN2+IN4", "input", "L", -2.54),
            ("4", "GND (-)", "power_in", "L", -7.62),
            ("5", "OUT_A1+B1", "output", "R", 5.08),
            ("6", "OUT_A2+B2", "output", "R", -7.62),
        ],
    ))

    # 4. MX1508 Single-Channel Steering Mode (1.5 A, Ch.B tied to GND)
    symbols.append(make_box_symbol(
        "MX1508_Steer", "U", 27.94, 22.86,
        [
            ("1", "VDD (+)", "power_in", "L", 7.62),
            ("2", "IN1", "input", "L", 2.54),
            ("3", "IN2", "input", "L", -2.54),
            ("4", "GND+IN3/4", "power_in", "L", -7.62),
            ("5", "MOTOR_A1", "output", "R", 5.08),
            ("6", "MOTOR_A2", "output", "R", -7.62),
        ],
    ))

    # 5. Inter-board stack header J_STACK (1x10 pin)
    symbols.append(make_box_symbol(
        "Conn_J_STACK_10P", "XP", 25.40, 30.48,
        [
            ("1", "1: GND", "passive", "L", 11.43),
            ("2", "2: +5V_LOGIC", "passive", "L", 8.89),
            ("3", "3: +3V3_IO", "passive", "L", 6.35),
            ("4", "4: I2C_SDA", "passive", "L", 3.81),
            ("5", "5: I2C_SCL", "passive", "L", 1.27),
            ("6", "6: INA_ALERT", "passive", "L", -1.27),
            ("7", "7: DRV_IN1", "passive", "L", -3.81),
            ("8", "8: DRV_IN2", "passive", "L", -6.35),
            ("9", "9: STR_IN3", "passive", "L", -8.89),
            ("10", "10: STR_IN4", "passive", "L", -11.43),
        ],
    ))

    # 6. 2-pin terminal / JST connector (pins on Right or Left)
    symbols.append(make_box_symbol(
        "Conn_2Pin_R", "XS", 17.78, 10.16,
        [
            ("1", "1 (+)", "passive", "R", 2.54),
            ("2", "2 (-)", "passive", "R", -2.54),
        ],
    ))
    symbols.append(make_box_symbol(
        "Conn_2Pin_L", "XS", 17.78, 10.16,
        [
            ("1", "1 (+)", "passive", "L", 2.54),
            ("2", "2 (-)", "passive", "L", -2.54),
        ],
    ))

    # 7. ESP32 30-Pin Host Controller (CH340 Type-C)
    symbols.append(make_box_symbol(
        "ESP32_30Pin_Host", "U", 48.26, 58.42,
        [
            ("L15", "VIN [L15]", "power_in", "L", 25.40),
            ("L2", "VP/GPIO36 [L2]", "input", "L", 20.32),
            ("L3", "VN/GPIO39 [L3]", "input", "L", 15.24),
            ("L4", "D34/GPIO34 [L4]", "input", "L", 10.16),
            ("L5", "D35/GPIO35 [L5]", "input", "L", 5.08),
            ("L6", "D32/GPIO32 [L6]", "bidirectional", "L", 0.00),
            ("L8", "D25/DRV1 [L8]", "output", "L", -5.08),
            ("L9", "D26/DRV2 [L9]", "output", "L", -7.62),
            ("L10", "D27/STR3 [L10]", "output", "L", -10.16),
            ("L7", "D33/STR4 [L7]", "output", "L", -12.70),
            ("L13", "D13/IMU_INT [L13]", "input", "L", -17.78),
            ("L14", "GND [L14/R14]", "power_in", "L", -25.40),
            ("R15", "3V3 [R15]", "power_out", "R", 25.40),
            ("R2", "D22/SCL [R2]", "output", "R", 17.78),
            ("R5", "D21/SDA [R5]", "bidirectional", "R", 15.24),
            ("R7", "D18/XSH_F [R7]", "output", "R", 7.62),
            ("R6", "D19/XSH_R [R6]", "output", "R", 5.08),
            ("R11", "D4/APDS_INT [R11]", "input", "R", -2.54),
            ("R1", "D23/LED [R1]", "output", "R", -7.62),
            ("R9", "D17/U2TX [R9]", "output", "R", -17.78),
            ("R10", "D16/U2RX [R10]", "input", "R", -22.86),
        ],
    ))

    # 8. Analog & Digital Edge Sensors (Floor 2 Left)
    symbols.append(make_box_symbol(
        "GY_MAX4466", "U", 20.32, 12.70,
        [
            ("1", "VCC", "power_in", "L", 3.81),
            ("2", "GND", "power_in", "L", -3.81),
            ("3", "OUT", "output", "R", 0.0),
        ],
    ))
    symbols.append(make_box_symbol(
        "SS41F_Hall", "U", 20.32, 12.70,
        [
            ("1", "VCC (5V)", "power_in", "L", 3.81),
            ("2", "GND", "power_in", "L", -3.81),
            ("3", "OUT (OC)", "open_collector", "R", 0.0),
        ],
    ))
    symbols.append(make_box_symbol(
        "RCWL_0516", "U", 20.32, 12.70,
        [
            ("1", "VIN (5V)", "power_in", "L", 3.81),
            ("2", "GND", "power_in", "L", -3.81),
            ("3", "OUT (3V3)", "output", "R", 0.0),
        ],
    ))

    # 9. I2C Sensors & ESP32-CAM (Floor 2 Right)
    symbols.append(make_box_symbol(
        "VL53L0X_ToF", "U", 22.86, 15.24,
        [
            ("1", "VCC", "power_in", "L", 5.08),
            ("2", "SCL", "input", "L", 2.54),
            ("3", "SDA", "bidirectional", "L", 0.0),
            ("4", "XSHUT", "input", "L", -2.54),
            ("5", "GND", "power_in", "L", -5.08),
        ],
    ))
    symbols.append(make_box_symbol(
        "I2C_Sensor_5P", "U", 22.86, 15.24,
        [
            ("1", "VCC", "power_in", "L", 5.08),
            ("2", "SCL", "input", "L", 2.54),
            ("3", "SDA", "bidirectional", "L", 0.0),
            ("4", "INT", "output", "L", -2.54),
            ("5", "GND", "power_in", "L", -5.08),
        ],
    ))
    symbols.append(make_box_symbol(
        "I2C_Sensor_4P", "U", 22.86, 12.70,
        [
            ("1", "VCC", "power_in", "L", 3.81),
            ("2", "SCL", "input", "L", 1.27),
            ("3", "SDA", "bidirectional", "L", -1.27),
            ("4", "GND", "power_in", "L", -3.81),
        ],
    ))
    symbols.append(make_box_symbol(
        "ESP32_CAM_OV2640", "U", 25.40, 20.32,
        [
            ("1", "5V", "power_in", "L", 7.62),
            ("2", "U0R (GPIO3)", "input", "L", 2.54),
            ("3", "U0T (GPIO1)", "output", "L", -2.54),
            ("4", "GND", "power_in", "L", -7.62),
        ],
    ))
    symbols.append(make_box_symbol(
        "OEM_SY_C51001R_DL", "A", 50.80, 30.48,
        [
            ("1", "B+ (3.6V)", "power_in", "L", 7.62),
            ("2", "B- (GND)", "power_in", "L", -7.62),
            ("3", "M1+ (черв.)", "output", "R", 10.16),
            ("4", "M1- (чорн.)", "output", "R", 5.08),
            ("5", "MR (жовт.)", "output", "R", -2.54),
            ("6", "ML (біл.)", "output", "R", -7.62),
        ],
    ))
    symbols.append(make_box_symbol(
        "ESP32_PoC_Bench", "U", 38.10, 40.64,
        [
            ("1", "3V3 (вихід)", "power_out", "L", 12.70),
            ("2", "GND", "power_in", "L", 7.62),
            ("3", "D21 (SDA)", "bidirectional", "L", 0.0),
            ("4", "D22 (SCL)", "output", "L", -5.08),
            ("5", "D25 (IN1)", "output", "R", 12.70),
            ("6", "D26 (IN2)", "output", "R", 7.62),
            ("7", "D27 (IN3)", "output", "R", -2.54),
            ("8", "D33 (IN4)", "output", "R", -7.62),
        ],
    ))
    symbols.append(make_box_symbol(
        "MX1508_PoC_Bench", "U", 30.48, 35.56,
        [
            ("1", "+ (VDD)", "power_in", "L", 12.70),
            ("2", "IN1", "input", "L", 5.08),
            ("3", "IN2", "input", "L", 0.0),
            ("4", "IN3", "input", "L", -5.08),
            ("5", "IN4", "input", "L", -10.16),
            ("6", "- (GND)", "power_in", "L", -15.24),
            ("7", "MOTOR_A1", "output", "R", 10.16),
            ("8", "MOTOR_A2", "output", "R", 5.08),
            ("9", "MOTOR_B1", "output", "R", -5.08),
            ("10", "MOTOR_B2", "output", "R", -10.16),
        ],
    ))

    content = (
        '(kicad_symbol_lib\n'
        '\t(version 20251024)\n'
        '\t(generator "kicad_symbol_editor")\n'
        '\t(generator_version "10.0")\n'
        + "\n".join(symbols)
        + "\n)\n"
    )
    LIBS_DIR.mkdir(parents=True, exist_ok=True)
    (LIBS_DIR / "CadaCar.kicad_sym").write_text(content, encoding="utf-8")


def extract_symbol_block(lib_path: Path, sym_name: str, lib_prefix: str) -> str:
    text = lib_path.read_text(encoding="utf-8")
    target = f'(symbol "{sym_name}"'
    pos = 0
    while True:
        idx = text.find(target, pos)
        if idx == -1:
            raise KeyError(f"Symbol {sym_name} not found in {lib_path}")
        after = text[idx + len(target)]
        if after in (" ", "\t", "\n", "\r"):
            line_start = text.rfind("\n", 0, idx) + 1
            if text[line_start:idx] == "\t":
                break
        pos = idx + 1

    depth = 0
    end = idx
    in_str = False
    esc = False
    for i in range(idx, len(text)):
        ch = text[i]
        if esc:
            esc = False
            continue
        if ch == "\\":
            esc = True
            continue
        if ch == '"':
            in_str = not in_str
            continue
        if not in_str:
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    end = i + 1
                    break
    block = text[idx:end]
    return block.replace(f'(symbol "{sym_name}"', f'(symbol "{lib_prefix}:{sym_name}"', 1)


class KiCadSchematic:
    def __init__(self, project_name: str, paper: str = "A3"):
        self.project_name = project_name
        self.paper = paper
        self.root_uuid = det_uuid(f"root-{project_name}")
        self.used_lib_symbols: dict[str, str] = {}
        self.elements: list[str] = []
        self._pwr_idx = 1
        self._flg_idx = 1
        self._counter = 1

    def _next_id(self, tag: str) -> str:
        self._counter += 1
        return det_uuid(f"{self.project_name}-{tag}-{self._counter}")

    def require_lib_symbol(self, lib_id: str):
        if lib_id in self.used_lib_symbols:
            return
        lib_prefix, sym_name = lib_id.split(":", 1)
        if lib_prefix == "CadaCar":
            path = LIBS_DIR / "CadaCar.kicad_sym"
        else:
            path = Path(f"/usr/share/kicad/symbols/{lib_prefix}.kicad_sym")
        self.used_lib_symbols[lib_id] = extract_symbol_block(path, sym_name, lib_prefix)

    def add_symbol(
        self,
        lib_id: str,
        ref: str,
        value: str,
        x: float,
        y: float,
        angle: float = 0,
        ref_offset: tuple[float, float, float] = (2.54, -1.27, 0),
        val_offset: tuple[float, float, float] = (2.54, 1.27, 0),
        justify: str = "left",
        hide_ref: bool = False,
        mirror: str | None = None,
    ):
        self.require_lib_symbol(lib_id)
        blk = self.used_lib_symbols[lib_id]
        pin_nums = re.findall(r'\(number\s+"([^"]+)"', blk)
        sym_uuid = self._next_id(f"sym-{ref}")
        rot90 = 90 if int(angle) % 180 == 90 else 0
        rx, ry, rang = round(x + ref_offset[0], 3), round(y + ref_offset[1], 3), (ref_offset[2] + rot90) % 360
        vx, vy, vang = round(x + val_offset[0], 3), round(y + val_offset[1], 3), (val_offset[2] + rot90) % 360
        eff_just = justify
        if int(angle) in (90, 180) and justify in ("left", "right"):
            eff_just = "right" if justify == "left" else "left"
        just_str = f" (justify {eff_just})" if eff_just != "center" else ""
        hide_ref_str = " (hide yes)" if hide_ref else ""
        mirror_str = f" (mirror {mirror})" if mirror else ""
        pins_s = "\n".join(
            f'    (pin "{p}" (uuid "{self._next_id(f"pin-{ref}-{p}")}"))'
            for p in pin_nums
        )
        self.elements.append(
            f'  (symbol (lib_id "{lib_id}") (at {round(x,3)} {round(y,3)} {angle}){mirror_str} (unit 1)\n'
            f'    (exclude_from_sim no) (in_bom yes) (on_board yes)\n'
            f'    (uuid "{sym_uuid}")\n'
            f'    (property "Reference" "{ref}" (at {rx} {ry} {rang}) (do_not_autoplace yes) (effects (font (size 1.27 1.27)){just_str}){hide_ref_str})\n'
            f'    (property "Value" "{value}" (at {vx} {vy} {vang}) (do_not_autoplace yes) (effects (font (size 1.27 1.27)){just_str}))\n'
            f'    (property "Footprint" "" (at {round(x,3)} {round(y,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'    (property "Datasheet" "" (at {round(x,3)} {round(y,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'{pins_s}\n'
            f'    (instances (project "{self.project_name}" (path "/{self.root_uuid}" (reference "{ref}") (unit 1))))\n'
            f'  )'
        )

    def add_power(self, net: str, x: float, y: float, angle: float = 0):
        lib_id = f"power:{net}"
        ref = f"#PWR{self._pwr_idx:02d}"
        self._pwr_idx += 1
        vy_off = -3.81 if net == "GND" and angle == 180 else (3.81 if net == "GND" else -3.556)
        self.add_symbol(
            lib_id, ref, net, x, y, angle=angle,
            ref_offset=(0, 0, 0), val_offset=(0, vy_off, 0),
            justify="center", hide_ref=True,
        )

    def add_pwr_flag(self, x: float, y: float):
        ref = f"#FLG{self._flg_idx:02d}"
        self._flg_idx += 1
        self.require_lib_symbol("power:PWR_FLAG")
        sym_uuid = self._next_id(f"flg-{ref}")
        pin_uuid = self._next_id(f"flgpin-{ref}")
        self.elements.append(
            f'  (symbol (lib_id "power:PWR_FLAG") (at {round(x,3)} {round(y,3)} 0) (unit 1)\n'
            f'    (exclude_from_sim no) (in_bom yes) (on_board yes)\n'
            f'    (uuid "{sym_uuid}")\n'
            f'    (property "Reference" "{ref}" (at {round(x,3)} {round(y,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27))) (hide yes))\n'
            f'    (property "Value" "PWR_FLAG" (at {round(x,3)} {round(y-3.81,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27))) (hide yes))\n'
            f'    (property "Footprint" "" (at {round(x,3)} {round(y,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'    (property "Datasheet" "" (at {round(x,3)} {round(y,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'    (pin "1" (uuid "{pin_uuid}"))\n'
            f'    (instances (project "{self.project_name}" (path "/{self.root_uuid}" (reference "{ref}") (unit 1))))\n'
            f'  )'
        )

    def add_wire(self, x1: float, y1: float, x2: float, y2: float):
        w_uuid = self._next_id("wire")
        self.elements.append(
            f'  (wire (pts (xy {round(x1,3)} {round(y1,3)}) (xy {round(x2,3)} {round(y2,3)})) '
            f'(stroke (width 0) (type default)) (uuid "{w_uuid}"))'
        )

    def add_junction(self, x: float, y: float):
        j_uuid = self._next_id("junc")
        self.elements.append(
            f'  (junction (at {round(x,3)} {round(y,3)}) (diameter 0) (color 0 0 0 0) (uuid "{j_uuid}"))'
        )

    def add_label(self, name: str, x: float, y: float, angle: float = 0):
        l_uuid = self._next_id(f"lbl-{name}")
        just = "left bottom" if angle == 0 else ("right bottom" if angle == 180 else "left bottom")
        self.elements.append(
            f'  (label "{name}" (at {round(x,3)} {round(y,3)} {angle}) (fields_autoplaced yes)\n'
            f'    (effects (font (size 1.27 1.27) bold) (justify {just}))\n'
            f'    (uuid "{l_uuid}")\n'
            f'  )'
        )

    def add_no_connect(self, x: float, y: float):
        nc_uuid = self._next_id("nc")
        self.elements.append(
            f'  (no_connect (at {round(x,3)} {round(y,3)}) (uuid "{nc_uuid}"))'
        )

    def add_text(self, text: str, x: float, y: float, size: float = 1.524):
        t_uuid = self._next_id("txt")
        esc = text.replace('"', '\\"').replace("\n", "\\n")
        self.elements.append(
            f'  (text "{esc}" (exclude_from_sim no)\n'
            f'    (at {round(x,3)} {round(y,3)} 0)\n'
            f'    (effects (font (size {size} {size})) (justify left top))\n'
            f'    (uuid "{t_uuid}")\n'
            f'  )'
        )

    def export_and_verify(self, subdir: str, basename: str):
        proj_dir = SCHEM_DIR / subdir
        proj_dir.mkdir(parents=True, exist_ok=True)
        (proj_dir / "sym-lib-table").write_text(
            '(sym_lib_table\n  (version 7)\n  (lib (name "CadaCar")(type "KiCad")(uri "${KIPRJMOD}/../libs/CadaCar.kicad_sym")(options "")(descr "CaDA Car modules"))\n)\n',
            encoding="utf-8",
        )
        (proj_dir / f"{basename}.kicad_pro").write_text(
            '{\n  "meta": {\n    "filename": "' + basename + '.kicad_pro",\n    "version": 1\n  }\n}\n',
            encoding="utf-8",
        )
        sch_path = proj_dir / f"{basename}.kicad_sch"
        libs_str = "\n".join(self.used_lib_symbols.values())
        elems_str = "\n".join(self.elements)
        sch_text = (
            f'(kicad_sch\n'
            f'  (version 20231120)\n'
            f'  (generator "eeschema")\n'
            f'  (generator_version "10.0")\n'
            f'  (uuid "{self.root_uuid}")\n'
            f'  (paper "{self.paper}")\n'
            f'  (lib_symbols\n{libs_str}\n  )\n'
            f'{elems_str}\n'
            f'  (sheet_instances\n    (path "/" (page "1"))\n  )\n'
            f')\n'
        )
        sch_path.write_text(sch_text, encoding="utf-8")

        erc_rpt = Path("/tmp") / f"{basename}-erc.rpt"
        res = subprocess.run(
            ["kicad-cli", "sch", "erc", "--exit-code-violations", "--output", str(erc_rpt), str(sch_path)],
            capture_output=True, text=True,
        )
        if res.returncode != 0:
            rpt_txt = erc_rpt.read_text(encoding="utf-8") if erc_rpt.exists() else ""
            raise RuntimeError(f"ERC FAILED for {basename}:\n{res.stdout}\n{res.stderr}\n{rpt_txt}")
        erc_rpt.unlink(missing_ok=True)

        pdf_path = proj_dir / f"{basename}.pdf"
        subprocess.run(
            [
                "kicad-cli", "sch", "export", "pdf",
                "--exclude-drawing-sheet",
                "--no-background-color",
                "--output", str(pdf_path),
                str(sch_path),
            ],
            check=True,
        )
        IMG_DIR.mkdir(parents=True, exist_ok=True)
        out_prefix = IMG_DIR / basename
        subprocess.run(
            ["pdftoppm", "-png", "-r", "300", "-singlefile", str(pdf_path), str(out_prefix)],
            check=True,
        )
        pdf_path.unlink(missing_ok=True)
        png_path = IMG_DIR / f"{basename}.png"
        im = Image.open(png_path).convert("RGB")
        inv = ImageOps.invert(im)
        bbox = inv.getbbox()
        if bbox:
            pad = 45
            im.crop((
                max(0, bbox[0] - pad),
                max(0, bbox[1] - pad),
                min(im.width, bbox[2] + pad),
                min(im.height, bbox[3] + pad),
            )).save(png_path, dpi=(300, 300))
        print(f"[OK] ERC-clean & exported 300 DPI: {png_path}")


# ==============================================================================
# 1. KiCad 10 Schematic — Floor 1 (Power, Charging, INA226 & Dual MX1508 Drives)
# ==============================================================================
def gen_floor1_schematic():
    sch = KiCadSchematic("cada-floor1-power-drives-schematic", paper="A3")

    sch.add_symbol("Device:Battery", "GB1", "3S Ni-MH 3,6 В", 38.10, 106.68, angle=0,
                   ref_offset=(-3.81, -2.54, 0), val_offset=(-3.81, 2.54, 0), justify="right")
    sch.add_wire(38.10, 111.76, 38.10, 121.92)
    sch.add_power("GND", 38.10, 121.92)
    sch.add_pwr_flag(38.10, 121.92)

    sch.add_wire(38.10, 101.60, 38.10, 91.44)
    sch.add_wire(38.10, 91.44, 50.80, 91.44)
    sch.add_symbol("Switch:SW_SPDT", "SA1", "Тумблер ON/OFF", 55.88, 91.44, angle=0,
                   ref_offset=(0, -8.255, 0), val_offset=(0, -5.715, 0), justify="center")

    sch.add_symbol("CadaCar:Conn_2Pin_R", "XS1", "J_CHG (3,6 В)", 53.34, 134.62, angle=0,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(60.96, 93.98, 69.85, 93.98)
    sch.add_wire(69.85, 93.98, 69.85, 132.08)
    sch.add_wire(69.85, 132.08, 64.77, 132.08)
    sch.add_wire(64.77, 137.16, 69.85, 137.16)
    sch.add_wire(69.85, 137.16, 69.85, 144.78)
    sch.add_power("GND", 69.85, 144.78)

    sch.add_symbol("CadaCar:INA226_0x41", "U1", "INA226 (0x41)", 99.06, 96.52, angle=0,
                   ref_offset=(0, -13.97, 0), val_offset=(0, 13.97, 0), justify="center")
    sch.add_wire(60.96, 88.90, 78.74, 88.90)
    sch.add_junction(78.74, 88.90)
    sch.add_wire(78.74, 88.90, 83.82, 88.90)
    sch.add_wire(78.74, 88.90, 78.74, 93.98)
    sch.add_wire(78.74, 93.98, 83.82, 93.98)

    sch.add_wire(83.82, 99.06, 76.20, 99.06)
    sch.add_power("+3V3", 76.20, 99.06)
    sch.add_wire(83.82, 104.14, 78.74, 104.14)
    sch.add_wire(78.74, 104.14, 78.74, 114.30)
    sch.add_power("GND", 78.74, 114.30)

    for y_pin, lbl in [(93.98, "I2C_SDA"), (99.06, "I2C_SCL"), (104.14, "INA_ALERT")]:
        sch.add_wire(114.30, y_pin, 121.92, y_pin)
        sch.add_label(lbl, 121.92, y_pin, angle=0)

    sch.add_wire(114.30, 88.90, 139.70, 88.90)
    sch.add_junction(139.70, 88.90)
    sch.add_pwr_flag(139.70, 88.90)
    sch.add_symbol("Connector:TestPoint", "TP1", "TP1 (V_SYS)", 132.08, 88.90, angle=0,
                   ref_offset=(0, -5.08, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)
    sch.add_junction(132.08, 88.90)

    sch.add_symbol("CadaCar:Conn_2Pin_R", "XS2", "J_WPT (Док 5 В)", 53.34, 60.96, angle=0,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(64.77, 63.50, 69.85, 63.50)
    sch.add_wire(69.85, 63.50, 69.85, 71.12)
    sch.add_power("GND", 69.85, 71.12)

    sch.add_wire(64.77, 58.42, 80.01, 58.42)
    sch.add_symbol("Device:D_Schottky", "VD1", "1N5819 (1 А)", 83.82, 58.42, angle=180,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(87.63, 58.42, 102.87, 58.42)
    sch.add_symbol("Device:R", "R1", "3,33 Ом", 106.68, 58.42, angle=90,
                   ref_offset=(0, -3.302, 0), val_offset=(0, 3.302, 0), justify="center")
    sch.add_wire(110.49, 58.42, 139.70, 58.42)
    sch.add_wire(139.70, 58.42, 139.70, 88.90)

    sch.add_junction(139.70, 58.42)
    sch.add_wire(139.70, 58.42, 160.02, 58.42)
    sch.add_junction(160.02, 58.42)
    sch.add_wire(160.02, 58.42, 160.02, 64.77)
    sch.add_symbol("Device:C_Polarized", "C1", "470 мкФ", 160.02, 68.58, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(160.02, 72.39, 160.02, 78.74)
    sch.add_power("GND", 160.02, 78.74)

    sch.add_symbol("CadaCar:MX1508_DualPar", "U2", "MX1508 #1 (Тяга)", 208.28, 66.04, angle=0,
                   ref_offset=(0, -13.97, 0), val_offset=(0, 13.97, 0), justify="center")
    sch.add_wire(160.02, 58.42, 191.77, 58.42)
    sch.add_wire(184.15, 63.50, 191.77, 63.50)
    sch.add_label("DRV_IN1", 184.15, 63.50, angle=180)
    sch.add_wire(184.15, 68.58, 191.77, 68.58)
    sch.add_label("DRV_IN2", 184.15, 68.58, angle=180)
    sch.add_wire(191.77, 73.66, 185.42, 73.66)
    sch.add_wire(185.42, 73.66, 185.42, 78.74)
    sch.add_power("GND", 185.42, 78.74)

    sch.add_wire(224.79, 60.96, 241.30, 60.96)
    sch.add_junction(241.30, 60.96)
    sch.add_wire(241.30, 60.96, 261.62, 60.96)
    sch.add_wire(224.79, 73.66, 241.30, 73.66)
    sch.add_junction(241.30, 73.66)
    sch.add_wire(241.30, 73.66, 261.62, 73.66)
    sch.add_wire(241.30, 60.96, 241.30, 63.50)
    sch.add_symbol("Device:C", "C2", "100 нФ", 241.30, 67.31, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(241.30, 71.12, 241.30, 73.66)
    sch.add_symbol("Motor:Motor_DC", "M1", "260SC (Тяга)", 261.62, 66.04, angle=0,
                   ref_offset=(5.08, -2.54, 0), val_offset=(5.08, 2.54, 0), justify="left")

    sch.add_wire(139.70, 88.90, 139.70, 106.68)
    sch.add_junction(139.70, 106.68)
    sch.add_symbol("CadaCar:MX1508_Steer", "U3", "MX1508 #2 (Кермо)", 208.28, 114.30, angle=0,
                   ref_offset=(0, -13.97, 0), val_offset=(0, 13.97, 0), justify="center")
    sch.add_wire(139.70, 106.68, 191.77, 106.68)
    sch.add_wire(184.15, 111.76, 191.77, 111.76)
    sch.add_label("STR_IN3", 184.15, 111.76, angle=180)
    sch.add_wire(184.15, 116.84, 191.77, 116.84)
    sch.add_label("STR_IN4", 184.15, 116.84, angle=180)
    sch.add_wire(191.77, 121.92, 185.42, 121.92)
    sch.add_wire(185.42, 121.92, 185.42, 127.00)
    sch.add_power("GND", 185.42, 127.00)

    sch.add_wire(224.79, 109.22, 241.30, 109.22)
    sch.add_junction(241.30, 109.22)
    sch.add_wire(241.30, 109.22, 261.62, 109.22)
    sch.add_wire(224.79, 121.92, 241.30, 121.92)
    sch.add_junction(241.30, 121.92)
    sch.add_wire(241.30, 121.92, 261.62, 121.92)
    sch.add_wire(241.30, 109.22, 241.30, 111.76)
    sch.add_symbol("Device:C", "C3", "100 нФ", 241.30, 115.57, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(241.30, 119.38, 241.30, 121.92)
    sch.add_symbol("Motor:Motor_DC", "M2", "F130 (Кермо)", 261.62, 114.30, angle=0,
                   ref_offset=(5.08, -2.54, 0), val_offset=(5.08, 2.54, 0), justify="left")

    sch.add_wire(139.70, 106.68, 139.70, 154.94)
    sch.add_junction(139.70, 154.94)
    sch.add_wire(139.70, 154.94, 154.94, 154.94)
    sch.add_junction(154.94, 154.94)
    sch.add_wire(154.94, 154.94, 154.94, 158.75)
    sch.add_symbol("Device:C_Polarized", "C4", "470 мкФ", 154.94, 162.56, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(154.94, 166.37, 154.94, 172.72)
    sch.add_power("GND", 154.94, 172.72)

    sch.add_symbol("CadaCar:MT3608_Boost", "U4", "MT3608 #1 (5,00 В)", 193.04, 158.75, angle=0,
                   ref_offset=(0, -10.16, 0), val_offset=(0, 10.16, 0), justify="center")
    sch.add_wire(154.94, 154.94, 179.07, 154.94)
    sch.add_wire(179.07, 162.56, 173.99, 162.56)
    sch.add_wire(173.99, 162.56, 173.99, 172.72)
    sch.add_power("GND", 173.99, 172.72)
    sch.add_wire(207.01, 162.56, 212.09, 162.56)
    sch.add_wire(212.09, 162.56, 212.09, 172.72)
    sch.add_power("GND", 212.09, 172.72)

    sch.add_wire(207.01, 154.94, 226.06, 154.94)
    sch.add_junction(226.06, 154.94)
    sch.add_wire(226.06, 154.94, 226.06, 158.75)
    sch.add_symbol("Device:C_Polarized", "C5", "470 мкФ", 226.06, 162.56, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(226.06, 166.37, 226.06, 172.72)
    sch.add_power("GND", 226.06, 172.72)

    sch.add_wire(226.06, 154.94, 241.30, 154.94)
    sch.add_junction(241.30, 154.94)
    sch.add_symbol("Connector:TestPoint", "TP2", "TP2 (+5V_LOGIC)", 241.30, 154.94, angle=0,
                   ref_offset=(0, -5.08, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)
    sch.add_wire(241.30, 154.94, 251.46, 154.94)
    sch.add_label("5V_LOGIC", 251.46, 154.94, angle=0)

    sch.add_wire(139.70, 154.94, 139.70, 198.12)
    sch.add_wire(139.70, 198.12, 154.94, 198.12)
    sch.add_junction(154.94, 198.12)
    sch.add_wire(154.94, 198.12, 154.94, 201.93)
    sch.add_symbol("Device:C_Polarized", "C6", "470 мкФ", 154.94, 205.74, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(154.94, 209.55, 154.94, 215.90)
    sch.add_power("GND", 154.94, 215.90)

    sch.add_symbol("CadaCar:MT3608_Boost", "U5", "MT3608 #2 (5,00 В)", 193.04, 201.93, angle=0,
                   ref_offset=(0, -10.16, 0), val_offset=(0, 10.16, 0), justify="center")
    sch.add_wire(154.94, 198.12, 179.07, 198.12)
    sch.add_wire(179.07, 205.74, 173.99, 205.74)
    sch.add_wire(173.99, 205.74, 173.99, 215.90)
    sch.add_power("GND", 173.99, 215.90)
    sch.add_wire(207.01, 205.74, 212.09, 205.74)
    sch.add_wire(212.09, 205.74, 212.09, 215.90)
    sch.add_power("GND", 212.09, 215.90)

    sch.add_wire(207.01, 198.12, 226.06, 198.12)
    sch.add_junction(226.06, 198.12)
    sch.add_wire(226.06, 198.12, 226.06, 201.93)
    sch.add_symbol("Device:C_Polarized", "C7", "470 мкФ", 226.06, 205.74, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(226.06, 209.55, 226.06, 215.90)
    sch.add_power("GND", 226.06, 215.90)

    sch.add_wire(226.06, 198.12, 241.30, 198.12)
    sch.add_junction(241.30, 198.12)
    sch.add_symbol("Connector:TestPoint", "TP3", "TP3 (+5V_CAM)", 241.30, 198.12, angle=0,
                   ref_offset=(0, -5.08, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)
    sch.add_wire(241.30, 198.12, 255.27, 198.12)
    sch.add_symbol("CadaCar:Conn_2Pin_L", "XS3", "J_CAM_PWR", 266.70, 200.66, angle=0,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(255.27, 203.20, 248.92, 203.20)
    sch.add_wire(248.92, 203.20, 248.92, 215.90)
    sch.add_power("GND", 248.92, 215.90)

    sch.add_symbol("CadaCar:Conn_J_STACK_10P", "XP1", "J_STACK (1x10)", 325.12, 134.62, angle=0,
                   ref_offset=(0, -17.78, 0), val_offset=(0, 17.78, 0), justify="center")
    sch.add_wire(309.88, 123.19, 294.64, 123.19)
    sch.add_wire(294.64, 123.19, 294.64, 118.11)
    sch.add_power("GND", 294.64, 118.11, angle=180)
    sch.add_wire(309.88, 125.73, 302.26, 125.73)
    sch.add_label("5V_LOGIC", 302.26, 125.73, angle=180)
    sch.add_wire(309.88, 128.27, 287.02, 128.27)
    sch.add_junction(292.10, 128.27)
    sch.add_pwr_flag(292.10, 128.27)
    sch.add_power("+3V3", 287.02, 128.27)
    for y_p, net_name in [
        (130.81, "I2C_SDA"),
        (133.35, "I2C_SCL"),
        (135.89, "INA_ALERT"),
        (138.43, "DRV_IN1"),
        (140.97, "DRV_IN2"),
        (143.51, "STR_IN3"),
        (146.05, "STR_IN4"),
    ]:
        sch.add_wire(309.88, y_p, 302.26, y_p)
        sch.add_label(net_name, 302.26, y_p, angle=180)

    sch.export_and_verify("floor1-power-drives", "cada-floor1-power-drives-schematic")


# ==============================================================================
# 2. KiCad 10 Schematic — Floor 2 (ESP32 Host, Sensors, I2C Bus & ESP32-CAM)
# ==============================================================================
def gen_floor2_schematic():
    sch = KiCadSchematic("cada-floor2-esp32-sensors-schematic", paper="A3")

    sch.add_symbol("CadaCar:Conn_J_STACK_10P", "XP1", "J_STACK (з Плати 1)", 68.58, 78.74, angle=0,
                   ref_offset=(0, -17.78, 0), val_offset=(0, 17.78, 0), justify="center")
    sch.add_wire(53.34, 67.31, 35.56, 67.31)
    sch.add_wire(35.56, 67.31, 35.56, 62.23)
    sch.add_power("GND", 35.56, 62.23, angle=180)
    sch.add_pwr_flag(35.56, 67.31)
    sch.add_junction(35.56, 67.31)

    sch.add_wire(53.34, 69.85, 30.48, 69.85)
    sch.add_junction(38.10, 69.85)
    sch.add_pwr_flag(38.10, 69.85)
    sch.add_power("+5V", 30.48, 69.85)

    sch.add_wire(53.34, 72.39, 25.40, 72.39)
    sch.add_power("+3V3", 25.40, 72.39)

    for y_p, net_name in [
        (74.93, "I2C_SDA"),
        (77.47, "I2C_SCL"),
        (80.01, "INA_ALERT"),
        (82.55, "DRV_IN1"),
        (85.09, "DRV_IN2"),
        (87.63, "STR_IN3"),
        (90.17, "STR_IN4"),
    ]:
        sch.add_wire(53.34, y_p, 45.72, y_p)
        sch.add_label(net_name, 45.72, y_p, angle=180)

    sch.add_symbol("CadaCar:GY_MAX4466", "U7", "GY-MAX4466 (Мікр.)", 58.42, 127.00, angle=0,
                   ref_offset=(0, -8.89, 0), val_offset=(0, 8.89, 0), justify="center")
    sch.add_wire(45.72, 123.19, 38.10, 123.19)
    sch.add_power("+3V3", 38.10, 123.19)
    sch.add_wire(45.72, 130.81, 38.10, 130.81)
    sch.add_wire(38.10, 130.81, 38.10, 135.89)
    sch.add_power("GND", 38.10, 135.89)
    sch.add_wire(71.12, 127.00, 78.74, 127.00)
    sch.add_label("MIC_OUT", 78.74, 127.00, angle=0)

    sch.add_symbol("CadaCar:SS41F_Hall", "U8", "SS41F (Одометр)", 58.42, 160.02, angle=0,
                   ref_offset=(0, -8.89, 0), val_offset=(0, 8.89, 0), justify="center")
    sch.add_wire(45.72, 156.21, 38.10, 156.21)
    sch.add_power("+5V", 38.10, 156.21)
    sch.add_wire(45.72, 163.83, 38.10, 163.83)
    sch.add_wire(38.10, 163.83, 38.10, 168.91)
    sch.add_power("GND", 38.10, 168.91)
    sch.add_wire(71.12, 160.02, 78.74, 160.02)
    sch.add_junction(78.74, 160.02)
    sch.add_wire(78.74, 160.02, 86.36, 160.02)
    sch.add_wire(78.74, 160.02, 78.74, 154.94)
    sch.add_symbol("Device:R", "R2", "10 кОм", 78.74, 151.13, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(78.74, 147.32, 78.74, 144.78)
    sch.add_power("+3V3", 78.74, 144.78)
    sch.add_label("WHEEL_HALL", 86.36, 160.02, angle=0)

    sch.add_symbol("CadaCar:RCWL_0516", "U9", "RCWL-0516 (Радар)", 58.42, 193.04, angle=0,
                   ref_offset=(0, -8.89, 0), val_offset=(0, 8.89, 0), justify="center")
    sch.add_wire(45.72, 189.23, 38.10, 189.23)
    sch.add_power("+5V", 38.10, 189.23)
    sch.add_wire(45.72, 196.85, 38.10, 196.85)
    sch.add_wire(38.10, 196.85, 38.10, 201.93)
    sch.add_power("GND", 38.10, 201.93)
    sch.add_wire(71.12, 193.04, 78.74, 193.04)
    sch.add_label("RCWL_OUT", 78.74, 193.04, angle=0)

    sch.add_symbol("CadaCar:ESP32_30Pin_Host", "U6", "ESP32 (30-pin CH340)", 175.26, 114.30, angle=0,
                   ref_offset=(0, -31.75, 0), val_offset=(0, 31.75, 0), justify="center")

    sch.add_symbol("Jumper:Jumper_2_Bridged", "JP1", "JP_VIN", 132.08, 88.90, angle=0,
                   ref_offset=(0, -6.35, 0), val_offset=(0, -3.81, 0), justify="center")
    sch.add_wire(137.16, 88.90, 148.59, 88.90)
    sch.add_pwr_flag(143.51, 88.90)
    sch.add_junction(143.51, 88.90)
    sch.add_wire(127.00, 88.90, 119.38, 88.90)
    sch.add_power("+5V", 119.38, 88.90)

    sch.add_wire(148.59, 93.98, 140.97, 93.98)
    sch.add_label("MIC_OUT", 140.97, 93.98, angle=180)
    sch.add_wire(148.59, 99.06, 140.97, 99.06)
    sch.add_label("WHEEL_HALL", 140.97, 99.06, angle=180)

    sch.add_wire(148.59, 104.14, 109.22, 104.14)
    sch.add_junction(109.22, 104.14)
    sch.add_wire(109.22, 104.14, 101.60, 104.14)
    sch.add_label("INA_ALERT", 101.60, 104.14, angle=180)
    sch.add_wire(109.22, 104.14, 109.22, 99.06)
    sch.add_symbol("Device:R", "R3", "10 кОм", 109.22, 95.25, angle=0,
                   ref_offset=(-2.286, -1.27, 0), val_offset=(-2.286, 1.27, 0), justify="right")
    sch.add_wire(109.22, 91.44, 109.22, 88.90)
    sch.add_power("+3V3", 109.22, 88.90)

    sch.add_wire(148.59, 109.22, 140.97, 109.22)
    sch.add_label("RCWL_OUT", 140.97, 109.22, angle=180)

    sch.add_wire(148.59, 114.30, 121.92, 114.30)
    sch.add_junction(121.92, 114.30)
    sch.add_symbol("Connector:TestPoint", "TP5", "TP5 (WPT_CTRL)", 121.92, 114.30, angle=180,
                   ref_offset=(0, 5.08, 0), val_offset=(0, 5.08, 0), justify="center", hide_ref=True)
    sch.add_wire(121.92, 114.30, 109.22, 114.30)
    sch.add_label("WPT_CTRL", 109.22, 114.30, angle=180)

    for off, net_name in [
        (-5.08, "DRV_IN1"),
        (-7.62, "DRV_IN2"),
        (-10.16, "STR_IN3"),
        (-12.70, "STR_IN4"),
        (-17.78, "IMU_INT1"),
    ]:
        yp = round(114.30 - off, 3)
        sch.add_wire(148.59, yp, 140.97, yp)
        sch.add_label(net_name, 140.97, yp, angle=180)

    sch.add_wire(148.59, 139.70, 140.97, 139.70)
    sch.add_wire(140.97, 139.70, 140.97, 147.32)
    sch.add_power("GND", 140.97, 147.32)

    sch.add_wire(201.93, 88.90, 209.55, 88.90)
    sch.add_wire(209.55, 88.90, 209.55, 55.88)
    sch.add_wire(209.55, 55.88, 247.65, 55.88)
    sch.add_junction(217.17, 55.88)
    sch.add_symbol("Connector:TestPoint", "TP4", "TP4 (+3V3)", 217.17, 55.88, angle=0,
                   ref_offset=(0, -5.08, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)
    sch.add_junction(227.33, 55.88)
    sch.add_wire(227.33, 55.88, 227.33, 60.96)
    sch.add_symbol("Device:C_Polarized", "C8", "10 мкФ", 227.33, 64.77, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(227.33, 68.58, 227.33, 73.66)
    sch.add_power("GND", 227.33, 73.66)

    sch.add_junction(240.03, 55.88)
    sch.add_wire(240.03, 55.88, 240.03, 60.96)
    sch.add_symbol("Device:C", "C9", "100 нФ", 240.03, 64.77, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(240.03, 68.58, 240.03, 73.66)
    sch.add_power("GND", 240.03, 73.66)
    sch.add_power("+3V3", 247.65, 55.88)

    for yp, net_name in [
        (96.52, "I2C_SCL"),
        (99.06, "I2C_SDA"),
        (106.68, "XSHUT_FRONT"),
        (109.22, "XSHUT_REAR"),
        (116.84, "APDS_INT"),
    ]:
        sch.add_wire(201.93, yp, 209.55, yp)
        sch.add_label(net_name, 209.55, yp, angle=0)

    sch.add_wire(201.93, 121.92, 212.09, 121.92)
    sch.add_symbol("Device:R", "R4", "330 Ом", 215.90, 121.92, angle=90,
                   ref_offset=(0, -3.302, 0), val_offset=(0, 3.302, 0), justify="center")
    sch.add_wire(219.71, 121.92, 226.06, 121.92)
    sch.add_symbol("Device:LED", "HL1", "Фари", 229.87, 121.92, angle=180,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(233.68, 121.92, 237.49, 121.92)
    sch.add_wire(237.49, 121.92, 237.49, 125.73)
    sch.add_power("GND", 237.49, 125.73)

    sch.add_symbol("CadaCar:ESP32_CAM_OV2640", "U16", "ESP32-CAM (OV2640)", 276.86, 134.62, angle=0,
                   ref_offset=(0, -12.70, 0), val_offset=(0, 12.70, 0), justify="center")
    sch.add_wire(261.62, 127.00, 256.54, 127.00)
    sch.add_junction(256.54, 127.00)
    sch.add_pwr_flag(256.54, 127.00)
    sch.add_wire(256.54, 127.00, 251.46, 127.00)
    sch.add_label("5V_CAM", 251.46, 127.00, angle=180)

    sch.add_wire(201.93, 132.08, 214.63, 132.08)
    sch.add_symbol("Device:R", "R5", "330 Ом", 218.44, 132.08, angle=90,
                   ref_offset=(0, -3.302, 0), val_offset=(0, 3.302, 0), justify="center")
    sch.add_wire(222.25, 132.08, 261.62, 132.08)

    sch.add_wire(201.93, 137.16, 231.14, 137.16)
    sch.add_symbol("Device:R", "R6", "330 Ом", 234.95, 137.16, angle=90,
                   ref_offset=(0, -3.302, 0), val_offset=(0, 3.302, 0), justify="center")
    sch.add_wire(238.76, 137.16, 261.62, 137.16)

    sch.add_wire(261.62, 142.24, 256.54, 142.24)
    sch.add_wire(256.54, 142.24, 256.54, 148.59)
    sch.add_power("GND", 256.54, 148.59)

    sch.add_symbol("CadaCar:Conn_2Pin_R", "XS4", "Вхід +5V_CAM (з XS3)", 215.90, 162.56, angle=0,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(227.33, 160.02, 234.95, 160.02)
    sch.add_label("5V_CAM", 234.95, 160.02, angle=0)
    sch.add_wire(227.33, 165.10, 233.68, 165.10)
    sch.add_wire(233.68, 165.10, 233.68, 170.18)
    sch.add_power("GND", 233.68, 170.18)

    five_pin_sensors = [
        ("CadaCar:I2C_Sensor_5P", "U10", "LSM6DS3 (0x6A)", 63.50, "IMU_INT1"),
        ("CadaCar:I2C_Sensor_5P", "U12", "APDS-9960 (0x39)", 96.52, "APDS_INT"),
        ("CadaCar:VL53L0X_ToF", "U14", "VL53L0X #1 (0x30)", 129.54, "XSHUT_FRONT"),
        ("CadaCar:VL53L0X_ToF", "U15", "VL53L0X #2 (0x31)", 162.56, "XSHUT_REAR"),
    ]
    for lib_s, ref_s, val_s, cy, ctrl_net in five_pin_sensors:
        sch.add_symbol(lib_s, ref_s, val_s, 342.90, cy, angle=0,
                       ref_offset=(0, -10.16, 0), val_offset=(0, 10.16, 0), justify="center")
        sch.add_wire(328.93, cy - 5.08, 320.04, cy - 5.08)
        sch.add_power("+3V3", 320.04, cy - 5.08)
        sch.add_wire(328.93, cy - 2.54, 312.42, cy - 2.54)
        sch.add_label("I2C_SCL", 312.42, cy - 2.54, angle=180)
        sch.add_wire(328.93, cy, 312.42, cy)
        sch.add_label("I2C_SDA", 312.42, cy, angle=180)
        sch.add_wire(328.93, cy + 2.54, 312.42, cy + 2.54)
        sch.add_label(ctrl_net, 312.42, cy + 2.54, angle=180)
        sch.add_wire(328.93, cy + 5.08, 322.58, cy + 5.08)
        sch.add_wire(322.58, cy + 5.08, 322.58, cy + 8.89)
        sch.add_power("GND", 322.58, cy + 8.89)

    four_pin_sensors = [
        ("U11", "HW-127 (0x0D/0x1E)", 193.04),
        ("U13", "HDC1080 (0x40)", 220.98),
    ]
    for ref_s, val_s, cy in four_pin_sensors:
        sch.add_symbol("CadaCar:I2C_Sensor_4P", ref_s, val_s, 342.90, cy, angle=0,
                       ref_offset=(0, -8.89, 0), val_offset=(0, 8.89, 0), justify="center")
        sch.add_wire(328.93, cy - 3.81, 320.04, cy - 3.81)
        sch.add_power("+3V3", 320.04, cy - 3.81)
        sch.add_wire(328.93, cy - 1.27, 312.42, cy - 1.27)
        sch.add_label("I2C_SCL", 312.42, cy - 1.27, angle=180)
        sch.add_wire(328.93, cy + 1.27, 312.42, cy + 1.27)
        sch.add_label("I2C_SDA", 312.42, cy + 1.27, angle=180)
        sch.add_wire(328.93, cy + 3.81, 322.58, cy + 3.81)
        sch.add_wire(322.58, cy + 3.81, 322.58, cy + 7.62)
        sch.add_power("GND", 322.58, cy + 7.62)

    sch.export_and_verify("floor2-esp32-sensors", "cada-floor2-esp32-sensors-schematic")


# ==============================================================================
# 2b. KiCad 10 Schematic — Stock Chassis (Pre-Modification Baseline)
# ==============================================================================
def gen_stock_chassis_schematic():
    sch = KiCadSchematic("cada-stock-chassis-schematic", paper="A4")

    sch.add_text(
        "ПОЧАТКОВИЙ СТАН ШАСІ CaDA SY-C51001R-DL (ДО ПЕРЕРОБКИ)\n"
        "Умовний блок A1: штатна плата 48x27 мм (U1 RF+MCU 2.4 ГГц + 12 МГц, U2 LDO, U3 MX1516L, 470 мкФ 10 В)",
        25.40, 50.80, size=1.778
    )

    # Battery GB1 (3S Ni-MH 3.6V, JST SM-2P)
    sch.add_symbol("Device:Battery", "GB1", "3S Ni-MH 3,6 В (JST SM-2P)", 45.72, 106.68, angle=0,
                   ref_offset=(-3.81, -2.54, 0), val_offset=(-3.81, 2.54, 0), justify="right")
    sch.add_wire(45.72, 111.76, 45.72, 121.92)
    sch.add_power("GND", 45.72, 121.92)
    sch.add_pwr_flag(45.72, 121.92)

    # Red wire (+BAT) through SA1 (SPDT on chassis bottom)
    sch.add_wire(45.72, 101.60, 45.72, 91.44)
    sch.add_wire(45.72, 91.44, 71.12, 91.44)
    sch.add_text("BAT+ (черв., JST SM-2P)", 48.26, 87.63, size=1.27)

    sch.add_symbol("Switch:SW_SPDT", "SA1", "Тумблер SPDT (днище)", 76.20, 91.44, angle=0,
                   ref_offset=(0, -8.255, 0), val_offset=(0, -5.715, 0), justify="center")
    sch.add_no_connect(81.28, 93.98)
    sch.add_text("OFF (вільна клема)", 83.82, 93.20, size=1.27)

    # Stock PCB A1 (center 139.70, 96.52; L pins at 111.76, R pins at 167.64)
    sch.add_symbol("CadaCar:OEM_SY_C51001R_DL", "A1", "Штатна плата SY-C51001R-DL", 139.70, 96.52, angle=0,
                   ref_offset=(0, -20.32, 0), val_offset=(0, 20.32, 0), justify="center")

    sch.add_wire(81.28, 88.90, 111.76, 88.90)
    sch.add_junction(96.52, 88.90)
    sch.add_pwr_flag(96.52, 88.90)
    sch.add_text("ON → B+ (+3,6 В)", 99.06, 85.09, size=1.27)

    sch.add_wire(111.76, 104.14, 101.60, 104.14)
    sch.add_wire(101.60, 104.14, 101.60, 114.30)
    sch.add_power("GND", 101.60, 114.30)
    sch.add_text("BAT− (чорн., JST SM-2P)", 48.26, 114.30, size=1.27)

    # Traction Motor M1 (260SC-2482-38V) at (215.90, 83.82): pins at y-5.08=78.74 and y+7.62=91.44
    # A1 center 96.52 => M1+ at 96.52-10.16=86.36, M1- at 96.52-5.08=91.44
    sch.add_wire(167.64, 86.36, 185.42, 86.36)
    sch.add_wire(185.42, 86.36, 185.42, 78.74)
    sch.add_wire(185.42, 78.74, 215.90, 78.74)
    sch.add_text("Червоний (+)", 190.50, 75.60, size=1.27)
    sch.add_wire(167.64, 91.44, 215.90, 91.44)
    sch.add_text("Чорний (−)", 190.50, 92.20, size=1.27)
    sch.add_symbol("Motor:Motor_DC", "M1", "260SC-2482-38V (Тяга)", 215.90, 83.82, angle=0,
                   ref_offset=(5.08, -2.54, 0), val_offset=(5.08, 2.54, 0), justify="left")

    # Steering Motor M2 (F130-7120-38V) at (215.90, 106.68): pins at y-5.08=101.60 and y+7.62=114.30
    # A1 center 96.52 => MR at 96.52+2.54=99.06, ML at 96.52+7.62=104.14
    sch.add_wire(167.64, 99.06, 190.50, 99.06)
    sch.add_wire(190.50, 99.06, 190.50, 101.60)
    sch.add_wire(190.50, 101.60, 215.90, 101.60)
    sch.add_text("MR: жовтий", 193.04, 98.20, size=1.27)

    sch.add_wire(167.64, 104.14, 185.42, 104.14)
    sch.add_wire(185.42, 104.14, 185.42, 114.30)
    sch.add_wire(185.42, 114.30, 215.90, 114.30)
    sch.add_text("ML: білий", 190.50, 115.20, size=1.27)

    # Stock ceramic suppression capacitor 104 (100 nF) soldered across M2 terminals
    sch.add_junction(198.12, 101.60)
    sch.add_wire(198.12, 101.60, 198.12, 104.14)
    sch.add_symbol("Device:C", "C_M2", "100 нФ (104)", 198.12, 107.95, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_junction(198.12, 114.30)
    sch.add_wire(198.12, 111.76, 198.12, 114.30)

    sch.add_symbol("Motor:Motor_DC", "M2", "F130-7120-38V (Кермо)", 215.90, 106.68, angle=0,
                   ref_offset=(5.08, -2.54, 0), val_offset=(5.08, 2.54, 0), justify="left")

    sch.export_and_verify("stock-chassis", "cada-stock-chassis-schematic")


# ==============================================================================
# 2c. KiCad 10 Schematic — Current PoC Bench (ESP32 + MX1508 + INA226)
# ==============================================================================
def gen_poc_bench_schematic():
    sch = KiCadSchematic("cada-poc-bench-schematic", paper="A3")

    sch.add_text(
        "ПОТОЧНИЙ НАСТІЛЬНИЙ СТЕНД PoC (2026-12-20): ESP32 + MX1508 + INA226\n"
        "Живлення ESP32 по USB-C; мотори від батареї 3S Ni-MH 3,7 В через синій клемник INA226 (тільки розрив +!)",
        25.40, 35.56, size=1.778
    )

    # Battery GB1 (3S Ni-MH 600 mAh) & bottom switch SA1
    sch.add_symbol("Device:Battery", "GB1", "3S Ni-MH 3,7 В (600 мА·год)", 43.18, 96.52, angle=0,
                   ref_offset=(-3.81, -2.54, 0), val_offset=(-3.81, 2.54, 0), justify="right")
    sch.add_wire(43.18, 101.60, 43.18, 114.30)
    sch.add_power("GND", 43.18, 114.30)
    sch.add_pwr_flag(43.18, 114.30)

    sch.add_wire(43.18, 91.44, 43.18, 78.74)
    sch.add_wire(43.18, 78.74, 60.96, 78.74)
    sch.add_symbol("Switch:SW_SPDT", "SA1", "Тумблер (днище)", 66.04, 78.74, angle=0,
                   ref_offset=(0, -8.255, 0), val_offset=(0, -5.715, 0), justify="center")
    sch.add_no_connect(71.12, 81.28)

    # INA226 at (114.30, 83.82): L pins at x=99.06, R pins at x=129.54
    # L: IN+ (76.20), VBUS (81.28), VCC (86.36), GND (91.44)
    # R: IN- (76.20), SDA (81.28), SCL (86.36), ALE (91.44)
    sch.add_symbol("CadaCar:INA226_0x41", "U1", "INA226 (0x40 / 0x41)", 114.30, 83.82, angle=0,
                   ref_offset=(0, -13.97, 0), val_offset=(0, 13.97, 0), justify="center")
    sch.add_wire(71.12, 76.20, 99.06, 76.20)
    sch.add_junction(86.36, 76.20)
    sch.add_pwr_flag(86.36, 76.20)
    sch.add_wire(86.36, 76.20, 86.36, 81.28)
    sch.add_wire(86.36, 81.28, 99.06, 81.28)
    sch.add_text("+ батареї → IN+ (синій клемник)", 73.66, 72.39, size=1.27)

    sch.add_wire(99.06, 86.36, 91.44, 86.36)
    sch.add_power("+3V3", 91.44, 86.36)
    sch.add_wire(99.06, 91.44, 91.44, 91.44)
    sch.add_wire(91.44, 91.44, 91.44, 101.60)
    sch.add_power("GND", 91.44, 101.60)

    sch.add_wire(129.54, 76.20, 144.78, 76.20)
    sch.add_label("V_SYS", 144.78, 76.20, angle=0)
    sch.add_text("IN− → + на MX1508", 132.08, 72.39, size=1.27)

    sch.add_wire(129.54, 81.28, 142.24, 81.28)
    sch.add_label("I2C_SDA", 142.24, 81.28, angle=0)
    sch.add_wire(129.54, 86.36, 142.24, 86.36)
    sch.add_label("I2C_SCL", 142.24, 86.36, angle=0)
    sch.add_no_connect(129.54, 91.44)

    # ESP32 PoC Bench at (114.30, 147.32): L pins at x=92.71, R pins at x=135.89
    # L: 3V3 (134.62), GND (139.70), D21/SDA (147.32), D22/SCL (152.40)
    # R: D25/IN1 (134.62), D26/IN2 (139.70), D27/IN3 (149.86), D33/IN4 (154.94)
    sch.add_symbol("CadaCar:ESP32_PoC_Bench", "U2", "ESP32 (Terminal Adapter, USB-C)", 114.30, 147.32, angle=0,
                   ref_offset=(0, -22.86, 0), val_offset=(0, 22.86, 0), justify="center")

    sch.add_wire(92.71, 134.62, 81.28, 134.62)
    sch.add_power("+3V3", 81.28, 134.62)

    sch.add_wire(92.71, 139.70, 81.28, 139.70)
    sch.add_wire(81.28, 139.70, 81.28, 147.32)
    sch.add_power("GND", 81.28, 147.32)

    sch.add_wire(92.71, 147.32, 76.20, 147.32)
    sch.add_label("I2C_SDA", 76.20, 147.32, angle=180)
    sch.add_wire(92.71, 152.40, 76.20, 152.40)
    sch.add_label("I2C_SCL", 76.20, 152.40, angle=180)

    # Control wires ESP32 -> MX1508
    # MX1508 at (215.90, 144.78): L pins at x=198.12, R pins at x=233.68
    # L: +(132.08), IN1(139.70), IN2(144.78), IN3(149.86), IN4(154.94), -(160.02)
    # R: A1(134.62), A2(139.70), B1(149.86), B2(154.94)
    sch.add_symbol("CadaCar:MX1508_PoC_Bench", "U3", "MX1508 (Стенд)", 215.90, 144.78, angle=0,
                   ref_offset=(0, -20.32, 0), val_offset=(0, 20.32, 0), justify="center")

    sch.add_wire(198.12, 132.08, 182.88, 132.08)
    sch.add_junction(185.42, 132.08)
    sch.add_pwr_flag(185.42, 132.08)
    sch.add_label("V_SYS", 182.88, 132.08, angle=180)
    sch.add_wire(198.12, 160.02, 187.96, 160.02)
    sch.add_wire(187.96, 160.02, 187.96, 167.64)
    sch.add_power("GND", 187.96, 167.64)

    # D25(134.62)->IN1(139.70), D26(139.70)->IN2(144.78), D27(149.86)->IN3(149.86), D33(154.94)->IN4(154.94)
    sch.add_wire(135.89, 134.62, 165.10, 134.62)
    sch.add_wire(165.10, 134.62, 165.10, 139.70)
    sch.add_wire(165.10, 139.70, 198.12, 139.70)
    sch.add_text("ліловий", 142.24, 131.57, size=1.27)

    sch.add_wire(135.89, 139.70, 160.02, 139.70)
    sch.add_wire(160.02, 139.70, 160.02, 144.78)
    sch.add_wire(160.02, 144.78, 198.12, 144.78)
    sch.add_text("помаранчевий", 142.24, 136.65, size=1.27)

    sch.add_wire(135.89, 149.86, 198.12, 149.86)
    sch.add_text("сірий", 142.24, 146.81, size=1.27)

    sch.add_wire(135.89, 154.94, 198.12, 154.94)
    sch.add_text("білий", 142.24, 151.89, size=1.27)

    # Motors: M1 at (266.70, 132.08): pins 127.00, 139.70
    sch.add_wire(233.68, 134.62, 246.38, 134.62)
    sch.add_wire(246.38, 134.62, 246.38, 127.00)
    sch.add_wire(246.38, 127.00, 266.70, 127.00)
    sch.add_wire(233.68, 139.70, 266.70, 139.70)
    sch.add_symbol("Motor:Motor_DC", "M1", "260SC (Тяга)", 266.70, 132.08, angle=0,
                   ref_offset=(5.08, -2.54, 0), val_offset=(5.08, 2.54, 0), justify="left")

    # M2 at (266.70, 154.94): pins 149.86, 162.56
    sch.add_wire(233.68, 149.86, 266.70, 149.86)
    sch.add_wire(233.68, 154.94, 246.38, 154.94)
    sch.add_wire(246.38, 154.94, 246.38, 162.56)
    sch.add_wire(246.38, 162.56, 266.70, 162.56)
    sch.add_symbol("Motor:Motor_DC", "M2", "F130 (Кермо)", 266.70, 154.94, angle=0,
                   ref_offset=(5.08, -2.54, 0), val_offset=(5.08, 2.54, 0), justify="left")

    sch.export_and_verify("poc-bench", "cada-poc-bench-schematic")


# ==============================================================================
# 3 & 4. Perfboard Top-View Layouts (FR4 70 x 50 mm, 24 x 18 holes, 300 DPI)
# ==============================================================================
ROW_LETTERS = [chr(ord("A") + i) for i in range(18)]


def draw_fr4_base(ax):
    pcb = patches.FancyBboxPatch(
        (-1.45, -18.85), 27.9, 20.7,
        boxstyle="round,pad=0.2,rounding_size=0.55",
        facecolor="#ECFDF5", edgecolor="#047857", linewidth=2.2, zorder=1,
    )
    ax.add_patch(pcb)

    for mx, my in [(-0.68, 1.02), (25.68, 1.02), (-0.68, -18.02), (25.68, -18.02)]:
        ring = patches.Circle((mx, my), radius=0.66, facecolor="#FDE68A", edgecolor="#B45309", lw=1.2, zorder=2)
        hole = patches.Circle((mx, my), radius=0.40, facecolor="#FFFFFF", edgecolor="#475569", lw=1.0, zorder=2.2)
        ax.add_patch(ring)
        ax.add_patch(hole)
        ax.text(mx, my, "M3", ha="center", va="center", fontsize=6.0, fontweight="bold", color="#334155", zorder=2.5)

    xs = [c for c in range(1, 25)]
    for r_idx, r_ch in enumerate(ROW_LETTERS):
        y = -float(r_idx)
        ax.text(0.22, y, r_ch, ha="center", va="center", fontsize=8.0, fontweight="bold", color="#065F46")
        ax.text(24.78, y, r_ch, ha="center", va="center", fontsize=8.0, fontweight="bold", color="#065F46")
        for c in xs:
            pad = patches.Circle((c, y), radius=0.23, facecolor="#D97706", edgecolor="#92400E", lw=0.4, alpha=0.55, zorder=1.6)
            hole = patches.Circle((c, y), radius=0.11, facecolor="#FFFFFF", edgecolor="none", zorder=1.7)
            ax.add_patch(pad)
            ax.add_patch(hole)

    for c in xs:
        lbl = f"{c:02d}"
        ax.text(c, 0.92, lbl, ha="center", va="center", fontsize=7.5, fontweight="bold", color="#065F46")
        ax.text(c, -17.92, lbl, ha="center", va="center", fontsize=7.5, fontweight="bold", color="#065F46")

    ax.text(-1.85, -8.5, "ЗАДНЯ ВІСЬ\n(260SC)", ha="right", va="center", fontsize=8.5, fontweight="bold", color="#334155")
    ax.text(26.85, -8.5, "ПЕРЕДНЯ ВІСЬ\n(Кермо F130)", ha="left", va="center", fontsize=8.5, fontweight="bold", color="#334155")


def add_mod_box(ax, c1, r1, c2, r2, title, fc="#EFF6FF", ec="#1D4ED8", tc="#1E3A8A", alpha=0.92, fs=8.0):
    y_top = -ROW_LETTERS.index(r1) + 0.38
    y_bot = -ROW_LETTERS.index(r2) - 0.38
    x_l = c1 - 0.38
    x_r = c2 + 0.38
    rect = patches.FancyBboxPatch(
        (x_l, y_bot), x_r - x_l, y_top - y_bot,
        boxstyle="round,pad=0.04,rounding_size=0.22",
        facecolor=fc, edgecolor=ec, linewidth=1.5, alpha=alpha, zorder=3,
    )
    ax.add_patch(rect)
    ax.text((x_l + x_r) / 2, (y_top + y_bot) / 2, title,
            ha="center", va="center", fontsize=fs, fontweight="bold", color=tc, zorder=3.5)


def add_cap_el(ax, c, r_plus, r_minus, label):
    yp = -ROW_LETTERS.index(r_plus)
    ym = -ROW_LETTERS.index(r_minus)
    yc = (yp + ym) / 2.0
    circ = patches.Circle((c, yc), radius=0.72, facecolor="#DBEAFE", edgecolor="#1E40AF", lw=1.4, zorder=3.2)
    ax.add_patch(circ)
    ax.text(c, yp - 0.05, "+", ha="center", va="center", fontsize=7.5, fontweight="bold", color="#DC2626", zorder=3.6)
    ax.text(c, ym + 0.05, "−", ha="center", va="center", fontsize=7.5, fontweight="bold", color="#1E3A8A", zorder=3.6)
    ax.text(c, yc, label, ha="center", va="center", fontsize=6.5, fontweight="bold", color="#0F172A", zorder=3.6)


def ext_callout(ax, target_c, target_r, text_x, text_y, text, color="#0F172A", ec="#475569", fc="#F8FAFC"):
    ty = -ROW_LETTERS.index(target_r) if isinstance(target_r, str) else target_r
    ax.annotate(
        text,
        xy=(target_c, ty),
        xytext=(text_x, text_y),
        ha="center", va="center",
        fontsize=7.6, fontweight="bold", color=color,
        bbox=dict(boxstyle="round,pad=0.28", fc=fc, ec=ec, lw=1.1),
        arrowprops=dict(arrowstyle="->", color=ec, lw=1.15, shrinkA=2, shrinkB=3),
        zorder=5,
    )


def draw_fr4_base_vert(ax):
    """Draw FR4 50 x 70 mm perfboard vertically: front wheels UP (row 24), rear axle DOWN (row 01), left A, right R."""
    pcb = patches.FancyBboxPatch(
        (-0.85, -0.45), 19.7, 25.9,
        boxstyle="round,pad=0.2,rounding_size=0.55",
        facecolor="#ECFDF5", edgecolor="#047857", linewidth=2.2, zorder=1,
    )
    ax.add_patch(pcb)

    for mx, my in [(-0.22, 0.18), (19.22, 0.18), (-0.22, 24.82), (19.22, 24.82)]:
        ring = patches.Circle((mx, my), radius=0.58, facecolor="#FDE68A", edgecolor="#B45309", lw=1.2, zorder=2)
        hole = patches.Circle((mx, my), radius=0.34, facecolor="#FFFFFF", edgecolor="#475569", lw=1.0, zorder=2.2)
        ax.add_patch(ring)
        ax.add_patch(hole)
        ax.text(mx, my, "M2.5", ha="center", va="center", fontsize=5.0, fontweight="bold", color="#334155", zorder=2.5)

    for r_idx, r_ch in enumerate(ROW_LETTERS):
        x = float(r_idx + 1)
        ax.text(x, 0.25, r_ch, ha="center", va="center", fontsize=7.5, fontweight="bold", color="#065F46")
        ax.text(x, 24.75, r_ch, ha="center", va="center", fontsize=7.5, fontweight="bold", color="#065F46")
        for c in range(1, 25):
            y = float(c)
            pad = patches.Circle((x, y), radius=0.23, facecolor="#D97706", edgecolor="#92400E", lw=0.4, alpha=0.55, zorder=1.6)
            hole = patches.Circle((x, y), radius=0.11, facecolor="#FFFFFF", edgecolor="none", zorder=1.7)
            ax.add_patch(pad)
            ax.add_patch(hole)

    for c in range(1, 25):
        lbl = f"{c:02d}"
        ax.text(0.18, float(c), lbl, ha="center", va="center", fontsize=7.2, fontweight="bold", color="#065F46")
        ax.text(18.82, float(c), lbl, ha="center", va="center", fontsize=7.2, fontweight="bold", color="#065F46")

    ax.text(9.5, 26.35, "▲  ПЕРЕДНІ КОЛЕСА / УПЕРЕД (Кермо F130)  ▲", ha="center", va="center", fontsize=9.2, fontweight="bold", color="#0F172A")
    ax.text(9.5, -1.35, "▼  ЗАДНЯ ВІСЬ (Тяга 260SC)  ▼", ha="center", va="center", fontsize=9.2, fontweight="bold", color="#334155")
    ax.text(-1.55, 23.2, "ЛІВИЙ\nБОРТ", ha="right", va="center", fontsize=8.2, fontweight="bold", color="#475569")
    ax.text(20.55, 23.2, "ПРАВИЙ БОРТ\n(тумблер і батарея)", ha="left", va="center", fontsize=8.2, fontweight="bold", color="#991B1B")


def add_mod_box_v(ax, c1, r1, c2, r2, title, fc="#EFF6FF", ec="#1D4ED8", tc="#1E3A8A", alpha=0.92, fs=7.5):
    x_l = (ROW_LETTERS.index(r1) + 1) - 0.38
    x_r = (ROW_LETTERS.index(r2) + 1) + 0.38
    y_bot = min(c1, c2) - 0.38
    y_top = max(c1, c2) + 0.38
    rect = patches.FancyBboxPatch(
        (x_l, y_bot), x_r - x_l, y_top - y_bot,
        boxstyle="round,pad=0.04,rounding_size=0.22",
        facecolor=fc, edgecolor=ec, linewidth=1.5, alpha=alpha, zorder=3,
    )
    ax.add_patch(rect)
    ax.text((x_l + x_r) / 2, (y_top + y_bot) / 2, title,
            ha="center", va="center", fontsize=fs, fontweight="bold", color=tc, zorder=3.5)


def add_cap_el_v(ax, c_plus, c_minus, r, label):
    x = float(ROW_LETTERS.index(r) + 1)
    yp = float(c_plus)
    ym = float(c_minus)
    yc = (yp + ym) / 2.0
    circ = patches.Circle((x, yc), radius=0.68, facecolor="#DBEAFE", edgecolor="#1E40AF", lw=1.4, zorder=3.2)
    ax.add_patch(circ)
    ax.text(x, yp - 0.05, "+", ha="center", va="center", fontsize=7.2, fontweight="bold", color="#DC2626", zorder=3.6)
    ax.text(x, ym + 0.05, "−", ha="center", va="center", fontsize=7.2, fontweight="bold", color="#1E3A8A", zorder=3.6)
    ax.text(x, yc, label, ha="center", va="center", fontsize=6.2, fontweight="bold", color="#0F172A", zorder=3.6)


def ext_callout_v(ax, target_c, target_r, text_x, text_y, text, color="#0F172A", ec="#475569", fc="#F8FAFC"):
    tx = float(ROW_LETTERS.index(target_r) + 1) if isinstance(target_r, str) else float(target_r)
    ax.annotate(
        text,
        xy=(tx, float(target_c)),
        xytext=(text_x, text_y),
        ha="center", va="center",
        fontsize=7.5, fontweight="bold", color=color,
        bbox=dict(boxstyle="round,pad=0.28", fc=fc, ec=ec, lw=1.1),
        arrowprops=dict(arrowstyle="->", color=ec, lw=1.15, shrinkA=2, shrinkB=3),
        zorder=5,
    )


def gen_floor1_layout():
    fig, ax = plt.subplots(figsize=(11.5, 12.2), dpi=300)
    draw_fr4_base_vert(ax)

    # Vertical Star GND bus along column L (02L..23L)
    x_gnd = float(ROW_LETTERS.index("L") + 1)
    ax.plot([x_gnd, x_gnd], [2, 23], color="#1D4ED8", lw=5.0, alpha=0.35, zorder=2.4)
    ax.plot([x_gnd, x_gnd], [2, 23], color="#1E40AF", lw=1.8, ls="-", zorder=2.6)

    # Right long edge (M..R): battery switch/wires -> J_BAT -> INA226 -> XP1
    add_mod_box_v(ax, 1, "P", 2, "R", "XS1\nJ_CHG", fc="#FEF3C7", ec="#D97706", tc="#92400E", fs=6.8)
    add_mod_box_v(ax, 3, "P", 5, "R", "J_BAT\n(+3,6 В)", fc="#FEE2E2", ec="#DC2626", tc="#991B1B", fs=7.0)
    add_mod_box_v(ax, 7, "N", 12, "Q", "U1: INA226\n(A0→VS: 0x41)\nШунт", fc="#EDE9FE", ec="#6D28D9", tc="#4C1D95", fs=7.4)
    add_mod_box_v(ax, 14, "R", 23, "R", "XP1\nJ_STACK\n(1×10)", fc="#FEF9C3", ec="#CA8A04", tc="#713F12", fs=6.8)
    add_mod_box_v(ax, 14, "N", 16, "P", "VD1+R1\n1N5819", fc="#FCE7F3", ec="#BE185D", tc="#831843", fs=6.6)
    add_mod_box_v(ax, 18, "N", 20, "P", "XS2\nJ_WPT", fc="#DCFCE7", ec="#15803D", tc="#14532D", fs=6.8)

    # Rear axle center: Traction motor M1 + U2 MX1508 #1 + C1
    add_mod_box_v(ax, 1, "G", 3, "I", "M1 (260SC)\nЗадній хід", fc="#F1F5F9", ec="#475569", tc="#0F172A", fs=6.6)
    add_cap_el_v(ax, 2, 3, "K", "C1")
    add_mod_box_v(ax, 4, "F", 9, "K", "U2: MX1508 #1\nТяга 260SC\n(2× канали, 3 А)", fc="#FFEDD5", ec="#C2410C", tc="#7C2D12", fs=7.2)

    # Middle of chassis (lengthwise & crosswise): Steering motor M2 + U3 MX1508 #2
    add_mod_box_v(ax, 11, "H", 13, "J", "M2 (F130)\nКермо", fc="#F1F5F9", ec="#475569", tc="#0F172A", fs=6.8)
    add_mod_box_v(ax, 15, "G", 20, "K", "U3: MX1508 #2\nКермо F130\n(1 канал)", fc="#FFEDD5", ec="#C2410C", tc="#7C2D12", fs=7.2)

    # Left long edge (A..E): MT3608 #1 (Logic 5V) and MT3608 #2 (Cam 5V) + caps + XS3
    add_cap_el_v(ax, 4, 5, "A", "C4")
    add_mod_box_v(ax, 6, "A", 11, "D", "U4: MT3608 #1\n+5,00 В\nЛОГІКА", fc="#DBEAFE", ec="#1D4ED8", tc="#1E3A8A", fs=7.2)
    add_cap_el_v(ax, 12, 13, "A", "C5")

    add_cap_el_v(ax, 14, 15, "A", "C6")
    add_mod_box_v(ax, 16, "A", 20, "D", "U5: MT3608 #2\n+5,00 В\nКАМЕРА", fc="#E0E7FF", ec="#4338CA", tc="#312E81", fs=7.2)
    add_cap_el_v(ax, 21, 22, "A", "C7")
    add_mod_box_v(ax, 21, "F", 23, "I", "XS3\nCAM 5V", fc="#FEE2E2", ec="#DC2626", tc="#991B1B", fs=6.8)

    # External callouts
    ext_callout_v(ax, 4, "R", 25.0, 4.0, "J_BAT (03P–05R):\nввід дротів батареї\nі тумблера з правого краю", ec="#DC2626", fc="#FEF2F2")
    ext_callout_v(ax, 9.5, "Q", 25.2, 9.5, "U1 INA226 (07N–12Q):\nна правому довгому краю;\nзапаяти A0→VS (0x41)", ec="#6D28D9", fc="#F5F3FF")
    ext_callout_v(ax, 18.5, "R", 25.0, 18.5, "XP1 J_STACK (14R–23R):\nміжповерховий роз'єм 1×10\nна Плату № 2", ec="#CA8A04", fc="#FEFCE8")
    ext_callout_v(ax, 2, "H", 9.5, -3.5, "M1 (01G–03I): вихід дротів заднього\nдвигуна 260SC по центру біля задньої осі", ec="#475569", fc="#F8FAFC")
    ext_callout_v(ax, 12, "I", -6.2, 12.5, "M2 (11H–13J): вихід пари дротів\nповоротного двигуна F130\nпосередині шасі (вздовж і поперек)", ec="#475569", fc="#F8FAFC")
    ext_callout_v(ax, 8.5, "A", -6.2, 5.5, "U4 MT3608 #1 (+5,00 В)\n+ буфери C4, C5 (470 мкФ)", ec="#1D4ED8", fc="#EFF6FF")
    ext_callout_v(ax, 18, "A", -6.2, 18.5, "U5 MT3608 #2 (+5,00 В)\n+ XS3 CAM 5V", ec="#4338CA", fc="#EEF2FF")
    ext_callout_v(ax, 23, "L", 16.5, 28.4, "Шина Star GND (02L–23L): суцільна мідна жила 22 AWG", ec="#1E40AF", fc="#EFF6FF")

    ax.set_xlim(-11.2, 30.8)
    ax.set_ylim(-5.2, 29.5)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.4)
    out = IMG_DIR / "cada-floor1-layout.png"
    fig.savefig(out, dpi=300, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


def gen_floor2_layout():
    fig, ax = plt.subplots(figsize=(14.0, 8.8), dpi=300)
    draw_fr4_base(ax)

    add_mod_box(ax, 2, "A", 6, "B", "J_VL_REAR\n(5p ToF #2)", fc="#F1F5F9", ec="#475569", tc="#0F172A", fs=7.0)
    add_mod_box(ax, 8, "A", 12, "C", "U11: HW-127\nКомпас", fc="#ECFDF5", ec="#059669", tc="#064E3B", fs=7.4)
    add_mod_box(ax, 14, "A", 18, "C", "U12: APDS-9960\nЖести / Світло", fc="#EDE9FE", ec="#7C3AED", tc="#4C1D95", fs=7.2)
    add_mod_box(ax, 20, "A", 24, "B", "J_VL_FRONT\n(5p ToF #1)", fc="#F1F5F9", ec="#475569", tc="#0F172A", fs=7.0)

    add_mod_box(ax, 2, "D", 5, "E", "J_HALL\n(SS41F)", fc="#FEF3C7", ec="#D97706", tc="#92400E", fs=7.0)
    add_mod_box(ax, 8, "D", 12, "E", "U10: LSM6DS3\n6-осьовий IMU", fc="#E0F2FE", ec="#0284C7", tc="#0C4A6E", fs=7.2)
    add_mod_box(ax, 14, "D", 18, "E", "U7: GY-MAX4466\nМікрофон ADC1", fc="#FCE7F3", ec="#DB2777", tc="#831843", fs=7.0)
    add_mod_box(ax, 20, "D", 23, "E", "J_CAM_UART\n(2×330 Ом)", fc="#FFEDD5", ec="#EA580C", tc="#7C2D12", fs=7.0)

    esp_body = patches.FancyBboxPatch(
        (7.4, -15.45), 15.2, 10.9,
        boxstyle="round,pad=0.05,rounding_size=0.25",
        facecolor="#1E293B", edgecolor="#0F172A", lw=1.8, alpha=0.88, zorder=3.0,
    )
    ax.add_patch(esp_body)
    ant_box = patches.FancyBboxPatch(
        (22.6, -13.8), 2.55, 7.6,
        boxstyle="round,pad=0.03,rounding_size=0.15",
        facecolor="#334155", edgecolor="#F59E0B", lw=1.5, zorder=3.1,
    )
    ax.add_patch(ant_box)
    ax.text(23.88, -10.0, "PCB\nANT\n2,4 ГГц", ha="center", va="center", fontsize=6.8, fontweight="bold", color="#FDE68A", zorder=3.5)

    usbc = patches.Rectangle((6.55, -11.6), 1.1, 3.2, facecolor="#CBD5E1", edgecolor="#475569", lw=1.2, zorder=3.3)
    ax.add_patch(usbc)
    ax.text(7.1, -10.0, "USB\nC", ha="center", va="center", fontsize=6.2, fontweight="bold", color="#0F172A", zorder=3.6)

    add_mod_box(ax, 8, "F", 22, "F", "Сокет PBS-1x15: ЛІВИЙ РЯД L15 (VIN, 08F) … L1 (EN, 22F)", fc="#FEE2E2", ec="#DC2626", tc="#991B1B", fs=7.0)
    add_mod_box(ax, 8, "P", 22, "P", "Сокет PBS-1x15: ПРАВИЙ РЯД R15 (3V3, 08P) … R1 (D23, 22P)", fc="#DBEAFE", ec="#1D4ED8", tc="#1E3A8A", fs=7.0)
    ax.text(15.0, -10.0, "U6: ESP32-DOWD-V3 (30 pin, CH340)\nПоворот 90° за год. стрілкою: крок між F та P = 10 × 2,54 = 25,4 мм",
            ha="center", va="center", fontsize=8.0, fontweight="bold", color="#F8FAFC", zorder=3.5)

    add_mod_box(ax, 5, "F", 6, "G", "JP1\nVIN", fc="#FEF08A", ec="#CA8A04", tc="#713F12", fs=6.8)

    add_mod_box(ax, 2, "Q", 5, "Q", "J_RCWL (3p)", fc="#F1F5F9", ec="#475569", tc="#0F172A", fs=6.6)
    add_mod_box(ax, 6, "Q", 8, "Q", "C8+C9 3V3", fc="#DBEAFE", ec="#1E40AF", tc="#1E3A8A", fs=6.4)
    add_mod_box(ax, 19, "Q", 23, "Q", "J_HDC1080 (4p)", fc="#F1F5F9", ec="#475569", tc="#0F172A", fs=6.6)
    add_mod_box(ax, 9, "R", 18, "R", "XP1: J_STACK (1×10 pin: 09R..18R)", fc="#FEF9C3", ec="#CA8A04", tc="#713F12", fs=7.4)

    ext_callout(ax, 4.6, -5.5, -5.2, -6.5, "JP1 JP_VIN (05F–06G):\nзнімати перемичку перед\nпідключенням USB-C до ПК!", ec="#CA8A04", fc="#FEFCE8")
    ext_callout(ax, 13.0, "F", 13.0, 2.7, "Рядок F (08F–22F): Лівий борт L15..L1\n(08F=VIN, 09F=GND, 13F..16F=ШІМ, 21F=VP/ADC1)", ec="#DC2626", fc="#FEF2F2")
    ext_callout(ax, 24.8, -10.0, 30.8, -4.0, "Зона під антеною (23G–24O):\nзалишити чистою від мідних\nшин, перемичок і дротів", ec="#D97706", fc="#FFFBEB")
    ext_callout(ax, 22.35, "P", 30.8, -13.5, "Рядок P (08P–22P): Правий борт\n(08P=3V3, 09P=GND, 18P=SDA, 21P=SCL)", ec="#1D4ED8", fc="#EFF6FF")
    ext_callout(ax, 13.5, "R", 13.5, -20.3, "XP1 J_STACK (09R–18R): збігається по вертикалі\nз відповідною колодкою на Платі № 1", ec="#CA8A04", fc="#FEFCE8")

    ax.set_xlim(-9.2, 35.2)
    ax.set_ylim(-21.8, 4.2)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.4)
    out = IMG_DIR / "cada-floor2-layout.png"
    fig.savefig(out, dpi=300, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


if __name__ == "__main__":
    build_cadacar_lib()
    gen_floor1_schematic()
    gen_floor2_schematic()
    gen_stock_chassis_schematic()
    gen_poc_bench_schematic()
    gen_floor1_layout()
    gen_floor2_layout()
    print("All 4 CaDA Car engineering figures generated and ERC-verified!")
