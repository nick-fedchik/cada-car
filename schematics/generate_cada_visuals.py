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
        "ESP32_PoC_Bench", "U", 38.10, 45.72,
        [
            ("1", "USB_5V (вхід)", "power_in", "L", 15.24),
            ("2", "3V3 (вихід)", "power_out", "L", 7.62),
            ("3", "GND", "power_in", "L", -17.78),
            ("4", "D21 (SDA)", "bidirectional", "L", -2.54),
            ("5", "D22 (SCL)", "output", "L", -7.62),
            ("6", "D25 (IN1)", "output", "R", 12.70),
            ("7", "D26 (IN2)", "output", "R", 7.62),
            ("8", "D27 (IN3)", "output", "R", -2.54),
            ("9", "D33 (IN4)", "output", "R", -7.62),
        ],
    ))
    symbols.append(make_box_symbol(
        "ESP32_PoC_Auto", "U", 40.64, 50.80,
        [
            ("1", "VIN (5V)", "power_in", "L", 17.78),
            ("2", "D34 (INA_ALE)", "input", "L", -2.54),
            ("3", "GND", "power_in", "L", -17.78),
            ("4", "3V3 (вихід)", "power_out", "R", 17.78),
            ("5", "D22 (SCL)", "output", "R", 10.16),
            ("6", "D21 (SDA)", "bidirectional", "R", 5.08),
            ("7", "D25 (DRV1)", "output", "R", -5.08),
            ("8", "D26 (DRV2)", "output", "R", -10.16),
            ("9", "D27 (STR3)", "output", "R", -15.24),
            ("10", "D33 (STR4)", "output", "R", -20.32),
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
# 2c. KiCad 10 Schematic — Stage PoC-1 Bench (USB-C ESP32 + MX1508 + INA226)
# ==============================================================================
def gen_poc_bench_schematic():
    sch = KiCadSchematic("cada-poc-bench-schematic", paper="A3")

    # Battery GB1 (3S Ni-MH 400/600 mAh) & bottom switch SA1
    sch.add_symbol("Device:Battery", "GB1", "3S Ni-MH 3,6 В (400/600 мА·год)", 43.18, 96.52, angle=0,
                   ref_offset=(-3.81, -2.54, 0), val_offset=(-3.81, 2.54, 0), justify="right")
    sch.add_wire(43.18, 101.60, 43.18, 114.30)
    sch.add_power("GND", 43.18, 114.30)
    sch.add_pwr_flag(43.18, 114.30)

    sch.add_wire(43.18, 91.44, 43.18, 78.74)
    sch.add_wire(43.18, 78.74, 63.50, 78.74)
    sch.add_symbol("Switch:SW_SPDT", "SA1", "Тумблер SPDT", 68.58, 78.74, angle=0,
                   ref_offset=(0, -8.255, 0), val_offset=(0, -5.715, 0), justify="center")
    sch.add_no_connect(73.66, 81.28)

    # INA226 at (132.08, 83.82): L pins at x=116.84, R pins at x=147.32
    # L: IN+ (76.20), VBUS (81.28), VCC (86.36), GND (91.44)
    # R: IN- (76.20), SDA (81.28), SCL (86.36), ALE (91.44)
    sch.add_symbol("CadaCar:INA226_0x41", "U1", "CJMCU-226 (INA226, 0x40/0x41)", 132.08, 83.82, angle=0,
                   ref_offset=(0, -13.97, 0), val_offset=(0, 13.97, 0), justify="center")
    sch.add_wire(73.66, 76.20, 116.84, 76.20)
    sch.add_junction(104.14, 76.20)
    sch.add_pwr_flag(104.14, 76.20)
    sch.add_wire(104.14, 76.20, 104.14, 81.28)
    sch.add_wire(104.14, 81.28, 116.84, 81.28)
    sch.add_text("червоний + → IN+ (синій клемник)", 80.01, 72.39, size=1.143)

    sch.add_wire(116.84, 86.36, 106.68, 86.36)
    sch.add_power("+3V3", 106.68, 86.36)
    sch.add_wire(116.84, 91.44, 109.22, 91.44)
    sch.add_wire(109.22, 91.44, 109.22, 101.60)
    sch.add_power("GND", 109.22, 101.60)

    sch.add_wire(147.32, 76.20, 177.80, 76.20)
    sch.add_junction(162.56, 76.20)
    sch.add_symbol("Connector:TestPoint", "TP1", "TP1 (V_SYS)", 162.56, 76.20, angle=0,
                   ref_offset=(0, -5.08, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)
    sch.add_label("V_SYS", 177.80, 76.20, angle=0)

    sch.add_wire(147.32, 81.28, 165.10, 81.28)
    sch.add_label("I2C_SDA", 165.10, 81.28, angle=0)
    sch.add_wire(147.32, 86.36, 165.10, 86.36)
    sch.add_label("I2C_SCL", 165.10, 86.36, angle=0)
    sch.add_no_connect(147.32, 91.44)

    # USB-C 5V input connector XS1 at (60.96, 142.24) -> R pins at x=72.39, y=139.70 / 144.78
    sch.add_symbol("CadaCar:Conn_2Pin_R", "XS1", "USB-C 5 В (від ПК)", 60.96, 142.24, angle=0,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(72.39, 139.70, 97.79, 139.70)
    sch.add_junction(83.82, 139.70)
    sch.add_pwr_flag(83.82, 139.70)
    sch.add_wire(72.39, 144.78, 78.74, 144.78)
    sch.add_wire(78.74, 144.78, 78.74, 149.86)
    sch.add_power("GND", 78.74, 149.86)

    # ESP32 PoC Bench at (119.38, 154.94): L pins at x=97.79, R pins at x=140.97
    # L: USB_5V(139.70), 3V3(147.32), D21/SDA(157.48), D22/SCL(162.56), GND(172.72)
    # R: D25/IN1(142.24), D26/IN2(147.32), D27/IN3(157.48), D33/IN4(162.56)
    sch.add_symbol("CadaCar:ESP32_PoC_Bench", "U2", "ESP32 (Terminal Adapter 30Pin)", 119.38, 154.94, angle=0,
                   ref_offset=(0, -25.40, 0), val_offset=(0, 25.40, 0), justify="center")

    sch.add_wire(97.79, 147.32, 86.36, 147.32)
    sch.add_power("+3V3", 86.36, 147.32)

    sch.add_wire(97.79, 157.48, 81.28, 157.48)
    sch.add_label("I2C_SDA", 81.28, 157.48, angle=180)
    sch.add_wire(97.79, 162.56, 81.28, 162.56)
    sch.add_label("I2C_SCL", 81.28, 162.56, angle=180)

    sch.add_wire(97.79, 172.72, 88.90, 172.72)
    sch.add_wire(88.90, 172.72, 88.90, 177.80)
    sch.add_power("GND", 88.90, 177.80)

    # MX1508 at (226.06, 152.40): L pins at x=208.28, R pins at x=243.84
    # L: +(139.70), IN1(147.32), IN2(152.40), IN3(157.48), IN4(162.56), -(167.64)
    # R: A1(142.24), A2(147.32), B1(157.48), B2(162.56)
    sch.add_symbol("CadaCar:MX1508_PoC_Bench", "U3", "MX1508 (2 канали)", 226.06, 152.40, angle=0,
                   ref_offset=(0, -20.32, 0), val_offset=(0, 20.32, 0), justify="center")

    sch.add_wire(208.28, 139.70, 190.50, 139.70)
    sch.add_junction(195.58, 139.70)
    sch.add_pwr_flag(195.58, 139.70)
    sch.add_label("V_SYS", 190.50, 139.70, angle=180)
    sch.add_wire(208.28, 167.64, 198.12, 167.64)
    sch.add_wire(198.12, 167.64, 198.12, 175.26)
    sch.add_power("GND", 198.12, 175.26)

    # Control wires ESP32 -> MX1508
    sch.add_wire(140.97, 142.24, 175.26, 142.24)
    sch.add_wire(175.26, 142.24, 175.26, 147.32)
    sch.add_wire(175.26, 147.32, 208.28, 147.32)
    sch.add_text("ліловий", 147.32, 139.19, size=1.27)

    sch.add_wire(140.97, 147.32, 170.18, 147.32)
    sch.add_wire(170.18, 147.32, 170.18, 152.40)
    sch.add_wire(170.18, 152.40, 208.28, 152.40)
    sch.add_text("помаранчевий", 147.32, 144.27, size=1.27)

    sch.add_wire(140.97, 157.48, 208.28, 157.48)
    sch.add_text("сірий", 147.32, 154.43, size=1.27)

    sch.add_wire(140.97, 162.56, 208.28, 162.56)
    sch.add_text("білий", 147.32, 159.51, size=1.27)

    # Traction Motor M1 at (294.64, 134.62): pins 129.54 and 142.24; stock cap C1 (100 nF)
    sch.add_wire(243.84, 142.24, 256.54, 142.24)
    sch.add_wire(256.54, 142.24, 256.54, 129.54)
    sch.add_wire(256.54, 129.54, 294.64, 129.54)
    sch.add_wire(243.84, 147.32, 261.62, 147.32)
    sch.add_wire(261.62, 147.32, 261.62, 142.24)
    sch.add_wire(261.62, 142.24, 294.64, 142.24)
    sch.add_junction(274.32, 129.54)
    sch.add_junction(274.32, 142.24)
    sch.add_wire(274.32, 129.54, 274.32, 132.08)
    sch.add_symbol("Device:C", "C1", "100 нФ (104)", 274.32, 135.89, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(274.32, 139.70, 274.32, 142.24)
    sch.add_text("черв. (+)", 259.08, 126.49, size=1.143)
    sch.add_text("чорн. (−)", 262.89, 143.20, size=1.143)
    sch.add_symbol("Motor:Motor_DC", "M1", "260SC (Тяга)", 294.64, 134.62, angle=0,
                   ref_offset=(5.08, -2.54, 0), val_offset=(5.08, 2.54, 0), justify="left")

    # Steering Motor M2 at (294.64, 165.10): pins 160.02 and 172.72; stock cap C2 (100 nF)
    sch.add_wire(243.84, 157.48, 261.62, 157.48)
    sch.add_wire(261.62, 157.48, 261.62, 160.02)
    sch.add_wire(261.62, 160.02, 294.64, 160.02)
    sch.add_wire(243.84, 162.56, 256.54, 162.56)
    sch.add_wire(256.54, 162.56, 256.54, 172.72)
    sch.add_wire(256.54, 172.72, 294.64, 172.72)
    sch.add_junction(274.32, 160.02)
    sch.add_junction(274.32, 172.72)
    sch.add_wire(274.32, 160.02, 274.32, 162.56)
    sch.add_symbol("Device:C", "C2", "100 нФ (104)", 274.32, 166.37, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(274.32, 170.18, 274.32, 172.72)
    sch.add_text("жовт. (MR)", 262.89, 156.97, size=1.143)
    sch.add_text("біл. (ML)", 259.08, 173.68, size=1.143)
    sch.add_symbol("Motor:Motor_DC", "M2", "F130 (Кермо)", 294.64, 165.10, angle=0,
                   ref_offset=(5.08, -2.54, 0), val_offset=(5.08, 2.54, 0), justify="left")

    sch.export_and_verify("poc-bench", "cada-poc-bench-schematic")


# ==============================================================================
# 2d. KiCad 10 Schematic — Stage PoC-2 Autonomous Rover (MT3608 + JP_VIN + OLED)
# ==============================================================================
def gen_poc_autonomous_schematic():
    sch = KiCadSchematic("cada-poc-autonomous-schematic", paper="A3")

    # 1. Battery GB1, Switch SA1, Cable Charge Port XS1 (OFF position)
    sch.add_symbol("Device:Battery", "GB1", "3S Ni-MH 3,6 В", 38.10, 96.52, angle=0,
                   ref_offset=(-3.81, -2.54, 0), val_offset=(-3.81, 2.54, 0), justify="right")
    sch.add_wire(38.10, 101.60, 38.10, 111.76)
    sch.add_power("GND", 38.10, 111.76)
    sch.add_pwr_flag(38.10, 111.76)

    sch.add_wire(38.10, 91.44, 38.10, 78.74)
    sch.add_wire(38.10, 78.74, 53.34, 78.74)
    sch.add_symbol("Switch:SW_SPDT", "SA1", "Тумблер SPDT", 58.42, 78.74, angle=0,
                   ref_offset=(0, -8.255, 0), val_offset=(0, -5.715, 0), justify="center")

    sch.add_symbol("CadaCar:Conn_2Pin_R", "XS1", "J_CHG (заряд OFF)", 53.34, 124.46, angle=0,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(63.50, 81.28, 71.12, 81.28)
    sch.add_wire(71.12, 81.28, 71.12, 121.92)
    sch.add_wire(71.12, 121.92, 64.77, 121.92)
    sch.add_wire(64.77, 127.00, 71.12, 127.00)
    sch.add_wire(71.12, 127.00, 71.12, 134.62)
    sch.add_power("GND", 71.12, 134.62)

    # 2. U1: INA226 (0x41, A0->VS) at (104.14, 83.82): L at 88.90, R at 119.38
    sch.add_symbol("CadaCar:INA226_0x41", "U1", "INA226 (0x41, A0→VS)", 104.14, 83.82, angle=0,
                   ref_offset=(0, -13.97, 0), val_offset=(0, 13.97, 0), justify="center")
    sch.add_wire(63.50, 76.20, 88.90, 76.20)
    sch.add_junction(81.28, 76.20)
    sch.add_pwr_flag(81.28, 76.20)
    sch.add_wire(81.28, 76.20, 81.28, 81.28)
    sch.add_wire(81.28, 81.28, 88.90, 81.28)

    sch.add_wire(88.90, 86.36, 78.74, 86.36)
    sch.add_power("+3V3", 78.74, 86.36)
    sch.add_wire(88.90, 91.44, 81.28, 91.44)
    sch.add_wire(81.28, 91.44, 81.28, 101.60)
    sch.add_power("GND", 81.28, 101.60)

    for yp, lbl in [(81.28, "I2C_SDA"), (86.36, "I2C_SCL"), (91.44, "INA_ALERT")]:
        sch.add_wire(119.38, yp, 129.54, yp)
        sch.add_label(lbl, 129.54, yp, angle=0)

    sch.add_wire(119.38, 76.20, 152.40, 76.20)
    sch.add_junction(142.24, 76.20)
    sch.add_pwr_flag(142.24, 76.20)
    sch.add_symbol("Connector:TestPoint", "TP1", "TP1 (V_SYS)", 134.62, 76.20, angle=0,
                   ref_offset=(0, -5.08, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)
    sch.add_junction(134.62, 76.20)
    sch.add_label("V_SYS", 152.40, 76.20, angle=0)

    # 3. U4: MT3608 Boost (3.6 V -> 5.00 V) + C1, C2 (470 uF Low ESR) + JP1 (JP_VIN)
    # MT3608 at (88.90, 167.64): L at 74.93 (163.83, 171.45), R at 102.87 (163.83, 171.45)
    sch.add_wire(45.72, 163.83, 74.93, 163.83)
    sch.add_label("V_SYS", 45.72, 163.83, angle=180)
    sch.add_junction(58.42, 163.83)
    sch.add_wire(58.42, 163.83, 58.42, 167.64)
    sch.add_symbol("Device:C_Polarized", "C1", "470 мкФ", 58.42, 171.45, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(58.42, 175.26, 58.42, 180.34)
    sch.add_power("GND", 58.42, 180.34)

    sch.add_symbol("CadaCar:MT3608_Boost", "U4", "MT3608 (5,00 В)", 88.90, 167.64, angle=0,
                   ref_offset=(0, -10.16, 0), val_offset=(0, 10.16, 0), justify="center")
    sch.add_wire(74.93, 171.45, 69.85, 171.45)
    sch.add_wire(69.85, 171.45, 69.85, 180.34)
    sch.add_power("GND", 69.85, 180.34)
    sch.add_wire(102.87, 171.45, 107.95, 171.45)
    sch.add_wire(107.95, 171.45, 107.95, 180.34)
    sch.add_power("GND", 107.95, 180.34)

    sch.add_wire(102.87, 163.83, 139.70, 163.83)
    sch.add_junction(121.92, 163.83)
    sch.add_wire(121.92, 163.83, 121.92, 167.64)
    sch.add_symbol("Device:C_Polarized", "C2", "470 мкФ", 121.92, 171.45, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(121.92, 175.26, 121.92, 180.34)
    sch.add_power("GND", 121.92, 180.34)

    sch.add_junction(129.54, 163.83)
    sch.add_symbol("Connector:TestPoint", "TP2", "TP2 (+5V)", 129.54, 163.83, angle=0,
                   ref_offset=(0, -5.08, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)

    # JP1 (JP_VIN) at (144.78, 163.83): pins at 139.70 and 149.86
    sch.add_symbol("Jumper:Jumper_2_Bridged", "JP1", "JP_VIN", 144.78, 163.83, angle=0,
                   ref_offset=(0, -6.35, 0), val_offset=(0, -3.81, 0), justify="center")
    sch.add_wire(149.86, 163.83, 160.02, 163.83)
    sch.add_junction(154.94, 163.83)
    sch.add_pwr_flag(154.94, 163.83)

    # 4. U2: ESP32_PoC_Auto at (182.88, 181.61): L at 160.02, R at 205.74
    # L: VIN(163.83), D34(184.15), GND(199.39)
    # R: 3V3(163.83), SCL(171.45), SDA(176.53), D25(186.69), D26(191.77), D27(196.85), D33(201.93)
    sch.add_symbol("CadaCar:ESP32_PoC_Auto", "U2", "ESP32 (30-pin, SoftAP Wi-Fi)", 182.88, 181.61, angle=0,
                   ref_offset=(0, -27.94, 0), val_offset=(0, 27.94, 0), justify="center")

    # D34 + upright external pull-up R1 = 10 kOhm to +3V3
    sch.add_wire(160.02, 184.15, 140.97, 184.15)
    sch.add_label("INA_ALERT", 140.97, 184.15, angle=180)
    sch.add_junction(151.13, 184.15)
    sch.add_wire(151.13, 184.15, 151.13, 181.61)
    sch.add_symbol("Device:R", "R1", "10 кОм", 151.13, 177.80, angle=0,
                   ref_offset=(-2.286, -1.27, 0), val_offset=(-2.286, 1.27, 0), justify="right")
    sch.add_wire(151.13, 173.99, 151.13, 171.45)
    sch.add_power("+3V3", 151.13, 171.45, angle=0)

    sch.add_wire(160.02, 199.39, 152.40, 199.39)
    sch.add_wire(152.40, 199.39, 152.40, 205.74)
    sch.add_power("GND", 152.40, 205.74)

    # +3V3 rail with C4 (10 uF) + C5 (100 nF)
    sch.add_wire(205.74, 163.83, 213.36, 163.83)
    sch.add_wire(213.36, 163.83, 213.36, 134.62)
    sch.add_wire(213.36, 134.62, 248.92, 134.62)
    sch.add_junction(220.98, 134.62)
    sch.add_symbol("Connector:TestPoint", "TP3", "TP3 (+3V3)", 220.98, 134.62, angle=0,
                   ref_offset=(0, -5.08, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)
    sch.add_junction(228.60, 134.62)
    sch.add_wire(228.60, 134.62, 228.60, 139.70)
    sch.add_symbol("Device:C_Polarized", "C4", "10 мкФ", 228.60, 143.51, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(228.60, 147.32, 228.60, 152.40)
    sch.add_power("GND", 228.60, 152.40)

    sch.add_junction(241.30, 134.62)
    sch.add_wire(241.30, 134.62, 241.30, 139.70)
    sch.add_symbol("Device:C", "C5", "100 нФ", 241.30, 143.51, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(241.30, 147.32, 241.30, 152.40)
    sch.add_power("GND", 241.30, 152.40)
    sch.add_power("+3V3", 248.92, 134.62)

    sch.add_wire(205.74, 171.45, 220.98, 171.45)
    sch.add_label("I2C_SCL", 220.98, 171.45, angle=0)
    sch.add_wire(205.74, 176.53, 220.98, 176.53)
    sch.add_label("I2C_SDA", 220.98, 176.53, angle=0)

    # 5. U5: OLED 0.96" SSD1306 (0x3C) at (228.60, 83.82): L pins at x=214.63
    # L: VCC(80.01), SCL(82.55), SDA(85.09), GND(87.63)
    sch.add_symbol("CadaCar:I2C_Sensor_4P", "U5", "OLED SSD1306 (0x3C)", 228.60, 83.82, angle=0,
                   ref_offset=(0, -8.89, 0), val_offset=(0, 8.89, 0), justify="center")
    sch.add_wire(214.63, 80.01, 203.20, 80.01)
    sch.add_power("+3V3", 203.20, 80.01)
    sch.add_wire(214.63, 82.55, 198.12, 82.55)
    sch.add_label("I2C_SCL", 198.12, 82.55, angle=180)
    sch.add_wire(214.63, 85.09, 198.12, 85.09)
    sch.add_label("I2C_SDA", 198.12, 85.09, angle=180)
    sch.add_wire(214.63, 87.63, 205.74, 87.63)
    sch.add_wire(205.74, 87.63, 205.74, 93.98)
    sch.add_power("GND", 205.74, 93.98)

    # 6. U3: MX1508 at (294.64, 191.77): L pins at x=276.86, R pins at x=312.42
    # L: +(179.07), IN1(186.69), IN2(191.77), IN3(196.85), IN4(201.93), -(207.01)
    # R: A1(181.61), A2(186.69), B1(196.85), B2(201.93)
    sch.add_symbol("CadaCar:MX1508_PoC_Bench", "U3", "MX1508 (2 канали)", 294.64, 191.77, angle=0,
                   ref_offset=(0, -20.32, 0), val_offset=(0, 20.32, 0), justify="center")

    sch.add_wire(248.92, 179.07, 276.86, 179.07)
    sch.add_label("V_SYS", 248.92, 179.07, angle=180)
    sch.add_junction(259.08, 179.07)
    sch.add_wire(259.08, 179.07, 259.08, 152.40)
    sch.add_wire(259.08, 152.40, 266.70, 152.40)
    sch.add_wire(266.70, 152.40, 266.70, 154.94)
    sch.add_symbol("Device:C_Polarized", "C3", "470 мкФ", 266.70, 158.75, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(266.70, 162.56, 266.70, 165.10)
    sch.add_power("GND", 266.70, 165.10)

    sch.add_wire(276.86, 207.01, 269.24, 207.01)
    sch.add_wire(269.24, 207.01, 269.24, 213.36)
    sch.add_power("GND", 269.24, 213.36)

    # Direct PWM lines from U2 (205.74) to U3 (276.86) — exact horizontal alignment!
    for yp, clr_txt in [
        (186.69, "DRV_IN1 (ліловий)"),
        (191.77, "DRV_IN2 (помаранч.)"),
        (196.85, "STR_IN3 (сірий)"),
        (201.93, "STR_IN4 (білий)"),
    ]:
        sch.add_wire(205.74, yp, 276.86, yp)
        sch.add_text(clr_txt, 213.36, yp - 3.05, size=1.143)

    # M1 (260SC) at (360.68, 174.00 -> grid 173.99: pins 168.91 and 181.61)
    sch.add_wire(312.42, 181.61, 325.12, 181.61)
    sch.add_wire(325.12, 181.61, 325.12, 168.91)
    sch.add_wire(325.12, 168.91, 360.68, 168.91)
    sch.add_wire(312.42, 186.69, 330.20, 186.69)
    sch.add_wire(330.20, 186.69, 330.20, 181.61)
    sch.add_wire(330.20, 181.61, 360.68, 181.61)
    sch.add_junction(340.36, 168.91)
    sch.add_junction(340.36, 181.61)
    sch.add_wire(340.36, 168.91, 340.36, 171.45)
    sch.add_symbol("Device:C", "C6", "100 нФ", 340.36, 175.26, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(340.36, 179.07, 340.36, 181.61)
    sch.add_symbol("Motor:Motor_DC", "M1", "260SC (Тяга)", 360.68, 173.99, angle=0,
                   ref_offset=(5.08, -2.54, 0), val_offset=(5.08, 2.54, 0), justify="left")

    # M2 (F130) at (360.68, 204.47: pins 199.39 and 212.09)
    sch.add_wire(312.42, 196.85, 330.20, 196.85)
    sch.add_wire(330.20, 196.85, 330.20, 199.39)
    sch.add_wire(330.20, 199.39, 360.68, 199.39)
    sch.add_wire(312.42, 201.93, 325.12, 201.93)
    sch.add_wire(325.12, 201.93, 325.12, 212.09)
    sch.add_wire(325.12, 212.09, 360.68, 212.09)
    sch.add_junction(340.36, 199.39)
    sch.add_junction(340.36, 212.09)
    sch.add_wire(340.36, 199.39, 340.36, 201.93)
    sch.add_symbol("Device:C", "C7", "100 нФ", 340.36, 205.74, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(340.36, 209.55, 340.36, 212.09)
    sch.add_symbol("Motor:Motor_DC", "M2", "F130 (Кермо)", 360.68, 204.47, angle=0,
                   ref_offset=(5.08, -2.54, 0), val_offset=(5.08, 2.54, 0), justify="left")

    sch.export_and_verify("poc-autonomous", "cada-poc-autonomous-schematic")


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


def gen_poc_bench_wiring():
    """Generate 300-DPI point-to-point bench wiring diagram for Stage PoC-1 (Terminal Adapter + INA226 + MX1508)."""
    fig, ax = plt.subplots(figsize=(16.4, 10.2), dpi=300)
    ax.set_xlim(0, 108)
    ax.set_ylim(2, 65)
    ax.set_aspect("equal")
    ax.axis("off")

    def box(x, y, w, h, fc, ec, lw=1.8, r=0.8, z=2):
        p = patches.FancyBboxPatch(
            (x, y), w, h,
            boxstyle=f"round,pad=0.05,rounding_size={r}",
            facecolor=fc, edgecolor=ec, linewidth=lw, zorder=z,
        )
        ax.add_patch(p)

    def pin_dot(x, y, lbl="", side="R", fc="#FDE68A", ec="#92400E", tc="#0F172A", fs=7.4, r=0.52, z=6):
        c = patches.Circle((x, y), radius=r, facecolor=fc, edgecolor=ec, lw=1.1, zorder=z)
        ax.add_patch(c)
        if lbl:
            if side == "R":
                ax.text(x + 0.85, y, lbl, ha="left", va="center", fontsize=fs, fontweight="bold", color=tc, zorder=z + 1)
            elif side == "L":
                ax.text(x - 0.85, y, lbl, ha="right", va="center", fontsize=fs, fontweight="bold", color=tc, zorder=z + 1)
            elif side == "T":
                ax.text(x, y + 0.85, lbl, ha="center", va="bottom", fontsize=fs, fontweight="bold", color=tc, zorder=z + 1)
            elif side == "B":
                ax.text(x, y - 0.85, lbl, ha="center", va="top", fontsize=fs, fontweight="bold", color=tc, zorder=z + 1)

    def wire(pts, color, lw=2.4, outline=None, z=4):
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        if outline:
            ax.plot(xs, ys, color=outline, lw=lw + 1.5, solid_capstyle="round", solid_joinstyle="round", zorder=z - 0.1)
        ax.plot(xs, ys, color=color, lw=lw, solid_capstyle="round", solid_joinstyle="round", zorder=z)

    # ------------------------------------------------------------------
    # 1. Left Top: Chassis Battery GB1 + Switch SA1 (x: 2..22, y: 29..58)
    # ------------------------------------------------------------------
    box(2.0, 29.0, 20.0, 29.0, "#F8FAFC", "#475569", lw=1.8)
    ax.text(12.0, 56.2, "ШАСІ: ПЕРВИННЕ ЖИВЛЕННЯ", ha="center", va="center", fontsize=8.4, fontweight="bold", color="#1E293B", zorder=5)

    # Battery pack GB1
    box(3.5, 39.5, 17.0, 9.2, "#FEF3C7", "#D97706", lw=1.5, r=0.6, z=3)
    ax.text(12.0, 45.4, "GB1: 3S Ni-MH 3,6–4,0 В", ha="center", va="center", fontsize=8.0, fontweight="bold", color="#78350F", zorder=5)
    ax.text(12.0, 42.2, "400 / 600 мА·год (JST SM-2P)", ha="center", va="center", fontsize=7.0, color="#92400E", zorder=5)

    # Switch SA1
    box(3.5, 49.8, 17.0, 4.8, "#FEE2E2", "#DC2626", lw=1.4, r=0.5, z=3)
    ax.text(12.0, 52.2, "SA1: Тумблер (ON)", ha="center", va="center", fontsize=7.6, fontweight="bold", color="#991B1B", zorder=5)

    # Internal battery + to SA1
    wire([(12.0, 48.7), (12.0, 49.8)], "#DC2626", lw=2.6, z=4)
    pin_dot(22.0, 53.0, "SA1:1", side="T", fc="#FCA5A5", ec="#991B1B")
    pin_dot(22.0, 32.5, "", side="B", fc="#CBD5E1", ec="#1E293B")
    wire([(12.0, 39.5), (12.0, 32.5), (22.0, 32.5)], "#0F172A", lw=2.6, z=4)
    ax.text(17.0, 31.5, "BAT− (GND)", ha="center", va="top", fontsize=7.2, fontweight="bold", color="#0F172A", zorder=6)

    # ------------------------------------------------------------------
    # 2. Left Bottom: Host PC USB Type-C (x: 3.2..20.5, y: 14..23)
    # ------------------------------------------------------------------
    box(3.2, 14.0, 17.3, 9.0, "#EFF6FF", "#2563EB", lw=1.6, r=0.6)
    ax.text(11.85, 19.8, "ПК / Ноутбук (USB-C)", ha="center", va="center", fontsize=8.0, fontweight="bold", color="#1E3A8A", zorder=5)
    ax.text(11.85, 16.5, "+5 В логіки + прошивка\nUART0 (/dev/ttyUSB0)", ha="center", va="center", fontsize=6.9, color="#1E40AF", zorder=5)
    wire([(20.5, 18.5), (28.0, 18.5)], "#2563EB", lw=3.6, z=4)
    ax.text(24.2, 19.7, "USB-C", ha="center", va="bottom", fontsize=7.1, fontweight="bold", color="#1D4ED8")

    # ------------------------------------------------------------------
    # 3. Top Center: U1 CJMCU-226 (INA226) with Blue DG-360-7,5-2P
    # ------------------------------------------------------------------
    box(31.0, 44.0, 28.0, 14.2, "#EDE9FE", "#6D28D9", lw=2.0, r=0.7)
    ax.text(45.0, 56.5, "U1: Модуль CJMCU-226 (INA226, 0x40 / 0x41)", ha="center", va="center", fontsize=8.2, fontweight="bold", color="#4C1D95", zorder=5)

    # Blue 2-screw terminal block DG-360-7,5-2P
    box(32.8, 50.2, 24.4, 4.6, "#2563EB", "#1E3A8A", lw=1.5, r=0.4, z=3)
    pin_dot(35.2, 52.5, "IN+", side="R", fc="#E2E8F0", ec="#0F172A", tc="#FFFFFF", fs=7.8, r=0.72, z=6)
    pin_dot(54.8, 52.5, "IN−", side="L", fc="#E2E8F0", ec="#0F172A", tc="#FFFFFF", fs=7.8, r=0.72, z=6)

    # Shunt resistor R100 between IN+ and IN-
    box(41.8, 51.2, 6.4, 2.6, "#1E293B", "#F8FAFC", lw=1.1, r=0.2, z=5)
    ax.text(45.0, 52.5, "R100 (0,1 Ом)", ha="center", va="center", fontsize=6.6, fontweight="bold", color="#FDE68A", zorder=6)

    # Warning callout above blue block
    ax.text(
        45.0, 61.6,
        "Синій клемник DG-360-7,5-2P — ТІЛЬКИ в розрив червоного плюса (+)!\nЧорний мінусовий провід батареї сюди НЕ підключати (інакше КЗ через R100)",
        ha="center", va="center", fontsize=7.6, fontweight="bold", color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.32", fc="#FEF2F2", ec="#DC2626", lw=1.3), zorder=7,
    )

    # 6-pin PLS header along bottom of INA226 (y = 44.0)
    ina_pins = [
        (35.0, "VCC", "#DC2626"),
        (39.5, "GND", "#0F172A"),
        (44.0, "SDA", "#059669"),
        (48.5, "SCL", "#0284C7"),
        (53.0, "ALE", "#64748B"),
        (57.2, "VBS", "#B91C1C"),
    ]
    for px, plbl, _ in ina_pins:
        pin_dot(px, 44.0, plbl, side="T", fc="#FDE68A", ec="#78350F", tc="#3B0764", fs=7.0, r=0.45)

    # VBS <-> IN+ jumper note on module
    wire([(57.2, 44.0), (57.2, 48.8), (35.2, 48.8), (35.2, 52.5)], "#EF4444", lw=1.4, z=4)
    ax.text(46.2, 48.0, "перемичка VBS → IN+", ha="center", va="top", fontsize=6.6, fontweight="bold", color="#991B1B", zorder=6)

    # ------------------------------------------------------------------
    # 4. Center: U2 ESP32-DOWD-V3 on 30-Pin Terminal Adapter (x: 28..61, y: 10..35)
    # ------------------------------------------------------------------
    box(28.0, 10.0, 33.0, 25.0, "#ECFDF5", "#047857", lw=2.1, r=0.8)
    ax.text(44.5, 11.8, "Підставка ESP32 Terminal Adapter 30Pin (гвинтові клеми)", ha="center", va="center", fontsize=7.5, fontweight="bold", color="#065F46", zorder=5)

    # Inner dark ESP32 module + USB-C + PCB antenna
    box(30.8, 14.0, 23.8, 17.0, "#1E293B", "#0F172A", lw=1.6, r=0.5, z=3)
    box(28.2, 16.5, 3.0, 4.0, "#CBD5E1", "#475569", lw=1.2, r=0.2, z=4)
    ax.text(29.7, 18.5, "USB\nC", ha="center", va="center", fontsize=6.2, fontweight="bold", color="#0F172A", zorder=5)

    box(54.6, 15.8, 3.6, 13.4, "#334155", "#F59E0B", lw=1.4, r=0.3, z=3.5)
    ax.text(56.4, 22.5, "PCB\nANT\n2,4G", ha="center", va="center", fontsize=6.5, fontweight="bold", color="#FDE68A", zorder=5)
    ax.text(42.5, 22.5, "U2: ESP32-DOWD-V3 (30 pin)\nWi-Fi SoftAP: CADA-ROVER\nUDP 192.168.4.1:4210", ha="center", va="center", fontsize=7.8, fontweight="bold", color="#F8FAFC", zorder=5)

    # Top screw terminals (I2C + 3V3 + GND) at y = 35.0
    esp_top = [
        (35.0, "3V3"),
        (39.5, "GND"),
        (44.0, "D21"),
        (48.5, "D22"),
    ]
    for px, plbl in esp_top:
        pin_dot(px, 35.0, plbl, side="B", fc="#BBF7D0", ec="#166534", tc="#064E3B", fs=7.2, r=0.48)

    # Left GND screw terminal for common battery ground (x = 28.0, y = 28.5)
    pin_dot(28.0, 28.5, "GND", side="R", fc="#BBF7D0", ec="#166534", tc="#064E3B", fs=7.2, r=0.48)

    # Right screw terminals (PWM outputs to MX1508) at x = 61.0
    esp_right = [
        (30.5, "D25", "#7C3AED", "ліловий"),
        (26.5, "D26", "#EA580C", "помаранч."),
        (22.5, "D27", "#64748B", "сірий"),
        (18.5, "D33", "#FFFFFF", "білий"),
    ]
    for py, plbl, _, _ in esp_right:
        pin_dot(61.0, py, plbl, side="L", fc="#BBF7D0", ec="#166534", tc="#064E3B", fs=7.2, r=0.48)

    # ------------------------------------------------------------------
    # 5. Right: U3 MX1508 Dual H-Bridge (x: 70..83, y: 12..41)
    # ------------------------------------------------------------------
    box(70.0, 12.0, 13.0, 29.0, "#FFE4E6", "#BE123C", lw=2.0, r=0.7)
    ax.text(76.5, 39.0, "U3: MX1508\n(2× H-міст)", ha="center", va="top", fontsize=8.0, fontweight="bold", color="#881337", zorder=5)

    pin_dot(70.0, 35.0, "+ (VDD)", side="R", fc="#FCA5A5", ec="#991B1B", tc="#881337", fs=7.2)
    pin_dot(70.0, 14.5, "− (GND)", side="R", fc="#CBD5E1", ec="#1E293B", tc="#0F172A", fs=7.2)

    mx_in = [(30.5, "IN1"), (26.5, "IN2"), (22.5, "IN3"), (18.5, "IN4")]
    for py, plbl in mx_in:
        pin_dot(70.0, py, plbl, side="R", fc="#FDE68A", ec="#92400E", tc="#881337", fs=7.2)

    pin_dot(83.0, 33.5, "A1", side="L", fc="#FDE68A", ec="#92400E", tc="#881337", fs=7.1)
    pin_dot(83.0, 29.5, "A2", side="L", fc="#FDE68A", ec="#92400E", tc="#881337", fs=7.1)
    pin_dot(83.0, 22.5, "B1", side="L", fc="#FDE68A", ec="#92400E", tc="#881337", fs=7.1)
    pin_dot(83.0, 18.5, "B2", side="L", fc="#FDE68A", ec="#92400E", tc="#881337", fs=7.1)

    # ------------------------------------------------------------------
    # 6. Far Right: CH-2 Spring Connectors & Chassis Motors M1, M2
    # ------------------------------------------------------------------
    # CH-2 clips
    box(85.5, 28.2, 3.4, 6.6, "#F1F5F9", "#64748B", lw=1.3, r=0.3, z=5)
    ax.text(87.2, 31.5, "CH-2", ha="center", va="center", fontsize=6.5, fontweight="bold", color="#334155", rotation=90, zorder=6)

    box(85.5, 17.2, 3.4, 6.6, "#F1F5F9", "#64748B", lw=1.3, r=0.3, z=5)
    ax.text(87.2, 20.5, "CH-2", ha="center", va="center", fontsize=6.5, fontweight="bold", color="#334155", rotation=90, zorder=6)

    # M1: 260SC Traction Motor
    box(96.0, 27.5, 10.2, 8.2, "#F8FAFC", "#334155", lw=1.8, r=0.8)
    ax.text(101.1, 32.8, "M1: 260SC", ha="center", va="center", fontsize=8.0, fontweight="bold", color="#0F172A", zorder=5)
    ax.text(101.1, 29.8, "Задня тяга\n(1,6 Ом + 104)", ha="center", va="center", fontsize=6.8, color="#475569", zorder=5)

    # M2: F130 Steering Motor
    box(96.0, 16.5, 10.2, 8.2, "#F8FAFC", "#334155", lw=1.8, r=0.8)
    ax.text(101.1, 21.8, "M2: F130", ha="center", va="center", fontsize=8.0, fontweight="bold", color="#0F172A", zorder=5)
    ax.text(101.1, 18.8, "Переднє кермо\n(2,3 Ом + 104)", ha="center", va="center", fontsize=6.8, color="#475569", zorder=5)

    # ------------------------------------------------------------------
    # 7. Point-to-Point Color-Coded Wires (Zero Crossings!)
    # ------------------------------------------------------------------
    # Power + from SA1 -> INA226 IN+ -> V_SYS -> MX1508 +
    wire([(22.0, 53.0), (35.2, 53.0), (35.2, 52.5)], "#DC2626", lw=3.2)
    ax.text(27.6, 54.0, "+3,6..4,0 В\n(червоний)", ha="center", va="bottom", fontsize=7.1, fontweight="bold", color="#B91C1C")

    wire([(54.8, 52.5), (65.5, 52.5), (65.5, 35.0), (70.0, 35.0)], "#DC2626", lw=3.2)
    ax.text(65.5, 53.6, "Шина V_SYS (+ на мотори)", ha="center", va="bottom", fontsize=7.4, fontweight="bold", color="#B91C1C")

    # Common Star GND (CH-2 junction at x=24.5, y=28.5): BAT- + ESP32 GND + MX1508 - (routed around left of USB-C!)
    box(23.2, 26.8, 2.6, 3.6, "#E2E8F0", "#334155", lw=1.3, r=0.3, z=5)
    ax.text(24.5, 28.6, "CH-2\nGND", ha="center", va="center", fontsize=5.8, fontweight="bold", color="#0F172A", zorder=6)
    wire([(22.0, 32.5), (24.5, 32.5), (24.5, 30.4)], "#0F172A", lw=2.8)
    wire([(25.8, 28.5), (28.0, 28.5)], "#0F172A", lw=2.8)
    wire([(23.2, 27.6), (1.2, 27.6), (1.2, 7.2), (66.5, 7.2), (66.5, 14.5), (70.0, 14.5)], "#0F172A", lw=2.8)
    ax.text(44.5, 7.9, "Спільна земля GND (чорний дріт в обхід синього клемника INA226)",
            ha="center", va="bottom", fontsize=7.1, fontweight="bold", color="#0F172A")

    # 4 vertical logic/I2C wires between ESP32 top and INA226 bottom
    wire([(35.0, 35.0), (35.0, 44.0)], "#EF4444", lw=2.1)
    ax.text(34.3, 39.5, "3,3 В", ha="right", va="center", fontsize=7.0, fontweight="bold", color="#B91C1C")

    wire([(39.5, 35.0), (39.5, 44.0)], "#0F172A", lw=2.1)
    ax.text(38.9, 39.5, "GND", ha="right", va="center", fontsize=7.0, fontweight="bold", color="#0F172A")

    wire([(44.0, 35.0), (44.0, 44.0)], "#059669", lw=2.1)
    ax.text(43.4, 39.5, "SDA", ha="right", va="center", fontsize=7.0, fontweight="bold", color="#047857")

    wire([(48.5, 35.0), (48.5, 44.0)], "#0284C7", lw=2.1)
    ax.text(49.2, 39.5, "SCL", ha="left", va="center", fontsize=7.0, fontweight="bold", color="#0369A1")

    # 4 horizontal PWM wires between ESP32 right and MX1508 left
    for py, _, wcol, wlbl in esp_right:
        outline = "#334155" if wcol == "#FFFFFF" else None
        wire([(61.0, py), (70.0, py)], wcol, lw=2.3, outline=outline)
        tc = "#334155" if wcol == "#FFFFFF" else wcol
        ax.text(65.5, py + 0.75, wlbl, ha="center", va="bottom", fontsize=6.9, fontweight="bold", color=tc)

    # Motor output wires through CH-2 clips
    wire([(83.0, 33.5), (96.0, 33.5)], "#DC2626", lw=2.5)
    ax.text(92.5, 34.3, "черв. +", ha="center", va="bottom", fontsize=6.8, fontweight="bold", color="#B91C1C")
    wire([(83.0, 29.5), (96.0, 29.5)], "#0F172A", lw=2.5)
    ax.text(92.5, 28.6, "чорн. −", ha="center", va="top", fontsize=6.8, fontweight="bold", color="#0F172A")

    wire([(83.0, 22.5), (96.0, 22.5)], "#EAB308", lw=2.5, outline="#713F12")
    ax.text(92.5, 23.3, "жовт. MR", ha="center", va="bottom", fontsize=6.8, fontweight="bold", color="#A16207")
    wire([(83.0, 18.5), (96.0, 18.5)], "#FFFFFF", lw=2.5, outline="#334155")
    ax.text(92.5, 17.6, "біл. ML", ha="center", va="top", fontsize=6.8, fontweight="bold", color="#334155")

    # Bottom Legend Strip
    box(1.5, 2.5, 105.0, 3.3, "#F8FAFC", "#CBD5E1", lw=1.1, r=0.4, z=2)
    ax.text(
        54.0, 4.15,
        "Кольори провідників на стенді:  Червоний (22 AWG) — силовий + батареї та V_SYS  |  Чорний — спільна земля GND  |  "
        "Тонкий червоний — логіка +3,3 В  |  Зелений / Синій — I²C (SDA / SCL)  |  Ліловий, Помаранчевий, Сірий, Білий — 4 канали ШІМ 20 кГц",
        ha="center", va="center", fontsize=6.6, fontweight="bold", color="#334155", zorder=5,
    )

    fig.tight_layout(pad=0.35)
    out = IMG_DIR / "cada-poc-bench-wiring.png"
    fig.savefig(out, dpi=300, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


def gen_poc_autonomous_layout():
    """Generate 300-DPI single-board FR4 50x70 mm top layout for untethered Stage PoC-2."""
    fig, ax = plt.subplots(figsize=(12.0, 12.6), dpi=300)
    draw_fr4_base_vert(ax)

    # Vertical Star GND bare 22 AWG bus along column M (02M..23M)
    x_gnd = float(ROW_LETTERS.index("M") + 1)
    ax.plot([x_gnd, x_gnd], [2, 23], color="#1D4ED8", lw=5.0, alpha=0.35, zorder=2.4)
    ax.plot([x_gnd, x_gnd], [2, 23], color="#1E40AF", lw=1.8, ls="-", zorder=2.6)

    # U2: ESP32-DOWD-V3 (30-pin) vertical at 10B..24B and 10L..24L (pitch B..L = 10 * 2.54 = 25.4 mm)
    esp_body = patches.FancyBboxPatch(
        (1.55, 9.55), 10.90, 14.90,
        boxstyle="round,pad=0.05,rounding_size=0.25",
        facecolor="#1E293B", edgecolor="#0F172A", lw=1.8, alpha=0.90, zorder=3.0,
    )
    ax.add_patch(esp_body)

    # PCB antenna overhanging front edge past row 24 into open air
    ant_box = patches.FancyBboxPatch(
        (3.60, 24.45), 6.80, 1.45,
        boxstyle="round,pad=0.03,rounding_size=0.15",
        facecolor="#334155", edgecolor="#F59E0B", lw=1.5, zorder=3.2,
    )
    ax.add_patch(ant_box)
    ax.text(7.00, 25.18, "PCB ANT 2,4 ГГц (назовні)", ha="center", va="center", fontsize=6.4, fontweight="bold", color="#FDE68A", zorder=3.6)

    # USB-C port facing rear (row 09) for safe programming with JP1 removed
    usbc = patches.Rectangle((5.40, 8.65), 3.20, 1.00, facecolor="#CBD5E1", edgecolor="#475569", lw=1.2, zorder=3.3)
    ax.add_patch(usbc)
    ax.text(7.00, 9.15, "USB-C", ha="center", va="center", fontsize=5.8, fontweight="bold", color="#0F172A", zorder=3.6)

    add_mod_box_v(ax, 10, "B", 24, "B", "", fc="#FEE2E2", ec="#DC2626", tc="#991B1B", fs=6.3)
    add_mod_box_v(ax, 10, "L", 24, "L", "", fc="#DBEAFE", ec="#1D4ED8", tc="#1E3A8A", fs=6.3)
    ax.text(
        7.00, 17.0,
        "U2: ESP32-DOWD-V3\n(30 pin, SoftAP Wi-Fi)\n10B=VIN, 11B=GND\n15B..18B=ШІМ моторів\n21B=D34 (INA_ALE)\n10L=3V3, 20L/23L=I²C",
        ha="center", va="center", fontsize=6.9, fontweight="bold", color="#F8FAFC", zorder=3.6,
    )

    # JP1 (JP_VIN) & local 3V3 decoupling near ESP32 bottom pins
    add_mod_box_v(ax, 8, "B", 9, "C", "JP1\nVIN", fc="#FEF08A", ec="#CA8A04", tc="#713F12", fs=6.5)
    add_mod_box_v(ax, 8, "K", 9, "L", "C4+C5\n3V3", fc="#DBEAFE", ec="#1E40AF", tc="#1E3A8A", fs=6.0)

    # Rear Drive Zone (rows 01..07, cols B..L — keeping col A numbers visible)
    add_mod_box_v(ax, 1, "F", 2, "H", "M1 (260SC)\nЗадня тяга", fc="#F1F5F9", ec="#475569", tc="#0F172A", fs=6.4)
    add_mod_box_v(ax, 6, "B", 7, "D", "M2 (F130)\nКермо", fc="#F1F5F9", ec="#475569", tc="#0F172A", fs=6.4)
    add_mod_box_v(ax, 3, "E", 7, "I", "U3: MX1508\nТяга (A) + Кермо (B)", fc="#FFEDD5", ec="#C2410C", tc="#7C2D12", fs=7.0)
    add_cap_el_v(ax, 4, 5, "K", "C3")

    # Right Power & Telemetry Strip (cols N..Q, rows 01..24 — keeping col R row numbers clear!)
    add_mod_box_v(ax, 1, "P", 2, "Q", "XS1\nJ_CHG", fc="#FEF3C7", ec="#D97706", tc="#92400E", fs=6.3)
    add_mod_box_v(ax, 3, "P", 5, "Q", "J_BAT\n(+3,6 В)", fc="#FEE2E2", ec="#DC2626", tc="#991B1B", fs=6.5)
    add_mod_box_v(ax, 7, "N", 11, "Q", "U1: INA226\n(0x41, A0→VS)\nШунт R100", fc="#EDE9FE", ec="#6D28D9", tc="#4C1D95", fs=6.9)
    add_mod_box_v(ax, 12, "N", 12, "O", "R1 10к", fc="#FCE7F3", ec="#BE185D", tc="#831843", fs=5.8)

    add_cap_el_v(ax, 12, 13, "Q", "C1")
    add_mod_box_v(ax, 14, "N", 18, "Q", "U4: MT3608\n3,6→5,00 В\n+5V_LOGIC", fc="#DBEAFE", ec="#1D4ED8", tc="#1E3A8A", fs=6.9)
    add_cap_el_v(ax, 19, 20, "P", "C2")
    add_mod_box_v(ax, 21, "N", 24, "Q", "U5: OLED\n0,96\" (0x3C)", fc="#DCFCE7", ec="#15803D", tc="#14532D", fs=6.8)

    # External Callouts (non-overlapping around perimeter)
    ext_callout_v(ax, 8.5, "B", -6.4, 8.8, "JP1 JP_VIN (08B–09C):\nзнімати перед підключенням\nкабелю USB-C до ПК!", ec="#CA8A04", fc="#FEFCE8")
    ext_callout_v(ax, 17.0, "B", -6.4, 17.0, "Сокет ESP32 (10B..24B / 10L..24L):\nкрок B..L = 25,4 мм; антена 2,4 ГГц\nвинесена за передній край 24", ec="#0F172A", fc="#F8FAFC")
    ext_callout_v(ax, 6.5, "B", -6.4, 3.2, "M2 (06B–07D) та U3 MX1508 (03E–07I):\nкерування тягою й кермом + буфер C3", ec="#C2410C", fc="#FFF7ED")
    ext_callout_v(ax, 1.3, "F", -6.4, -2.2, "M1 (01F–02H): вихід пари дротів 22 AWG\nдо заднього тягового двигуна 260SC", ec="#475569", fc="#F8FAFC")
    ext_callout_v(ax, 4.0, "Q", 25.4, 3.8, "J_BAT (03P–05Q) та XS1 (01P–02Q):\nввід батареї 3S Ni-MH з правого борту", ec="#DC2626", fc="#FEF2F2")
    ext_callout_v(ax, 9.0, "Q", 25.4, 9.5, "U1 INA226 (07N–11Q) + R1 10 кОм:\nоблік V_SYS/I_SYS та переривання D34", ec="#6D28D9", fc="#F5F3FF")
    ext_callout_v(ax, 16.0, "Q", 25.4, 16.0, "U4 MT3608 (14N–18Q) + C1, C2 (470 мкФ):\nавтономні 5,00 В на VIN без кабелю USB", ec="#1D4ED8", fc="#EFF6FF")
    ext_callout_v(ax, 23.2, "Q", 25.4, 26.2, "U5 OLED 0,96\" (21N–24Q, адреса 0x3C):\nжива телеметрія IP, V_SYS, I_SYS, FSM", ec="#15803D", fc="#F0FDF4")
    ext_callout_v(ax, 2.0, "M", 25.4, -2.2, "Шина Star GND (02M–23M):\nсуцільна мідна жила 22 AWG", ec="#1E40AF", fc="#EFF6FF")

    ax.set_xlim(-11.8, 31.6)
    ax.set_ylim(-4.5, 30.0)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.4)
    out = IMG_DIR / "cada-poc-autonomous-layout.png"
    fig.savefig(out, dpi=300, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# Pin-Accurate Chassis Stack Layouts (70x50 mm Main Stack + 60x40 mm Front Stack)
# ==============================================================================
def draw_perfboard_grid_v(ax, ncols, nrows, top_lbl, bot_lbl, left_lbl="", right_lbl="", x_off=0.0):
    """Draw a vertical FR4 perfboard with exact 2.54 mm grid (A..ncols x 01..nrows) and 4x M2.5 standoffs."""
    letters = ROW_LETTERS[:ncols]
    pcb = patches.FancyBboxPatch(
        (x_off - 0.85, -0.45), ncols + 2.70, nrows + 1.90,
        boxstyle="round,pad=0.20,rounding_size=0.55",
        facecolor="#ECFDF5", edgecolor="#047857", linewidth=2.2, zorder=1.0,
    )
    ax.add_patch(pcb)

    # 4 corner M2,5 mounting standoffs (Ø2,5 mm)
    corners = [
        (x_off - 0.22, 0.18),
        (x_off + ncols + 1.22, 0.18),
        (x_off - 0.22, nrows + 0.82),
        (x_off + ncols + 1.22, nrows + 0.82),
    ]
    for mx, my in corners:
        hex_ring = patches.RegularPolygon(
            (mx, my), numVertices=6, radius=0.66, orientation=0.52,
            facecolor="#FEF08A", edgecolor="#B45309", lw=1.25, zorder=2.0,
        )
        hole = patches.Circle((mx, my), radius=0.33, facecolor="#FFFFFF", edgecolor="#334155", lw=1.0, zorder=2.2)
        ax.add_patch(hex_ring)
        ax.add_patch(hole)
        ax.text(mx, my, "M2,5", ha="center", va="center", fontsize=4.8, fontweight="bold", color="#1E293B", zorder=2.5)

    for c_idx, ch in enumerate(letters):
        x = x_off + float(c_idx + 1)
        ax.text(x, 0.22, ch, ha="center", va="center", fontsize=7.2, fontweight="bold", color="#065F46", zorder=5.2)
        ax.text(x, nrows + 0.78, ch, ha="center", va="center", fontsize=7.2, fontweight="bold", color="#065F46", zorder=5.2)
        for r in range(1, nrows + 1):
            y = float(r)
            pad = patches.Circle((x, y), radius=0.22, facecolor="#D97706", edgecolor="#92400E", lw=0.38, alpha=0.48, zorder=1.5)
            hole = patches.Circle((x, y), radius=0.10, facecolor="#FFFFFF", edgecolor="none", zorder=1.6)
            ax.add_patch(pad)
            ax.add_patch(hole)

    for r in range(1, nrows + 1):
        lbl = f"{r:02d}"
        ax.text(x_off + 0.16, float(r), lbl, ha="center", va="center", fontsize=6.8, fontweight="bold", color="#065F46", zorder=5.2)
        ax.text(x_off + ncols + 0.84, float(r), lbl, ha="center", va="center", fontsize=6.8, fontweight="bold", color="#065F46", zorder=5.2)

    xc = x_off + (ncols + 1) / 2.0
    ax.text(xc, nrows + 2.38, top_lbl, ha="center", va="center", fontsize=8.8, fontweight="bold", color="#0F172A")
    ax.text(xc, -1.28, bot_lbl, ha="center", va="center", fontsize=8.6, fontweight="bold", color="#334155")
    if left_lbl:
        ax.text(
            x_off - 1.55, nrows + 1.55, left_lbl, ha="right", va="center",
            fontsize=7.4, fontweight="bold", color="#334155",
            bbox=dict(boxstyle="round,pad=0.22", fc="#F8FAFC", ec="#94A3B8", lw=0.9),
        )
    if right_lbl:
        ax.text(
            x_off + ncols + 2.55, nrows + 1.55, right_lbl, ha="left", va="center",
            fontsize=7.4, fontweight="bold", color="#991B1B",
            bbox=dict(boxstyle="round,pad=0.22", fc="#FEF2F2", ec="#FCA5A5", lw=0.9),
        )


def pxy(row, col_ch, x_off=0.0):
    return (x_off + float(ROW_LETTERS.index(col_ch) + 1), float(row))


def draw_pin_pad(ax, row, col_ch, label="", side="R", fc="#FEF08A", ec="#0F172A", tc="#0F172A",
                 fs=5.5, x_off=0.0, dist=0.40, rot=0, z=4.6):
    x, y = pxy(row, col_ch, x_off)
    pad = patches.Circle((x, y), radius=0.29, facecolor=fc, edgecolor=ec, lw=1.15, zorder=z)
    dot = patches.Circle((x, y), radius=0.09, facecolor="#0F172A", edgecolor="none", zorder=z + 0.1)
    ax.add_patch(pad)
    ax.add_patch(dot)
    if label:
        if side == "R":
            tx, ty, ha, va = x + dist, y, "left", "center"
        elif side == "L":
            tx, ty, ha, va = x - dist, y, "right", "center"
        elif side == "T":
            tx, ty, ha, va = x, y + dist, "left" if rot > 0 else "center", "bottom"
        elif side == "B":
            tx, ty, ha, va = x, y - dist, "right" if rot > 0 else "center", "top"
        else:
            tx, ty, ha, va = x, y, "center", "center"
        ax.text(
            tx, ty, label, ha=ha, va=va, rotation=rot,
            fontsize=fs, fontweight="bold", color=tc, zorder=z + 0.4,
            bbox=dict(boxstyle="round,pad=0.05", fc="#FFFFFF", ec="none", alpha=0.80),
        )


def draw_mod_outline(ax, r1, c1, r2, c2, title="", fc="#EFF6FF", ec="#1D4ED8", tc="#1E3A8A",
                     ls="-", lw=1.6, alpha=0.84, fs=7.0, x_off=0.0, pad_xy=0.42, title_dy=0.0, z=2.8):
    xl = x_off + float(ROW_LETTERS.index(c1) + 1) - pad_xy
    xr = x_off + float(ROW_LETTERS.index(c2) + 1) + pad_xy
    yb = float(min(r1, r2)) - pad_xy
    yt = float(max(r1, r2)) + pad_xy
    rect = patches.FancyBboxPatch(
        (xl, yb), xr - xl, yt - yb,
        boxstyle="round,pad=0.03,rounding_size=0.20",
        facecolor=fc, edgecolor=ec, linewidth=lw, linestyle=ls, alpha=alpha, zorder=z,
    )
    ax.add_patch(rect)
    if title:
        ax.text(
            (xl + xr) / 2.0, (yb + yt) / 2.0 + title_dy, title,
            ha="center", va="center", fontsize=fs, fontweight="bold", color=tc, zorder=z + 0.5,
        )


def draw_bus_trace(ax, pts, color, lw=2.2, ls="-", alpha=0.88, x_off=0.0, z=2.4):
    xs, ys = [], []
    for r, c in pts:
        x = x_off + (float(ROW_LETTERS.index(c) + 1) if isinstance(c, str) else float(c))
        xs.append(x)
        ys.append(float(r))
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, alpha=alpha, solid_capstyle="round", solid_joinstyle="round", zorder=z)


def draw_junction_dot(ax, row, col_ch, color, x_off=0.0, z=3.9):
    x = x_off + (float(ROW_LETTERS.index(col_ch) + 1) if isinstance(col_ch, str) else float(col_ch))
    y = float(row)
    dot = patches.Circle((x, y), radius=0.16, facecolor=color, edgecolor="#FFFFFF", lw=0.75, zorder=z)
    ax.add_patch(dot)


def draw_blue_screw_terminal_2p_h(ax, edge_row, inner_row, col_l="G", col_mid="H", col_r="I",
                                  mouth_dir="down", fc="#2563EB", ec="#1E3A8A"):
    """Draw realistic opaque 2-chamber 5.0/5.08 mm blue PCB screw terminal (VP301 / DT-166) on horizontal edge."""
    xl = float(ROW_LETTERS.index(col_l) + 1) - 0.56
    xm = float(ROW_LETTERS.index(col_mid) + 1)
    xr = float(ROW_LETTERS.index(col_r) + 1) + 0.56
    yb = float(min(edge_row, inner_row)) - 0.46
    yt = float(max(edge_row, inner_row)) + 0.46

    body = patches.FancyBboxPatch(
        (xl, yb), xr - xl, yt - yb,
        boxstyle="round,pad=0.02,rounding_size=0.12",
        facecolor=fc, edgecolor=ec, lw=1.65, alpha=0.97, zorder=3.75,
    )
    ax.add_patch(body)
    # Center molding wall dividing housing into TWO distinct chambers (never 3!)
    ax.plot([xm, xm], [yb + 0.03, yt - 0.03], color=ec, lw=1.6, zorder=3.9)

    # Outward wire-entry mouths + two metallic slotted screw heads
    if mouth_dir == "down":
        my = yb + 0.02
        sy = float(inner_row) - 0.16
    else:
        my = yt - 0.22
        sy = float(inner_row) + 0.16

    for cx_mouth, cx_screw in [(xm - 0.82, xm - 0.80), (xm + 0.82, xm + 0.80)]:
        mouth = patches.Rectangle((cx_mouth - 0.38, my), 0.76, 0.20, facecolor="#0F172A", edgecolor="#1E293B", lw=0.6, zorder=3.95)
        ax.add_patch(mouth)
        screw = patches.Circle((cx_screw, sy), radius=0.35, facecolor="#E2E8F0", edgecolor="#334155", lw=1.05, zorder=4.15)
        ax.add_patch(screw)
        ax.plot([cx_screw - 0.22, cx_screw + 0.22], [sy - 0.22, sy + 0.22], color="#334155", lw=1.35, zorder=4.25)

    # Mark skipped middle perfboard hole (5.0 / 5.08 mm pitch skips middle 2.54 mm hole!)
    ym_hole = float(edge_row)
    skip_bg = patches.Circle((xm, ym_hole), radius=0.18, facecolor="#DBEAFE", edgecolor=ec, lw=0.85, zorder=4.35)
    ax.add_patch(skip_bg)
    ax.text(xm, ym_hole, "×", ha="center", va="center", fontsize=5.2, fontweight="bold", color=ec, zorder=4.45)


def draw_screw_terminal_2p_v(ax, r_bot, r_mid, r_top, col_in="Q", col_edge="R",
                             fc="#16A34A", ec="#14532D", label=""):
    """Draw realistic opaque 2-chamber 5.0/5.08 mm 2-pin terminal block on right vertical edge."""
    xl = float(ROW_LETTERS.index(col_in) + 1) - 0.32
    xr = float(ROW_LETTERS.index(col_edge) + 1) + 0.38
    yb = float(r_bot) - 0.46
    ym = float(r_mid)
    yt = float(r_top) + 0.46

    body = patches.FancyBboxPatch(
        (xl, yb), xr - xl, yt - yb,
        boxstyle="round,pad=0.02,rounding_size=0.12",
        facecolor=fc, edgecolor=ec, lw=1.55, alpha=0.96, zorder=3.75,
    )
    ax.add_patch(body)
    ax.plot([xl + 0.03, xr - 0.03], [ym, ym], color=ec, lw=1.5, zorder=3.9)

    sx = xl + 0.54
    for cy in (ym - 0.82, ym + 0.82):
        mouth = patches.Rectangle((xr - 0.18, cy - 0.35), 0.16, 0.70, facecolor="#0F172A", edgecolor="#1E293B", lw=0.55, zorder=3.95)
        ax.add_patch(mouth)
        screw = patches.Circle((sx, cy), radius=0.31, facecolor="#E2E8F0", edgecolor="#334155", lw=1.0, zorder=4.15)
        ax.add_patch(screw)
        ax.plot([sx - 0.19, sx + 0.19], [cy - 0.19, cy + 0.19], color="#334155", lw=1.25, zorder=4.25)

    xe_hole = float(ROW_LETTERS.index(col_edge) + 1)
    skip_bg = patches.Circle((xe_hole, ym), radius=0.18, facecolor="#DCFCE7", edgecolor=ec, lw=0.85, zorder=4.35)
    ax.add_patch(skip_bg)
    ax.text(xe_hole, ym, "×", ha="center", va="center", fontsize=5.1, fontweight="bold", color=ec, zorder=4.45)
    if label:
        ax.text(xl - 0.18, ym + 0.38, label, ha="right", va="center", fontsize=5.1, fontweight="bold", color=ec,
                bbox=dict(boxstyle="round,pad=0.08", fc="#F0FDF4", ec=ec, lw=0.7), zorder=4.5)


def callout_xy(ax, tx, ty, bx, by, text, ec="#334155", fc="#F8FAFC", tc="#0F172A", fs=7.1, rad=0.0):
    conn = f"arc3,rad={rad}" if rad != 0.0 else "arc3,rad=0.0"
    ax.annotate(
        text, xy=(tx, ty), xytext=(bx, by),
        ha="center", va="center", fontsize=fs, fontweight="bold", color=tc,
        bbox=dict(boxstyle="round,pad=0.26", fc=fc, ec=ec, lw=1.15),
        arrowprops=dict(arrowstyle="->", color=ec, lw=1.15, shrinkA=2, shrinkB=3, connectionstyle=conn),
        zorder=6.0,
    )


def gen_poc_chassis_stacks_overview():
    """Generate side elevation + top plan of the two M2.5 perfboard stacks on the CaDA chassis."""
    fig, (ax_side, ax_top) = plt.subplots(
        2, 1, figsize=(13.2, 9.6), dpi=300, gridspec_kw={"height_ratios": [1.18, 1.0]}
    )

    # --- TOP SUBPLOT: Side Elevation (Rear left -> Front right) ---
    ax_side.set_xlim(0, 175)
    ax_side.set_ylim(-4, 72)
    ax_side.set_aspect("equal")
    ax_side.axis("off")

    ax_side.text(
        87.5, 68.5,
        "А. Поздовжній розріз шасі (вид збоку): основний стек 70 × 50 мм (2–3 плати) та передній стек 60 × 40 мм на стійках Ø2,5 мм (M2,5)",
        ha="center", va="center", fontsize=9.0, fontweight="bold", color="#0F172A",
    )

    # Chassis deck stepped profile: wide rear/cabin + narrower front nose
    chassis = patches.FancyBboxPatch(
        (12, 9.5), 151, 6.2, boxstyle="round,pad=0.1,rounding_size=1.2",
        facecolor="#E2E8F0", edgecolor="#475569", lw=1.8, zorder=2.2,
    )
    ax_side.add_patch(chassis)
    ax_side.text(62, 12.6, "Основна частина шасі (GB1 3S Ni-MH + SA1 + M1 260SC)",
                 ha="center", va="center", fontsize=6.9, fontweight="bold", color="#1E293B", zorder=3)
    ax_side.text(122, 12.6, "Передня частина (M2 F130)",
                 ha="center", va="center", fontsize=6.9, fontweight="bold", color="#1E293B", zorder=3)

    # Wheels (placed low at y=5.2 so chassis labels stay 100% unobstructed)
    for wx, wlbl in [(25, "Заднє колесо\n(M1: 260SC)"), (149, "Переднє колесо\n(M2: F130)")]:
        w_out = patches.Circle((wx, 5.2), radius=7.0, facecolor="#334155", edgecolor="#0F172A", lw=1.6, zorder=3.5)
        w_rim = patches.Circle((wx, 5.2), radius=3.5, facecolor="#CBD5E1", edgecolor="#475569", lw=1.0, zorder=3.6)
        ax_side.add_patch(w_out)
        ax_side.add_patch(w_rim)
        ax_side.text(wx, -2.6, wlbl, ha="center", va="top", fontsize=6.7, fontweight="bold", color="#334155")

    def standoffs(x1, x2, y_bot, h, lbl, ls="-"):
        for sx in (x1, x2):
            st = patches.Rectangle((sx - 1.1, y_bot), 2.2, h, facecolor="#FEF08A", edgecolor="#B45309", lw=1.1, ls=ls, zorder=2.5)
            ax_side.add_patch(st)
        ax_side.text((x1 + x2) / 2.0, y_bot + h / 2.0, lbl, ha="center", va="center",
                     fontsize=6.4, fontweight="bold", color="#92400E",
                     bbox=dict(boxstyle="round,pad=0.14", fc="#FFFBEB", ec="#F59E0B", lw=0.8))

    # Main Stack 70x50 mm (x: 18..88, length = 70 mm!)
    standoffs(21, 85, 15.5, 6.5, "Стійки M2,5: TP2,5-7 (7 мм)")
    b_m1 = patches.Rectangle((18, 22.0), 70, 2.2, facecolor="#10B981", edgecolor="#065F46", lw=1.5, zorder=4)
    ax_side.add_patch(b_m1)
    ax_side.text(53, 23.1, "Плата M1 (FR4 70×50 мм, Ярус 1): INA226 + MT3608 (5 В) + MX1508 + Star GND",
                 ha="center", va="center", fontsize=6.5, fontweight="bold", color="#FFFFFF", zorder=5)

    standoffs(21, 85, 24.2, 16.0, "Стійки M2,5: TP2,5-25 (25 мм)")
    # XP1 vertical connector at x=82
    xp1 = patches.Rectangle((80.2, 24.2), 2.6, 16.0, facecolor="#DDD6FE", edgecolor="#5B21B6", lw=1.3, zorder=3.8)
    ax_side.add_patch(xp1)
    ax_side.text(79.3, 32.2, "XP1\n(10 pin)", ha="right", va="center", fontsize=6.2, fontweight="bold", color="#4C1D95")

    b_m2 = patches.Rectangle((18, 40.2), 70, 2.2, facecolor="#059669", edgecolor="#064E3B", lw=1.5, zorder=4)
    ax_side.add_patch(b_m2)
    ax_side.text(53, 41.3, "Плата M2 (FR4 70×50 мм, Ярус 2): ESP32 (30 pin) + резерв OLED 0,96\"",
                 ha="center", va="center", fontsize=6.5, fontweight="bold", color="#FFFFFF", zorder=5)

    # ESP32 + reserved OLED modules on M2
    esp_s = patches.Rectangle((24, 42.4), 28, 4.2, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=4.5)
    ax_side.add_patch(esp_s)
    ax_side.text(38, 44.5, "U2: ESP32", ha="center", va="center", fontsize=6.2, fontweight="bold", color="#F8FAFC", zorder=5)

    oled_st_l = patches.Rectangle((57.0, 42.4), 1.8, 2.0, facecolor="#FEF08A", edgecolor="#B45309", lw=0.9, zorder=4.3)
    oled_st_r = patches.Rectangle((79.2, 42.4), 1.8, 2.0, facecolor="#FEF08A", edgecolor="#B45309", lw=0.9, zorder=4.3)
    ax_side.add_patch(oled_st_l)
    ax_side.add_patch(oled_st_r)
    oled_s = patches.Rectangle((56, 44.4), 26, 2.4, facecolor="#DCFCE7", edgecolor="#15803D", lw=1.3, ls="--", zorder=4.5)
    ax_side.add_patch(oled_s)
    ax_side.text(69, 45.6, "Резерв OLED 26×26 (4×M2,5)", ha="center", va="center", fontsize=5.8, fontweight="bold", color="#14532D", zorder=5)

    # Optional 3rd board M3 (dashed)
    standoffs(21, 85, 42.4, 14.0, "Опційно M2,5: TP2,5-18/20", ls="--")
    b_m3 = patches.Rectangle((18, 56.4), 70, 2.0, facecolor="#ECFDF5", edgecolor="#047857", lw=1.4, ls="--", zorder=4)
    ax_side.add_patch(b_m3)
    ax_side.text(53, 57.4, "Плата M3 (FR4 70×50 мм, Ярус 3 — резерв): винос компаса HW-127, IMU, APDS-9960",
                 ha="center", va="center", fontsize=6.3, fontweight="bold", color="#065F46", zorder=5)

    # Front Stack 60x40 mm (x: 100..160, length = 60 mm!)
    standoffs(103, 157, 15.5, 6.5, "Стійки M2,5: TP2,5-7")
    b_f1 = patches.Rectangle((100, 22.0), 60, 2.2, facecolor="#0284C7", edgecolor="#075985", lw=1.5, zorder=4)
    ax_side.add_patch(b_f1)
    ax_side.text(130, 23.1, "Плата F1 (FR4 60×40 мм, Ярус 1): J_NOSE + VL53L0X + SR-505 + HL1",
                 ha="center", va="center", fontsize=6.3, fontweight="bold", color="#FFFFFF", zorder=5)

    standoffs(103, 157, 24.2, 15.0, "Стійки M2,5: TP2,5-18/20")
    xf1 = patches.Rectangle((149.0, 24.2), 2.4, 15.0, facecolor="#BAE6FD", edgecolor="#0369A1", lw=1.2, zorder=3.8)
    ax_side.add_patch(xf1)
    ax_side.text(148.2, 31.7, "XF1\n(8 pin)", ha="right", va="center", fontsize=6.0, fontweight="bold", color="#0C4A6E")

    b_f2 = patches.Rectangle((100, 39.2), 60, 2.2, facecolor="#E0F2FE", edgecolor="#0284C7", lw=1.4, ls="--", zorder=4)
    ax_side.add_patch(b_f2)
    ax_side.text(130, 40.3, "Плата F2 (FR4 60×40 мм, Ярус 2 — резерв): ESP32-CAM + SG-90",
                 ha="center", va="center", fontsize=6.3, fontweight="bold", color="#0C4A6E", zorder=5)

    # Flexible 11-wire ribbon XP2 (J_NOSE) from M2 front (x=88, y=41.3) to F1 rear (x=100, y=23.1)
    ax_side.plot([88, 94, 94, 100], [41.3, 41.3, 23.1, 23.1], color="#DC2626", lw=2.6, zorder=5)
    ax_side.text(94.8, 33.0, "Шлейф\nXP2\n(11 жил)", ha="left", va="center", fontsize=6.3, fontweight="bold", color="#B91C1C")

    # --- BOTTOM SUBPLOT: Top Plan View (Footprint on Chassis) ---
    ax_top.set_xlim(0, 175)
    ax_top.set_ylim(-4.5, 65.5)
    ax_top.set_aspect("equal")
    ax_top.axis("off")

    ax_top.text(
        87.5, 62.5,
        "Б. План розміщення зверху: основний стек 70 × 50 мм (широка частина) та носовий стек 60 × 40 мм (між арками коліс)",
        ha="center", va="center", fontsize=9.0, fontweight="bold", color="#0F172A",
    )

    # Wide rear/middle body shell outline (80 x 50 mm) + narrower front nose (70 x 41 mm)
    wide_shell = patches.FancyBboxPatch(
        (13, 4), 80, 50, boxstyle="round,pad=0.1,rounding_size=2.5",
        facecolor="#F1F5F9", edgecolor="#64748B", lw=1.6, ls="--", zorder=1.5,
    )
    nose_shell = patches.FancyBboxPatch(
        (93, 8.5), 70, 41, boxstyle="round,pad=0.1,rounding_size=2.5",
        facecolor="#F8FAFC", edgecolor="#64748B", lw=1.6, ls="--", zorder=1.5,
    )
    ax_top.add_patch(wide_shell)
    ax_top.add_patch(nose_shell)

    # 4 wheels top view (outside shell edges, clear of title & side labels)
    for wx, wy in [(20, -0.8), (20, 54.6), (138, 3.2), (138, 50.6)]:
        wt = patches.FancyBboxPatch((wx, wy), 18, 4.0, boxstyle="round,pad=0.05,rounding_size=0.8",
                                    facecolor="#334155", edgecolor="#0F172A", lw=1.2, zorder=2.0)
        ax_top.add_patch(wt)

    # Main 70x50 mm board (x: 18..88, y: 4..54 -> 70 x 50 mm!)
    main_pcb = patches.FancyBboxPatch(
        (18, 4), 70, 50, boxstyle="round,pad=0.05,rounding_size=1.5",
        facecolor="#D1FAE5", edgecolor="#047857", lw=2.2, zorder=3.0,
    )
    ax_top.add_patch(main_pcb)
    for sx, sy in [(21, 7), (85, 7), (21, 51), (85, 51)]:
        ax_top.add_patch(patches.Circle((sx, sy), radius=1.9, facecolor="#FEF08A", edgecolor="#B45309", lw=1.1, zorder=4))
    ax_top.text(53, 35.5, "ОСНОВНИЙ СТЕК: 2–3 плати FR4 70 × 50 мм\n(24 × 18 отворів, крок 2,54 мм, 4 стійки M2,5)\nЯрус 1: живлення й мотори | Ярус 2: ESP32 + OLED 26×26 мм (10×10)",
                ha="center", va="center", fontsize=7.1, fontweight="bold", color="#064E3B", zorder=4.5)

    # Wire entry points on Main Stack (clear of rear wheels x=20..38)
    ax_top.text(11.6, 29.0, "Вихід M1\n(260SC)\nпозаду", ha="right", va="center", fontsize=6.6, fontweight="bold", color="#334155")
    ax_top.text(65.0, 0.8, "ПРАВИЙ БОРТ: ввід SA1 та батареї GB1 (+3,6 В)", ha="center", va="center", fontsize=6.8, fontweight="bold", color="#991B1B")
    ax_top.text(65.0, 57.2, "ЛІВИЙ БОРТ: вільний доступ до порту USB-C (Ярус 2)", ha="center", va="center", fontsize=6.8, fontweight="bold", color="#1D4ED8")
    ax_top.plot([88, 99], [29, 29], color="#DC2626", lw=3.0, zorder=4.5)
    ax_top.text(93.5, 32.0, "XP2\n11 pin", ha="center", va="bottom", fontsize=6.4, fontweight="bold", color="#B91C1C",
                bbox=dict(boxstyle="round,pad=0.10", fc="#FFFFFF", ec="none", alpha=0.85))
    ax_top.text(93.5, 26.0, "Вихід M2\n(F130)", ha="center", va="top", fontsize=6.3, fontweight="bold", color="#9A3412",
                bbox=dict(boxstyle="round,pad=0.10", fc="#FFFFFF", ec="none", alpha=0.85))

    # Front 60x40 mm board (x: 99..159, y: 9..49 -> 60 mm long x 40 mm wide!)
    front_pcb = patches.FancyBboxPatch(
        (99, 9), 60, 40, boxstyle="round,pad=0.05,rounding_size=1.5",
        facecolor="#E0F2FE", edgecolor="#0284C7", lw=2.2, zorder=3.0,
    )
    ax_top.add_patch(front_pcb)
    for sx, sy in [(102, 12), (156, 12), (102, 46), (156, 46)]:
        ax_top.add_patch(patches.Circle((sx, sy), radius=1.9, facecolor="#FEF08A", edgecolor="#B45309", lw=1.1, zorder=4))
    ax_top.text(129, 29.0, "ПЕРЕДНІЙ СТЕК: 2 плати FR4 60 × 40 мм\n(ширина 40 мм між арками коліс, 20 × 14 отворів,\n4 стійки M2,5): передні сенсори + резерв ESP32-CAM",
                ha="center", va="center", fontsize=7.0, fontweight="bold", color="#0C4A6E", zorder=4.5)

    fig.tight_layout(pad=0.45)
    out = IMG_DIR / "cada-poc-chassis-stacks-overview.png"
    fig.savefig(out, dpi=300, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


def gen_poc_main_floor1_pinout():
    """Generate 300-DPI pin-accurate mounting layout for Main Stack 70x50 mm — Floor 1 (Power & Drives PoC)."""
    fig, ax = plt.subplots(figsize=(13.6, 9.2), dpi=300)
    draw_perfboard_grid_v(
        ax, 18, 24,
        "▲  УПЕРЕД (до межі широкої частини шасі та переднього стека 60×40 мм)  ▲",
        "▼  ЗАДНЯ ВІСЬ (вихід дротів тягового двигуна M1: 260SC)  ▼",
        left_lbl="",
        right_lbl="",
    )
    ax.text(
        -7.6, 26.25, "ЛІВИЙ БОРТ (5,00 В та сині клемники моторів)",
        ha="center", va="center", fontsize=6.8, fontweight="bold", color="#334155",
        bbox=dict(boxstyle="round,pad=0.20", fc="#F8FAFC", ec="#94A3B8", lw=0.9),
    )
    ax.text(
        27.9, 26.25, "ПРАВИЙ БОРТ (тумблер SA1, батарея, INA226, XP1)",
        ha="center", va="center", fontsize=6.8, fontweight="bold", color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.20", fc="#FEF2F2", ec="#FCA5A5", lw=0.9),
    )

    # Star GND bare copper bus along column F (02F..24F) — clean unobstructed channel between regulators (A..E) and power/motor stage (G..R)
    draw_bus_trace(ax, [(2, "F"), (24, "F")], "#1E3A8A", lw=5.2, alpha=0.32, z=2.1)
    draw_bus_trace(ax, [(2, "F"), (24, "F")], "#1D4ED8", lw=2.0, alpha=0.95, z=2.3)
    for rg in (3, 4, 5, 8, 11, 13, 24):
        draw_pin_pad(ax, rg, "F", "", fc="#93C5FD", ec="#1E3A8A", z=3.2)

    # Key bus traces (dedicated well-separated lanes + explicit T-junction dots, zero collinearity!)
    # V_SYS (Red): J_BAT +BAT (04R) -> INA226 IN+ (05K, internally linked to edge screw clamp 08R) + VBUS jumper (12K);
    #              INA226 IN- (06K, internally linked to edge screw clamp 10R) -> C3+ (10I), U3+ (15O), U4 VIN+ (05B) & C1+ (03B)
    draw_bus_trace(ax, [(4, "R"), (4, "K"), (5, "K")], "#DC2626", lw=2.4, z=3.1)
    draw_bus_trace(ax, [(4, "K"), (4, 8.50), (12, 8.50), (12, "K")], "#DC2626", lw=1.5, ls="--", z=3.1)
    draw_junction_dot(ax, 4, "K", "#DC2626")
    # Internal shunt connections inside INA226 between 8-pin header (05K/06K) and right-edge screw terminal (08R/10R)
    draw_bus_trace(ax, [(5, "K"), (5, "P"), (8, "P"), (8, "R")], "#DC2626", lw=1.3, ls=":", alpha=0.75, z=3.05)
    draw_bus_trace(ax, [(6, "K"), (6, "O"), (10, "O"), (10, "R")], "#DC2626", lw=1.3, ls=":", alpha=0.75, z=3.05)
    # V_SYS distribution from 06K (IN-)
    draw_bus_trace(ax, [(6, "K"), (6, "I"), (10, "I")], "#DC2626", lw=2.4, z=3.1)
    draw_bus_trace(ax, [(6, 9.52), (12.48, 9.52), (12.48, 15.44), (15, 15.44), (15, "O")], "#DC2626", lw=2.3, z=3.1)
    draw_bus_trace(ax, [(6, "I"), (4.35, "I"), (4.35, "A"), (5, "A"), (5, "B")], "#DC2626", lw=2.2, z=3.1)
    draw_bus_trace(ax, [(4.35, "A"), (3, "A"), (3, "B")], "#DC2626", lw=1.9, z=3.1)
    draw_junction_dot(ax, 6, 9.52, "#DC2626")
    draw_junction_dot(ax, 6, "I", "#DC2626")
    draw_junction_dot(ax, 4.35, "A", "#DC2626")

    # +5V_LOGIC (Orange-Red): MT3608 VOUT+ (11B) -> C2+ (12B) -> around 13B via col A -> y=13.38 -> x=16.04 -> XP1:2 (15R)
    draw_bus_trace(ax, [(11, "B"), (12, "B"), (12, "A"), (13.38, "A"), (13.38, 16.04), (15, 16.04), (15, "R")], "#EA580C", lw=2.2, z=3.12)
    draw_junction_dot(ax, 12, "B", "#EA580C")

    # GND ties to Star GND column F (U3/XP1 GND runs along y=13.60, completely separated from I2C!)
    draw_bus_trace(ax, [(3, "F"), (3, "M"), (1, "M")], "#1E3A8A", lw=1.8, z=3.05)
    draw_bus_trace(ax, [(3, "M"), (3, "O"), (2, "O"), (2, "R")], "#1E3A8A", lw=1.9, z=3.05)
    draw_junction_dot(ax, 3, "M", "#1E3A8A")
    for r_tie, c_tie in [(4, "B"), (5, "E"), (11, "E"), (13, "B"), (8, "K"), (11, "I")]:
        draw_bus_trace(ax, [(r_tie, c_tie), (r_tie, "F")], "#1E3A8A", lw=1.8, z=3.05)
    draw_bus_trace(ax, [(24, "C"), (24, "F")], "#1E3A8A", lw=1.5, ls="--", z=3.05)
    draw_bus_trace(ax, [(13.60, "F"), (13.60, 15.74), (16, 15.74), (16, "O")], "#1E3A8A", lw=1.8, z=3.05)
    draw_bus_trace(ax, [(14, 15.74), (14, "R")], "#1E3A8A", lw=1.8, z=3.05)
    draw_junction_dot(ax, 13.60, "F", "#1E3A8A")
    draw_junction_dot(ax, 14, 15.74, "#1E3A8A")

    # I2C + ALE + +3V3 between INA226 8-pin header (07K..11K) and XP1 (16R..19R) in separated horizontal & vertical lanes
    draw_bus_trace(ax, [(7, "K"), (7, 9.90), (12.66, 9.90), (12.66, 16.34), (16, 16.34), (16, "R")], "#9333EA", lw=1.7, z=3.1)
    draw_bus_trace(ax, [(9, "K"), (9, 10.18), (12.84, 10.18), (12.84, 17.42), (19, 17.42), (19, "R")], "#DB2777", lw=1.6, z=3.1)
    draw_bus_trace(ax, [(10, "K"), (10, 10.46), (13.02, 10.46), (13.02, 17.08), (18, 17.08), (18, "R")], "#0284C7", lw=1.7, z=3.1)
    draw_bus_trace(ax, [(11, "K"), (11, 10.74), (13.20, 10.74), (13.20, 16.74), (17, 16.74), (17, "R")], "#16A34A", lw=1.7, z=3.1)

    # 4x PWM from XP1 (20R..23R) to U3 (17O..20O) in planar nested staircase lanes x=16.46..15.50 (ZERO crossings!)
    draw_bus_trace(ax, [(20, "R"), (20, 16.46), (17, 16.46), (17, "O")], "#7C3AED", lw=1.6, z=3.15)
    draw_bus_trace(ax, [(21, "R"), (21, 16.14), (18, 16.14), (18, "O")], "#D97706", lw=1.6, z=3.15)
    draw_bus_trace(ax, [(22, "R"), (22, 15.82), (19, 15.82), (19, "O")], "#475569", lw=1.6, z=3.15)
    draw_bus_trace(ax, [(23, "R"), (23, 15.50), (20, 15.50), (20, "O")], "#0D9488", lw=1.6, z=3.15)

    # 4x Motor output traces from U3 (col G) to BLUE EDGE SCREW TERMINALS J_M1 (01G, 01I) and J_M2 (24G, 24I)
    draw_bus_trace(ax, [(15, "G"), (1, "G")], "#78350F", lw=2.2, z=3.15)
    draw_bus_trace(ax, [(16, "G"), (16, "H"), (2.82, "H"), (2.82, "I"), (1, "I")], "#334155", lw=2.1, z=3.15)
    draw_bus_trace(ax, [(20, "G"), (24, "G")], "#CA8A04", lw=2.1, z=3.15)
    draw_bus_trace(ax, [(19, "G"), (19, "H"), (22.18, "H"), (22.18, "I"), (24, "I")], "#0284C7", lw=2.0, z=3.15)

    # Module outlines — ALL terminals placed directly on the outer edges of the 70x50 mm perfboard!
    draw_mod_outline(ax, 1, "M", 2, "N", "XS1", fc="#FEF3C7", ec="#D97706", tc="#92400E", fs=5.8, title_dy=0.68)
    draw_screw_terminal_2p_v(ax, 2, 3, 4, col_in="Q", col_edge="R", fc="#16A34A", ec="#14532D", label="J_BAT\n(2EDG 2P)")

    # U1: INA226 — exact 8x8 square (05K..12R = 20.3 x 20.3 mm), blue 2P screw terminal + 2x Ø2.5 mm holes on right edge R!
    draw_mod_outline(
        ax, 5, "K", 12, "R",
        "U1: INA226\n(8×8 отворів, 0x41)",
        fc="#EDE9FE", ec="#6D28D9", tc="#4C1D95", fs=5.9, pad_xy=0.42, title_dy=2.25,
    )
    # Onboard blue 2-pin screw terminal of INA226 flush on right edge R (08R=IN+, 09R=skipped, 10R=IN-)
    draw_screw_terminal_2p_v(ax, 8, 9, 10, col_in="Q", col_edge="R", fc="#2563EB", ec="#1E3A8A")
    ax.text(16.46, 9.0, "R100", ha="right", va="center", fontsize=4.8, fontweight="bold", color="#1E3A8A", zorder=4.5)
    # Two Ø2.5 mm mounting holes of INA226 at outer right corners 05R and 12R
    for (irow, ildy) in [(5, 0.48), (12, -0.48)]:
        ix, iy = pxy(irow, "R")
        ihex = patches.RegularPolygon(
            (ix, iy), numVertices=6, radius=0.40, orientation=0.52,
            facecolor="#FEF08A", edgecolor="#B45309", lw=1.05, zorder=4.2,
        )
        ihole = patches.Circle((ix, iy), radius=0.19, facecolor="#FFFFFF", edgecolor="#334155", lw=0.9, zorder=4.3)
        ax.add_patch(ihex)
        ax.add_patch(ihole)
        ax.text(ix - 0.58, iy + ildy, "Ø2,5", ha="center", va="center", fontsize=4.3, fontweight="bold",
                color="#92400E", bbox=dict(boxstyle="round,pad=0.04", fc="#FFFBEB", ec="none", alpha=0.88), zorder=4.5)

    draw_mod_outline(ax, 14, "R", 23, "R", "", fc="#DDD6FE", ec="#5B21B6", tc="#4C1D95")

    # TWO SEPARATE BLUE 2-PIN SCREW TERMINALS (ВП301-5.0-02P / DT-166-5,0-2P):
    # 1) J_M1 flush on REAR edge (01G..02I, pins 01G & 01I, hole 01H skipped)
    draw_blue_screw_terminal_2p_h(ax, edge_row=1, inner_row=2, col_l="G", col_mid="H", col_r="I", mouth_dir="down")
    ax.text(
        9.82, 1.50, "J_M1 (синій 2P)\n01G:M1+ | 01I:M1−",
        ha="left", va="center", fontsize=4.9, fontweight="bold", color="#1E3A8A",
        bbox=dict(boxstyle="round,pad=0.09", fc="#EFF6FF", ec="#1D4ED8", lw=0.85), zorder=6.2,
    )
    # 2) J_M2 flush on FRONT edge (23G..24I, pins 24G & 24I, hole 24H skipped)
    draw_blue_screw_terminal_2p_h(ax, edge_row=24, inner_row=23, col_l="G", col_mid="H", col_r="I", mouth_dir="up")
    ax.text(
        9.82, 23.50, "J_M2 (синій 2P)\n24G:MR | 24I:ML",
        ha="left", va="center", fontsize=4.9, fontweight="bold", color="#1E3A8A",
        bbox=dict(boxstyle="round,pad=0.09", fc="#EFF6FF", ec="#1D4ED8", lw=0.85), zorder=6.2,
    )

    # U3: Motor driver PCB ~21 x 24 mm (placed horizontally as ~24 x 21 mm = 9 cols G..O x 8 rows 14..21)
    draw_mod_outline(
        ax, 14, "G", 21, "O",
        "U3: MX1508\nдрайвер двигунів\n(~21 × 24 мм, 9×8)",
        fc="#FFEDD5", ec="#C2410C", tc="#7C2D12", fs=6.1, pad_xy=0.42, title_dy=0.0,
    )
    add_cap_el_v(ax, 10, 11, "I", "C3")

    add_cap_el_v(ax, 3, 4, "B", "C1")
    draw_mod_outline(ax, 5, "A", 11, "E", "U4: MT3608 #1\n3,6 → 5,00 В\n(+5V_LOGIC)", fc="#DBEAFE", ec="#1D4ED8", tc="#1E3A8A", fs=6.5)
    add_cap_el_v(ax, 12, 13, "B", "C2")

    # Reserved 2nd MT3608 (#2 for camera) + XS3_CAM flush on front edge (24B, 24C)
    draw_mod_outline(ax, 16, "A", 22, "E", "РЕЗЕРВ U5:\nMT3608 #2\n(+5V_CAM)", fc="#F0F9FF", ec="#0284C7", tc="#0369A1",
                     ls="--", alpha=0.65, fs=6.4)
    draw_mod_outline(ax, 24, "B", 24, "C", "", fc="#E0F2FE", ec="#0284C7", ls="--", pad_xy=0.30)
    draw_pin_pad(ax, 24, "B", "+5V_CAM", side="B", fc="#FED7AA", fs=4.2, dist=0.54)
    draw_pin_pad(ax, 24, "C", "GND", side="B", fc="#CBD5E1", fs=4.4, dist=0.54)

    # Pin-by-pin pads & labels (clear of border row numbers and column letters!)
    # XS1 (rear edge 01M, 01N) & J_BAT (right edge 02R, 04R; 03R skipped)
    draw_pin_pad(ax, 1, "M", "GND", side="T", fc="#CBD5E1", ec="#1E293B", fs=4.5, dist=0.33)
    draw_pin_pad(ax, 1, "N", "XS1+", side="R", fc="#FDE68A", ec="#B45309", fs=4.8, dist=0.34)
    draw_pin_pad(ax, 2, "R", "BAT−", side="R", fc="#CBD5E1", ec="#1E293B", dist=2.18)
    draw_pin_pad(ax, 4, "R", "+BAT", side="R", fc="#FCA5A5", ec="#DC2626", tc="#991B1B", dist=2.18)

    # U1: INA226 8-pin header on col K (05K..12K) + 2 screw clamps on right edge col R (08R, 10R; 09R skipped)
    for r_ina, lbl_ina, col_ina in [
        (5, "IN+", "#FCA5A5"),
        (6, "IN−(V_SYS)", "#FECACA"),
        (7, "VS(+3V3)", "#DDD6FE"),
        (8, "GND", "#CBD5E1"),
        (9, "ALE", "#FBCFE8"),
        (10, "SCL", "#BAE6FD"),
        (11, "SDA", "#BBF7D0"),
        (12, "VBUS", "#FCA5A5"),
    ]:
        draw_pin_pad(ax, r_ina, "K", lbl_ina, side="R", fc=col_ina, fs=4.8, dist=0.32)
    draw_pin_pad(ax, 8, "R", "IN+", side="R", fc="#FCA5A5", ec="#DC2626", tc="#991B1B", fs=5.1, dist=2.18)
    draw_pin_pad(ax, 10, "R", "IN−(V_SYS)", side="R", fc="#FCA5A5", ec="#DC2626", tc="#991B1B", fs=4.9, dist=2.18)

    # XP1 (14R..23R) 10-pin stack connector
    xp1_pins = [
        (14, "1:GND", "#CBD5E1"),
        (15, "2:+5V", "#FED7AA"),
        (16, "3:+3V3", "#DDD6FE"),
        (17, "4:SDA", "#BBF7D0"),
        (18, "5:SCL", "#BAE6FD"),
        (19, "6:ALE", "#FBCFE8"),
        (20, "7:DRV1(D25)", "#DDD6FE"),
        (21, "8:DRV2(D26)", "#FED7AA"),
        (22, "9:STR3(D27)", "#E2E8F0"),
        (23, "10:STR4(D33)", "#CCFBF1"),
    ]
    for rx, plbl, pfc in xp1_pins:
        draw_pin_pad(ax, rx, "R", plbl, side="R", fc=pfc, fs=5.3, dist=2.18)

    # Soldered pins inside blue edge screw terminals J_M1 (01G, 01I) & J_M2 (24G, 24I)
    draw_pin_pad(ax, 1, "G", "", fc="#FCA5A5", ec="#DC2626")
    draw_pin_pad(ax, 1, "I", "", fc="#E2E8F0", ec="#0F172A")
    ax.text(6.62, 1.36, "+", ha="center", va="center", fontsize=5.2, fontweight="bold", color="#FFFFFF", zorder=4.8)
    ax.text(9.38, 1.36, "−", ha="center", va="center", fontsize=5.6, fontweight="bold", color="#FFFFFF", zorder=4.8)

    draw_pin_pad(ax, 24, "G", "", fc="#FEF08A", ec="#CA8A04")
    draw_pin_pad(ax, 24, "I", "", fc="#F8FAFC", ec="#0284C7")
    ax.text(6.64, 23.66, "R", ha="center", va="center", fontsize=4.6, fontweight="bold", color="#FFFFFF", zorder=4.8)
    ax.text(9.38, 23.66, "L", ha="center", va="center", fontsize=4.6, fontweight="bold", color="#FFFFFF", zorder=4.8)

    # U3: MX1508 (~21x24 mm, 14G..21O) pins
    draw_pin_pad(ax, 15, "G", "A1", side="B", fc="#FCA5A5", fs=5.0, dist=0.33)
    draw_pin_pad(ax, 16, "G", "A2", side="T", fc="#CBD5E1", fs=5.0, dist=0.33)
    draw_pin_pad(ax, 19, "G", "B2", side="B", fc="#F8FAFC", fs=5.0, dist=0.33)
    draw_pin_pad(ax, 20, "G", "B1", side="T", fc="#FEF08A", fs=5.0, dist=0.33)

    draw_pin_pad(ax, 15, "O", "+(V_SYS)", side="L", fc="#FCA5A5", fs=4.7, dist=0.33)
    draw_pin_pad(ax, 16, "O", "−(GND)", side="L", fc="#CBD5E1", fs=4.7, dist=0.33)
    draw_pin_pad(ax, 17, "O", "IN1", side="L", fc="#DDD6FE", fs=5.0, dist=0.33)
    draw_pin_pad(ax, 18, "O", "IN2", side="L", fc="#FED7AA", fs=5.0, dist=0.33)
    draw_pin_pad(ax, 19, "O", "IN3", side="L", fc="#E2E8F0", fs=5.0, dist=0.33)
    draw_pin_pad(ax, 20, "O", "IN4", side="L", fc="#CCFBF1", fs=5.0, dist=0.33)

    # U4: MT3608 4 corner pads
    draw_pin_pad(ax, 5, "B", "VIN+", side="R", fc="#FCA5A5", dist=0.34)
    draw_pin_pad(ax, 5, "E", "VIN−", side="T", fc="#CBD5E1", dist=0.34)
    draw_pin_pad(ax, 11, "B", "VOUT+", side="R", fc="#FED7AA", ec="#EA580C", dist=0.34)
    draw_pin_pad(ax, 11, "E", "VOUT−", side="B", fc="#CBD5E1", dist=0.34)

    # Clean perimeter callouts — TWO SEPARATE BLUE CALLOUTS for J_M1 (bottom) and J_M2 (top)!
    callout_xy(ax, 6.42, 1.50, -7.6, 1.50,
               "Синій клемник J_M1 (ВП301 / DT-166, 2P):\nзадній край — 01G (M1+ черв), 01I (M1− чорн),\nотвір 01H пустий (крок 5,0 мм, тяга 260SC)",
               ec="#1D4ED8", fc="#EFF6FF", tc="#1E3A8A", fs=6.8)
    callout_xy(ax, 0.58, 8.50, -7.6, 8.50,
               "U4 MT3608 #1 (05A..11E) + C1, C2:\nвиставити рівно 5,00 В ± 0,05 В\nдо встановлення Ярусу 2!",
               ec="#1D4ED8", fc="#EFF6FF", fs=6.9)
    callout_xy(ax, 6.00, 14.50, -7.6, 14.50,
               "Шина Star GND (02F..24F):\nсуцільна мідна жила 22 AWG",
               ec="#1E3A8A", fc="#EFF6FF", fs=6.9)
    callout_xy(ax, 0.58, 19.20, -7.6, 19.20,
               "Резерв U5 (16A..22E) + XS3_CAM (24B,C):\nокремий MT3608 #2 (+5V_CAM) на краю\nдля майбутньої ESP32-CAM",
               ec="#0284C7", fc="#F0F9FF", fs=6.8)
    callout_xy(ax, 6.42, 23.48, -7.6, 23.48,
               "Синій клемник J_M2 (ВП301 / DT-166, 2P):\nпередній край — 24G (MR жовт), 24I (ML біл),\nотвір 24H пустий (крок 5,0 мм, кермо F130)",
               ec="#1D4ED8", fc="#EFF6FF", tc="#1E3A8A", fs=6.8)

    callout_xy(ax, 18.40, 3.48, 28.6, 3.48,
               "Рознімний J_BAT (2EDG-5.08-2P-R: 02R, 04R,\n03R пустий) та XS1 (JST SM-2P: 01M, 01N):\nввід 3S Ni-MH і заряд у положенні OFF",
               ec="#15803D", fc="#F0FDF4", tc="#14532D", fs=6.8)
    callout_xy(ax, 18.40, 9.48, 28.6, 9.48,
               "U1 INA226 (квадрат 8×8 = 05K..12R):\nсиній клемник R100 (08R, 10R; 09R пустий)\n+ 2×Ø2,5 (05R, 12R) на краю; 8 штирів 05K..12K",
               ec="#6D28D9", fc="#F5F3FF", fs=6.8)
    callout_xy(ax, 18.00, 23.48, 28.6, 23.48,
               "Міжплатна колодка XP1 (14R..23R, 10 pin):\nживлення, I²C та 4×ШІМ на U3 MX1508\n(~21×24 мм, 14G..21O; стійки M2,5 TP2,5-25)",
               ec="#5B21B6", fc="#F5F3FF", fs=6.8)

    ax.set_xlim(-13.8, 35.3)
    ax.set_ylim(-2.1, 27.4)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.35)
    out = IMG_DIR / "cada-poc-main-floor1-pinout.png"
    fig.savefig(out, dpi=300, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


def gen_poc_main_floor2_pinout():
    """Generate 300-DPI pin-accurate mounting layout for Main Stack 70x50 mm — Floor 2 (ESP32 + Reserved OLED 0.96)."""
    fig, ax = plt.subplots(figsize=(13.4, 13.2), dpi=300)
    draw_perfboard_grid_v(
        ax, 18, 24,
        "▲  УПЕРЕД: роз'єм XP2 (J_NOSE) до переднього стека 60 × 40 мм  ▲",
        "▼  ЗАДНІЙ КРАЙ ОСНОВНОГО СТЕКА 70 × 50 мм (Ярус 2 на стійках M2,5)  ▼",
        left_lbl="ЛІВИЙ БОРТ\n(вільний вхід\nкабелю USB-C)",
        right_lbl="ПРАВИЙ БОРТ\n(виліт антени\nта колодка XP1)",
    )

    # Copper keep-out zone under protruding 2.4 GHz antenna (03R..11R) — leaves R pads, ESP32 body, and row numbers 100% uncovered!
    keepout = patches.Rectangle((17.64, 2.60), 0.72, 8.80, facecolor="#FEF2F2", edgecolor="#EF4444", lw=1.15, ls=":", alpha=0.82, zorder=1.35)
    ax.add_patch(keepout)

    # U2: ESP32-DOWD-V3 (transverse at rows 02..12: L15..L1 in 12C..12Q, R15..R1 in 02C..02Q; ends at x=17.42 clear of col R!)
    esp_pcb = patches.FancyBboxPatch(
        (2.15, 1.55), 15.27, 10.90,
        boxstyle="round,pad=0.04,rounding_size=0.25",
        facecolor="#1E293B", edgecolor="#0F172A", lw=1.8, alpha=0.88, zorder=2.8,
    )
    ax.add_patch(esp_pcb)
    usbc = patches.Rectangle((1.45, 5.60), 1.15, 2.80, facecolor="#CBD5E1", edgecolor="#475569", lw=1.2, zorder=3.2)
    ax.add_patch(usbc)
    ax.text(2.02, 7.00, "USB\nC", ha="center", va="center", fontsize=5.5, fontweight="bold", color="#0F172A", zorder=3.5)

    # Protruding 2.4 GHz PCB antenna overhanging past the right PCB edge in rows 04..10 (neck lines at y=4.50 and y=9.50 between row numbers!)
    ax.plot([17.42, 20.15], [4.50, 4.50], color="#F59E0B", lw=1.3, ls="--", zorder=2.6)
    ax.plot([17.42, 20.15], [9.50, 9.50], color="#F59E0B", lw=1.3, ls="--", zorder=2.6)
    ant = patches.FancyBboxPatch(
        (20.15, 4.00), 2.20, 6.00,
        boxstyle="round,pad=0.03,rounding_size=0.18",
        facecolor="#334155", edgecolor="#F59E0B", lw=1.5, zorder=3.2,
    )
    ax.add_patch(ant)
    ax.text(21.25, 7.00, "PCB\nANT\n2,4 ГГц", ha="center", va="center", fontsize=5.4, fontweight="bold", color="#FDE68A", zorder=3.5)

    ax.text(
        9.80, 6.45,
        "U2: ESP32-DOWD-V3 (30 pin, крок рядів 02..12 = 25,4 мм)\nВерхня панелька PBS-1x15 (12C..12Q) — Лівий ряд L15..L1\nНижня панелька PBS-1x15 (02C..02Q) — Правий ряд R15..R1",
        ha="center", va="center", fontsize=6.5, fontweight="bold", color="#F8FAFC", zorder=3.4,
    )

    # All 15 Upper Socket Pins (Row 12: L15..L1 in C..Q — labels tucked inside U2 PCB so row 13 OLED window is 100% clear!)
    l_pins = [
        ("C", "VIN", "#FCA5A5"), ("D", "GND", "#CBD5E1"), ("E", "D13", "#E2E8F0"),
        ("F", "D12*", "#FEE2E2"), ("G", "D14", "#E2E8F0"), ("H", "D27", "#DDD6FE"),
        ("I", "D26", "#FED7AA"), ("J", "D25", "#DDD6FE"), ("K", "D33", "#CCFBF1"),
        ("L", "D32", "#E2E8F0"), ("M", "D35", "#E2E8F0"), ("N", "D34", "#FBCFE8"),
        ("O", "VN", "#E2E8F0"), ("P", "VP", "#E2E8F0"), ("Q", "EN", "#E2E8F0"),
    ]
    for c_ch, plbl, pfc in l_pins:
        draw_pin_pad(ax, 12, c_ch, plbl, side="B", fc=pfc, fs=4.9, dist=0.35, rot=55)

    # All 15 Lower Socket Pins (Row 02: R15..R1 in C..Q)
    r_pins = [
        ("C", "3V3", "#DDD6FE"), ("D", "GND", "#CBD5E1"), ("E", "D15*", "#FEE2E2"),
        ("F", "D2", "#E2E8F0"), ("G", "D4", "#E2E8F0"), ("H", "D16", "#FED7AA"),
        ("I", "D17", "#FED7AA"), ("J", "D5*", "#FEE2E2"), ("K", "D18", "#BAE6FD"),
        ("L", "D19", "#BAE6FD"), ("M", "D21(SDA)", "#BBF7D0"), ("N", "RX0", "#E2E8F0"),
        ("O", "TX0", "#E2E8F0"), ("P", "D22(SCL)", "#BAE6FD"), ("Q", "D23", "#FEF08A"),
    ]
    for c_ch, plbl, pfc in r_pins:
        draw_pin_pad(ax, 2, c_ch, plbl, side="B", fc=pfc, fs=4.9, dist=0.35, rot=55)

    # Auxiliary PoC parts on Floor 2 (completely outside 14E..23N OLED seat!)
    # JP1 (JP_VIN) at 14B..15C (pads at 14B & 15B; +5V_LOGIC routed cleanly along col A -> XP2:2 at 24D!)
    draw_mod_outline(ax, 14, "B", 15, "C", "", fc="#FEF08A", ec="#CA8A04", tc="#713F12", fs=6.1)
    ax.text(3.05, 14.5, "JP1\nVIN", ha="center", va="center", fontsize=5.8, fontweight="bold", color="#713F12", zorder=3.6)
    draw_pin_pad(ax, 14, "B", "до VIN", side="L", fc="#FCA5A5", fs=5.0)
    draw_pin_pad(ax, 15, "B", "+5V", side="L", fc="#FED7AA", fs=5.0)
    draw_bus_trace(ax, [(12, "C"), (14, "B")], "#DC2626", lw=2.0, z=3.5)
    draw_bus_trace(ax, [(15, "B"), (15, "A"), (23.52, "A"), (23.52, "D"), (24, "D")], "#EA580C", lw=1.7, ls="--", z=3.5)
    ax.text(2.45, 23.52, "+5V_LOGIC → XP2:2", ha="center", va="center", fontsize=4.8, fontweight="bold",
            color="#9A3412", bbox=dict(boxstyle="round,pad=0.10", fc="#FFF7ED", ec="#EA580C", lw=0.7), zorder=4.6)

    # C4 (10 uF) + C5 (100 nF) near 02C (3V3) / 02D (GND) at 01A..01B
    draw_mod_outline(ax, 1, "A", 2, "B", "C4+C5\n3V3", fc="#DBEAFE", ec="#1D4ED8", tc="#1E3A8A", fs=5.6)
    draw_bus_trace(ax, [(2, "B"), (2, "C")], "#9333EA", lw=1.8, z=3.5)
    draw_bus_trace(ax, [(1, "B"), (1, "D"), (2, "D")], "#1E3A8A", lw=1.8, z=3.5)

    # R1 (10 kOhm pull-up for D34 / INA_ALERT to +3V3) at 16P..18Q — ALE routed cleanly in empty buffer col O (zero crossing of XP1!)
    draw_mod_outline(ax, 16, "P", 18, "Q", "R1\n10к", fc="#FCE7F3", ec="#BE185D", tc="#831843", fs=5.5, pad_xy=0.34)
    draw_pin_pad(ax, 16, "Q", "+3V3", side="B", fc="#DDD6FE", fs=4.8, dist=0.34)
    draw_pin_pad(ax, 18, "P", "ALE", side="T", fc="#FBCFE8", fs=4.8, dist=0.34)
    draw_bus_trace(ax, [(16, "Q"), (16, "R")], "#9333EA", lw=1.7, z=3.5)
    draw_bus_trace(ax, [(12, "N"), (13, "N"), (13, "O"), (19, "O"), (19, "R")], "#DB2777", lw=1.6, z=3.5)
    draw_bus_trace(ax, [(18, "P"), (18, "O")], "#DB2777", lw=1.6, z=3.5)
    draw_junction_dot(ax, 18, "O", "#DB2777", z=4.0)

    # RESERVED FOOTPRINT FOR SMALL DISPLAY: exact 10x10 holes (14E..23N) for 26 x 26 mm OLED PCB with 4 corner Ø2.5 mm holes!
    draw_mod_outline(
        ax, 14, "E", 23, "N",
        "ЗАРЕЗЕРВОВАНО ПІД ДИСПЛЕЙ OLED 0,96\"\nU5: SSD1306 (плата 26 × 26 мм, 128×64, I²C 0x3C)\nПоле 14E..23N (10 × 10 отворів)\n4 кутові отвори Ø2,5 мм: 14E, 14N, 23E, 23N",
        fc="#DCFCE7", ec="#15803D", tc="#14532D", ls="--", lw=1.9, alpha=0.80, fs=6.0, pad_xy=0.45, title_dy=-0.75,
    )
    # 4 corner Ø2,5 mm (M2,5) mounting holes/standoffs of the 26x26 mm OLED PCB at 14E, 14N, 23E, 23N
    for (orow, ocol, ldx, ldy) in [(14, "E", 0.58, 0.45), (14, "N", -0.58, 0.45), (23, "E", 0.58, -0.45), (23, "N", -0.58, -0.45)]:
        ox, oy = pxy(orow, ocol)
        ohex = patches.RegularPolygon(
            (ox, oy), numVertices=6, radius=0.42, orientation=0.52,
            facecolor="#FEF08A", edgecolor="#B45309", lw=1.1, zorder=4.2,
        )
        ohole = patches.Circle((ox, oy), radius=0.20, facecolor="#FFFFFF", edgecolor="#334155", lw=0.95, zorder=4.3)
        ax.add_patch(ohex)
        ax.add_patch(ohole)
        ax.text(ox + ldx, oy + ldy, "Ø2,5", ha="center", va="center", fontsize=4.5, fontweight="bold",
                color="#92400E", bbox=dict(boxstyle="round,pad=0.05", fc="#FFFBEB", ec="none", alpha=0.85), zorder=4.5)

    # 4-pin female header J_OLED (PBS-1x4) centered symmetrically at 23H..23K (3 + 4 + 3 = 10 holes!)
    draw_mod_outline(ax, 23, "H", 23, "K", "", fc="#BBF7D0", ec="#166534", lw=1.4, pad_xy=0.34, z=3.4)
    oled_pins = [
        ("H", "GND", "#CBD5E1"),
        ("I", "VCC(3V3)", "#DDD6FE"),
        ("J", "SCL", "#BAE6FD"),
        ("K", "SDA", "#BBF7D0"),
    ]
    for och, olbl, ofc in oled_pins:
        draw_pin_pad(ax, 23, och, olbl, side="B", fc=ofc, fs=5.0, dist=0.36, rot=35, z=4.8)

    # XP1 (14R..23R) vertical mating connector from Floor 1 (+ pass-through to optional Floor 3)
    draw_mod_outline(ax, 14, "R", 23, "R", "", fc="#DDD6FE", ec="#5B21B6")
    xp1_f2 = [
        (14, "1:GND", "#CBD5E1"), (15, "2:+5V", "#FED7AA"), (16, "3:+3V3", "#DDD6FE"),
        (17, "4:SDA", "#BBF7D0"), (18, "5:SCL", "#BAE6FD"), (19, "6:ALE(D34)", "#FBCFE8"),
        (20, "7:DRV1(D25)", "#DDD6FE"), (21, "8:DRV2(D26)", "#FED7AA"),
        (22, "9:STR3(D27)", "#E2E8F0"), (23, "10:STR4(D33)", "#CCFBF1"),
    ]
    for rx, plbl, pfc in xp1_f2:
        draw_pin_pad(ax, rx, "R", plbl, side="R", fc=pfc, fs=5.2, dist=2.18)

    # XP2 (J_NOSE, 11-pin bridge 24C..24M to Front 60x40 mm Stack — carries ALL front signals!)
    draw_mod_outline(ax, 24, "C", 24, "M", "", fc="#E0F2FE", ec="#0284C7", pad_xy=0.34)
    xp2_pins = [
        ("C", "1:GND", "#CBD5E1"), ("D", "2:+5V", "#FED7AA"), ("E", "3:+3V3", "#DDD6FE"),
        ("F", "4:SCL", "#BAE6FD"), ("G", "5:SDA", "#BBF7D0"), ("H", "6:XSH_F", "#BAE6FD"),
        ("I", "7:TX2", "#FED7AA"), ("J", "8:RX2", "#FED7AA"), ("K", "9:SERVO", "#E2E8F0"),
        ("L", "10:SR505", "#FEF08A"), ("M", "11:HL1", "#FEF9C3"),
    ]
    for xch, xlbl, xfc in xp2_pins:
        draw_pin_pad(ax, 24, xch, xlbl, side="T", fc=xfc, fs=4.8, dist=0.98, rot=55)

    # Exact orthogonal SCL/SDA connections between J_OLED (23J, 23K) and XP2 (24F, 24G) rendered above outlines!
    draw_bus_trace(ax, [(23, "J"), (23.48, "J"), (23.48, "F"), (24, "F")], "#0284C7", lw=1.5, ls="--", z=3.6)
    draw_bus_trace(ax, [(23, "K"), (23.62, "K"), (23.62, "G"), (24, "G")], "#16A34A", lw=1.5, ls="--", z=3.6)

    # Clean perimeter callouts
    callout_xy(ax, 1.6, 14.5, -7.4, 14.5,
               "JP1 JP_VIN (14B–15B):\nзнімати перед вмиканням\nкабелю USB-C зліва!",
               ec="#CA8A04", fc="#FEFCE8")
    callout_xy(ax, 1.5, 6.5, -7.4, 6.5,
               "Вхід USB Type-C з лівого борту:\nдоступний без розбирання\n2- і 3-поверхового стека",
               ec="#1E293B", fc="#F8FAFC")
    callout_xy(ax, 1.5, 1.5, -7.4, 1.0,
               "Фільтр C4+C5 (10 мкФ + 100 нФ):\nвпритул до 02C (3V3) і 02D (GND)",
               ec="#1D4ED8", fc="#EFF6FF")
    callout_xy(ax, 4.55, 19.0, -7.4, 21.0,
               "Резерв OLED 0,96\" (плата 26×26 мм, 14E..23N):\n10×10 отворів, 4 кутові отвори Ø2,5 мм\n(14E, 14N, 23E, 23N) + J_OLED (23H..23K)",
               ec="#15803D", fc="#F0FDF4")
    callout_xy(ax, 18.0, 23.48, 28.8, 23.85,
               "XP1 (14R..23R, 10 pin):\nнаскрізна колодка Ярус 1 ↔ Ярус 2\n(+ вихід на опційний Ярус 3)",
               ec="#5B21B6", fc="#F5F3FF")
    callout_xy(ax, 22.35, 7.0, 29.0, 7.0,
               "Антена 2,4 ГГц виступає за край у рядах 04..10;\nсмуга отворів 03R..11R без міді й дротів",
               ec="#D97706", fc="#FFFBEB")
    # Orthogonal R1 callout routed cleanly through empty gap y=13.45 below 14R (1:GND) and above row 13!
    ax.text(
        29.0, 13.45,
        "R1 = 10 кОм (16Q–18P):\nзовнішня підтяжка D34 (INA_ALE) до +3V3",
        ha="center", va="center", fontsize=7.1, fontweight="bold", color="#0F172A",
        bbox=dict(boxstyle="round,pad=0.26", fc="#FDF2F8", ec="#BE185D", lw=1.15), zorder=6.0,
    )
    ax.plot([23.55, 16.35], [13.45, 13.45], color="#BE185D", lw=1.15, zorder=5.8)
    ax.annotate(
        "", xy=(16.35, 15.65), xytext=(16.35, 13.45),
        arrowprops=dict(arrowstyle="->", color="#BE185D", lw=1.15, shrinkA=0, shrinkB=2), zorder=5.8,
    )

    ax.set_xlim(-13.4, 35.6)
    ax.set_ylim(-3.2, 29.2)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.35)
    out = IMG_DIR / "cada-poc-main-floor2-pinout.png"
    fig.savefig(out, dpi=300, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


def gen_poc_front_60x40_pinout():
    """Generate 300-DPI pin-accurate mounting layout for Front 60x40 mm Stack (20x14 holes, 2 floors on M2.5 standoffs)."""
    fig, ax = plt.subplots(figsize=(15.4, 11.4), dpi=300)

    # Left board (x_off = 0): Front Floor F1 (60x40 mm, 20 rows x 14 cols A..N — Sensor & Bridge Deck)
    draw_perfboard_grid_v(
        ax, 14, 20,
        "▲  ПЕРЕДНІЙ БАМПЕР (Плата F1: 60×40 мм, Ярус 1 носа)  ▲",
        "▼  ДО ОСНОВНОГО СТЕКА 70×50 мм (вхід XP2_IN)  ▼",
        x_off=0.0,
    )

    # Star GND_F along column C (01C..17C) on F1 — connects directly to 01C (1:GND), 20F (TOF GND), 05N (XF1:1 GND)!
    draw_bus_trace(ax, [(1, "C"), (17, "C")], "#1E3A8A", lw=4.5, alpha=0.30, x_off=0.0, z=2.1)
    draw_bus_trace(ax, [(1, "C"), (17, "C"), (17, "F"), (20, "F")], "#1D4ED8", lw=1.8, alpha=0.95, x_off=0.0, z=2.3)
    draw_bus_trace(ax, [(5, "C"), (5, "N")], "#1D4ED8", lw=1.6, ls="--", x_off=0.0, z=2.3)

    # XP2_IN (01C..01M, 11-pin input from Main Floor 2)
    draw_mod_outline(ax, 1, "C", 1, "M", "", fc="#E0F2FE", ec="#0284C7", x_off=0.0, pad_xy=0.36)
    xp2_in = [
        ("C", "1:GND", "#CBD5E1"), ("D", "2:+5V", "#FED7AA"), ("E", "3:+3V3", "#DDD6FE"),
        ("F", "4:SCL", "#BAE6FD"), ("G", "5:SDA", "#BBF7D0"), ("H", "6:XSH_F", "#BAE6FD"),
        ("I", "7:CAM_RX", "#FED7AA"), ("J", "8:CAM_TX", "#FED7AA"), ("K", "9:SERVO", "#E2E8F0"),
        ("L", "10:SR505", "#FEF08A"), ("M", "11:HL1", "#FEF9C3"),
    ]
    for xch, xlbl, xfc in xp2_in:
        draw_pin_pad(ax, 1, xch, xlbl, side="T", fc=xfc, fs=4.7, x_off=0.0, dist=0.38, rot=55)

    # Vertical stack connector XF1 (05N..12N, 8-pin to Front Floor F2 on M2.5 standoffs)
    draw_mod_outline(ax, 5, "N", 12, "N", "", fc="#BAE6FD", ec="#0369A1", x_off=0.0)
    xf1_pins = [
        (5, "1:GND", "#CBD5E1"), (6, "2:+5V_LOG", "#FED7AA"), (7, "3:+3V3", "#DDD6FE"),
        (8, "4:SCL", "#BAE6FD"), (9, "5:SDA", "#BBF7D0"), (10, "6:CAM_RX", "#FED7AA"),
        (11, "7:CAM_TX", "#FED7AA"), (12, "8:SERVO", "#E2E8F0"),
    ]
    for rx, xlbl, xfc in xf1_pins:
        draw_pin_pad(ax, rx, "N", xlbl, side="R", fc=xfc, fs=4.9, x_off=0.0, dist=2.15)

    # Reserved sensors on F1
    # J_TOF_F (20E..20I): Front VL53L0X #1 (0x30)
    draw_mod_outline(ax, 18, "E", 20, "I", "РЕЗЕРВ J_TOF_F (VL53L0X 0x30)", fc="#F0FDF4", ec="#15803D", tc="#14532D",
                     ls="--", fs=5.4, x_off=0.0, title_dy=-0.92)
    for tch, tlbl, tfc in [("E", "3V3", "#DDD6FE"), ("F", "GND", "#CBD5E1"), ("G", "SCL", "#BAE6FD"),
                           ("H", "SDA", "#BBF7D0"), ("I", "XSH", "#FBCFE8")]:
        draw_pin_pad(ax, 20, tch, tlbl, side="B", fc=tfc, fs=4.9, x_off=0.0, dist=0.35, rot=35)

    # J_SR505 (12A..14B): Passive IR sensor SR-505 (clear of col C Star GND_F!)
    draw_mod_outline(ax, 12, "A", 14, "B", "", fc="#FEFCE8", ec="#CA8A04", tc="#713F12", ls="--", x_off=0.0)
    ax.text(2.10, 13.0, "SR\n505", ha="center", va="center", fontsize=5.4, fontweight="bold", color="#713F12", zorder=3.5)
    draw_pin_pad(ax, 12, "A", "+5V", side="L", fc="#FED7AA", fs=4.8, x_off=0.0, dist=2.20)
    draw_pin_pad(ax, 13, "A", "OUT", side="L", fc="#FEF08A", fs=4.8, x_off=0.0, dist=2.20)
    draw_pin_pad(ax, 14, "A", "GND", side="L", fc="#CBD5E1", fs=4.8, x_off=0.0, dist=2.20)

    # Front Headlights J_HL1 (18A..19B & 18L..19M) + R_HL 330 Ohm
    draw_mod_outline(ax, 18, "A", 19, "B", "HL1-L", fc="#FEF9C3", ec="#CA8A04", tc="#713F12", ls="--", fs=5.5, x_off=0.0)
    draw_mod_outline(ax, 18, "L", 19, "M", "HL1-R", fc="#FEF9C3", ec="#CA8A04", tc="#713F12", ls="--", fs=5.5, x_off=0.0)
    x_off_f2 = 27.6
    # Local buffer C_F1 at 05A..06A on F1
    c_f1 = patches.Circle((1.0, 5.5), radius=0.60, facecolor="#DBEAFE", edgecolor="#1E40AF", lw=1.3, zorder=3.2)
    ax.add_patch(c_f1)
    ax.text(1.0, 5.5, "C_F1", ha="center", va="center", fontsize=5.4, fontweight="bold", color="#0F172A", zorder=3.6)

    # Right board (x_off = 27.6): Front Floor F2 (60x40 mm, 20 rows x 14 cols A..N — Optical Camera & Servo Deck)
    draw_perfboard_grid_v(
        ax, 14, 20,
        "▲  ПЕРЕДНІЙ БАМПЕР (Плата F2: 60×40 мм, Ярус 2 оптики)  ▲",
        "▼  ВЕРХНІЙ ЯРУС НОСА НА СТІЙКАХ M2,5 (TP2,5-18/20)  ▼",
        x_off=x_off_f2,
    )

    # Mating XF1 (05N..12N) on F2
    draw_mod_outline(ax, 5, "N", 12, "N", "", fc="#BAE6FD", ec="#0369A1", x_off=x_off_f2)
    for rx, xlbl, xfc in xf1_pins:
        draw_pin_pad(ax, rx, "N", xlbl, side="R", fc=xfc, fs=4.9, x_off=x_off_f2, dist=2.15)

    # Full physical ESP32-CAM 27 x 40.5 mm body envelope (rows 03..18, cols C..M = 11x16 holes!) + sockets 06C..13C & 06L..13L
    draw_mod_outline(
        ax, 3, "C", 18, "M", "",
        fc="#FFF7ED", ec="#FB923C", tc="#9A3412", ls=":", lw=1.4, alpha=0.55, x_off=x_off_f2, pad_xy=0.25, z=2.2,
    )
    ax.text(x_off_f2 + 7.5, 16.4, "Габарит плати ESP32-CAM (27 × 40,5 мм, ряди 03..18)",
            ha="center", va="center", fontsize=5.3, fontweight="bold", color="#9A3412", zorder=3.5)
    draw_mod_outline(
        ax, 6, "C", 13, "L",
        "СОКЕТИ U16: ESP32-CAM\n(2×PBS-1x8: 06C..13C і 06L..13L,\nкрок 22,86 мм; об'єктив уперед)",
        fc="#FFEDD5", ec="#C2410C", tc="#7C2D12", ls="--", lw=1.7, alpha=0.84, fs=5.7, x_off=x_off_f2,
    )
    cam_left = [
        (6, "5V", "#FCA5A5"), (7, "GND", "#CBD5E1"), (8, "IO12", "#E2E8F0"), (9, "IO13", "#E2E8F0"),
        (10, "IO15", "#E2E8F0"), (11, "IO14", "#E2E8F0"), (12, "IO2", "#E2E8F0"), (13, "IO4", "#FEF08A"),
    ]
    cam_right = [
        (6, "3V3", "#DDD6FE"), (7, "IO16", "#FEE2E2"), (8, "IO0", "#FBCFE8"), (9, "GND", "#CBD5E1"),
        (10, "VCC", "#DDD6FE"), (11, "U0R", "#FED7AA"), (12, "U0T", "#FED7AA"), (13, "GND", "#CBD5E1"),
    ]
    # Place socket pin labels INSIDE the C..L span so col B and col M holes remain 100% uncovered!
    for r_cam, clbl, cfc in cam_left:
        draw_pin_pad(ax, r_cam, "C", clbl, side="R", fc=cfc, fs=4.8, x_off=x_off_f2, dist=0.35)
    for r_cam, clbl, cfc in cam_right:
        draw_pin_pad(ax, r_cam, "L", clbl, side="L", fc=cfc, fs=4.8, x_off=x_off_f2, dist=0.35)

    # Dedicated camera 5V input XS3_IN (06A..07A) + C_CAM (03A..04A) outside ESP32-CAM outline!
    draw_mod_outline(ax, 6, "A", 7, "A", "", fc="#FEE2E2", ec="#DC2626", ls="--", x_off=x_off_f2, pad_xy=0.33)
    draw_pin_pad(ax, 6, "A", "+5V_CAM", side="L", fc="#FCA5A5", fs=4.8, x_off=x_off_f2, dist=2.20)
    draw_pin_pad(ax, 7, "A", "GND", side="L", fc="#CBD5E1", fs=4.8, x_off=x_off_f2, dist=2.20)
    c_cam = patches.Circle((x_off_f2 + 1.0, 3.5), radius=0.58, facecolor="#DBEAFE", edgecolor="#1E40AF", lw=1.2, zorder=3.2)
    ax.add_patch(c_cam)
    ax.text(x_off_f2 + 1.0, 3.5, "C_CAM", ha="center", va="center", fontsize=5.0, fontweight="bold", color="#0F172A", zorder=3.6)

    # Series protection resistors R5, R6 (330 Ohm) at rows 01..02 (01I..02L, completely behind row 03!)
    draw_mod_outline(ax, 1, "I", 2, "L", "R5, R6 (2×330 Ом)", fc="#FFEDD5", ec="#EA580C", tc="#7C2D12", fs=5.3, x_off=x_off_f2)

    # Servo header J_SG90 at front row 20 (20F..20H, completely ahead of row 18!)
    draw_mod_outline(ax, 19, "E", 20, "I", "РЕЗЕРВ J_SG90 (Серво)", fc="#EEF2FF", ec="#4338CA", tc="#312E81",
                     ls="--", fs=5.3, x_off=x_off_f2, title_dy=-0.48)
    for sch, slbl, sfc in [("F", "GND", "#CBD5E1"), ("G", "+5V", "#FED7AA"), ("H", "PWM", "#DDD6FE")]:
        draw_pin_pad(ax, 20, sch, slbl, side="T", fc=sfc, fs=4.8, x_off=x_off_f2, dist=0.92, rot=35)

    # Optional alternate 4-pin OLED header J_OLED_NOSE (01D..01G) behind row 03
    draw_mod_outline(ax, 1, "D", 1, "G", "", fc="#DCFCE7", ec="#15803D", ls="--", x_off=x_off_f2, pad_xy=0.33)
    for och, olbl, ofc in [("D", "GND", "#CBD5E1"), ("E", "3V3", "#DDD6FE"), ("F", "SCL", "#BAE6FD"), ("G", "SDA", "#BBF7D0")]:
        draw_pin_pad(ax, 1, och, olbl, side="T", fc=ofc, fs=4.7, x_off=x_off_f2, dist=0.33)
    ax.text(x_off_f2 + 5.5, 2.15, "J_OLED_NOSE (01D..01G)",
            ha="center", va="center", fontsize=5.2, fontweight="bold", color="#166534")

    # Header titles XF1 on both boards + clean callout without crossing F2
    ax.text(14.0, 13.05, "XF1", ha="center", va="center", fontsize=5.6, fontweight="bold", color="#0369A1",
            bbox=dict(boxstyle="round,pad=0.14", fc="#E0F2FE", ec="#0284C7", lw=0.8), zorder=4.8)
    ax.text(x_off_f2 + 14.0, 13.05, "XF1", ha="center", va="center", fontsize=5.6, fontweight="bold", color="#0369A1",
            bbox=dict(boxstyle="round,pad=0.14", fc="#E0F2FE", ec="#0284C7", lw=0.8), zorder=4.8)
    callout_xy(ax, 14.45, 12.95, 21.1, 16.4,
               "Міжплатна колодка\nXF1 (05N..12N, 8 pin)\nF1 ↔ F2 на стійках M2,5\n(TP2,5-18 / TP2,5-20)",
               ec="#0284C7", fc="#F0F9FF", tc="#0369A1", fs=6.1, rad=0.14)

    ax.set_xlim(-3.8, 47.8)
    ax.set_ylim(-2.6, 23.6)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.35)
    out = IMG_DIR / "cada-poc-front-60x40-pinout.png"
    fig.savefig(out, dpi=300, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


if __name__ == "__main__":
    build_cadacar_lib()
    gen_floor1_schematic()
    gen_floor2_schematic()
    gen_stock_chassis_schematic()
    gen_poc_bench_schematic()
    gen_poc_autonomous_schematic()
    gen_poc_bench_wiring()
    gen_poc_autonomous_layout()
    gen_poc_chassis_stacks_overview()
    gen_poc_main_floor1_pinout()
    gen_poc_main_floor2_pinout()
    gen_poc_front_60x40_pinout()
    gen_floor1_layout()
    gen_floor2_layout()
    print("All CaDA Car engineering figures generated and ERC-verified!")
