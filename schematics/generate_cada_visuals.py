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

    # 5. Inter-board stack header XP1 (ZL231-16KG, IDC 2x8 = 16 pin) & under-board nose bridge XP2 (ZL231-14KG, IDC 2x7 = 14 pin)
    symbols.append(make_box_symbol(
        "Conn_J_STACK_16P", "XP", 30.48, 45.72,
        [
            ("1", "1▲: GND (03Q)", "passive", "L", 19.05),
            ("2", "2: HL1_CTRL (03R)", "passive", "L", 16.51),
            ("3", "3: SR505_OUT (04Q)", "passive", "L", 13.97),
            ("4", "4: CAM_SERVO (04R)", "passive", "L", 11.43),
            ("5", "5: CAM_RX (05Q)", "passive", "L", 8.89),
            ("6", "6: CAM_TX (05R)", "passive", "L", 6.35),
            ("7", "7: XSHUT_FRONT (06Q)", "passive", "L", 3.81),
            ("8", "8: STR_IN4 (06R)", "passive", "L", 1.27),
            ("9", "9: STR_IN3 (07Q)", "passive", "L", -1.27),
            ("10", "10: DRV_IN2 (07R)", "passive", "L", -3.81),
            ("11", "11: DRV_IN1 (08Q)", "passive", "L", -6.35),
            ("12", "12: INA_ALERT (08R)", "passive", "L", -8.89),
            ("13", "13: I2C_SCL (09Q)", "passive", "L", -11.43),
            ("14", "14: I2C_SDA (09R)", "passive", "L", -13.97),
            ("15", "15: +3V3_IO (10Q)", "passive", "L", -16.51),
            ("16", "16: +5V_LOGIC (10R)", "passive", "L", -19.05),
        ],
    ))
    symbols.append(make_box_symbol(
        "Conn_J_NOSE_14P", "XP", 30.48, 40.64,
        [
            ("1", "1▲: GND (02P/Ж1)", "passive", "L", 16.51),
            ("2", "2: CAM_TX (01P/Ж2)", "passive", "L", 13.97),
            ("3", "3: CAM_RX (02O/Ж3)", "passive", "L", 11.43),
            ("4", "4: CAM_SERVO (01O/Ж4)", "passive", "L", 8.89),
            ("5", "5: HL1_CTRL (02N/Ж5)", "passive", "L", 6.35),
            ("6", "6: XSHUT_F (01N/Ж6)", "passive", "L", 3.81),
            ("7", "7: I2C_SDA (02M/Ж7)", "passive", "L", 1.27),
            ("8", "8: I2C_SCL (01M/Ж8)", "passive", "L", -1.27),
            ("9", "9: +3V3_IO (02L/Ж9)", "passive", "L", -3.81),
            ("10", "10: SR505_OUT (01L/Ж10)", "passive", "L", -6.35),
            ("11", "11: +5V_LOGIC (02K/Ж11)", "passive", "L", -8.89),
            ("12", "12: +5V_CAM (01K/Ж12)", "passive", "L", -11.43),
            ("13", "13: +5V_CAM (02J/Ж13)", "passive", "L", -13.97),
            ("14", "14: GND (01J/Ж14)", "passive", "L", -16.51),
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
    symbols.append(make_box_symbol(
        "Conn_3Pin_Bat", "J", 17.78, 12.70,
        [
            ("1", "1 (+BAT)", "passive", "R", 2.54),
            ("2", "2 (GND1)", "passive", "R", 0.00),
            ("3", "3 (GND2)", "passive", "R", -2.54),
        ],
    ))

    # 7. ESP32 30-Pin Host Controller (CH340 Type-C)
    symbols.append(make_box_symbol(
        "ESP32_30Pin_Host", "U", 48.26, 58.42,
        [
            ("L15", "VIN [L15]", "power_in", "L", 25.40),
            ("L2", "VP/GPIO36 [L2]", "input", "L", 20.32),
            ("L3", "VN/GPIO39 [L3]", "input", "L", 15.24),
            ("L4", "D34/INA_ALE [L4]", "input", "L", 10.16),
            ("L5", "D35/RCWL [L5]", "input", "L", 5.08),
            ("L6", "D32/SR505 [L6]", "bidirectional", "L", 0.00),
            ("L8", "D25/DRV1 [L8]", "output", "L", -5.08),
            ("L9", "D26/DRV2 [L9]", "output", "L", -7.62),
            ("L10", "D27/STR3 [L10]", "output", "L", -10.16),
            ("L7", "D33/STR4 [L7]", "output", "L", -12.70),
            ("L11", "D14/SERVO [L11]", "output", "L", -15.24),
            ("L13", "D13/IMU_INT [L13]", "input", "L", -20.32),
            ("L14", "GND [L14/R14]", "power_in", "L", -25.40),
            ("R15", "3V3 [R15]", "power_out", "R", 25.40),
            ("R2", "D22/SCL [R2]", "output", "R", 17.78),
            ("R5", "D21/SDA [R5]", "bidirectional", "R", 15.24),
            ("R7", "D18/XSH_F [R7]", "output", "R", 7.62),
            ("R6", "D19/XSH_R [R6]", "output", "R", 5.08),
            ("R11", "D4/APDS_INT [R11]", "input", "R", -2.54),
            ("R1", "D23/HL1 [R1]", "output", "R", -7.62),
            ("R9", "D17/CAM_TX [R9]", "output", "R", -17.78),
            ("R10", "D16/CAM_RX [R10]", "input", "R", -22.86),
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

    sch.add_symbol("CadaCar:Conn_3Pin_Bat", "J_BAT", "DG301-5.0-3P12", 50.80, 111.76, angle=0,
                   ref_offset=(0, -8.89, 0), val_offset=(0, 8.89, 0), justify="center")
    sch.add_wire(62.23, 109.22, 66.04, 109.22)
    sch.add_label("+BAT", 66.04, 109.22, angle=0)
    sch.add_wire(62.23, 111.76, 64.77, 111.76)
    sch.add_wire(62.23, 114.30, 64.77, 114.30)
    sch.add_wire(64.77, 111.76, 64.77, 114.30)
    sch.add_junction(64.77, 114.30)
    sch.add_wire(64.77, 114.30, 64.77, 121.92)
    sch.add_power("GND", 64.77, 121.92)

    sch.add_symbol("CadaCar:INA226_0x41", "U1", "INA226 (0x41)", 99.06, 96.52, angle=0,
                   ref_offset=(0, -13.97, 0), val_offset=(0, 13.97, 0), justify="center")
    sch.add_wire(60.96, 88.90, 78.74, 88.90)
    sch.add_label("+BAT", 73.66, 88.90, angle=0)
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
    sch.add_wire(241.30, 198.12, 254.00, 198.12)
    sch.add_label("5V_CAM", 254.00, 198.12, angle=0)

    # XP1: Right-angle IDC 2x8 box header ZL231-16KG on top right edge (03Q..10R)
    xp1_cx, xp1_cy = 350.52, 86.36
    xp1_px = round(xp1_cx - 17.78, 3)  # 332.74
    sch.add_symbol("CadaCar:Conn_J_STACK_16P", "XP1", "ZL231-16KG (IDC 2×8, M1↔M2)", xp1_cx, xp1_cy, angle=0,
                   ref_offset=(0, -25.40, 0), val_offset=(0, 25.40, 0), justify="center")
    # Pin 1 (cy - 19.05 = 67.31): GND
    sch.add_wire(xp1_px, round(xp1_cy - 19.05, 3), 312.42, round(xp1_cy - 19.05, 3))
    sch.add_wire(312.42, round(xp1_cy - 19.05, 3), 312.42, round(xp1_cy - 24.13, 3))
    sch.add_power("GND", 312.42, round(xp1_cy - 24.13, 3), angle=180)
    for off_lib, net_name in [
        (16.51, "HL1_CTRL"),
        (13.97, "SR505_OUT"),
        (11.43, "CAM_SERVO"),
        (8.89, "CAM_RX"),
        (6.35, "CAM_TX"),
        (3.81, "XSHUT_FRONT"),
        (1.27, "STR_IN4"),
        (-1.27, "STR_IN3"),
        (-3.81, "DRV_IN2"),
        (-6.35, "DRV_IN1"),
        (-8.89, "INA_ALERT"),
        (-11.43, "I2C_SCL"),
        (-13.97, "I2C_SDA"),
    ]:
        yp = round(xp1_cy - off_lib, 3)
        sch.add_wire(xp1_px, yp, 320.04, yp)
        sch.add_label(net_name, 320.04, yp, angle=180)
    # Pin 15 (cy + 16.51 = 102.87): +3V3 from Floor 2
    y_3v3 = round(xp1_cy + 16.51, 3)
    sch.add_wire(xp1_px, y_3v3, 299.72, y_3v3)
    sch.add_junction(307.34, y_3v3)
    sch.add_pwr_flag(307.34, y_3v3)
    sch.add_power("+3V3", 299.72, y_3v3)
    # Pin 16 (cy + 19.05 = 105.41): +5V_LOGIC to Floor 2
    y_5vl = round(xp1_cy + 19.05, 3)
    sch.add_wire(xp1_px, y_5vl, 320.04, y_5vl)
    sch.add_label("5V_LOGIC", 320.04, y_5vl, angle=180)

    # XP2: Bottom-mounted right-angle IDC 2x7 box header ZL231-14KG (01J..02P, M1 bottom -> F1 bottom)
    xp2_cx, xp2_cy = 350.52, 190.50
    xp2_px = round(xp2_cx - 17.78, 3)  # 332.74
    sch.add_symbol("CadaCar:Conn_J_NOSE_14P", "XP2", "ZL231-14KG (IDC 2×7 знизу M1→F1)", xp2_cx, xp2_cy, angle=0,
                   ref_offset=(0, -22.86, 0), val_offset=(0, 22.86, 0), justify="center")
    # Pin 1 (cy - 16.51 = 173.99): GND (Ж1 черв.)
    y_xp2_1 = round(xp2_cy - 16.51, 3)
    sch.add_wire(xp2_px, y_xp2_1, 312.42, y_xp2_1)
    sch.add_wire(312.42, y_xp2_1, 312.42, round(y_xp2_1 - 5.08, 3))
    sch.add_power("GND", 312.42, round(y_xp2_1 - 5.08, 3), angle=180)
    for off_lib, net_name in [
        (13.97, "CAM_TX"),
        (11.43, "CAM_RX"),
        (8.89, "CAM_SERVO"),
        (6.35, "HL1_CTRL"),
        (3.81, "XSHUT_FRONT"),
        (1.27, "I2C_SDA"),
        (-1.27, "I2C_SCL"),
    ]:
        yp = round(xp2_cy - off_lib, 3)
        sch.add_wire(xp2_px, yp, 320.04, yp)
        sch.add_label(net_name, 320.04, yp, angle=180)
    # Pin 9 (cy + 3.81 = 194.31): +3V3
    y_xp2_9 = round(xp2_cy + 3.81, 3)
    sch.add_wire(xp2_px, y_xp2_9, 299.72, y_xp2_9)
    sch.add_power("+3V3", 299.72, y_xp2_9)
    # Pin 10..11: SR505_OUT, 5V_LOGIC
    for off_lib, net_name in [
        (-6.35, "SR505_OUT"),
        (-8.89, "5V_LOGIC"),
    ]:
        yp = round(xp2_cy - off_lib, 3)
        sch.add_wire(xp2_px, yp, 320.04, yp)
        sch.add_label(net_name, 320.04, yp, angle=180)
    # Pins 12 & 13 (cy + 11.43 & cy + 13.97): parallel +5V_CAM lines (Ж12 + Ж13)
    y_xp2_12 = round(xp2_cy + 11.43, 3)
    y_xp2_13 = round(xp2_cy + 13.97, 3)
    sch.add_wire(xp2_px, y_xp2_12, 325.12, y_xp2_12)
    sch.add_wire(xp2_px, y_xp2_13, 325.12, y_xp2_13)
    sch.add_wire(325.12, y_xp2_12, 325.12, y_xp2_13)
    sch.add_junction(325.12, y_xp2_12)
    sch.add_wire(325.12, y_xp2_12, 317.50, y_xp2_12)
    sch.add_label("5V_CAM", 317.50, y_xp2_12, angle=180)
    # Pin 14 (cy + 16.51 = 207.01): GND (Ж14)
    y_xp2_14 = round(xp2_cy + 16.51, 3)
    sch.add_wire(xp2_px, y_xp2_14, 312.42, y_xp2_14)
    sch.add_wire(312.42, y_xp2_14, 312.42, round(y_xp2_14 + 5.08, 3))
    sch.add_power("GND", 312.42, round(y_xp2_14 + 5.08, 3))

    sch.export_and_verify("floor1-power-drives", "cada-floor1-power-drives-schematic")


# ==============================================================================
# 2. KiCad 10 Schematic — Floor 2 (ESP32 Host, Sensors, I2C Bus & ESP32-CAM)
# ==============================================================================
def gen_floor2_schematic():
    sch = KiCadSchematic("cada-floor2-esp32-sensors-schematic", paper="A3")

    # XP1: Right-angle IDC 2x8 box header ZL231-16KG (03Q..10R, from Floor 1 M1)
    xp1_cx, xp1_cy = 68.58, 76.20
    xp1_px = round(xp1_cx - 17.78, 3)  # 50.80
    sch.add_symbol("CadaCar:Conn_J_STACK_16P", "XP1", "ZL231-16KG (IDC 2×8 до M1)", xp1_cx, xp1_cy, angle=0,
                   ref_offset=(0, -25.40, 0), val_offset=(0, 25.40, 0), justify="center")
    # Pin 1 (cy - 19.05 = 57.15): GND
    y_p1 = round(xp1_cy - 19.05, 3)
    sch.add_wire(xp1_px, y_p1, 33.02, y_p1)
    sch.add_wire(33.02, y_p1, 33.02, round(y_p1 - 5.08, 3))
    sch.add_power("GND", 33.02, round(y_p1 - 5.08, 3), angle=180)
    sch.add_pwr_flag(33.02, y_p1)
    sch.add_junction(33.02, y_p1)

    for off_lib, net_name in [
        (16.51, "HL1_CTRL"),
        (13.97, "SR505_OUT"),
        (11.43, "CAM_SERVO"),
        (8.89, "CAM_RX"),
        (6.35, "CAM_TX"),
        (3.81, "XSHUT_FRONT"),
        (1.27, "STR_IN4"),
        (-1.27, "STR_IN3"),
        (-3.81, "DRV_IN2"),
        (-6.35, "DRV_IN1"),
        (-8.89, "INA_ALERT"),
        (-11.43, "I2C_SCL"),
        (-13.97, "I2C_SDA"),
    ]:
        yp = round(xp1_cy - off_lib, 3)
        sch.add_wire(xp1_px, yp, 40.64, yp)
        sch.add_label(net_name, 40.64, yp, angle=180)

    # Pin 15 (cy + 16.51 = 92.71): +3V3
    y_p15 = round(xp1_cy + 16.51, 3)
    sch.add_wire(xp1_px, y_p15, 22.86, y_p15)
    sch.add_power("+3V3", 22.86, y_p15)

    # Pin 16 (cy + 19.05 = 95.25): +5V_LOGIC (+5V) routed slightly down for clean vertical clearance
    y_p16 = round(xp1_cy + 19.05, 3)
    sch.add_wire(xp1_px, y_p16, 38.10, y_p16)
    sch.add_wire(38.10, y_p16, 38.10, round(y_p16 + 5.08, 3))
    sch.add_wire(38.10, round(y_p16 + 5.08, 3), 27.94, round(y_p16 + 5.08, 3))
    sch.add_junction(33.02, round(y_p16 + 5.08, 3))
    sch.add_pwr_flag(33.02, round(y_p16 + 5.08, 3))
    sch.add_power("+5V", 27.94, round(y_p16 + 5.08, 3))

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

    # L6 (D32, y = 114.30): SR505_OUT (PIR на передньому стеку через XP1->XP2)
    sch.add_wire(148.59, 114.30, 121.92, 114.30)
    sch.add_junction(121.92, 114.30)
    sch.add_symbol("Connector:TestPoint", "TP5", "TP5 (SR505_OUT)", 121.92, 114.30, angle=180,
                   ref_offset=(0, 5.08, 0), val_offset=(0, 5.08, 0), justify="center", hide_ref=True)
    sch.add_wire(121.92, 114.30, 109.22, 114.30)
    sch.add_label("SR505_OUT", 109.22, 114.30, angle=180)

    for off, net_name in [
        (-5.08, "DRV_IN1"),
        (-7.62, "DRV_IN2"),
        (-10.16, "STR_IN3"),
        (-12.70, "STR_IN4"),
        (-15.24, "CAM_SERVO"),
        (-20.32, "IMU_INT1"),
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

    sch.add_wire(201.93, 121.92, 205.74, 121.92)
    sch.add_junction(205.74, 121.92)
    sch.add_label("HL1_CTRL", 205.74, 121.92, angle=0)
    sch.add_wire(205.74, 121.92, 222.25, 121.92)
    sch.add_symbol("Device:R", "R4", "330 Ом", 226.06, 121.92, angle=90,
                   ref_offset=(0, -3.302, 0), val_offset=(0, 3.302, 0), justify="center")
    sch.add_wire(229.87, 121.92, 236.22, 121.92)
    sch.add_symbol("Device:LED", "HL1", "Фари (на F1)", 240.03, 121.92, angle=180,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(243.84, 121.92, 247.65, 121.92)
    sch.add_wire(247.65, 121.92, 247.65, 125.73)
    sch.add_power("GND", 247.65, 125.73)

    sch.add_symbol("CadaCar:ESP32_CAM_OV2640", "U16", "ESP32-CAM (на F2)", 284.48, 134.62, angle=0,
                   ref_offset=(0, -12.70, 0), val_offset=(0, 12.70, 0), justify="center")
    sch.add_wire(269.24, 127.00, 264.16, 127.00)
    sch.add_junction(264.16, 127.00)
    sch.add_pwr_flag(264.16, 127.00)
    sch.add_wire(264.16, 127.00, 259.08, 127.00)
    sch.add_label("5V_CAM", 259.08, 127.00, angle=180)

    sch.add_wire(201.93, 132.08, 205.74, 132.08)
    sch.add_junction(205.74, 132.08)
    sch.add_label("CAM_TX", 205.74, 132.08, angle=0)
    sch.add_wire(205.74, 132.08, 224.79, 132.08)
    sch.add_symbol("Device:R", "R5", "330 Ом", 228.60, 132.08, angle=90,
                   ref_offset=(0, -3.302, 0), val_offset=(0, 2.794, 0), justify="center")
    sch.add_wire(232.41, 132.08, 269.24, 132.08)

    sch.add_wire(201.93, 137.16, 205.74, 137.16)
    sch.add_junction(205.74, 137.16)
    sch.add_label("CAM_RX", 205.74, 137.16, angle=0)
    sch.add_wire(205.74, 137.16, 241.30, 137.16)
    sch.add_symbol("Device:R", "R6", "330 Ом", 245.11, 137.16, angle=90,
                   ref_offset=(0, -2.794, 0), val_offset=(0, 3.302, 0), justify="center")
    sch.add_wire(248.92, 137.16, 269.24, 137.16)

    sch.add_wire(269.24, 142.24, 264.16, 142.24)
    sch.add_wire(264.16, 142.24, 264.16, 148.59)
    sch.add_power("GND", 264.16, 148.59)

    sch.add_symbol("CadaCar:Conn_2Pin_R", "XP3", "Шлейф XP2→XF1 (+5V_CAM)", 215.90, 162.56, angle=0,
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

    sch.add_symbol("CadaCar:Conn_3Pin_Bat", "J_BAT", "DG301-5.0-3P12", 52.07, 101.60, angle=0,
                   ref_offset=(0, -8.89, 0), val_offset=(0, 8.89, 0), justify="center")
    sch.add_wire(63.50, 99.06, 67.31, 99.06)
    sch.add_label("+BAT", 67.31, 99.06, angle=0)
    sch.add_wire(63.50, 101.60, 66.04, 101.60)
    sch.add_wire(63.50, 104.14, 66.04, 104.14)
    sch.add_wire(66.04, 101.60, 66.04, 104.14)
    sch.add_junction(66.04, 104.14)
    sch.add_wire(66.04, 104.14, 66.04, 111.76)
    sch.add_power("GND", 66.04, 111.76)

    # 2. U1: INA226 (0x41, A0->VS) at (104.14, 83.82): L at 88.90, R at 119.38
    sch.add_symbol("CadaCar:INA226_0x41", "U1", "INA226 (0x41, A0→VS)", 104.14, 83.82, angle=0,
                   ref_offset=(0, -13.97, 0), val_offset=(0, 13.97, 0), justify="center")
    sch.add_wire(63.50, 76.20, 88.90, 76.20)
    sch.add_label("+BAT", 69.85, 76.20, angle=0)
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


def prow_y(row, nrows=24):
    """Map top-to-bottom perfboard silkscreen row (01 at top .. nrows at bottom) to Matplotlib y."""
    return float(nrows + 1) - float(row)


def draw_fr4_base_vert(ax):
    """Draw FR4 50 x 70 mm perfboard vertically: front wheels UP (row 01), rear axle DOWN (row 24), left A, right R."""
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
        for r in range(1, 25):
            y = prow_y(r, 24)
            pad = patches.Circle((x, y), radius=0.23, facecolor="#D97706", edgecolor="#92400E", lw=0.4, alpha=0.55, zorder=1.6)
            hole = patches.Circle((x, y), radius=0.11, facecolor="#FFFFFF", edgecolor="none", zorder=1.7)
            ax.add_patch(pad)
            ax.add_patch(hole)

    for r in range(1, 25):
        lbl = f"{r:02d}"
        y = prow_y(r, 24)
        ax.text(0.18, y, lbl, ha="center", va="center", fontsize=7.2, fontweight="bold", color="#065F46", zorder=5.2)
        ax.text(18.82, y, lbl, ha="center", va="center", fontsize=7.2, fontweight="bold", color="#065F46", zorder=5.2)

    ax.text(9.5, 27.15, "▲  ПЕРЕДНІ КОЛЕСА / УПЕРЕД (Кермо F130, ряд 01)  ▲", ha="center", va="center", fontsize=9.2, fontweight="bold", color="#0F172A")
    ax.text(9.5, -1.35, "▼  ЗАДНЯ ВІСЬ (Тяга 260SC, ряд 24)  ▼", ha="center", va="center", fontsize=9.2, fontweight="bold", color="#334155")
    ax.text(-1.55, 25.55, "ЛІВИЙ\nБОРТ", ha="right", va="center", fontsize=8.2, fontweight="bold", color="#475569")
    ax.text(20.55, 25.55, "ПРАВИЙ БОРТ\n(тумблер і батарея)", ha="left", va="center", fontsize=8.2, fontweight="bold", color="#991B1B")


def add_mod_box_v(ax, r1, col1, r2, col2, title, fc="#EFF6FF", ec="#1D4ED8", tc="#1E3A8A", alpha=0.92, fs=7.5, nrows=24):
    x_l = (ROW_LETTERS.index(col1) + 1) - 0.38
    x_r = (ROW_LETTERS.index(col2) + 1) + 0.38
    y1, y2 = prow_y(r1, nrows), prow_y(r2, nrows)
    y_bot = min(y1, y2) - 0.38
    y_top = max(y1, y2) + 0.38
    rect = patches.FancyBboxPatch(
        (x_l, y_bot), x_r - x_l, y_top - y_bot,
        boxstyle="round,pad=0.04,rounding_size=0.22",
        facecolor=fc, edgecolor=ec, linewidth=1.5, alpha=alpha, zorder=3,
    )
    ax.add_patch(rect)
    ax.text((x_l + x_r) / 2, (y_top + y_bot) / 2, title,
            ha="center", va="center", fontsize=fs, fontweight="bold", color=tc, zorder=3.5)


def add_cap_el_v(ax, r_plus, r_minus, col_ch, label, nrows=24):
    x = float(ROW_LETTERS.index(col_ch) + 1)
    yp = prow_y(r_plus, nrows)
    ym = prow_y(r_minus, nrows)
    yc = (yp + ym) / 2.0
    circ = patches.Circle((x, yc), radius=0.68, facecolor="#DBEAFE", edgecolor="#1E40AF", lw=1.4, zorder=3.2)
    ax.add_patch(circ)
    dy_p = -0.05 if yp > ym else 0.05
    dy_m = 0.05 if yp > ym else -0.05
    ax.text(x, yp + dy_p, "+", ha="center", va="center", fontsize=7.2, fontweight="bold", color="#DC2626", zorder=3.6)
    ax.text(x, ym + dy_m, "−", ha="center", va="center", fontsize=7.2, fontweight="bold", color="#1E3A8A", zorder=3.6)
    ax.text(x, yc, label, ha="center", va="center", fontsize=6.2, fontweight="bold", color="#0F172A", zorder=3.6)


def ext_callout_v(ax, target_row, target_col, text_x, text_y, text, color="#0F172A", ec="#475569", fc="#F8FAFC", nrows=24):
    tx = float(ROW_LETTERS.index(target_col) + 1) if isinstance(target_col, str) else float(target_col)
    ax.annotate(
        text,
        xy=(tx, prow_y(target_row, nrows)),
        xytext=(text_x, text_y),
        ha="center", va="center",
        fontsize=7.5, fontweight="bold", color=color,
        bbox=dict(boxstyle="round,pad=0.28", fc=fc, ec=ec, lw=1.1),
        arrowprops=dict(arrowstyle="->", color=ec, lw=1.15, shrinkA=2, shrinkB=3),
        zorder=5,
    )


def gen_floor1_layout():
    """Generate two-sided (Top component + mirrored Bottom solder/XP2) Floor 1 layout for full 2-floor system."""
    fig, (ax_top, ax_bot) = plt.subplots(
        1, 2, figsize=(21.8, 12.8), dpi=300, gridspec_kw={"wspace": 0.03}
    )

    def render_side(ax, mirror: bool):
        title_top = (
            "Б. НИЖНІЙ ЯРУС (ПЛАТА № 1) ЗНИЗУ — ПАЯННЯ ТА XP2 (ДЗЕРКАЛЬНО: R → A)\n▲  УПЕРЕД: нижня розетка XP2 (ZL231-14KG, 01J..02P)  ▲"
            if mirror else
            "А. НИЖНІЙ ЯРУС (ПЛАТА № 1) ЗВЕРХУ — КОМПОНЕНТИ (КОЛОНКИ A → R)\n▲  УПЕРЕД (до переднього стека 60×40 мм, ряд 01)  ▲"
        )
        draw_perfboard_grid_v(
            ax, 18, 24, title_top,
            "▼  ЗАДНІЙ КРАЙ: M1 (24E, 24G), XS1 CHG (24I, 24J), XS2 WPT (24M, 24O)  ▼",
            mirror=mirror, top_lbl_dy=5.25, bot_lbl_dy=-2.85,
        )

        # XP1 (ZL231-16KG, IDC 2x8 on TOP F.Cu in 03Q..10R) & XP2 (ZL231-14KG, IDC 2x7 on BOTTOM B.Cu in 01J..02P)
        draw_idc_ra_header(ax, "right", 3, "Q", 10, "R", "top", "XP1: ZL231-16KG (2×8)", (3, "Q"), mirror=mirror)
        draw_idc_ra_header(ax, "front", 1, "J", 2, "P", "bottom", "XP2: ZL231-14KG (2×7)", (2, "P"), mirror=mirror)

        # ALL screw terminals strictly on OUTER PERIMETER with wire mouths facing outward!
        # Rear edge (row 24, down): M1 (260SC) in 23E..24G & XS2 (J_WPT 5V) in 23M..24O
        draw_blue_screw_terminal_2p_h(ax, 24, 23, "E", "F", "G", mouth_dir="down", mirror=mirror)
        draw_blue_screw_terminal_2p_h(ax, 24, 23, "M", "N", "O", mouth_dir="down",
                                      fc="#16A34A", ec="#14532D", mirror=mirror)
        # Left edge (col A..B, middle, mouth left): M2 (front steering F130) in 11A..13B
        draw_screw_terminal_2p_v(ax, 11, 12, 13, col_in="B", col_edge="A", mouth_dir="left",
                                 fc="#2563EB", ec="#1E3A8A", label="" if mirror else "M2\nF130", mirror=mirror)
        # Right edge (col Q..R, mouth right): 3-pin J_BAT (DG301-5.0-3P12) in 19Q..23R
        draw_screw_terminal_3p_v(ax, 19, 21, 23, col_in="Q", col_edge="R", mouth_dir="right",
                                 fc="#2563EB", ec="#1E3A8A", label="", mirror=mirror)

        # Capacitors (solid circle on Top, dotted ghost + +/- pads on Bottom)
        add_cap_el_2s(ax, 22, 21, "K", "C1", mirror=mirror)
        add_cap_el_2s(ax, 23, 22, "A", "C4", mirror=mirror)
        add_cap_el_2s(ax, 14, 15, "D", "C5", mirror=mirror)
        add_cap_el_2s(ax, 9, 10, "D", "C6", mirror=mirror)
        add_cap_el_2s(ax, 3, 2, "A", "C7", mirror=mirror)

        # Top-side module bodies (solid on Top, subtle dotted ghost on Bottom)
        g_fc = lambda fc: "none" if mirror else fc
        g_ls = ":" if mirror else "-"
        g_al = 0.42 if mirror else 0.88
        t_if = lambda s: "" if mirror else s

        draw_mod_outline(ax, 23, "I", 24, "J", t_if("XS1\nCHG"), fc=g_fc("#FEF3C7"), ec="#D97706", tc="#92400E",
                         ls=g_ls, alpha=g_al, fs=5.6, mirror=mirror)
        draw_mod_outline(ax, 12, "N", 17, "Q", t_if("U1: INA226\n(0x41, A0→VS)\nгніздо ZL262"), fc=g_fc("#EDE9FE"), ec="#6D28D9", tc="#4C1D95",
                         ls=g_ls, alpha=g_al, fs=6.0, mirror=mirror)
        draw_mod_outline(ax, 19, "M", 21, "O", t_if("VD1+R1\n1N5819\n3,33 Ом"), fc=g_fc("#FCE7F3"), ec="#BE185D", tc="#831843",
                         ls=g_ls, alpha=g_al, fs=5.4, mirror=mirror)

        draw_mod_outline(ax, 15, "F", 20, "K", t_if("U2: MX1508 № 1\nТяга 260SC\n(2× канали, 3 А)"), fc=g_fc("#FFEDD5"), ec="#C2410C", tc="#7C2D12",
                         ls=g_ls, alpha=g_al, fs=6.4, mirror=mirror)
        draw_mod_outline(ax, 5, "G", 10, "K", t_if("U3: MX1508 № 2\nКермо F130\n(1 канал)"), fc=g_fc("#FFEDD5"), ec="#C2410C", tc="#7C2D12",
                         ls=g_ls, alpha=g_al, fs=6.3, mirror=mirror)

        draw_mod_outline(ax, 16, "A", 21, "D", t_if("U4: MT3608 № 1\n+5,00 В\nЛОГІКА"), fc=g_fc("#DBEAFE"), ec="#1D4ED8", tc="#1E3A8A",
                         ls=g_ls, alpha=g_al, fs=6.3, mirror=mirror)
        draw_mod_outline(ax, 4, "A", 8, "D", t_if("U5: MT3608 № 2\n+5,00 В\nКАМЕРА"), fc=g_fc("#E0E7FF"), ec="#4338CA", tc="#312E81",
                         ls=g_ls, alpha=g_al, fs=6.3, mirror=mirror)
        draw_mod_outline(ax, 1, "C", 2, "D", t_if("TP3"), fc=g_fc("#FEE2E2"), ec="#DC2626", tc="#991B1B",
                         ls=g_ls, alpha=g_al, fs=5.5, mirror=mirror)

        if not mirror:
            # Subtle Star GND indicator on Top view (03L..23L, stops clear of XP2 02L=+3V3!)
            draw_bus_trace(ax, [(23, "L"), (3, "L")], "#1D4ED8", lw=3.6, alpha=0.22, z=1.9, mirror=False)
            ax.text(pcol_x("F", mirror=False), prow_y(23.5) + 0.85, "M1 (260SC)", ha="center", va="bottom",
                    fontsize=4.9, fontweight="bold", color="#1E3A8A",
                    bbox=dict(boxstyle="round,pad=0.06", fc="#EFF6FF", ec="#93C5FD", lw=0.6), zorder=4.8)
            ax.text(pcol_x("N", mirror=False), prow_y(23.5) + 0.85, "XS2 (J_WPT)", ha="center", va="bottom",
                    fontsize=4.9, fontweight="bold", color="#14532D",
                    bbox=dict(boxstyle="round,pad=0.06", fc="#F0FDF4", ec="#86EFAC", lw=0.6), zorder=4.8)
            for rx, qlbl in [(3, "1▲GND"), (5, "5:RX"), (7, "9:STR3"), (9, "13:SCL"), (10, "15:3V3")]:
                draw_pin_pad(ax, rx, "Q", qlbl, side="L", fc="#EDE9FE", fs=4.5, dist=0.34, mirror=False)
            for rx in (3, 5, 8, 10):
                draw_pin_pad(ax, rx, "R", "", fc="#DDD6FE", mirror=False)

            # 3-pin J_BAT pads (19R=+BAT, 21R=GND1, 23R=GND2) — clear of row numbers 19/21/23
            draw_pin_pad(ax, 19, "R", "+BAT", side="R", fc="#FCA5A5", fs=4.6, dist=1.42, mirror=False)
            draw_pin_pad(ax, 21, "R", "GND1", side="R", fc="#CBD5E1", fs=4.6, dist=1.42, mirror=False)
            draw_pin_pad(ax, 23, "R", "GND2", side="R", fc="#CBD5E1", fs=4.6, dist=1.42, mirror=False)
            ax.text(pcol_x("R", mirror=False) + 2.45, prow_y(20.0), "J_BAT\n3P", ha="center", va="center",
                    fontsize=4.6, fontweight="bold", color="#1E3A8A",
                    bbox=dict(boxstyle="round,pad=0.07", fc="#EFF6FF", ec="#1E3A8A", lw=0.7), zorder=4.8)

            # M2 left-edge pads (11A=MR, 13A=ML) — clear of terminal screws
            draw_pin_pad(ax, 11, "A", "MR", side="R", fc="#FEF08A", fs=4.5, dist=1.46, mirror=False)
            draw_pin_pad(ax, 13, "A", "ML", side="R", fc="#BAE6FD", fs=4.5, dist=1.46, mirror=False)

            callout_xy(ax, pcol_x("A", mirror=False) - 0.35, prow_y(6.0), -6.5, prow_y(4.2),
                       "U5 MT3608 № 2 (04A..08D, +5V_CAM)\n+ C6, C7 (470 мкФ) → живить\nЖ12+Ж13 шлейфа XP2 і TP3",
                       ec="#4338CA", fc="#EEF2FF", fs=6.3)
            callout_xy(ax, pcol_x("A", mirror=False) - 0.35, prow_y(12.0), -6.5, prow_y(11.4),
                       "Клемник M2 (11A..13B, вікна ліворуч):\nпереднє кермо F130 посередині лівого\nборту (11A=MR, 13A=ML, 12A×)",
                       ec="#C2410C", fc="#FFF7ED", fs=6.3)
            callout_xy(ax, pcol_x("A", mirror=False) - 0.35, prow_y(18.5), -6.5, prow_y(17.8),
                       "U4 MT3608 № 1 (16A..21D, +5V_LOGIC)\n+ C4, C5 (470 мкФ): виставити\nрівно 5,00 В до монтажу МК!",
                       ec="#1D4ED8", fc="#EFF6FF", fs=6.3)
            callout_xy(ax, pcol_x("E", mirror=False), prow_y(24.0), -6.5, prow_y(23.2),
                       "Задній край (ряд 24, вікна назад):\nM1 260SC (24E, 24G), XS1 CHG (24I, 24J)\nта XS2 J_WPT 5 В (24M, 24O)",
                       ec="#475569", fc="#F8FAFC", fs=6.3)
            ax.set_xlim(-12.4, 22.8)
        else:
            # --- BOTTOM SOLDER SIDE: Star GND (03L..23L, clear of XP2 02L=+3V3!) + J_BAT 3-pin bridge + Buses + Solid XP2 ---
            draw_bus_trace(ax, [(23, "L"), (3, "L")], "#1E3A8A", lw=5.2, alpha=0.34, z=2.1, mirror=True)
            draw_bus_trace(ax, [(23, "L"), (3, "L")], "#1D4ED8", lw=2.1, alpha=0.95, z=2.3, mirror=True)
            for rg in (23, 22, 21, 18, 15, 11, 8, 3):
                draw_pin_pad(ax, rg, "L", "", fc="#93C5FD", ec="#1E3A8A", z=3.2, mirror=True)

            # 3-pin J_BAT (19R=+BAT, 21R=GND1, 23R=GND2): explicit solder bridge 21R <-> 23R -> Star GND (23L)
            draw_bus_trace(ax, [(21, "R"), (23, "R")], "#1E3A8A", lw=3.8, alpha=0.95, z=3.5, mirror=True)
            draw_bus_trace(ax, [(23, "R"), (23, "L")], "#1D4ED8", lw=2.3, mirror=True)
            draw_pin_pad(ax, 19, "R", "+BAT", side="R", auto_flip=False, fc="#FCA5A5", fs=4.5, dist=0.45, mirror=True)
            draw_pin_pad(ax, 21, "R", "GND1", side="R", auto_flip=False, fc="#93C5FD", fs=4.5, dist=0.45, mirror=True)
            draw_pin_pad(ax, 23, "R", "GND2", side="R", auto_flip=False, fc="#93C5FD", fs=4.5, dist=0.45, mirror=True)

            # Other GND ties to Star GND (col L, 03L..23L) — routing cleanly around XP2 pads (01J..02P)!
            draw_bus_trace(ax, [(24, "M"), (23, "M"), (23, "L")], "#1D4ED8", lw=1.8, mirror=True)
            draw_bus_trace(ax, [(24, "J"), (23, "J"), (23, "L")], "#1D4ED8", lw=1.7, ls="--", mirror=True)
            draw_bus_trace(ax, [(3, "Q"), (3, "P"), (3, "L")], "#1D4ED8", lw=1.9, mirror=True)
            draw_bus_trace(ax, [(2, "P"), (3, "P")], "#1D4ED8", lw=1.9, mirror=True)
            draw_bus_trace(ax, [(1, "J"), (1, "I"), (3, "I"), (3, "L")], "#1D4ED8", lw=1.8, mirror=True)
            for r_gl in [(22, "A"), (21, "D"), (16, "D"), (15, "D"), (10, "D"), (8, "D"), (4, "D")]:
                draw_bus_trace(ax, [r_gl, (r_gl[0], "L")], "#1D4ED8", lw=1.5, ls="--", alpha=0.80, mirror=True)
            draw_bus_trace(ax, [(2, "A"), (3, "A"), (3, "L")], "#1D4ED8", lw=1.5, ls="--", alpha=0.80, mirror=True)

            # V_SYS (Red 22 AWG): 19R (+BAT) -> U1 IN+ (17N) -> IN- (16N) -> U2 (19K), U3 (09K), U4 (21B), U5 (08B)
            draw_bus_trace(ax, [(19, "R"), (19, "P"), (17, "P"), (17, "N")], "#DC2626", lw=2.3, mirror=True)
            draw_bus_trace(ax, [(16, "N"), (19, "K"), (22, "K")], "#DC2626", lw=2.2, mirror=True)
            draw_bus_trace(ax, [(16, "N"), (16, 11.4), (9, 11.4), (9, "K")], "#DC2626", lw=2.0, mirror=True)
            draw_bus_trace(ax, [(19, "K"), (21.5, "K"), (21.5, "B"), (21, "B"), (23, "A")], "#DC2626", lw=2.0, ls="--", mirror=True)
            draw_bus_trace(ax, [(21, "B"), (21, "C"), (8, "C"), (8, "B"), (9, "D")], "#DC2626", lw=1.8, ls="--", mirror=True)
            # WPT 5V charging path: XS2 24O -> VD1+R1 (21O..19M) -> V_SYS (16N)
            draw_bus_trace(ax, [(24, "O"), (21, "O"), (19, "M"), (16, "N")], "#15803D", lw=1.9, mirror=True)

            # +5V_LOGIC (Orange): U4 VOUT+ (16B -> 14D) -> XP1:16 (10R) -> XP2:11 (02K)
            draw_bus_trace(ax, [(16, "B"), (14, "D"), (13.4, "D"), (13.4, 15.6), (10, 15.6), (10, "R")], "#EA580C", lw=2.0, mirror=True)
            draw_bus_trace(ax, [(10, 15.6), (2.55, 15.6), (2.55, "K"), (2, "K")], "#EA580C", lw=1.8, mirror=True)

            # +5V_CAM (Crimson): U5 VOUT+ (04B -> 03A -> 01C TP3) -> parallel XP2:12 (01K) + XP2:13 (02J)
            draw_bus_trace(ax, [(4, "B"), (3, "A"), (1, "C"), (1, "K")], "#BE123C", lw=2.1, mirror=True)
            draw_bus_trace(ax, [(1, "K"), (2, "J")], "#BE123C", lw=2.0, mirror=True)

            # Pass-through jumpers XP1 (03Q..09R) <-> XP2 (01L..01P)
            for (r_s, c_s), (r_d, c_d), col_w in [
                ((3, "R"), (2, "N"), "#CA8A04"),
                ((4, "Q"), (1, "L"), "#0D9488"),
                ((4, "R"), (1, "O"), "#7C3AED"),
                ((5, "Q"), (2, "O"), "#EA580C"),
                ((5, "R"), (1, "P"), "#D97706"),
                ((6, "Q"), (1, "N"), "#0284C7"),
                ((9, "Q"), (1, "M"), "#0284C7"),
                ((9, "R"), (2, "M"), "#16A34A"),
                ((10, "Q"), (2, "L"), "#9333EA"),
            ]:
                draw_bus_trace(ax, [(r_s, c_s), (r_d, c_d)], col_w, lw=1.45, alpha=0.88, mirror=True)

            # Motor outputs: U2 -> M1 (24E, 24G) & U3 -> M2 (11A, 13A on left edge!)
            draw_bus_trace(ax, [(19, "F"), (19, "E"), (24, "E")], "#78350F", lw=2.2, mirror=True)
            draw_bus_trace(ax, [(18, "F"), (18, "G"), (24, "G")], "#334155", lw=2.1, mirror=True)
            draw_bus_trace(ax, [(6, "G"), (11, "G"), (11, "A")], "#CA8A04", lw=2.1, mirror=True)
            draw_bus_trace(ax, [(7, "G"), (7, "F"), (13, "F"), (13, "A")], "#0284C7", lw=2.1, mirror=True)

            # Key pad markers on Bottom (rotated cleanly so labels never overlap)
            draw_pin_pad(ax, 2, "P", "1▲GND", side="B", fc="#CBD5E1", fs=4.4, dist=0.38, rot=45, mirror=True)
            draw_pin_pad(ax, 1, "J", "14:GND", side="B", fc="#CBD5E1", fs=4.4, dist=1.35, rot=45, mirror=True)
            draw_pin_pad(ax, 2, "J", "13:+5V_C", side="B", fc="#FCA5A5", fs=4.4, dist=0.38, rot=45, mirror=True)
            draw_pin_pad(ax, 1, "K", "12:+5V_C", side="B", fc="#FCA5A5", fs=4.4, dist=1.35, rot=45, mirror=True)
            draw_pin_pad(ax, 3, "Q", "1▲", side="R", fc="#CBD5E1", fs=4.7, dist=0.32, mirror=True)
            draw_pin_pad(ax, 10, "R", "16:+5V", side="L", fc="#FED7AA", fs=4.6, dist=0.32, mirror=True)

            callout_xy(ax, pcol_x("M", mirror=True), 26.2, 25.4, prow_y(3.5),
                       "Нижня розетка XP2 (ZL231-14KG):\nпаяється ЗНИЗУ плати в 01J..02P\n(02P = 1▲ GND черв., 01K+02J = +5V_CAM)",
                       ec="#DC2626", fc="#FEF2F2", tc="#991B1B", fs=6.3)
            callout_xy(ax, pcol_x("A", mirror=True), prow_y(11.0), 25.4, prow_y(10.0),
                       "Лівий край M2 (11A=MR, 13A=ML):\nдві силові перемички 22 AWG від\nU3 (06G, 07G) до зовнішнього клемника",
                       ec="#CA8A04", fc="#FEFCE8", fs=6.3)
            callout_xy(ax, pcol_x("L", mirror=True), prow_y(15.5), 25.4, prow_y(16.0),
                       "Шина Star GND (03L..23L знизу):\nсуцільна луджена жила 22 AWG;\nна J_BAT перемичка 21R↔23R → 23L!",
                       ec="#1E3A8A", fc="#EFF6FF", fs=6.3)
            callout_xy(ax, 19.22, 0.18, 25.4, prow_y(22.2),
                       "Кутові втулки M2.5×4×3.5 знизу:\nрифлені латунні барила + пластикові\nшайби на шпильках M2.5×40 у Lego",
                       ec="#A16207", fc="#FEFCE8", fs=6.3)
            ax.set_xlim(-3.8, 31.2)

        ax.set_ylim(-3.8, 30.8)
        ax.set_aspect("equal")
        ax.axis("off")

    render_side(ax_top, mirror=False)
    render_side(ax_bot, mirror=True)
    out = IMG_DIR / "cada-floor1-layout.png"
    fig.savefig(out, dpi=300, bbox_inches="tight", pad_inches=0.18, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


def gen_floor2_layout():
    """Generate two-sided (Top component + mirrored Bottom solder) Floor 2 layout for full 2-floor system."""
    fig, (ax_top, ax_bot) = plt.subplots(
        1, 2, figsize=(21.6, 12.8), dpi=300, gridspec_kw={"wspace": 0.03}
    )

    def render_side(ax, mirror: bool):
        title_top = (
            "Б. ВЕРХНІЙ ЯРУС (ПЛАТА № 2) ЗНИЗУ — ПАЯННЯ ПЕРЕМИЧОК (ДЗЕРКАЛЬНО: R → A)\n▲  УПЕРЕД: розведення шин +3V3, I²C, ШІМ та датчиків  ▲"
            if mirror else
            "А. ВЕРХНІЙ ЯРУС (ПЛАТА № 2) ЗВЕРХУ — КОМПОНЕНТИ (КОЛОНКИ A → R)\n▲  УПЕРЕД: сенсорна палуба, XP1 (03Q..10R), без силових клемників  ▲"
        )
        draw_perfboard_grid_v(
            ax, 18, 24, title_top,
            "▼  ЗАДНІЙ КРАЙ ПЛАТИ № 2 (поперечний контролер U6: ESP32 у 13C..23Q)  ▼",
            mirror=mirror, top_lbl_dy=4.45, bot_lbl_dy=-2.85,
        )

        # XP1 (ZL231-16KG, IDC 2x8 on TOP F.Cu in 03Q..10R — 100% aligned vertically with Floor 1!)
        draw_idc_ra_header(ax, "right", 3, "Q", 10, "R", "top", "XP1: ZL231-16KG (2×8)", (3, "Q"), mirror=mirror)

        # Antenna copper keep-out 14R..22R on both views
        kx = pcol_x("R", mirror=mirror) - 0.36
        keepout = patches.Rectangle((kx, prow_y(22) - 0.35), 0.72, 8.70,
                                    facecolor="#FEF3C7", edgecolor="#D97706", lw=1.1, ls="--", alpha=0.65, zorder=1.8)
        ax.add_patch(keepout)

        g_fc = lambda fc: "none" if mirror else fc
        g_ls = ":" if mirror else "-"
        g_al = 0.42 if mirror else 0.90
        t_if = lambda s: "" if mirror else s

        # Sensor sockets & modules (rows 01..11, cols A..P — completely clear of cols Q..R!)
        draw_mod_outline(ax, 1, "A", 2, "E", t_if("J_VL_FRONT\n(5p ToF № 1)"), fc=g_fc("#F1F5F9"), ec="#475569", tc="#0F172A",
                         ls=g_ls, alpha=g_al, fs=5.9, mirror=mirror)
        draw_mod_outline(ax, 1, "G", 2, "J", t_if("R5, R6 (330 Ом)\nрезерв UART2"), fc=g_fc("#FFEDD5"), ec="#EA580C", tc="#7C2D12",
                         ls=g_ls, alpha=g_al, fs=5.7, mirror=mirror)
        draw_mod_outline(ax, 1, "L", 3, "O", t_if("U12: APDS-9960\nЖести / Світло"), fc=g_fc("#EDE9FE"), ec="#7C3AED", tc="#4C1D95",
                         ls=g_ls, alpha=g_al, fs=6.0, mirror=mirror)

        draw_mod_outline(ax, 4, "A", 6, "C", t_if("U11: HW-127\nКомпас"), fc=g_fc("#ECFDF5"), ec="#059669", tc="#064E3B",
                         ls=g_ls, alpha=g_al, fs=5.9, mirror=mirror)
        draw_mod_outline(ax, 4, "E", 6, "H", t_if("U7: GY-MAX4466\nМікрофон ADC1"), fc=g_fc("#FCE7F3"), ec="#DB2777", tc="#831843",
                         ls=g_ls, alpha=g_al, fs=5.8, mirror=mirror)
        draw_mod_outline(ax, 4, "J", 6, "M", t_if("U10: LSM6DS3\n6-осьовий IMU"), fc=g_fc("#E0F2FE"), ec="#0284C7", tc="#0C4A6E",
                         ls=g_ls, alpha=g_al, fs=5.9, mirror=mirror)
        draw_mod_outline(ax, 6, "P", 9, "P", t_if("R3\n10к"), fc=g_fc("#FCE7F3"), ec="#BE185D", tc="#831843",
                         ls=g_ls, alpha=g_al, fs=5.4, pad_xy=0.35, mirror=mirror)

        draw_mod_outline(ax, 8, "A", 11, "C", t_if("J_VL_REAR\n(5p ToF № 2)"), fc=g_fc("#F1F5F9"), ec="#475569", tc="#0F172A",
                         ls=g_ls, alpha=g_al, fs=5.6, mirror=mirror)
        draw_mod_outline(ax, 8, "E", 11, "G", t_if("J_HALL\n(SS41F + R2)"), fc=g_fc("#FEF3C7"), ec="#D97706", tc="#92400E",
                         ls=g_ls, alpha=g_al, fs=5.6, mirror=mirror)
        draw_mod_outline(ax, 8, "I", 10, "J", t_if("J_RCWL\n(3p)"), fc=g_fc("#F1F5F9"), ec="#475569", tc="#0F172A",
                         ls=g_ls, alpha=g_al, fs=5.5, mirror=mirror)
        draw_mod_outline(ax, 8, "K", 9, "L", t_if("JP1\nVIN"), fc=g_fc("#FEF08A"), ec="#CA8A04", tc="#713F12",
                         ls=g_ls, alpha=g_al, fs=5.8, mirror=mirror)
        draw_mod_outline(ax, 10, "M", 11, "O", t_if("J_HDC1080\n(4p)"), fc=g_fc("#F1F5F9"), ec="#475569", tc="#0F172A",
                         ls=g_ls, alpha=g_al, fs=5.6, mirror=mirror)
        draw_mod_outline(ax, 23, "A", 24, "B", t_if("C8+C9\n3V3"), fc=g_fc("#DBEAFE"), ec="#1E40AF", tc="#1E3A8A",
                         ls=g_ls, alpha=g_al, fs=5.5, mirror=mirror)

        # U6: ESP32 transverse across 13C..13Q & 23C..23Q
        xc_c = pcol_x("C", mirror=mirror)
        xc_q = pcol_x("Q", mirror=mirror)
        xl_esp, xr_esp = min(xc_c, xc_q) - 0.55, max(xc_c, xc_q) + 0.55
        esp_body = patches.FancyBboxPatch(
            (xl_esp, prow_y(23) - 0.55), xr_esp - xl_esp, 11.10,
            boxstyle="round,pad=0.05,rounding_size=0.25",
            facecolor="none" if mirror else "#1E293B",
            edgecolor="#0F172A", lw=1.2 if mirror else 1.8,
            ls=":" if mirror else "-", alpha=0.45 if mirror else 0.90, zorder=2.6 if mirror else 3.0,
        )
        ax.add_patch(esp_body)

        # Overhanging 2.4 GHz antenna past col R (right on Top, left on Mirrored Bottom)
        ant_dir = -1.0 if mirror else 1.0
        ax_r_edge = pcol_x("R", mirror=mirror)
        ant_x0 = ax_r_edge + ant_dir * 1.55
        ant_x1 = ax_r_edge + ant_dir * 3.75
        ant_box = patches.FancyBboxPatch(
            (min(ant_x0, ant_x1), prow_y(21) - 0.25), abs(ant_x1 - ant_x0), 6.50,
            boxstyle="round,pad=0.03,rounding_size=0.15",
            facecolor="none" if mirror else "#334155", edgecolor="#F59E0B",
            lw=1.2 if mirror else 1.5, ls="--" if mirror else "-", zorder=3.2,
        )
        ax.add_patch(ant_box)
        ax.text((ant_x0 + ant_x1) / 2.0, prow_y(18.0), "PCB\nANT\n2,4G",
                ha="center", va="center", fontsize=5.6, fontweight="bold",
                color="#B45309" if mirror else "#FDE68A", zorder=3.6)

        if not mirror:
            usbc = patches.Rectangle((1.42, prow_y(19.6)), 1.08, 3.20, facecolor="#CBD5E1", edgecolor="#475569", lw=1.2, zorder=3.4)
            ax.add_patch(usbc)
            ax.text(1.96, prow_y(18.0), "USB\nC", ha="center", va="center", fontsize=5.5, fontweight="bold", color="#0F172A", zorder=3.6)
            draw_mod_outline(ax, 13, "C", 13, "Q", "Сокет ZL262 (1×15): ВЕРХНІЙ РЯД L15 (VIN, 13C) … L1 (EN, 13Q)",
                             fc="#FEE2E2", ec="#DC2626", tc="#991B1B", fs=5.7, pad_xy=0.36, z=3.3, mirror=False)
            draw_mod_outline(ax, 23, "C", 23, "Q", "Сокет ZL262 (1×15): НИЖНІЙ РЯД R15 (3V3, 23C) … R1 (D23, 23Q)",
                             fc="#DBEAFE", ec="#1D4ED8", tc="#1E3A8A", fs=5.7, pad_xy=0.36, z=3.3, mirror=False)
            ax.text(10.0, prow_y(18.0),
                    "U6: ESP32-DOWD-V3 (30 pin, CH340)\nПоперечна посадка: крок рядів 13..23 = 25,4 мм\n(ряд 12 угорі відкритий під траси живлення та переривань)",
                    ha="center", va="center", fontsize=6.3, fontweight="bold", color="#F8FAFC", zorder=3.6)

            callout_xy(ax, pcol_x("A", mirror=False) - 0.35, prow_y(5.0), -6.4, prow_y(4.5),
                       "U11 HW-127 (04A–06C) та сенсори:\nкомпас і далекомір максимально\nвіддалені від тягового мотора M1",
                       ec="#059669", fc="#ECFDF5", fs=6.4)
            callout_xy(ax, pcol_x("C", mirror=False), prow_y(13.0), -6.4, prow_y(11.2),
                       "Верхній сокет 13C..13Q (L15..L1):\n13C=VIN (через JP1), 13H..13K=ШІМ,\n13L=SR505, 13G=SERVO, 13N=ALE",
                       ec="#DC2626", fc="#FEF2F2", fs=6.4)
            callout_xy(ax, 1.42, prow_y(18.0), -6.4, prow_y(17.6),
                       "Вхід USB Type-C з лівого борту:\nзнімати джампер JP1 (08K–09L)\nперед підключенням кабелю ПК!",
                       ec="#CA8A04", fc="#FEFCE8", fs=6.4)
            callout_xy(ax, pcol_x("A", mirror=False), prow_y(23.5), -6.4, prow_y(23.2),
                       "Нижній сокет 23C..23Q (R15..R1)\nта фільтр C8+C9: 23C=3V3, 23H/I=UART2,\n23K=XSH_F, 23M/P=I²C, 23Q=HL1",
                       ec="#1D4ED8", fc="#EFF6FF", fs=6.4)
            ax.set_xlim(-12.2, 22.3)
        else:
            # --- BOTTOM SOLDER SIDE: All ESP32 pin pads + Buses to XP1 (03Q..10R) & Sensors ---
            for c_ch, lbl_u, fc_u in [
                ("C", "VIN", "#FCA5A5"), ("D", "GND", "#CBD5E1"), ("E", "D13", "#E2E8F0"),
                ("G", "D14", "#DDD6FE"), ("H", "D27", "#DDD6FE"), ("I", "D26", "#FED7AA"),
                ("J", "D25", "#DDD6FE"), ("K", "D33", "#CCFBF1"), ("L", "D32", "#FEF08A"),
                ("M", "D35", "#E2E8F0"), ("N", "D34", "#FBCFE8"), ("O", "VN", "#FEF3C7"), ("P", "VP", "#FCE7F3"),
            ]:
                draw_pin_pad(ax, 13, c_ch, lbl_u, side="B", fc=fc_u, fs=4.4, dist=0.34, rot=55, mirror=True)
            for c_ch, lbl_l, fc_l in [
                ("C", "3V3", "#DDD6FE"), ("D", "GND", "#CBD5E1"), ("G", "D4", "#EDE9FE"),
                ("H", "D16", "#FED7AA"), ("I", "D17", "#FED7AA"), ("K", "D18", "#BAE6FD"),
                ("L", "D19", "#BAE6FD"), ("M", "SDA", "#BBF7D0"), ("P", "SCL", "#BAE6FD"), ("Q", "D23", "#FEF08A"),
            ]:
                draw_pin_pad(ax, 23, c_ch, lbl_l, side="T", fc=fc_l, fs=4.4, dist=0.34, rot=55, mirror=True)

            # Bottom bus traces (GND, +3V3, +5V->JP1->VIN, I2C, PWM, Nose signals -> XP1 03Q..10R)
            draw_bus_trace(ax, [(3, "Q"), (3, 15.6), (13, 15.6), (13, "D"), (23, "D"), (24, "B")], "#1D4ED8", lw=2.0, mirror=True)
            draw_bus_trace(ax, [(23, "C"), (23, "B")], "#9333EA", lw=2.0, mirror=True)
            # +3V3 routed cleanly in free corridor col 16.5 (between P and Q) — clear of 23P (SCL) and 13P (VP)!
            draw_bus_trace(ax, [(23, "C"), (22.2, "C"), (22.2, 16.5), (10.6, 16.5), (10, "Q")], "#9333EA", lw=1.9, mirror=True)
            draw_bus_trace(ax, [(10, "R"), (10, "L"), (8, "K")], "#EA580C", lw=1.9, mirror=True)
            draw_bus_trace(ax, [(9, "K"), (12.2, "K"), (12.2, "C"), (13, "C")], "#DC2626", lw=2.0, mirror=True)

            # I2C trunk (SCL=23P->09Q routed around 13P/VP via col 15.6; SDA=23M->09R + up to row 02..11 sensors)
            draw_bus_trace(ax, [(23, "P"), (14.2, "P"), (14.2, 15.6), (9, 15.6), (9, "Q"), (2, "N"), (2, "C")], "#0284C7", lw=1.7, mirror=True)
            draw_bus_trace(ax, [(23, "M"), (19.0, "M"), (12.7, "M"), (9, "R")], "#16A34A", lw=1.7, mirror=True)
            draw_bus_trace(ax, [(12.7, "M"), (2.4, "M"), (2.4, "D")], "#16A34A", lw=1.5, ls="--", mirror=True)

            # PWM + ALE + Nose signals between ESP32 (rows 13/23) and XP1 (03Q..08R)
            for (r0, c0), (r1, c1), col_s in [
                ((13, "J"), (8, "Q"), "#7C3AED"),
                ((13, "I"), (7, "R"), "#D97706"),
                ((13, "H"), (7, "Q"), "#475569"),
                ((13, "K"), (6, "R"), "#0D9488"),
                ((13, "N"), (6, "P"), "#DB2777"),
                ((6, "P"), (8, "R"), "#DB2777"),
                ((13, "G"), (4, "R"), "#6366F1"),
                ((13, "L"), (4, "Q"), "#CA8A04"),
                ((23, "Q"), (3, "R"), "#EAB308"),
                ((23, "I"), (5, "R"), "#EA580C"),
                ((23, "H"), (5, "Q"), "#F97316"),
                ((23, "K"), (6, "Q"), "#0284C7"),
            ]:
                draw_bus_trace(ax, [(r0, c0), (r1, c1)], col_s, lw=1.35, alpha=0.84, mirror=True)

            draw_pin_pad(ax, 3, "Q", "1▲", side="R", fc="#CBD5E1", fs=4.7, dist=0.32, mirror=True)
            draw_pin_pad(ax, 10, "R", "16:+5V", side="L", fc="#FED7AA", fs=4.6, dist=0.32, mirror=True)

            callout_xy(ax, pcol_x("Q", mirror=True), prow_y(6.5), 25.4, prow_y(4.2),
                       "Бічна колодка XP1 (ZL231-16KG):\nвпаяна зверху в 03Q..10R, знизу\nприймає всі траси ШІМ, I²C і носа",
                       ec="#5B21B6", fc="#F5F3FF", fs=6.4)
            callout_xy(ax, pcol_x("K", mirror=True), prow_y(12.2), 25.4, prow_y(10.2),
                       "Відкритий ряд 12 знизу плати:\nгоризонтальний канал для траси\nVIN (09K→13C), I²C та переривань",
                       ec="#DC2626", fc="#FEF2F2", fs=6.4)
            callout_xy(ax, pcol_x("R", mirror=True), prow_y(18.0), 25.4, prow_y(16.4),
                       "Зона антени 14R..22R (зліва внизу):\nжодних перемичок МГТФ і мідних шин\nпід винесеною антеною 2,4 ГГц!",
                       ec="#D97706", fc="#FFFBEB", fs=6.4)
            callout_xy(ax, pcol_x("B", mirror=True), prow_y(23.5), 25.4, prow_y(22.4),
                       "Шина +3V3 та C8+C9 (23A..24B):\nкороткі паяні містки до 23C (3V3)\nі 23D (GND) модуля ESP32",
                       ec="#1D4ED8", fc="#EFF6FF", fs=6.4)
            ax.set_xlim(-3.9, 31.2)

        ax.set_ylim(-3.8, 29.8)
        ax.set_aspect("equal")
        ax.axis("off")

    render_side(ax_top, mirror=False)
    render_side(ax_bot, mirror=True)
    out = IMG_DIR / "cada-floor2-layout.png"
    fig.savefig(out, dpi=300, bbox_inches="tight", pad_inches=0.18, facecolor="#FFFFFF")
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


# ==============================================================================
# Two-Sided Perfboard Helpers (Top Component Side + Mirrored Bottom Solder Side)
# ==============================================================================
def pcol_x(col_spec, ncols=18, x_off=0.0, mirror=False):
    """Map column letter ('A'..'R') or fractional 1-based column to Matplotlib x (mirrored when mirror=True)."""
    c_val = float(ROW_LETTERS.index(col_spec) + 1) if isinstance(col_spec, str) else float(col_spec)
    if mirror:
        return x_off + float(ncols + 1) - c_val
    return x_off + c_val


def flip_side(side: str, mirror: bool) -> str:
    if not mirror:
        return side
    if side == "L":
        return "R"
    if side == "R":
        return "L"
    return side


def draw_perfboard_grid_v(ax, ncols, nrows, top_lbl, bot_lbl, left_lbl="", right_lbl="",
                          x_off=0.0, mirror=False, top_lbl_dy=3.85, bot_lbl_dy=-2.85):
    """Draw a vertical FR4 perfboard (Top component view A..R when mirror=False; Bottom solder view R..A when mirror=True)."""
    letters = ROW_LETTERS[:ncols]
    pcb_fc = "#F7FEE7" if mirror else "#ECFDF5"
    pcb_ec = "#3F6212" if mirror else "#047857"
    silk_col = "#365314" if mirror else "#065F46"
    pad_fc = "#94A3B8" if mirror else "#D97706"
    pad_ec = "#475569" if mirror else "#92400E"
    pad_alpha = 0.62 if mirror else 0.48

    pcb = patches.FancyBboxPatch(
        (x_off - 0.85, -0.45), ncols + 2.70, nrows + 1.90,
        boxstyle="round,pad=0.20,rounding_size=0.55",
        facecolor=pcb_fc, edgecolor=pcb_ec, linewidth=2.2, zorder=1.0,
    )
    ax.add_patch(pcb)

    # 4 corner M2.5 mounting standoffs (M2.5X40/S/PH studs + B2.5/N/H on top / M2.5X4X3.5 knurled brass sleeve below)
    corners = [
        (x_off - 0.22, 0.18),
        (x_off + ncols + 1.22, 0.18),
        (x_off - 0.22, nrows + 0.82),
        (x_off + ncols + 1.22, nrows + 0.82),
    ]
    for mx, my in corners:
        if mirror:
            # Bottom side shows circular knurled brass thumbwheel M2.5X4X3.5 / plastic washer
            ring = patches.Circle((mx, my), radius=0.64, facecolor="#FDE047", edgecolor="#A16207", lw=1.3, ls="-", zorder=2.0)
            ax.add_patch(ring)
        else:
            hex_ring = patches.RegularPolygon(
                (mx, my), numVertices=6, radius=0.66, orientation=0.52,
                facecolor="#E2E8F0", edgecolor="#475569", lw=1.25, zorder=2.0,
            )
            ax.add_patch(hex_ring)
        hole = patches.Circle((mx, my), radius=0.33, facecolor="#FFFFFF", edgecolor="#334155", lw=1.0, zorder=2.2)
        ax.add_patch(hole)
        ax.text(mx, my, "M2,5", ha="center", va="center", fontsize=4.6, fontweight="bold", color="#1E293B", zorder=2.5)

    for c_idx, ch in enumerate(letters):
        x = pcol_x(c_idx + 1, ncols=ncols, x_off=x_off, mirror=mirror)
        ax.text(x, 0.22, ch, ha="center", va="center", fontsize=7.1, fontweight="bold", color=silk_col, zorder=5.2)
        ax.text(x, nrows + 0.78, ch, ha="center", va="center", fontsize=7.1, fontweight="bold", color=silk_col, zorder=5.2)
        for r in range(1, nrows + 1):
            y = prow_y(r, nrows)
            pad = patches.Circle((x, y), radius=0.22, facecolor=pad_fc, edgecolor=pad_ec, lw=0.40, alpha=pad_alpha, zorder=1.5)
            hole = patches.Circle((x, y), radius=0.10, facecolor="#FFFFFF", edgecolor="none", zorder=1.6)
            ax.add_patch(pad)
            ax.add_patch(hole)

    for r in range(1, nrows + 1):
        lbl = f"{r:02d}"
        y = prow_y(r, nrows)
        ax.text(x_off + 0.16, y, lbl, ha="center", va="center", fontsize=6.7, fontweight="bold", color=silk_col, zorder=5.2)
        ax.text(x_off + ncols + 0.84, y, lbl, ha="center", va="center", fontsize=6.7, fontweight="bold", color=silk_col, zorder=5.2)

    xc = x_off + (ncols + 1) / 2.0
    if top_lbl:
        ax.text(xc, nrows + top_lbl_dy, top_lbl, ha="center", va="center", fontsize=8.4, fontweight="bold", color="#0F172A")
    if bot_lbl:
        ax.text(xc, bot_lbl_dy, bot_lbl, ha="center", va="center", fontsize=8.2, fontweight="bold", color="#334155")
    if left_lbl:
        ax.text(
            x_off - 1.55, nrows + 1.55, left_lbl, ha="right", va="center",
            fontsize=7.0, fontweight="bold", color="#334155",
            bbox=dict(boxstyle="round,pad=0.20", fc="#F8FAFC", ec="#94A3B8", lw=0.9),
        )
    if right_lbl:
        ax.text(
            x_off + ncols + 2.55, nrows + 1.55, right_lbl, ha="left", va="center",
            fontsize=7.0, fontweight="bold", color="#991B1B",
            bbox=dict(boxstyle="round,pad=0.20", fc="#FEF2F2", ec="#FCA5A5", lw=0.9),
        )


def pxy(row, col_ch, x_off=0.0, nrows=24, ncols=18, mirror=False):
    return (pcol_x(col_ch, ncols=ncols, x_off=x_off, mirror=mirror), prow_y(row, nrows))


def draw_pin_pad(ax, row, col_ch, label="", side="R", fc="#FEF08A", ec="#0F172A", tc="#0F172A",
                 fs=5.4, x_off=0.0, dist=0.40, rot=0, z=4.6, nrows=24, ncols=18, mirror=False, auto_flip=True):
    x, y = pxy(row, col_ch, x_off, nrows, ncols, mirror)
    pad = patches.Circle((x, y), radius=0.29, facecolor=fc, edgecolor=ec, lw=1.15, zorder=z)
    dot = patches.Circle((x, y), radius=0.09, facecolor="#0F172A", edgecolor="none", zorder=z + 0.1)
    ax.add_patch(pad)
    ax.add_patch(dot)
    eff_side = flip_side(side, mirror) if auto_flip else side
    if label:
        if eff_side == "R":
            tx, ty, ha, va = x + dist, y, "left", "center"
        elif eff_side == "L":
            tx, ty, ha, va = x - dist, y, "right", "center"
        elif eff_side == "T":
            tx, ty, ha, va = x, y + dist, "left" if rot > 0 else "center", "bottom"
        elif eff_side == "B":
            tx, ty, ha, va = x, y - dist, "right" if rot > 0 else "center", "top"
        else:
            tx, ty, ha, va = x, y, "center", "center"
        ax.text(
            tx, ty, label, ha=ha, va=va, rotation=rot,
            fontsize=fs, fontweight="bold", color=tc, zorder=z + 0.4,
            bbox=dict(boxstyle="round,pad=0.05", fc="#FFFFFF", ec="none", alpha=0.82),
        )


def draw_mod_outline(ax, r1, c1, r2, c2, title="", fc="#EFF6FF", ec="#1D4ED8", tc="#1E3A8A",
                     ls="-", lw=1.6, alpha=0.84, fs=6.8, x_off=0.0, pad_xy=0.42, title_dy=0.0,
                     z=2.8, nrows=24, ncols=18, mirror=False):
    x1 = pcol_x(c1, ncols=ncols, x_off=x_off, mirror=mirror)
    x2 = pcol_x(c2, ncols=ncols, x_off=x_off, mirror=mirror)
    xl = min(x1, x2) - pad_xy
    xr = max(x1, x2) + pad_xy
    y1, y2 = prow_y(r1, nrows), prow_y(r2, nrows)
    yb = min(y1, y2) - pad_xy
    yt = max(y1, y2) + pad_xy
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


def add_cap_el_2s(ax, r_plus, r_minus, col_ch, label, nrows=24, ncols=18, x_off=0.0, mirror=False):
    x = pcol_x(col_ch, ncols=ncols, x_off=x_off, mirror=mirror)
    yp = prow_y(r_plus, nrows)
    ym = prow_y(r_minus, nrows)
    yc = (yp + ym) / 2.0
    fc = "none" if mirror else "#DBEAFE"
    ls = ":" if mirror else "-"
    lw = 1.15 if mirror else 1.4
    circ = patches.Circle((x, yc), radius=0.66, facecolor=fc, edgecolor="#1E40AF", lw=lw, ls=ls, zorder=3.2)
    ax.add_patch(circ)
    if mirror:
        draw_pin_pad(ax, r_plus, col_ch, "+", side="T", fc="#FCA5A5", ec="#DC2626", tc="#991B1B",
                     fs=5.2, dist=0.28, nrows=nrows, ncols=ncols, x_off=x_off, mirror=True)
        draw_pin_pad(ax, r_minus, col_ch, "−", side="B", fc="#CBD5E1", ec="#1E3A8A", tc="#1E3A8A",
                     fs=5.2, dist=0.28, nrows=nrows, ncols=ncols, x_off=x_off, mirror=True)
        ax.text(x, yc, label, ha="center", va="center", fontsize=5.2, fontweight="bold", color="#1E3A8A", zorder=4.9)
    else:
        dy_p = -0.05 if yp > ym else 0.05
        dy_m = 0.05 if yp > ym else -0.05
        ax.text(x, yp + dy_p, "+", ha="center", va="center", fontsize=7.0, fontweight="bold", color="#DC2626", zorder=3.6)
        ax.text(x, ym + dy_m, "−", ha="center", va="center", fontsize=7.0, fontweight="bold", color="#1E3A8A", zorder=3.6)
        ax.text(x, yc, label, ha="center", va="center", fontsize=6.0, fontweight="bold", color="#0F172A", zorder=3.6)


def draw_bus_trace(ax, pts, color, lw=2.2, ls="-", alpha=0.88, x_off=0.0, z=2.4, nrows=24, ncols=18, mirror=False):
    xs, ys = [], []
    for r, c in pts:
        xs.append(pcol_x(c, ncols=ncols, x_off=x_off, mirror=mirror))
        ys.append(prow_y(r, nrows))
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, alpha=alpha, solid_capstyle="round", solid_joinstyle="round", zorder=z)


def draw_junction_dot(ax, row, col_ch, color, x_off=0.0, z=3.9, nrows=24, ncols=18, mirror=False):
    x = pcol_x(col_ch, ncols=ncols, x_off=x_off, mirror=mirror)
    y = prow_y(row, nrows)
    dot = patches.Circle((x, y), radius=0.16, facecolor=color, edgecolor="#FFFFFF", lw=0.75, zorder=z)
    ax.add_patch(dot)


def draw_idc_ra_header(ax, edge: str, r1: int, c1: str, r2: int, c2: str,
                       mount_side: str, title: str, pad1_rc: tuple[int, str],
                       nrows=24, ncols=18, x_off=0.0, mirror=False):
    """Draw DIN 41651 shrouded right-angle IDC box header (ZL231-16KG / ZL231-14KG / ZL231-10KG).

    - Solid dark-charcoal housing + exposed L-pins + keyway slot + gold ▲1 when viewed from mount_side
      ((mount_side == 'top' and not mirror) or (mount_side == 'bottom' and mirror)).
    - Subtle dashed ghost housing on the opposite side so the builder immediately sees which side holds the shroud!
    """
    viewed_side = "bottom" if mirror else "top"
    here = (mount_side == viewed_side)

    x_a = pcol_x(c1, ncols=ncols, x_off=x_off, mirror=mirror)
    x_b = pcol_x(c2, ncols=ncols, x_off=x_off, mirror=mirror)
    y_a = prow_y(r1, nrows)
    y_b = prow_y(r2, nrows)

    # Pin base strip on PCB
    px_l, px_r = min(x_a, x_b) - 0.36, max(x_a, x_b) + 0.36
    py_b, py_t = min(y_a, y_b) - 0.36, max(y_a, y_b) + 0.36
    pin_strip = patches.FancyBboxPatch(
        (px_l, py_b), px_r - px_l, py_t - py_b,
        boxstyle="round,pad=0.02,rounding_size=0.12",
        facecolor="#334155" if here else "#F1F5F9",
        edgecolor="#0F172A" if here else "#64748B",
        lw=1.2 if here else 1.0, ls="-" if here else "--",
        alpha=0.90 if here else 0.55, zorder=2.9,
    )
    ax.add_patch(pin_strip)

    p1_x, p1_y = pxy(pad1_rc[0], pad1_rc[1], x_off=x_off, nrows=nrows, ncols=ncols, mirror=mirror)

    if edge == "right":
        # Mouth points outward past col ncols (+X when mirror=False, -X when mirror=True)
        out_dir = -1.0 if mirror else 1.0
        x_edge = pcol_x(ncols, ncols=ncols, x_off=x_off, mirror=mirror)
        x_in = pcol_x(ncols - 1, ncols=ncols, x_off=x_off, mirror=mirror)
        sh_yb = min(y_a, y_b) - 1.92
        sh_yt = max(y_a, y_b) + 1.92
        sh_x0 = x_edge + out_dir * 1.35
        sh_x1 = x_edge + out_dir * 3.55
        bx_l, bx_r = min(sh_x0, sh_x1), max(sh_x0, sh_x1)

        if here:
            for r_p in range(min(r1, r2), max(r1, r2) + 1):
                yp = prow_y(r_p, nrows)
                ax.plot([x_in, sh_x0], [yp, yp], color="#94A3B8", lw=1.55, zorder=2.85)
        shroud = patches.FancyBboxPatch(
            (bx_l, sh_yb), bx_r - bx_l, sh_yt - sh_yb,
            boxstyle="round,pad=0.02,rounding_size=0.16",
            facecolor="#1E293B" if here else "#F8FAFC",
            edgecolor="#0F172A" if here else "#64748B",
            lw=1.6 if here else 1.15, ls="-" if here else "--",
            alpha=0.95 if here else 0.48, zorder=3.3 if here else 2.2,
        )
        ax.add_patch(shroud)
        yc = (sh_yb + sh_yt) / 2.0
        if here:
            # Center keyway notch at mouth edge
            kx = bx_r - 0.34 if out_dir > 0 else bx_l + 0.02
            notch = patches.Rectangle((kx, yc - 0.78), 0.32, 1.56, facecolor="#FDE047", edgecolor="#CA8A04", lw=0.8, zorder=3.55)
            ax.add_patch(notch)
            ax.text((bx_l + bx_r) / 2.0, yc, title, ha="center", va="center", rotation=90,
                    fontsize=5.5, fontweight="bold", color="#F8FAFC", zorder=3.6)
            ax.text(bx_l + 0.36 if out_dir > 0 else bx_r - 0.36, p1_y + 0.55, "▲1",
                    ha="center", va="center", fontsize=5.3, fontweight="bold", color="#FDE047", zorder=3.7)
        else:
            ax.text((bx_l + bx_r) / 2.0, yc, f"(на тому боці:\n{title})", ha="center", va="center", rotation=90,
                    fontsize=5.0, fontweight="bold", color="#475569", zorder=2.5)

    elif edge in ("front", "rear"):
        # Mouth points UP (+Y) for 'front' (row 1) or DOWN (-Y) for 'rear' (row nrows)
        out_dir = 1.0 if edge == "front" else -1.0
        y_edge = prow_y(1 if edge == "front" else nrows, nrows)
        y_in = prow_y(2 if edge == "front" else nrows - 1, nrows)
        sh_xl = min(x_a, x_b) - 1.92
        sh_xr = max(x_a, x_b) + 1.92
        sh_y0 = y_edge + out_dir * 1.32
        sh_y1 = y_edge + out_dir * 3.32
        by_b, by_t = min(sh_y0, sh_y1), max(sh_y0, sh_y1)

        c_idx_1 = ROW_LETTERS.index(c1)
        c_idx_2 = ROW_LETTERS.index(c2)
        if here:
            for ci in range(min(c_idx_1, c_idx_2), max(c_idx_1, c_idx_2) + 1):
                xp = pcol_x(ci + 1, ncols=ncols, x_off=x_off, mirror=mirror)
                ax.plot([xp, xp], [y_in, sh_y0], color="#94A3B8", lw=1.55, zorder=2.85)
        shroud = patches.FancyBboxPatch(
            (sh_xl, by_b), sh_xr - sh_xl, by_t - by_b,
            boxstyle="round,pad=0.02,rounding_size=0.16",
            facecolor="#1E293B" if here else "#F0F9FF",
            edgecolor="#0F172A" if here else "#0284C7",
            lw=1.6 if here else 1.15, ls="-" if here else "--",
            alpha=0.95 if here else 0.50, zorder=3.3 if here else 2.2,
        )
        ax.add_patch(shroud)
        xc = (sh_xl + sh_xr) / 2.0
        yc = (by_b + by_t) / 2.0
        if here:
            ky = by_t - 0.34 if out_dir > 0 else by_b + 0.02
            notch = patches.Rectangle((xc - 0.78, ky), 1.56, 0.32, facecolor="#FDE047", edgecolor="#CA8A04", lw=0.8, zorder=3.55)
            ax.add_patch(notch)
            ax.text(xc, yc, title, ha="center", va="center",
                    fontsize=5.5, fontweight="bold", color="#F8FAFC", zorder=3.6)
            ax.text(p1_x, by_b + 0.34 if out_dir > 0 else by_t - 0.34, "▲1",
                    ha="center", va="center", fontsize=5.3, fontweight="bold", color="#FDE047", zorder=3.7)
        else:
            ax.text(xc, yc, f"(ЗНИЗУ ПЛАТИ: {title})", ha="center", va="center",
                    fontsize=5.2, fontweight="bold", color="#0369A1", zorder=2.5)


def draw_blue_screw_terminal_2p_h(ax, edge_row, inner_row, col_l="G", col_mid="H", col_r="I",
                                  mouth_dir="down", fc="#2563EB", ec="#1E3A8A",
                                  nrows=24, ncols=18, x_off=0.0, mirror=False):
    """Draw realistic 2-chamber 5.0 mm blue PCB screw terminal (DT-166 / ВП301) on horizontal edge (ghosted if mirror=True)."""
    x1 = pcol_x(col_l, ncols=ncols, x_off=x_off, mirror=mirror)
    xm = pcol_x(col_mid, ncols=ncols, x_off=x_off, mirror=mirror)
    x2 = pcol_x(col_r, ncols=ncols, x_off=x_off, mirror=mirror)
    xl, xr = min(x1, x2) - 0.54, max(x1, x2) + 0.54
    ye, yi = prow_y(edge_row, nrows), prow_y(inner_row, nrows)
    yb, yt = min(ye, yi) - 0.44, max(ye, yi) + 0.44

    if mirror:
        ghost = patches.FancyBboxPatch(
            (xl, yb), xr - xl, yt - yb,
            boxstyle="round,pad=0.02,rounding_size=0.12",
            facecolor="none", edgecolor=ec, lw=1.1, ls=":", alpha=0.55, zorder=2.5,
        )
        ax.add_patch(ghost)
        ax.text(xm, ye, "×", ha="center", va="center", fontsize=5.2, fontweight="bold", color=ec, zorder=4.4)
        return

    body = patches.FancyBboxPatch(
        (xl, yb), xr - xl, yt - yb,
        boxstyle="round,pad=0.02,rounding_size=0.12",
        facecolor=fc, edgecolor=ec, lw=1.65, alpha=0.97, zorder=3.75,
    )
    ax.add_patch(body)
    ax.plot([xm, xm], [yb + 0.03, yt - 0.03], color=ec, lw=1.6, zorder=3.9)

    my = yb + 0.02 if mouth_dir == "down" else yt - 0.22
    sy = yi - 0.16 if mouth_dir == "down" else yi + 0.16
    for cx_mouth, cx_screw in [(xm - 0.82, xm - 0.80), (xm + 0.82, xm + 0.80)]:
        mouth = patches.Rectangle((cx_mouth - 0.38, my), 0.76, 0.20, facecolor="#0F172A", edgecolor="#1E293B", lw=0.6, zorder=3.95)
        ax.add_patch(mouth)
        screw = patches.Circle((cx_screw, sy), radius=0.34, facecolor="#E2E8F0", edgecolor="#334155", lw=1.05, zorder=4.15)
        ax.add_patch(screw)
        ax.plot([cx_screw - 0.21, cx_screw + 0.21], [sy - 0.21, sy + 0.21], color="#334155", lw=1.3, zorder=4.25)

    skip_bg = patches.Circle((xm, ye), radius=0.18, facecolor="#DBEAFE", edgecolor=ec, lw=0.85, zorder=4.35)
    ax.add_patch(skip_bg)
    ax.text(xm, ye, "×", ha="center", va="center", fontsize=5.2, fontweight="bold", color=ec, zorder=4.45)


def draw_screw_terminal_2p_v(ax, r_top, r_mid, r_bot, col_in="Q", col_edge="R",
                             mouth_dir="right", fc="#2563EB", ec="#1E3A8A", label="",
                             nrows=24, ncols=18, x_off=0.0, mirror=False):
    """Draw 2-chamber 5.0 mm screw terminal (DT-166 / ВП301) on vertical edge (mouth_dir: 'right' or 'left')."""
    x_in = pcol_x(col_in, ncols=ncols, x_off=x_off, mirror=mirror)
    x_ed = pcol_x(col_edge, ncols=ncols, x_off=x_off, mirror=mirror)
    xl, xr = min(x_in, x_ed) - 0.36, max(x_in, x_ed) + 0.36
    y1, ym, y2 = prow_y(r_top, nrows), prow_y(r_mid, nrows), prow_y(r_bot, nrows)
    yb, yt = min(y1, y2) - 0.44, max(y1, y2) + 0.44

    if mirror:
        ghost = patches.FancyBboxPatch(
            (xl, yb), xr - xl, yt - yb,
            boxstyle="round,pad=0.02,rounding_size=0.12",
            facecolor="none", edgecolor=ec, lw=1.1, ls=":", alpha=0.55, zorder=2.5,
        )
        ax.add_patch(ghost)
        ax.text(x_ed, ym, "×", ha="center", va="center", fontsize=5.1, fontweight="bold", color=ec, zorder=4.4)
        return

    body = patches.FancyBboxPatch(
        (xl, yb), xr - xl, yt - yb,
        boxstyle="round,pad=0.02,rounding_size=0.12",
        facecolor=fc, edgecolor=ec, lw=1.55, alpha=0.96, zorder=3.75,
    )
    ax.add_patch(body)
    ax.plot([xl + 0.03, xr - 0.03], [ym, ym], color=ec, lw=1.5, zorder=3.9)

    mx = xr - 0.18 if mouth_dir == "right" else xl + 0.02
    sx = xl + 0.54 if mouth_dir == "right" else xr - 0.54
    for cy in (ym - 0.82, ym + 0.82):
        mouth = patches.Rectangle((mx, cy - 0.35), 0.16, 0.70, facecolor="#0F172A", edgecolor="#1E293B", lw=0.55, zorder=3.95)
        ax.add_patch(mouth)
        screw = patches.Circle((sx, cy), radius=0.31, facecolor="#E2E8F0", edgecolor="#334155", lw=1.0, zorder=4.15)
        ax.add_patch(screw)
        ax.plot([sx - 0.19, sx + 0.19], [cy - 0.19, cy + 0.19], color="#334155", lw=1.25, zorder=4.25)

    skip_bg = patches.Circle((x_ed, ym), radius=0.18, facecolor="#DBEAFE", edgecolor=ec, lw=0.85, zorder=4.35)
    ax.add_patch(skip_bg)
    ax.text(x_ed, ym, "×", ha="center", va="center", fontsize=5.1, fontweight="bold", color=ec, zorder=4.45)
    if label:
        if mouth_dir == "right":
            ax.text(xl - 0.18, ym + 0.38, label, ha="right", va="center", fontsize=5.0, fontweight="bold", color=ec,
                    bbox=dict(boxstyle="round,pad=0.08", fc="#EFF6FF", ec=ec, lw=0.7), zorder=4.5)
        else:
            ax.text(xr + 0.18, ym, label, ha="left", va="center", fontsize=5.0, fontweight="bold", color=ec,
                    bbox=dict(boxstyle="round,pad=0.08", fc="#EFF6FF", ec=ec, lw=0.7), zorder=4.5)


def draw_screw_terminal_3p_v(ax, r1, r2, r3, col_in="Q", col_edge="R",
                             mouth_dir="right", fc="#2563EB", ec="#1E3A8A", label="",
                             nrows=24, ncols=18, x_off=0.0, mirror=False):
    """Draw 3-chamber 5.0 mm screw terminal (DG301-5.0-3P12) on vertical edge (pins at r1, r2=r1+2, r3=r1+4)."""
    r_skip1 = r1 + 1
    r_skip2 = r2 + 1
    x_in = pcol_x(col_in, ncols=ncols, x_off=x_off, mirror=mirror)
    x_ed = pcol_x(col_edge, ncols=ncols, x_off=x_off, mirror=mirror)
    xl, xr = min(x_in, x_ed) - 0.36, max(x_in, x_ed) + 0.38
    y1, ys1, y2, ys2, y3 = (
        prow_y(r1, nrows), prow_y(r_skip1, nrows), prow_y(r2, nrows), prow_y(r_skip2, nrows), prow_y(r3, nrows)
    )
    yb, yt = min(y1, y3) - 0.44, max(y1, y3) + 0.44

    if mirror:
        ghost = patches.FancyBboxPatch(
            (xl, yb), xr - xl, yt - yb,
            boxstyle="round,pad=0.02,rounding_size=0.12",
            facecolor="none", edgecolor=ec, lw=1.1, ls=":", alpha=0.55, zorder=2.5,
        )
        ax.add_patch(ghost)
        for ysk in (ys1, ys2):
            ax.text(x_ed, ysk, "×", ha="center", va="center", fontsize=5.0, fontweight="bold", color=ec, zorder=4.4)
        return

    body = patches.FancyBboxPatch(
        (xl, yb), xr - xl, yt - yb,
        boxstyle="round,pad=0.02,rounding_size=0.12",
        facecolor=fc, edgecolor=ec, lw=1.6, alpha=0.97, zorder=3.75,
    )
    ax.add_patch(body)
    for ydiv in (ys1, ys2):
        ax.plot([xl + 0.03, xr - 0.03], [ydiv, ydiv], color=ec, lw=1.5, zorder=3.9)

    mx = xr - 0.18 if mouth_dir == "right" else xl + 0.02
    sx = xl + 0.54 if mouth_dir == "right" else xr - 0.54
    for cy in (y1, y2, y3):
        mouth = patches.Rectangle((mx, cy - 0.34), 0.16, 0.68, facecolor="#0F172A", edgecolor="#1E293B", lw=0.55, zorder=3.95)
        ax.add_patch(mouth)
        screw = patches.Circle((sx, cy), radius=0.30, facecolor="#E2E8F0", edgecolor="#334155", lw=1.0, zorder=4.15)
        ax.add_patch(screw)
        ax.plot([sx - 0.18, sx + 0.18], [cy - 0.18, cy + 0.18], color="#334155", lw=1.25, zorder=4.25)

    for ysk in (ys1, ys2):
        skip_bg = patches.Circle((x_ed, ysk), radius=0.17, facecolor="#DBEAFE", edgecolor=ec, lw=0.85, zorder=4.35)
        ax.add_patch(skip_bg)
        ax.text(x_ed, ysk, "×", ha="center", va="center", fontsize=5.0, fontweight="bold", color=ec, zorder=4.45)

    if label:
        if mouth_dir == "right":
            ax.text(xl - 0.22, y2, label, ha="right", va="center", fontsize=4.8, fontweight="bold", color=ec,
                    bbox=dict(boxstyle="round,pad=0.08", fc="#EFF6FF", ec=ec, lw=0.7), zorder=4.5)
        else:
            ax.text(xr + 0.22, y2, label, ha="left", va="center", fontsize=4.8, fontweight="bold", color=ec,
                    bbox=dict(boxstyle="round,pad=0.08", fc="#EFF6FF", ec=ec, lw=0.7), zorder=4.5)


def callout_xy(ax, tx, ty, bx, by, text, ec="#334155", fc="#F8FAFC", tc="#0F172A", fs=7.0, rad=0.0):
    conn = f"arc3,rad={rad}" if rad != 0.0 else "arc3,rad=0.0"
    ax.annotate(
        text, xy=(tx, ty), xytext=(bx, by),
        ha="center", va="center", fontsize=fs, fontweight="bold", color=tc,
        bbox=dict(boxstyle="round,pad=0.24", fc=fc, ec=ec, lw=1.12),
        arrowprops=dict(arrowstyle="->", color=ec, lw=1.12, shrinkA=2, shrinkB=3, connectionstyle=conn),
        zorder=6.0,
    )


def gen_poc_chassis_stacks_overview():
    """Generate side elevation + top plan of the two M2.5 perfboard stacks & IDC ribbons on the CaDA chassis."""
    fig, (ax_side, ax_top) = plt.subplots(
        2, 1, figsize=(13.6, 10.2), dpi=300, gridspec_kw={"height_ratios": [1.22, 1.0]}
    )

    # --- TOP SUBPLOT: Side Elevation (Rear left -> Front right) ---
    ax_side.set_xlim(0, 178)
    ax_side.set_ylim(-5, 75)
    ax_side.set_aspect("equal")
    ax_side.axis("off")

    ax_side.text(
        89.0, 71.5,
        "А. Поздовжній розріз шасі (вид збоку): шпильки M2.5×40 у пластині Lego, втулки M2.5×4×3.5 та шлейфи XP1 / XP2 / XF1",
        ha="center", va="center", fontsize=8.8, fontweight="bold", color="#0F172A",
    )

    # Chassis deck stepped profile
    chassis = patches.FancyBboxPatch(
        (12, 9.0), 153, 5.8, boxstyle="round,pad=0.1,rounding_size=1.2",
        facecolor="#E2E8F0", edgecolor="#475569", lw=1.8, zorder=2.2,
    )
    ax_side.add_patch(chassis)
    ax_side.text(55, 11.9, "Основна частина шасі (GB1 3S Ni-MH + SA1 + M1 260SC)",
                 ha="center", va="center", fontsize=6.7, fontweight="bold", color="#1E293B", zorder=3)
    ax_side.text(130, 11.9, "Передня частина (кермо M2 F130)",
                 ha="center", va="center", fontsize=6.7, fontweight="bold", color="#1E293B", zorder=3)

    # Donor Lego plates snapped onto chassis with flush heat-set countersunk M2.5X40/S/PH screws
    for lx, lw_p in [(18, 70), (103, 60)]:
        lego = patches.Rectangle((lx, 14.8), lw_p, 2.4, facecolor="#CBD5E1", edgecolor="#334155", lw=1.2, zorder=2.6)
        ax_side.add_patch(lego)
    ax_side.text(53, 16.0, "Донорська пластина Lego (гвинти M2.5×40 врівень)",
                 ha="center", va="center", fontsize=5.3, fontweight="bold", color="#0F172A", zorder=3.2)
    ax_side.text(133, 16.0, "Донорська пластина Lego (M2.5×40)",
                 ha="center", va="center", fontsize=5.3, fontweight="bold", color="#0F172A", zorder=3.2)

    # Wheels
    for wx, wlbl in [(25, "Заднє колесо\n(M1: 260SC)"), (151, "Переднє колесо\n(M2: F130)")]:
        w_out = patches.Circle((wx, 4.8), radius=6.8, facecolor="#334155", edgecolor="#0F172A", lw=1.6, zorder=3.5)
        w_rim = patches.Circle((wx, 4.8), radius=3.4, facecolor="#CBD5E1", edgecolor="#475569", lw=1.0, zorder=3.6)
        ax_side.add_patch(w_out)
        ax_side.add_patch(w_rim)
        ax_side.text(wx, -2.8, wlbl, ha="center", va="top", fontsize=6.6, fontweight="bold", color="#334155")

    def draw_studs_and_barrels(x1, x2, y_lego_top, y_b1, y_b2):
        for sx in (x1, x2):
            # Continuous stainless M2.5x40 shaft
            shaft = patches.Rectangle((sx - 0.65, y_lego_top - 2.2), 1.3, 39.5, facecolor="#94A3B8", edgecolor="#334155", lw=0.9, zorder=2.7)
            ax_side.add_patch(shaft)
            # Lower knurled brass leveling barrels M2.5X4X3.5 + plastic washer under Floor 1
            barrel_lo = patches.Rectangle((sx - 1.55, y_b1 - 4.8), 3.1, 4.2, facecolor="#FDE047", edgecolor="#A16207", lw=1.0, zorder=3.2)
            washer_lo = patches.Rectangle((sx - 1.9, y_b1 - 0.6), 3.8, 0.6, facecolor="#F8FAFC", edgecolor="#64748B", lw=0.7, zorder=3.3)
            ax_side.add_patch(barrel_lo)
            ax_side.add_patch(washer_lo)
            # Upper knurled brass barrel + B2.5/N/H lock-nut on Floor 2
            barrel_hi = patches.Rectangle((sx - 1.55, y_b2 - 4.6), 3.1, 4.0, facecolor="#FDE047", edgecolor="#A16207", lw=1.0, zorder=3.2)
            nut_top = patches.Rectangle((sx - 1.7, y_b2 + 2.2), 3.4, 2.0, facecolor="#E2E8F0", edgecolor="#334155", lw=0.9, zorder=4.4)
            ax_side.add_patch(barrel_hi)
            ax_side.add_patch(nut_top)

    # Main Stack 70x50 mm (x: 18..88; M1 elevated at y=25.5 so under-board ZL231-14KG clears Lego plate cleanly!)
    draw_studs_and_barrels(21, 85, 17.2, 25.5, 44.0)
    ax_side.text(47.0, 21.2, "Рифлені латунні втулки M2.5×4×3.5\n+ пластикові шайби (кліренс ≥ 9 мм)",
                 ha="center", va="center", fontsize=5.8, fontweight="bold", color="#92400E",
                 bbox=dict(boxstyle="round,pad=0.14", fc="#FFFBEB", ec="#F59E0B", lw=0.8), zorder=4.2)

    b_m1 = patches.Rectangle((18, 25.5), 70, 2.2, facecolor="#10B981", edgecolor="#065F46", lw=1.5, zorder=4)
    ax_side.add_patch(b_m1)
    ax_side.text(53, 26.6, "Плата M1 (70×50 мм, Ярус 1): INA226 + 2×MT3608 + MX1508",
                 ha="center", va="center", fontsize=5.8, fontweight="bold", color="#FFFFFF", zorder=5)

    # Vertical side IDC 2x8 XP1 (ZL231-16KG + AWP-16) on RIGHT (+X) edge of M1 & M2 (rows 03..10 -> x=61..79, facing viewer!)
    for hy in (27.7, 46.2):
        hdr = patches.Rectangle((61.0, hy), 18.0, 3.4, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=4.6)
        key_n = patches.Rectangle((68.2, hy + 2.7), 3.6, 0.7, facecolor="#FDE047", edgecolor="#CA8A04", lw=0.6, zorder=4.8)
        ax_side.add_patch(hdr)
        ax_side.add_patch(key_n)
    ribbon_xp1 = patches.Rectangle((62.2, 31.1), 15.6, 12.9, facecolor="#DDD6FE", edgecolor="#7C3AED", lw=1.5, alpha=0.88, zorder=3.6)
    ax_side.add_patch(ribbon_xp1)
    ax_side.plot([77.1, 77.1], [31.1, 44.0], color="#DC2626", lw=2.0, zorder=3.7)  # Red stripe Ж1 on front side
    ax_side.text(44.5, 36.6, "XP1 (2×8) на правому борту:\nвікна вправо назовні, прямий\nвертикальний шлейф AWP-16", ha="center", va="center",
                 fontsize=5.5, fontweight="bold", color="#4C1D95",
                 bbox=dict(boxstyle="round,pad=0.14", fc="#F5F3FF", ec="#8B5CF6", lw=0.8), zorder=4.9)
    ax_side.annotate("", xy=(61.8, 37.5), xytext=(56.5, 36.8),
                     arrowprops=dict(arrowstyle="->", color="#7C3AED", lw=1.1), zorder=4.9)

    b_m2 = patches.Rectangle((18, 44.0), 70, 2.2, facecolor="#059669", edgecolor="#064E3B", lw=1.5, zorder=4.2)
    ax_side.add_patch(b_m2)
    ax_side.text(53, 45.1, "Плата M2 (70×50 мм, Верхній ярус): ESP32 + OLED 0,96\"",
                 ha="center", va="center", fontsize=5.8, fontweight="bold", color="#FFFFFF", zorder=5.2)

    esp_s = patches.Rectangle((22, 46.2), 25, 4.0, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=4.5)
    ax_side.add_patch(esp_s)
    ax_side.text(34.5, 48.2, "U2: ESP32", ha="center", va="center", fontsize=5.9, fontweight="bold", color="#F8FAFC", zorder=5)

    oled_s = patches.Rectangle((48.5, 47.4), 11.5, 2.6, facecolor="#DCFCE7", edgecolor="#15803D", lw=1.2, zorder=4.5)
    ax_side.add_patch(oled_s)
    ax_side.text(54.25, 48.7, "OLED", ha="center", va="center", fontsize=5.6, fontweight="bold", color="#14532D", zorder=5)

    # Optional 3rd board M3 (dashed)
    b_m3 = patches.Rectangle((18, 59.5), 70, 2.6, facecolor="#ECFDF5", edgecolor="#047857", lw=1.3, ls="--", zorder=4)
    ax_side.add_patch(b_m3)
    ax_side.text(53, 60.8, "Плата M3 (70×50 мм, резерв SDR / компаса / IMU)",
                 ha="center", va="center", fontsize=5.6, fontweight="bold", color="#065F46", zorder=5)

    # Front Stack 60x40 mm (x: 103..163)
    draw_studs_and_barrels(106, 160, 17.2, 25.5, 43.0)
    b_f1 = patches.Rectangle((103, 25.5), 60, 2.2, facecolor="#0284C7", edgecolor="#075985", lw=1.5, zorder=4.2)
    ax_side.add_patch(b_f1)
    ax_side.text(133, 26.6, "Плата F1 (60×40 мм, Нижній ярус): VL53L0X + SR-505 + HL1",
                 ha="center", va="center", fontsize=5.6, fontweight="bold", color="#FFFFFF", zorder=5.2)

    # Vertical side IDC 2x5 XF1 (ZL231-10KG + AWP-10) on RIGHT (+X) edge of F1 & F2 (rows 10..14 -> x=123..136, facing viewer!)
    for hy in (27.7, 45.2):
        hdr_f = patches.Rectangle((123.0, hy), 13.0, 3.2, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=4.6)
        key_f = patches.Rectangle((128.0, hy + 2.5), 3.0, 0.7, facecolor="#FDE047", edgecolor="#CA8A04", lw=0.6, zorder=4.8)
        ax_side.add_patch(hdr_f)
        ax_side.add_patch(key_f)
    ribbon_xf1 = patches.Rectangle((124.0, 30.9), 11.0, 12.1, facecolor="#BAE6FD", edgecolor="#0284C7", lw=1.4, alpha=0.88, zorder=3.6)
    ax_side.add_patch(ribbon_xf1)
    ax_side.plot([134.3, 134.3], [30.9, 43.0], color="#DC2626", lw=1.8, zorder=3.7)
    ax_side.text(149.2, 36.2, "XF1 (2×5) справа:\nвікна вправо назовні,\nпрямий шлейф AWP-10", ha="center", va="center",
                 fontsize=5.4, fontweight="bold", color="#0C4A6E",
                 bbox=dict(boxstyle="round,pad=0.12", fc="#F0F9FF", ec="#0284C7", lw=0.8), zorder=4.9)
    ax_side.annotate("", xy=(135.4, 36.5), xytext=(139.2, 36.2),
                     arrowprops=dict(arrowstyle="->", color="#0284C7", lw=1.1), zorder=4.9)

    b_f2 = patches.Rectangle((103, 43.0), 60, 2.2, facecolor="#E0F2FE", edgecolor="#0284C7", lw=1.4, ls="-", zorder=4.2)
    ax_side.add_patch(b_f2)
    ax_side.text(133, 44.1, "Плата F2 (60×40 мм, Верхній ярус): ESP32-CAM + SG90",
                 ha="center", va="center", fontsize=5.6, fontweight="bold", color="#0C4A6E", zorder=5.2)

    # UNDER-BOARD RIGHT-ANGLE IDC 2x7 BRIDGE XP2 (facing FWD →) <-> XP2_IN (facing REAR ←) underneath M1 & F1!
    xp2_m1 = patches.Rectangle((82.0, 21.1), 8.2, 4.4, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=4.6)
    xp2_f1 = patches.Rectangle((100.8, 21.1), 8.2, 4.4, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=4.6)
    ax_side.add_patch(xp2_m1)
    ax_side.add_patch(xp2_f1)
    # Bottom key slots on both under-board headers
    ax_side.add_patch(patches.Rectangle((88.4, 21.1), 1.8, 0.7, facecolor="#FDE047", edgecolor="#CA8A04", lw=0.5, zorder=4.8))
    ax_side.add_patch(patches.Rectangle((100.8, 21.1), 1.8, 0.7, facecolor="#FDE047", edgecolor="#CA8A04", lw=0.5, zorder=4.8))
    ax_side.plot([90.2, 100.8], [23.2, 23.2], color="#DC2626", lw=3.6, zorder=4.8)
    ax_side.annotate(
        "XP2 (→ вперед) ↔ XP2_IN (← назад):\n2× ZL231-14KG знизу + AWP-14\n(ключі вниз, прямий шлейф 2×7)",
        xy=(95.5, 23.2), xytext=(100.5, 36.2),
        ha="center", va="center", fontsize=5.4, fontweight="bold", color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.16", fc="#FEF2F2", ec="#DC2626", lw=1.0),
        arrowprops=dict(arrowstyle="->", color="#DC2626", lw=1.2, connectionstyle="arc3,rad=0.12"),
        zorder=5.5,
    )

    # --- BOTTOM SUBPLOT: Top Plan View (Footprint on Chassis) ---
    ax_top.set_xlim(0, 178)
    ax_top.set_ylim(-6.0, 68.5)
    ax_top.set_aspect("equal")
    ax_top.axis("off")

    ax_top.text(
        89.0, 65.5,
        "Б. План розміщення зверху: вікна XP1 (2×8) і XF1 (2×5) вправо назовні, міст XP2 → ← XP2_IN (2×7) між стеками",
        ha="center", va="center", fontsize=8.6, fontweight="bold", color="#0F172A",
    )

    wide_shell = patches.FancyBboxPatch(
        (13, 4), 80, 50, boxstyle="round,pad=0.1,rounding_size=2.5",
        facecolor="#F1F5F9", edgecolor="#64748B", lw=1.6, ls="--", zorder=1.5,
    )
    nose_shell = patches.FancyBboxPatch(
        (95, 8.5), 70, 41, boxstyle="round,pad=0.1,rounding_size=2.5",
        facecolor="#F8FAFC", edgecolor="#64748B", lw=1.6, ls="--", zorder=1.5,
    )
    ax_top.add_patch(wide_shell)
    ax_top.add_patch(nose_shell)

    for wx, wy in [(20, -1.0), (20, 54.8), (140, 3.2), (140, 50.6)]:
        wt = patches.FancyBboxPatch((wx, wy), 18, 4.0, boxstyle="round,pad=0.05,rounding_size=0.8",
                                    facecolor="#334155", edgecolor="#0F172A", lw=1.2, zorder=2.0)
        ax_top.add_patch(wt)

    main_pcb = patches.FancyBboxPatch(
        (18, 4), 70, 50, boxstyle="round,pad=0.05,rounding_size=1.5",
        facecolor="#D1FAE5", edgecolor="#047857", lw=2.2, zorder=3.0,
    )
    ax_top.add_patch(main_pcb)
    for sx, sy in [(21, 7), (85, 7), (21, 51), (85, 51)]:
        ax_top.add_patch(patches.Circle((sx, sy), radius=1.9, facecolor="#FDE047", edgecolor="#A16207", lw=1.1, zorder=4))
    ax_top.text(51, 31.5, "ОСНОВНИЙ СТЕК: FR4 70 × 50 мм\n(24 × 18 отворів, 4 × M2.5×40)\nВерхній (M2): ESP32 + OLED 0,96\"\nНижній (M1): живлення + мотори + XP2",
                ha="center", va="center", fontsize=6.2, fontweight="bold", color="#064E3B", zorder=4.5)

    # Right-side XP1 box header overhanging starboard edge (mouth facing outward right/down in plan view)
    xp1_top = patches.Rectangle((60, 1.0), 21, 4.4, facecolor="#1E293B", edgecolor="#0F172A", lw=1.1, zorder=4.6)
    ax_top.add_patch(xp1_top)
    ax_top.text(70.5, 3.2, "XP1 (2×8) ↓", ha="center", va="center", fontsize=5.4, fontweight="bold", color="#FDE047", zorder=4.8)

    # Under-board XP2 (→ fwd) <-> XP2_IN (← rear) 14-wire flat ribbon bridge
    xp2_band = patches.Rectangle((86, 14.5), 19, 15.0, facecolor="#FECACA", edgecolor="#DC2626", lw=1.4, ls="--", alpha=0.88, zorder=3.6)
    ax_top.add_patch(xp2_band)
    ax_top.plot([86, 105], [15.3, 15.3], color="#DC2626", lw=2.2, zorder=3.9)  # Red stripe Ж1 on starboard (+X)
    ax_top.text(95.5, 22.0, "XP2 → ← XP2_IN\nAWP-14 (2×7)\nпрямий знизу", ha="center", va="center",
                fontsize=5.2, fontweight="bold", color="#991B1B", zorder=4.8)
    ax_top.text(53.0, 51.4, "M2 (F130): 11A..13B ↑", ha="center", va="center", fontsize=5.6, fontweight="bold", color="#9A3412",
                bbox=dict(boxstyle="round,pad=0.10", fc="#FFF7ED", ec="#F97316", lw=0.8), zorder=4.8)
    ax_top.text(39.0, 6.4, "J_BAT 3P (19Q..23R) ↓", ha="center", va="center", fontsize=5.4, fontweight="bold", color="#1E3A8A",
                bbox=dict(boxstyle="round,pad=0.10", fc="#EFF6FF", ec="#2563EB", lw=0.8), zorder=4.8)

    ax_top.text(11.6, 29.0, "← Вихід M1\n(260SC)\nпозаду", ha="right", va="center", fontsize=6.3, fontweight="bold", color="#334155")
    ax_top.text(58.0, -3.6, "ПРАВИЙ БОРТ (+X): J_BAT 3P (DG301-5.0-3P12), тумблер SA1, бічні шлейфи XP1 (2×8) та XF1 (2×5)",
                ha="center", va="center", fontsize=6.3, fontweight="bold", color="#991B1B")
    ax_top.text(89.0, 61.2, "ЛІВИЙ БОРТ (−X): клемник керма M2 (11A..13B) посередині M1 та вільний USB Type-C (M2)",
                ha="center", va="center", fontsize=6.3, fontweight="bold", color="#1D4ED8")

    # Front 60x40 mm board (x: 103..163, y: 9..49)
    front_pcb = patches.FancyBboxPatch(
        (103, 9), 60, 40, boxstyle="round,pad=0.05,rounding_size=1.5",
        facecolor="#E0F2FE", edgecolor="#0284C7", lw=2.2, zorder=3.0,
    )
    ax_top.add_patch(front_pcb)
    for sx, sy in [(106, 12), (160, 12), (106, 46), (160, 46)]:
        ax_top.add_patch(patches.Circle((sx, sy), radius=1.9, facecolor="#FDE047", edgecolor="#A16207", lw=1.1, zorder=4))
    ax_top.text(133, 30.5, "ПЕРЕДНІЙ СТЕК: FR4 60 × 40 мм\n(20 × 14 отворів, 4 × M2.5×40)\nВерхній (F2): ESP32-CAM + SG90\nНижній (F1): XP2_IN + ToF + SR-505 + HL1",
                ha="center", va="center", fontsize=5.8, fontweight="bold", color="#0C4A6E", zorder=4.5)

    xf1_top = patches.Rectangle((126, 6.0), 17, 4.2, facecolor="#1E293B", edgecolor="#0F172A", lw=1.1, zorder=4.6)
    ax_top.add_patch(xf1_top)
    ax_top.text(134.5, 8.1, "XF1 (2×5) ↓", ha="center", va="center", fontsize=5.2, fontweight="bold", color="#FDE047", zorder=4.8)

    out = IMG_DIR / "cada-poc-chassis-stacks-overview.png"
    fig.savefig(out, dpi=300, bbox_inches="tight", pad_inches=0.18, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


def gen_poc_main_floor1_pinout():
    """Generate two-sided (Top component + mirrored Bottom solder/XP2) pinout for Main Stack M1 (70x50 mm, Floor 1)."""
    fig, (ax_top, ax_bot) = plt.subplots(
        1, 2, figsize=(22.2, 13.0), dpi=300, gridspec_kw={"wspace": 0.03}
    )

    def render_side(ax, mirror: bool):
        title_top = (
            "Б. НИЖНІЙ ЯРУС (ПЛАТА M1) ЗНИЗУ — ПАЯННЯ І XP2 (ДЗЕРКАЛЬНО: R → A)\n▲  УПЕРЕД: впаяна знизу розетка XP2 (ZL231-14KG, 01J..02P)  ▲"
            if mirror else
            "А. НИЖНІЙ ЯРУС (ПЛАТА M1) ЗВЕРХУ — КОМПОНЕНТИ (КОЛОНКИ A → R)\n▲  УПЕРЕД (до межі широкої частини шасі та стека 60×40 мм)  ▲"
        )
        draw_perfboard_grid_v(
            ax, 18, 24, title_top,
            "▼  ЗАДНІЙ КРАЙ: J_M1 260SC (24G, 24I) та XS1 заряд OFF (24M, 24N)  ▼",
            mirror=mirror, top_lbl_dy=5.25, bot_lbl_dy=-2.85,
        )

        # XP1 (ZL231-16KG on TOP F.Cu in 03Q..10R) & XP2 (ZL231-14KG on BOTTOM B.Cu in 01J..02P)
        draw_idc_ra_header(ax, "right", 3, "Q", 10, "R", "top", "XP1: ZL231-16KG (2×8)", (3, "Q"), mirror=mirror)
        draw_idc_ra_header(ax, "front", 1, "J", 2, "P", "bottom", "XP2: ZL231-14KG (2×7)", (2, "P"), mirror=mirror)

        # ALL PCB screw terminals strictly on OUTER PERIMETER with wire mouths facing outward!
        # Rear edge (row 24, mouth down): J_M1 (rear traction 260SC) in 23G..24I
        draw_blue_screw_terminal_2p_h(ax, 24, 23, "G", "H", "I", mouth_dir="down", mirror=mirror)
        # Left edge (col A..B, middle, mouth left): J_M2 (front steering F130) in 11A..13B
        draw_screw_terminal_2p_v(ax, 11, 12, 13, col_in="B", col_edge="A", mouth_dir="left",
                                 fc="#2563EB", ec="#1E3A8A", label="" if mirror else "J_M2\nF130", mirror=mirror)
        # Right edge (col Q..R, mouth right): 3-pin J_BAT (DG301-5.0-3P12) in 19Q..23R
        draw_screw_terminal_3p_v(ax, 19, 21, 23, col_in="Q", col_edge="R", mouth_dir="right",
                                 fc="#2563EB", ec="#1E3A8A", label="" if mirror else "J_BAT\nDG301-3P", mirror=mirror)
        # Factory onboard screw terminal of INA226 (CJMCU-226) module inside 11K..18R
        draw_screw_terminal_2p_v(ax, 13, 14, 15, col_in="Q", col_edge="R", mouth_dir="right",
                                 fc="#2563EB", ec="#1E3A8A", mirror=mirror)

        # Electrolytic capacitors
        add_cap_el_2s(ax, 15, 14, "I", "C3", mirror=mirror)
        add_cap_el_2s(ax, 23, 22, "B", "C1", mirror=mirror)
        add_cap_el_2s(ax, 14, 15, "D", "C2", mirror=mirror)
        add_cap_el_2s(ax, 9, 10, "D", "C6", mirror=mirror)
        add_cap_el_2s(ax, 2, 1, "B", "C7", mirror=mirror)

        g_fc = lambda fc: "none" if mirror else fc
        g_ls = ":" if mirror else "-"
        g_al = 0.40 if mirror else 0.88
        t_if = lambda s: "" if mirror else s

        draw_mod_outline(ax, 23, "M", 24, "N", t_if("XS1\nCHG"), fc=g_fc("#FEF3C7"), ec="#D97706", tc="#92400E",
                         ls=g_ls, alpha=g_al, fs=5.6, mirror=mirror)
        draw_mod_outline(ax, 11, "K", 18, "R", t_if("U1: INA226\n(8×8, 0x41,\nгніздо ZL262)"), fc=g_fc("#EDE9FE"), ec="#6D28D9", tc="#4C1D95",
                         ls=g_ls, alpha=g_al, fs=5.6, pad_xy=0.32, title_dy=2.05, mirror=mirror)
        draw_mod_outline(ax, 3, "G", 10, "O", t_if("U3: MX1508\nдрайвер двигунів\n(03G..10O)"), fc=g_fc("#FFEDD5"), ec="#C2410C", tc="#7C2D12",
                         ls=g_ls, alpha=g_al, fs=6.1, pad_xy=0.34, mirror=mirror)
        draw_mod_outline(ax, 16, "A", 21, "E", t_if("U4: MT3608 № 1\n3,6 → 5,00 В\n(+5V_LOGIC)"), fc=g_fc("#DBEAFE"), ec="#1D4ED8", tc="#1E3A8A",
                         ls=g_ls, alpha=g_al, fs=6.2, mirror=mirror)
        draw_mod_outline(ax, 3, "A", 8, "E", t_if("U5: MT3608 № 2\n3,6 → 5,00 В\n(+5V_CAM)"), fc=g_fc("#E0F2FE"), ec="#0284C7", tc="#0369A1",
                         ls=":" if mirror else "--", alpha=0.40 if mirror else 0.78, fs=6.2, mirror=mirror)
        draw_mod_outline(ax, 1, "D", 1, "E", "", fc=g_fc("#FEE2E2"), ec="#DC2626", ls=":" if mirror else "--", pad_xy=0.30, mirror=mirror)

        if not mirror:
            # --- TOP SIDE: Module pin labels & clean component callouts ---
            draw_bus_trace(ax, [(23, "F"), (1, "F")], "#1D4ED8", lw=3.6, alpha=0.20, z=1.8, mirror=False)
            for (irow, ildy) in [(18, 0.46), (11, -0.46)]:
                ix, iy = pxy(irow, "R", mirror=False)
                ax.add_patch(patches.RegularPolygon((ix, iy), numVertices=6, radius=0.36, orientation=0.52,
                                                    facecolor="#FEF08A", edgecolor="#B45309", lw=1.0, zorder=4.2))
                ax.add_patch(patches.Circle((ix, iy), radius=0.17, facecolor="#FFFFFF", edgecolor="#334155", lw=0.85, zorder=4.3))
                ax.text(ix - 0.56, iy + ildy, "Ø2,5", ha="center", va="center", fontsize=4.2, fontweight="bold", color="#92400E", zorder=4.5)

            for r_ina, lbl_ina, col_ina in [
                (18, "IN+", "#FCA5A5"), (17, "IN−", "#FECACA"), (16, "VS", "#DDD6FE"), (15, "GND", "#CBD5E1"),
                (14, "ALE", "#FBCFE8"), (13, "SCL", "#BAE6FD"), (12, "SDA", "#BBF7D0"), (11, "VBUS", "#FCA5A5"),
            ]:
                draw_pin_pad(ax, r_ina, "K", lbl_ina, side="R", fc=col_ina, fs=4.6, dist=0.32, mirror=False)

            for r_u3, lbl_g, fc_g in [(9, "A1+", "#FCA5A5"), (8, "A2−", "#CBD5E1"), (5, "B2", "#F8FAFC"), (4, "B1", "#FEF08A")]:
                draw_pin_pad(ax, r_u3, "G", lbl_g, side="R", fc=fc_g, fs=4.7, dist=0.32, mirror=False)
            for r_u3, lbl_o, fc_o in [
                (9, "+V", "#FCA5A5"), (8, "GND", "#CBD5E1"), (7, "IN1", "#DDD6FE"),
                (6, "IN2", "#FED7AA"), (5, "IN3", "#E2E8F0"), (4, "IN4", "#CCFBF1"),
            ]:
                draw_pin_pad(ax, r_u3, "O", lbl_o, side="L", fc=fc_o, fs=4.7, dist=0.32, mirror=False)

            for r_m, c_m, mlbl in [(21, "B", "VIN+"), (21, "E", "VIN−"), (16, "B", "OUT+"), (16, "E", "OUT−"),
                                   (8, "B", "VIN+"), (8, "E", "VIN−"), (3, "B", "OUT+"), (3, "E", "OUT−")]:
                draw_pin_pad(ax, r_m, c_m, mlbl, side="R" if c_m == "B" else "L", fc="#E0F2FE", fs=4.3, dist=0.30, mirror=False)

            for rx, qlbl in [
                (3, "1▲GND"), (4, "3:SR505"), (5, "5:RX"), (6, "7:XSH"),
                (7, "9:STR3"), (8, "11:DRV1"), (9, "13:SCL"), (10, "15:3V3"),
            ]:
                draw_pin_pad(ax, rx, "Q", qlbl, side="L", fc="#EDE9FE", fs=4.1, dist=0.32, mirror=False)
                draw_pin_pad(ax, rx, "R", "", fc="#DDD6FE", mirror=False)

            # Edge terminal pin labels (clear of screws and row numbers)
            draw_pin_pad(ax, 24, "G", "M1+", side="T", fc="#FCA5A5", fs=4.5, dist=1.22, mirror=False)
            draw_pin_pad(ax, 24, "I", "M1−", side="T", fc="#CBD5E1", fs=4.5, dist=1.22, mirror=False)
            draw_pin_pad(ax, 11, "A", "MR", side="R", fc="#FEF08A", fs=4.5, dist=1.46, mirror=False)
            draw_pin_pad(ax, 13, "A", "ML", side="R", fc="#BAE6FD", fs=4.5, dist=1.46, mirror=False)
            draw_pin_pad(ax, 19, "R", "+BAT", side="R", fc="#FCA5A5", fs=4.6, dist=1.42, mirror=False)
            draw_pin_pad(ax, 21, "R", "GND1", side="R", fc="#CBD5E1", fs=4.6, dist=1.42, mirror=False)
            draw_pin_pad(ax, 23, "R", "GND2", side="R", fc="#CBD5E1", fs=4.6, dist=1.42, mirror=False)
            draw_pin_pad(ax, 1, "D", "TP3", side="B", fc="#FCA5A5", fs=4.3, dist=0.38, mirror=False)
            draw_pin_pad(ax, 1, "E", "GND", side="B", fc="#CBD5E1", fs=4.3, dist=0.38, mirror=False)

            callout_xy(ax, pcol_x("A", mirror=False) - 0.35, prow_y(5.5), -6.6, prow_y(4.2),
                       "U5 MT3608 № 2 (03A..08E) + C6, C7:\nокрема шина +5V_CAM (5,00 В) іде\nна Ж12+Ж13 нижньої розетки XP2",
                       ec="#0284C7", fc="#F0F9FF", fs=6.3)
            callout_xy(ax, pcol_x("A", mirror=False) - 0.35, prow_y(12.0), -6.6, prow_y(11.4),
                       "Синій клемник J_M2 (11A..13B, вікна ліворуч):\n11A=MR (жовт), 13A=ML (біл), 12A пустий;\nвихід переднього керма F130 посередині",
                       ec="#1D4ED8", fc="#EFF6FF", fs=6.3)
            callout_xy(ax, pcol_x("A", mirror=False) - 0.35, prow_y(18.5), -6.6, prow_y(17.8),
                       "U4 MT3608 № 1 (16A..21E) + C1, C2:\nвиставити 5,00 В ± 0,05 В до\nстикування шлейфа XP1 з M2!",
                       ec="#1D4ED8", fc="#EFF6FF", fs=6.3)
            callout_xy(ax, pcol_x("G", mirror=False), prow_y(23.8), -6.6, prow_y(23.0),
                       "Задній край: J_M1 (24G=M1+, 24I=M1−)\nтяга 260SC + XS1 CHG (24M, 24N);\nправоруч — 3-конт. J_BAT (19Q..23R)",
                       ec="#1D4ED8", fc="#EFF6FF", fs=6.3)
            ax.set_xlim(-12.6, 22.8)
        else:
            # --- BOTTOM SOLDER SIDE: Star GND (01F..23F), J_BAT 3P bridge, Solid XP2 (01J..02P), Power & Signal Jumpers ---
            draw_bus_trace(ax, [(23, "F"), (1, "F")], "#1E3A8A", lw=5.2, alpha=0.34, z=2.1, mirror=True)
            draw_bus_trace(ax, [(23, "F"), (1, "F")], "#1D4ED8", lw=2.1, alpha=0.95, z=2.3, mirror=True)
            for rg in (23, 22, 21, 16, 15, 14, 10, 8, 3, 1):
                draw_pin_pad(ax, rg, "F", "", fc="#93C5FD", ec="#1E3A8A", z=3.2, mirror=True)

            # 3-pin J_BAT (19R=+BAT, 21R=GND1, 23R=GND2): explicit solder bridge 21R <-> 23R -> Star GND (23F)
            draw_bus_trace(ax, [(21, "R"), (23, "R")], "#1E3A8A", lw=3.8, alpha=0.95, z=3.5, mirror=True)
            draw_bus_trace(ax, [(23, "R"), (23, "M"), (23, "F")], "#1D4ED8", lw=2.2, mirror=True)
            draw_bus_trace(ax, [(24, "M"), (23, "M")], "#1D4ED8", lw=1.7, ls="--", mirror=True)
            draw_pin_pad(ax, 19, "R", "+BAT", side="R", auto_flip=False, fc="#FCA5A5", fs=4.5, dist=0.45, mirror=True)
            draw_pin_pad(ax, 21, "R", "GND1", side="R", auto_flip=False, fc="#93C5FD", fs=4.5, dist=0.45, mirror=True)
            draw_pin_pad(ax, 23, "R", "GND2", side="R", auto_flip=False, fc="#93C5FD", fs=4.5, dist=0.45, mirror=True)

            # Other GND ties to Star GND col F (ensure U3 08O, XP1:1 03Q & XP2:1 02P all tie directly to Star GND!)
            for r_tie, c_tie in [(22, "B"), (21, "E"), (16, "E"), (15, "D"), (10, "D"), (8, "E"), (3, "E"), (1, "B"),
                                 (1, "E"), (15, "K"), (14, "I")]:
                draw_bus_trace(ax, [(r_tie, c_tie), (r_tie, "F")], "#1D4ED8", lw=1.65, mirror=True)
            draw_bus_trace(ax, [(8, "O"), (8, 15.6), (3, 15.6), (3, "Q")], "#1D4ED8", lw=1.8, mirror=True)
            draw_bus_trace(ax, [(3, "Q"), (3, "P"), (3, "F")], "#1D4ED8", lw=1.9, mirror=True)
            draw_bus_trace(ax, [(2, "P"), (3, "P")], "#1D4ED8", lw=1.9, mirror=True)
            draw_bus_trace(ax, [(1, "J"), (1, "F")], "#1D4ED8", lw=1.9, mirror=True)

            # V_SYS (Red 22 AWG): 19R (+BAT) -> 18K (IN+) + 11K (VBUS); 17K (IN-) -> 15I (C3+), 09O (U3+), 21B (U4), 08B (U5)
            draw_bus_trace(ax, [(19, "R"), (19, "K"), (18, "K")], "#DC2626", lw=2.3, mirror=True)
            draw_bus_trace(ax, [(19, "K"), (19, 9.6), (11, 9.6), (11, "K")], "#DC2626", lw=1.5, ls="--", mirror=True)
            draw_bus_trace(ax, [(17, "K"), (17, "I"), (15, "I")], "#DC2626", lw=2.3, mirror=True)
            draw_bus_trace(ax, [(17, "K"), (10.5, "K"), (10.5, "O"), (9, "O")], "#DC2626", lw=2.2, mirror=True)
            draw_bus_trace(ax, [(17, "I"), (21.5, "I"), (21.5, "B"), (21, "B"), (23, "B")], "#DC2626", lw=2.1, mirror=True)
            draw_bus_trace(ax, [(21, "B"), (21, "C"), (8, "C"), (8, "B"), (9, "D")], "#DC2626", lw=1.9, ls="--", mirror=True)

            # +5V_LOGIC (Orange): U4 OUT+ (16B -> 14D) -> XP1:16 (10R) -> XP2:11 (02K)
            draw_bus_trace(ax, [(16, "B"), (14, "D"), (12.2, "D"), (12.2, 16.2), (10, 16.2), (10, "R")], "#EA580C", lw=2.0, mirror=True)
            draw_bus_trace(ax, [(10, 16.2), (2.55, 16.2), (2.55, "K"), (2, "K")], "#EA580C", lw=1.8, mirror=True)

            # +5V_CAM (Crimson): U5 OUT+ (03B -> 02B -> 01D TP3) -> parallel XP2:12 (01K) + XP2:13 (02J)
            draw_bus_trace(ax, [(3, "B"), (2, "B"), (1, "D"), (1, "K")], "#BE123C", lw=2.1, mirror=True)
            draw_bus_trace(ax, [(1, "K"), (2, "J")], "#BE123C", lw=2.0, mirror=True)

            # 4x PWM (XP1 08Q..06R -> U3 07O..04O)
            for (rx, cx), (ru, cu), cw in [
                ((8, "Q"), (7, "O"), "#7C3AED"),
                ((7, "R"), (6, "O"), "#D97706"),
                ((7, "Q"), (5, "O"), "#475569"),
                ((6, "R"), (4, "O"), "#0D9488"),
            ]:
                draw_bus_trace(ax, [(rx, cx), (ru, cu)], cw, lw=1.6, mirror=True)

            # I2C + ALE + +3V3 (INA226 16K..12K <-> XP1 10Q..08R <-> XP2 02L..01M)
            draw_bus_trace(ax, [(16, "K"), (10.7, "K"), (10.7, "Q"), (10, "Q"), (2, "L")], "#9333EA", lw=1.6, ls="--", mirror=True)
            draw_bus_trace(ax, [(14, "K"), (10.9, "K"), (10.9, "R"), (8, "R")], "#DB2777", lw=1.5, mirror=True)
            draw_bus_trace(ax, [(13, "K"), (11.2, "K"), (11.2, 16.7), (9, "Q"), (1, "M")], "#0284C7", lw=1.6, mirror=True)
            draw_bus_trace(ax, [(12, "K"), (11.5, "K"), (11.5, 17.3), (9, "R"), (2, "M")], "#16A34A", lw=1.6, mirror=True)

            # Nose pass-through jumpers (XP1 rows 03..06 <-> XP2 01L..01P)
            for (r_s, c_s), (r_d, c_d), cw in [
                ((3, "R"), (2, "N"), "#CA8A04"),
                ((4, "Q"), (1, "L"), "#0D9488"),
                ((4, "R"), (1, "O"), "#6366F1"),
                ((5, "Q"), (2, "O"), "#F97316"),
                ((5, "R"), (1, "P"), "#EA580C"),
                ((6, "Q"), (1, "N"), "#0284C7"),
            ]:
                draw_bus_trace(ax, [(r_s, c_s), (r_d, c_d)], cw, lw=1.45, mirror=True)

            # Motor outputs: U3 A1+/A2- (09G, 08G) -> J_M1 (24G, 24I) & U3 B1/B2 (04G, 05G) -> J_M2 (11A, 13A) without col F/G overlap!
            draw_bus_trace(ax, [(9, "G"), (24, "G")], "#78350F", lw=2.2, mirror=True)
            draw_bus_trace(ax, [(8, "G"), (8, "H"), (18, "H"), (18, "I"), (24, "I")], "#334155", lw=2.1, mirror=True)
            draw_bus_trace(ax, [(4, "G"), (4, 6.55), (11, 6.55), (11, "A")], "#CA8A04", lw=2.1, mirror=True)
            draw_bus_trace(ax, [(5, "G"), (5, 5.45), (13, 5.45), (13, "A")], "#0284C7", lw=2.1, mirror=True)

            # Key pad labels on XP2 & XP1 bottom
            for (rp, cp, plb, pfc, dy_d) in [
                (2, "P", "1▲GND", "#CBD5E1", 0.35), (1, "P", "2:TX", "#FED7AA", 1.25),
                (2, "O", "3:RX", "#FED7AA", 0.35), (2, "M", "7:SDA", "#BBF7D0", 0.35),
                (1, "M", "8:SCL", "#BAE6FD", 1.25), (2, "K", "11:+5V", "#FED7AA", 0.35),
                (1, "K", "12:CAM", "#FCA5A5", 1.25), (2, "J", "13:CAM", "#FCA5A5", 0.35),
                (1, "J", "14:GND", "#CBD5E1", 1.25),
            ]:
                draw_pin_pad(ax, rp, cp, plb, side="B", fc=pfc, fs=4.2, dist=dy_d, rot=45, mirror=True)
            draw_pin_pad(ax, 3, "Q", "1▲", side="R", fc="#CBD5E1", fs=4.6, dist=0.32, mirror=True)
            draw_pin_pad(ax, 10, "R", "16:+5V", side="L", fc="#FED7AA", fs=4.5, dist=0.32, mirror=True)

            callout_xy(ax, pcol_x("M", mirror=True), 26.2, 25.4, prow_y(3.6),
                       "XP2 (ZL231-14KG, кутова IDC 2×7):\nпаяється ЗНИЗУ плати M1 в 01J..02P;\nЖ1 черв. = 02P (1▲ GND), Ж14 = 01J (GND)",
                       ec="#DC2626", fc="#FEF2F2", tc="#991B1B", fs=6.3)
            callout_xy(ax, pcol_x("A", mirror=True), prow_y(11.0), 25.4, prow_y(10.0),
                       "Лівий край J_M2 (11A=MR, 13A=ML):\nдві силові перемички 22 AWG від\nвиходів B1/B2 (04G, 05G) драйвера U3",
                       ec="#CA8A04", fc="#FEFCE8", fs=6.3)
            callout_xy(ax, pcol_x("F", mirror=True), prow_y(15.5), 25.4, prow_y(16.0),
                       "Шина Star GND (01F..23F знизу):\nсуцільна луджена жила 22 AWG;\nна J_BAT перемичка 21R↔23R → 23F!",
                       ec="#1E3A8A", fc="#EFF6FF", fs=6.3)
            callout_xy(ax, 19.22, 0.18, 25.4, prow_y(22.2),
                       "Кріплення знизу (кліренс ≥ 9 мм для XP2):\n4 × шпильки M2.5×40 потай у Lego +\nрифлені барила M2.5×4×3.5 і M2.5×3×3.5",
                       ec="#A16207", fc="#FEFCE8", fs=6.3)
            ax.set_xlim(-3.8, 31.4)

        ax.set_ylim(-3.8, 30.8)
        ax.set_aspect("equal")
        ax.axis("off")

    render_side(ax_top, mirror=False)
    render_side(ax_bot, mirror=True)
    out = IMG_DIR / "cada-poc-main-floor1-pinout.png"
    fig.savefig(out, dpi=300, bbox_inches="tight", pad_inches=0.18, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


def gen_poc_main_floor2_pinout():
    """Generate two-sided (Top component + mirrored Bottom solder) pinout for Main Stack M2 (70x50 mm, Floor 2)."""
    fig, (ax_top, ax_bot) = plt.subplots(
        1, 2, figsize=(22.0, 13.0), dpi=300, gridspec_kw={"wspace": 0.03}
    )

    def render_side(ax, mirror: bool):
        title_top = (
            "Б. ВЕРХНІЙ ЯРУС (ПЛАТА M2) ЗНИЗУ — ПАЯННЯ ПЕРЕМИЧОК (ДЗЕРКАЛЬНО: R → A)\n▲  УПЕРЕД: розведення ESP32 ↔ XP1 (03Q..10R) та OLED  ▲"
            if mirror else
            "А. ВЕРХНІЙ ЯРУС (ПЛАТА M2) ЗВЕРХУ — КОМПОНЕНТИ (КОЛОНКИ A → R)\n▲  УПЕРЕД: OLED 0,96\" (01A..11I), XP1, без силових клемників  ▲"
        )
        draw_perfboard_grid_v(
            ax, 18, 24, title_top,
            "▼  ЗАДНІЙ КРАЙ ПЛАТИ M2 (поперечний контролер U2: ESP32 у 13C..23Q)  ▼",
            mirror=mirror, top_lbl_dy=4.45, bot_lbl_dy=-2.85,
        )

        # XP1 (ZL231-16KG on TOP F.Cu in 03Q..10R — 1-to-1 C-loop with M1!)
        draw_idc_ra_header(ax, "right", 3, "Q", 10, "R", "top", "XP1: ZL231-16KG (2×8)", (3, "Q"), mirror=mirror)

        # Copper keep-out 14R..22R under protruding 2.4 GHz antenna
        kx = pcol_x("R", mirror=mirror) - 0.36
        ax.add_patch(patches.Rectangle((kx, prow_y(22) - 0.35), 0.72, 8.70,
                                       facecolor="#FEF2F2", edgecolor="#EF4444", lw=1.1, ls=":", alpha=0.80, zorder=1.6))

        g_fc = lambda fc: "none" if mirror else fc
        g_ls = ":" if mirror else "-"
        g_al = 0.42 if mirror else 0.88

        # U2: ESP32 transverse across 13C..13Q & 23C..23Q
        xc_c, xc_q = pcol_x("C", mirror=mirror), pcol_x("Q", mirror=mirror)
        xl_e, xr_e = min(xc_c, xc_q) - 0.55, max(xc_c, xc_q) + 0.55
        ax.add_patch(patches.FancyBboxPatch(
            (xl_e, prow_y(23) - 0.55), xr_e - xl_e, 11.10,
            boxstyle="round,pad=0.04,rounding_size=0.25",
            facecolor="none" if mirror else "#1E293B", edgecolor="#0F172A",
            lw=1.2 if mirror else 1.8, ls=":" if mirror else "-",
            alpha=0.45 if mirror else 0.90, zorder=2.6 if mirror else 2.8,
        ))

        ant_dir = -1.0 if mirror else 1.0
        ax_r = pcol_x("R", mirror=mirror)
        ant_x0, ant_x1 = ax_r + ant_dir * 1.55, ax_r + ant_dir * 3.75
        ax.add_patch(patches.FancyBboxPatch(
            (min(ant_x0, ant_x1), prow_y(21) - 0.25), abs(ant_x1 - ant_x0), 6.50,
            boxstyle="round,pad=0.03,rounding_size=0.18",
            facecolor="none" if mirror else "#334155", edgecolor="#F59E0B",
            lw=1.2 if mirror else 1.5, ls="--" if mirror else "-", zorder=3.2,
        ))
        ax.text((ant_x0 + ant_x1) / 2.0, prow_y(18.0), "PCB\nANT\n2,4G",
                ha="center", va="center", fontsize=5.5, fontweight="bold",
                color="#B45309" if mirror else "#FDE68A", zorder=3.5)

        # U5: OLED 0,96" SSD1306 (01A..11I, socket J_OLED in 02C..02F)
        draw_mod_outline(ax, 1, "A", 11, "I", "", fc=g_fc("#DCFCE7"), ec="#15803D", tc="#14532D",
                         ls=g_ls, alpha=g_al, pad_xy=0.36, mirror=mirror)
        draw_mod_outline(ax, 2, "C", 2, "F", "", fc=g_fc("#BBF7D0"), ec="#166534", ls=g_ls, pad_xy=0.34, mirror=mirror)

        # JP1 (08K..09L), R1 10k (07N..10N — completely clear of cols Q..R!), C4+C5 (23A..24B)
        draw_mod_outline(ax, 8, "K", 9, "L", "" if mirror else "JP1\nVIN", fc=g_fc("#FEF08A"), ec="#CA8A04", tc="#713F12",
                         ls=g_ls, alpha=g_al, fs=5.7, mirror=mirror)
        draw_mod_outline(ax, 7, "N", 10, "N", "" if mirror else "R1\n10к", fc=g_fc("#FCE7F3"), ec="#BE185D", tc="#831843",
                         ls=g_ls, alpha=g_al, fs=5.4, pad_xy=0.35, mirror=mirror)
        draw_mod_outline(ax, 23, "A", 24, "B", "" if mirror else "C4+C5\n3V3", fc=g_fc("#DBEAFE"), ec="#1D4ED8", tc="#1E3A8A",
                         ls=g_ls, alpha=g_al, fs=5.4, mirror=mirror)

        l_pins = [
            ("C", "VIN", "#FCA5A5"), ("D", "GND", "#CBD5E1"), ("E", "D13", "#E2E8F0"),
            ("F", "D12*", "#FEE2E2"), ("G", "D14", "#DDD6FE"), ("H", "D27", "#DDD6FE"),
            ("I", "D26", "#FED7AA"), ("J", "D25", "#DDD6FE"), ("K", "D33", "#CCFBF1"),
            ("L", "D32", "#FEF08A"), ("M", "D35", "#E2E8F0"), ("N", "D34", "#FBCFE8"),
            ("O", "VN", "#E2E8F0"), ("P", "VP", "#E2E8F0"), ("Q", "EN", "#E2E8F0"),
        ]
        r_pins = [
            ("C", "3V3", "#DDD6FE"), ("D", "GND", "#CBD5E1"), ("E", "D15*", "#FEE2E2"),
            ("F", "D2", "#E2E8F0"), ("G", "D4", "#E2E8F0"), ("H", "D16", "#FED7AA"),
            ("I", "D17", "#FED7AA"), ("J", "D5*", "#FEE2E2"), ("K", "D18", "#BAE6FD"),
            ("L", "D19", "#BAE6FD"), ("M", "SDA", "#BBF7D0"), ("N", "RX0", "#E2E8F0"),
            ("O", "TX0", "#E2E8F0"), ("P", "SCL", "#BAE6FD"), ("Q", "D23", "#FEF08A"),
        ]

        if not mirror:
            usbc = patches.Rectangle((1.45, prow_y(19.4)), 1.15, 2.80, facecolor="#CBD5E1", edgecolor="#475569", lw=1.2, zorder=3.2)
            ax.add_patch(usbc)
            ax.text(2.02, prow_y(18.0), "USB\nC", ha="center", va="center", fontsize=5.5, fontweight="bold", color="#0F172A", zorder=3.5)

            oled_glass = patches.FancyBboxPatch(
                (1.08, prow_y(10.2)), 7.84, 6.20,
                boxstyle="round,pad=0.03,rounding_size=0.18",
                facecolor="#0F172A", edgecolor="#166534", lw=1.3, alpha=0.92, zorder=3.1,
            )
            ax.add_patch(oled_glass)
            ax.text(5.00, prow_y(7.1),
                    "U5: OLED 0,96\" SSD1306 (0x3C)\nАктивне вікно 128 × 64 px\nГабарит: 01A..11I (ряд 12 відкритий)\nГніздо J_OLED (ZL262-1×4): 02C..02F",
                    ha="center", va="center", fontsize=5.4, fontweight="bold", color="#DCFCE7", zorder=3.4)
            for och, olbl, ofc in [("C", "GND", "#CBD5E1"), ("D", "3V3", "#DDD6FE"), ("E", "SCL", "#BAE6FD"), ("F", "SDA", "#BBF7D0")]:
                draw_pin_pad(ax, 2, och, olbl, side="B", fc=ofc, fs=4.7, dist=0.35, rot=35, mirror=False)

            ax.text(9.80, prow_y(18.0),
                    "U2: ESP32-DOWD-V3 (30 pin, крок 25,4 мм)\nВерхній сокет ZL262-1×15 (13C..13Q) — L15..L1\nНижній сокет ZL262-1×15 (23C..23Q) — R15..R1",
                    ha="center", va="center", fontsize=6.1, fontweight="bold", color="#F8FAFC", zorder=3.4)
            for c_ch, plbl, pfc in l_pins:
                draw_pin_pad(ax, 13, c_ch, plbl, side="B", fc=pfc, fs=4.6, dist=0.34, rot=55, mirror=False)
            for c_ch, plbl, pfc in r_pins:
                draw_pin_pad(ax, 23, c_ch, plbl, side="T", fc=pfc, fs=4.6, dist=0.34, rot=55, mirror=False)

            for rx, qlbl in [(3, "1▲GND"), (4, "3:SR505"), (5, "5:RX"), (6, "7:XSH"),
                             (7, "9:STR3"), (8, "11:DRV1"), (9, "13:SCL"), (10, "15:3V3")]:
                draw_pin_pad(ax, rx, "Q", qlbl, side="L", fc="#EDE9FE", fs=4.3, dist=0.32, mirror=False)
                draw_pin_pad(ax, rx, "R", "", fc="#DDD6FE", mirror=False)

            callout_xy(ax, 1.0, prow_y(5.5), -6.6, prow_y(4.8),
                       "Дисплей U5 OLED 0,96\" (0x3C):\nпанелька J_OLED (ZL262) у 02C..02F;\nвікно 01J..06P праворуч повністю вільне!",
                       ec="#15803D", fc="#F0FDF4", fs=6.4)
            callout_xy(ax, pcol_x("K", mirror=False), prow_y(8.5), -6.6, prow_y(11.2),
                       "JP1 (08K–09L) та R1 10 кОм (07N–10N):\nджампер VIN знімати перед USB-C;\nR1 підтягує D34 (ALE) до +3V3",
                       ec="#CA8A04", fc="#FEFCE8", fs=6.4)
            callout_xy(ax, 1.45, prow_y(18.0), -6.6, prow_y(17.6),
                       "Вхід USB Type-C з лівого борту:\nпоперечна посадка ESP32 на сокетах\nZL262-20SG (обрізаних до 1×15)",
                       ec="#1E293B", fc="#F8FAFC", fs=6.4)
            callout_xy(ax, 1.5, prow_y(23.5), -6.6, prow_y(23.0),
                       "Фільтр C4+C5 (10 мкФ + 100 нФ):\nвпритул до 23C (3V3) і 23D (GND)\nдля захисту від імпульсів Wi-Fi",
                       ec="#1D4ED8", fc="#EFF6FF", fs=6.4)
            ax.set_xlim(-12.4, 22.3)
        else:
            # --- BOTTOM SOLDER SIDE: All soldered pads + clean point-to-point AWG28/МГТФ routing ---
            for c_ch, plbl, pfc in l_pins:
                draw_pin_pad(ax, 13, c_ch, plbl, side="B", fc=pfc, fs=4.4, dist=0.33, rot=55, mirror=True)
            for c_ch, plbl, pfc in r_pins:
                draw_pin_pad(ax, 23, c_ch, plbl, side="T", fc=pfc, fs=4.4, dist=0.33, rot=55, mirror=True)
            for och, olbl, ofc in [("C", "GND", "#CBD5E1"), ("D", "3V3", "#DDD6FE"), ("E", "SCL", "#BAE6FD"), ("F", "SDA", "#BBF7D0")]:
                draw_pin_pad(ax, 2, och, olbl, side="B", fc=ofc, fs=4.6, dist=0.34, rot=35, mirror=True)
            draw_pin_pad(ax, 8, "K", "+5V", side="R", fc="#FED7AA", fs=4.5, dist=0.32, mirror=True)
            draw_pin_pad(ax, 9, "K", "VIN", side="R", fc="#FCA5A5", fs=4.5, dist=0.32, mirror=True)
            draw_pin_pad(ax, 7, "N", "ALE", side="R", fc="#FBCFE8", fs=4.5, dist=0.32, mirror=True)
            draw_pin_pad(ax, 10, "N", "3V3", side="R", fc="#DDD6FE", fs=4.5, dist=0.32, mirror=True)
            draw_pin_pad(ax, 3, "Q", "1▲", side="R", fc="#CBD5E1", fs=4.6, dist=0.32, mirror=True)
            draw_pin_pad(ax, 10, "R", "16:+5V", side="L", fc="#FED7AA", fs=4.5, dist=0.32, mirror=True)

            # GND trunk (Blue): XP1:1 (03Q) <-> J_OLED:1 (02C) & ESP32 GND (13D, 23D) & C4/C5 (24B)
            draw_bus_trace(ax, [(3, "Q"), (1.5, "Q"), (1.5, "C"), (2, "C")], "#1D4ED8", lw=1.8, mirror=True)
            draw_bus_trace(ax, [(2, "C"), (2, "D"), (13, "D"), (23, "D"), (24, "B")], "#1D4ED8", lw=2.0, mirror=True)

            # +3V3 trunk (Purple): ESP32 23C <-> C4/C5 23B & R1 10N & XP1:15 10Q & J_OLED 02D
            draw_bus_trace(ax, [(23, "C"), (23, "B")], "#9333EA", lw=2.0, mirror=True)
            draw_bus_trace(ax, [(23, "C"), (22.2, "C"), (22.2, "N"), (10, "N"), (10, "Q")], "#9333EA", lw=1.8, mirror=True)
            draw_bus_trace(ax, [(10, "N"), (4.2, "N"), (4.2, "D"), (2, "D")], "#9333EA", lw=1.6, ls="--", mirror=True)

            # +5V_LOGIC -> JP1 -> VIN: 10R -> 08K; 09K -> 12.2 -> 13C
            draw_bus_trace(ax, [(10, "R"), (10, "L"), (8, "K")], "#EA580C", lw=1.9, mirror=True)
            draw_bus_trace(ax, [(9, "K"), (12.2, "K"), (12.2, "C"), (13, "C")], "#DC2626", lw=2.0, mirror=True)

            # I2C (SCL=23P->09Q->02E, SDA=23M->09R->02F)
            draw_bus_trace(ax, [(23, "P"), (12.5, "P"), (9, "Q"), (4.6, "Q"), (4.6, "E"), (2, "E")], "#0284C7", lw=1.7, mirror=True)
            draw_bus_trace(ax, [(23, "M"), (12.7, "M"), (9, "R")], "#16A34A", lw=1.7, mirror=True)
            draw_bus_trace(ax, [(12.7, "M"), (5.0, "M"), (5.0, "F"), (2, "F")], "#16A34A", lw=1.6, ls="--", mirror=True)

            # 4x PWM + ALE + 6x Nose signals to XP1 (03R..08R)
            for (r0, c0), (r1, c1), cw in [
                ((13, "J"), (8, "Q"), "#7C3AED"),
                ((13, "I"), (7, "R"), "#D97706"),
                ((13, "H"), (7, "Q"), "#475569"),
                ((13, "K"), (6, "R"), "#0D9488"),
                ((13, "N"), (7, "N"), "#DB2777"),
                ((7, "N"), (8, "R"), "#DB2777"),
                ((13, "G"), (4, "R"), "#6366F1"),
                ((13, "L"), (4, "Q"), "#CA8A04"),
                ((23, "Q"), (3, "R"), "#EAB308"),
                ((23, "I"), (5, "R"), "#EA580C"),
                ((23, "H"), (5, "Q"), "#F97316"),
                ((23, "K"), (6, "Q"), "#0284C7"),
            ]:
                draw_bus_trace(ax, [(r0, c0), (r1, c1)], cw, lw=1.4, alpha=0.86, mirror=True)

            callout_xy(ax, pcol_x("Q", mirror=True), prow_y(6.5), 25.4, prow_y(4.2),
                       "Єдиний шлейф XP1 (ZL231-16KG, 2×8):\nусі сигнали носа (UART2, серво, фари)\nідуть у XP1 і далі в нижню XP2 на M1!",
                       ec="#5B21B6", fc="#F5F3FF", fs=6.4)
            callout_xy(ax, pcol_x("K", mirror=True), prow_y(12.2), 25.4, prow_y(10.5),
                       "Відкритий канал ряду 12 знизу:\nрозводить VIN (09K→13C), I²C та ШІМ\nміж панелькою ESP32 і колодкою XP1",
                       ec="#DC2626", fc="#FEF2F2", fs=6.4)
            callout_xy(ax, pcol_x("R", mirror=True), prow_y(18.0), 25.4, prow_y(16.6),
                       "Зона антени 14R..22R (зліва внизу):\nзалишити повністю чистою від припою,\nшин і дротів під антеною 2,4 ГГц",
                       ec="#D97706", fc="#FFFBEB", fs=6.4)
            callout_xy(ax, 19.22, 0.18, 25.4, prow_y(22.6),
                       "Верхня фіксація M2 на шпильках M2.5×40:\nопорні втулки M2.5×4×3.5 знизу плати +\nнейлонові контргайки B2.5/N/H зверху",
                       ec="#A16207", fc="#FEFCE8", fs=6.4)
            ax.set_xlim(-3.9, 31.4)

        ax.set_ylim(-3.8, 29.8)
        ax.set_aspect("equal")
        ax.axis("off")

    render_side(ax_top, mirror=False)
    render_side(ax_bot, mirror=True)
    out = IMG_DIR / "cada-poc-main-floor2-pinout.png"
    fig.savefig(out, dpi=300, bbox_inches="tight", pad_inches=0.18, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


def gen_poc_front_60x40_pinout():
    """Generate two-sided 2x2 book-fold pinout for Front 60x40 mm Stack (Row 1: Upper F2 Top/Bottom, Row 2: Lower F1 Top/Bottom)."""
    fig, ((ax_f2_top, ax_f2_bot), (ax_f1_top, ax_f1_bot)) = plt.subplots(
        2, 2, figsize=(21.2, 20.6), dpi=300, gridspec_kw={"wspace": 0.03, "hspace": 0.08}
    )

    # --- ROW 2: LOWER FRONT BOARD F1 (60x40 mm, 20x14 holes A..N, 01..20) ---
    def render_f1(ax, mirror: bool):
        title_top = (
            "Г. НИЖНІЙ ЯРУС (F1) ЗНИЗУ — ПАЯННЯ І XP2_IN (ДЗЕРКАЛЬНО: N → A)\n▲  ПЕРЕДНІЙ БАМПЕР (шина Star GND_F у 04C..19C)  ▲"
            if mirror else
            "В. НИЖНІЙ ЯРУС (F1) ЗВЕРХУ — СЕНСОРИ (КОЛОНКИ A → N)\n▲  ПЕРЕДНІЙ БАМПЕР (Плата F1: 60×40 мм, нижній ярус носа)  ▲"
        )
        bot_txt = (
            "▼  ЗНИЗУ ВПАЯНА XP2_IN (ZL231-14KG, 19D..20J, 1▲ = 19D)  ▼"
            if mirror else
            "▼  ДО СТЕКА 70×50 мм (знизу під платою розетка XP2_IN: 19D..20J)  ▼"
        )
        draw_perfboard_grid_v(
            ax, 14, 20, title_top, bot_txt,
            mirror=mirror, top_lbl_dy=4.25, bot_lbl_dy=-4.15,
        )

        # XF1 (ZL231-10KG on TOP F.Cu in 10M..14N) & XP2_IN (ZL231-14KG on BOTTOM B.Cu in 19D..20J, Pad 1 = 19D)
        draw_idc_ra_header(ax, "right", 10, "M", 14, "N", "top", "XF1: ZL231-10KG (2×5)", (10, "M"),
                           ncols=14, nrows=20, mirror=mirror)
        draw_idc_ra_header(ax, "rear", 19, "D", 20, "J", "bottom", "XP2_IN: ZL231-14KG (2×7)", (19, "D"),
                           ncols=14, nrows=20, mirror=mirror)

        add_cap_el_2s(ax, 16, 15, "A", "C_F1", ncols=14, nrows=20, mirror=mirror)

        g_fc = lambda fc: "none" if mirror else fc
        g_ls = ":" if mirror else "--"
        g_al = 0.40 if mirror else 0.85
        t_if = lambda s: "" if mirror else s

        draw_mod_outline(ax, 1, "E", 3, "I", t_if("J_TOF_F (VL53L0X 0x30)"), fc=g_fc("#F0FDF4"), ec="#15803D", tc="#14532D",
                         ls=g_ls, alpha=g_al, fs=5.3, title_dy=-0.88, ncols=14, nrows=20, mirror=mirror)
        draw_mod_outline(ax, 7, "A", 9, "B", t_if("SR-505"), fc=g_fc("#FEFCE8"), ec="#CA8A04", tc="#713F12",
                         ls=g_ls, alpha=g_al, fs=5.2, title_dy=1.36, ncols=14, nrows=20, mirror=mirror)
        draw_mod_outline(ax, 2, "A", 3, "B", t_if("HL1-L"), fc=g_fc("#FEF9C3"), ec="#CA8A04", tc="#713F12",
                         ls=g_ls, alpha=g_al, fs=5.3, ncols=14, nrows=20, mirror=mirror)
        draw_mod_outline(ax, 2, "L", 3, "M", t_if("HL1-R"), fc=g_fc("#FEF9C3"), ec="#CA8A04", tc="#713F12",
                         ls=g_ls, alpha=g_al, fs=5.3, ncols=14, nrows=20, mirror=mirror)
        draw_mod_outline(ax, 5, "K", 7, "K", t_if("R4\n330"), fc=g_fc("#FCE7F3"), ec="#BE185D", tc="#831843",
                         ls=g_ls, alpha=g_al, fs=5.0, pad_xy=0.34, ncols=14, nrows=20, mirror=mirror)

        if not mirror:
            draw_bus_trace(ax, [(19, "C"), (4, "C")], "#1D4ED8", lw=3.4, alpha=0.20, ncols=14, nrows=20, mirror=False)
            for tch, tlbl, tfc in [("E", "3V3", "#DDD6FE"), ("F", "GND", "#CBD5E1"), ("G", "SCL", "#BAE6FD"),
                                   ("H", "SDA", "#BBF7D0"), ("I", "XSH", "#FBCFE8")]:
                draw_pin_pad(ax, 1, tch, tlbl, side="B", fc=tfc, fs=4.7, dist=0.34, rot=35, ncols=14, nrows=20, mirror=False)
            for r_s, slb, sfc in [(9, "+5V", "#FED7AA"), (8, "OUT", "#FEF08A"), (7, "GND", "#CBD5E1")]:
                draw_pin_pad(ax, r_s, "A", slb, side="R", fc=sfc, fs=4.5, dist=0.32, ncols=14, nrows=20, mirror=False)
            for rx, mlbl in [(10, "1▲GND"), (11, "3:+5V_L"), (12, "5:SCL"), (13, "7:TX"), (14, "9:+5V_C")]:
                draw_pin_pad(ax, rx, "M", mlbl, side="L", fc="#E0F2FE", fs=4.3, dist=0.58, ncols=14, nrows=20, mirror=False)
                draw_pin_pad(ax, rx, "N", "", fc="#BAE6FD", ncols=14, nrows=20, mirror=False)

            callout_xy(ax, pcol_x("A", 14, mirror=False) - 0.35, prow_y(2.5, 20), -6.2, prow_y(3.0, 20),
                       "Фари HL1-L/R (02A..03B, 02L..03M)\n+ R4 330 Ом (05K..07K) та гніздо\nпереднього далекоміра J_TOF_F (01E..01I)",
                       ec="#15803D", fc="#F0FDF4", fs=6.2)
            callout_xy(ax, pcol_x("A", 14, mirror=False) - 0.35, prow_y(8.0, 20), -6.2, prow_y(9.5, 20),
                       "ІЧ-датчик руху J_SR505 (07A..09B)\nта буфер C_F1 (100 мкФ у 16A+, 15A−)\nна шині +5V_LOGIC носового вузла",
                       ec="#CA8A04", fc="#FEFCE8", fs=6.2)
            callout_xy(ax, pcol_x("D", 14, mirror=False), prow_y(19.5, 20), -6.2, prow_y(16.8, 20),
                       "Пунктир XP2_IN (19D..20J знизу F1)\nта верхня розетка XF1 (ZL231-10KG\nу 10M..14N для прямого шлейфа до F2)",
                       ec="#0284C7", fc="#F0F9FF", fs=6.2)
            ax.set_xlim(-11.8, 18.4)
        else:
            # --- BOTTOM OF F1: Solid XP2_IN (19D..20J), Star GND_F (04C..19C), buses to XF1 (10M..14N) & sensors ---
            draw_bus_trace(ax, [(19, "C"), (4, "C")], "#1E3A8A", lw=4.8, alpha=0.34, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(19, "C"), (4, "C")], "#1D4ED8", lw=2.0, alpha=0.95, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(19, "D"), (19, "C")], "#1D4ED8", lw=2.0, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(20, "J"), (20, "M"), (14, "N"), (10, "M")], "#1D4ED8", lw=1.8, ncols=14, nrows=20, mirror=True)
            # GND bridge from XF1:1 (10M) to Star GND_F (10C) routed via row 9.4 clear of SERVO!
            draw_bus_trace(ax, [(10, "M"), (9.4, "M"), (9.4, "C"), (10, "C")], "#1D4ED8", lw=1.9, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(15, "A"), (15, "C")], "#1D4ED8", lw=1.7, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(7, "A"), (7, "C")], "#1D4ED8", lw=1.7, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(4, "C"), (4, "F"), (1, "F")], "#1D4ED8", lw=1.8, ncols=14, nrows=20, mirror=True)

            # +5V_CAM (Ж12=19E + Ж13=20D -> XF1:9 14M)
            draw_bus_trace(ax, [(20, "D"), (19, "E"), (17.5, "E"), (17.5, "M"), (14, "M")], "#BE123C", lw=2.2, ncols=14, nrows=20, mirror=True)
            # +5V_LOGIC (Ж11=20E -> C_F1+ 16A -> SR505 09A -> XF1:3 11M)
            draw_bus_trace(ax, [(20, "E"), (16, "E"), (16, "A"), (9, "A")], "#EA580C", lw=1.9, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(16, "E"), (11, "E"), (11, "M")], "#EA580C", lw=1.7, ls="--", ncols=14, nrows=20, mirror=True)
            # +3V3 (Ж9=20F -> XF1:4 11N & TOF 01E)
            draw_bus_trace(ax, [(20, "F"), (11, "F"), (11, "N")], "#9333EA", lw=1.7, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(11, "F"), (1, "E")], "#9333EA", lw=1.6, ls="--", ncols=14, nrows=20, mirror=True)
            # I2C SCL (Ж8=19G -> 12M & 01G), SDA (Ж7=20G -> 12N & 01H), XSH_F (Ж6=19H -> 01I)
            draw_bus_trace(ax, [(19, "G"), (12, "G"), (12, "M")], "#0284C7", lw=1.7, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(12, "G"), (1, "G")], "#0284C7", lw=1.5, ls="--", ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(20, "G"), (12.4, "G"), (12.4, "N"), (12, "N")], "#16A34A", lw=1.7, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(12.4, "G"), (1, "H")], "#16A34A", lw=1.5, ls="--", ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(19, "H"), (1, "I")], "#0284C7", lw=1.4, mirror=True, ncols=14, nrows=20)
            # SR505 (08A -> 19F), HL1 (20H -> 07K..05K -> HL1), SERVO (19I -> 10N), TX (19J -> 13M), RX (20I -> 13N)
            draw_bus_trace(ax, [(8, "A"), (8, "D"), (18.2, "D"), (19, "F")], "#0D9488", lw=1.4, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(20, "H"), (7, "K")], "#CA8A04", lw=1.5, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(5, "K"), (3, "L")], "#CA8A04", lw=1.5, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(19, "I"), (10.55, "I"), (10.55, "N"), (10, "N")], "#6366F1", lw=1.6, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(19, "J"), (13, "J"), (13, "M")], "#EA580C", lw=1.7, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(20, "I"), (13.4, "I"), (13.4, "N"), (13, "N")], "#F97316", lw=1.7, ncols=14, nrows=20, mirror=True)

            for (rp, cp, plb, pfc, dy_d) in [
                (19, "D", "1▲GND", "#CBD5E1", 0.35), (20, "D", "2:CAM", "#FCA5A5", 1.25),
                (19, "E", "3:CAM", "#FCA5A5", 0.35), (20, "E", "4:+5V", "#FED7AA", 1.25),
                (19, "G", "7:SCL", "#BAE6FD", 0.35), (20, "G", "8:SDA", "#BBF7D0", 1.25),
                (19, "J", "13:TX", "#FED7AA", 0.35), (20, "J", "14:GND", "#CBD5E1", 1.25),
            ]:
                draw_pin_pad(ax, rp, cp, plb, side="T", fc=pfc, fs=4.2, dist=dy_d, rot=45, ncols=14, nrows=20, mirror=True)
            draw_pin_pad(ax, 10, "M", "1▲", side="R", fc="#CBD5E1", fs=4.6, dist=0.32, ncols=14, nrows=20, mirror=True)
            draw_pin_pad(ax, 14, "M", "9:+5V_C", side="R", fc="#FCA5A5", fs=4.4, dist=0.32, ncols=14, nrows=20, mirror=True)

            callout_xy(ax, pcol_x("C", 14, mirror=True), prow_y(6.0, 20), 21.2, prow_y(3.8, 20),
                       "Шина Star GND_F (04C..19C знизу):\nз'єднує обидва краї землі шлейфа\n(19D і 20J), датчик ToF і XF1 (10M, 14N)",
                       ec="#1E3A8A", fc="#EFF6FF", fs=6.2)
            callout_xy(ax, pcol_x("M", 14, mirror=True), prow_y(14.0, 20), 21.2, prow_y(10.2, 20),
                       "Транзит +5V_CAM та сигналів у XF1:\nдві жили Ж12+Ж13 (19E + 20D) сходяться\nна 14M (XF1:9) для живлення камери",
                       ec="#BE123C", fc="#FFF1F2", fs=6.2)
            callout_xy(ax, pcol_x("D", 14, mirror=True), prow_y(19.0, 20), 21.2, prow_y(17.2, 20),
                       "Впаяна знизу XP2_IN (ZL231-14KG):\n19D = Pad 1▲ (Ж14 GND), 20J = Pad 14\n(Ж1 черв. GND — плоский шлейф без скрутки!)",
                       ec="#DC2626", fc="#FEF2F2", tc="#991B1B", fs=6.2)
            ax.set_xlim(-3.2, 27.0)

        ax.set_ylim(-5.2, 25.8)
        ax.set_aspect("equal")
        ax.axis("off")

    # --- ROW 1: UPPER FRONT BOARD F2 (60x40 mm, 20x14 holes A..N, 01..20 — Optical Camera & Servo Deck) ---
    def render_f2(ax, mirror: bool):
        title_top = (
            "Б. ВЕРХНІЙ ЯРУС (F2) ЗНИЗУ — ПАЯННЯ СОКЕТІВ КАМЕРИ (ДЗЕРКАЛЬНО: N → A)\n▲  ПЕРЕДНІЙ БАМПЕР (шини +5V_CAM, GND та захист R5, R6)  ▲"
            if mirror else
            "А. ВЕРХНІЙ ЯРУС (F2) ЗВЕРХУ — ОПТИКА (КОЛОНКИ A → N)\n▲  ПЕРЕДНІЙ БАМПЕР (Плата F2: ESP32-CAM та серво SG90, без клемників)  ▲"
        )
        draw_perfboard_grid_v(
            ax, 14, 20, title_top,
            "▼  ВЕРХНІЙ ЯРУС НОСА НА ШПИЛЬКАХ M2.5×40 (контргайки B2.5/N/H)  ▼",
            mirror=mirror, top_lbl_dy=4.25, bot_lbl_dy=-2.85,
        )

        # XF1 (ZL231-10KG on TOP F.Cu in 10M..14N — 1-to-1 C-loop from F1!)
        draw_idc_ra_header(ax, "right", 10, "M", 14, "N", "top", "XF1: ZL231-10KG (2×5)", (10, "M"),
                           ncols=14, nrows=20, mirror=mirror)
        add_cap_el_2s(ax, 15, 14, "A", "C_CAM", ncols=14, nrows=20, mirror=mirror)

        g_fc = lambda fc: "none" if mirror else fc
        g_ls = ":" if mirror else "--"
        g_al = 0.40 if mirror else 0.85
        t_if = lambda s: "" if mirror else s

        # ESP32-CAM body envelope 03B..18L (leaving cols M..N 100% open for XF1 and col A open for C_CAM!)
        draw_mod_outline(ax, 3, "B", 18, "L", "", fc="none" if mirror else "#FFF7ED", ec="#FB923C",
                         ls=":", lw=1.3, alpha=0.45 if mirror else 0.58, pad_xy=0.24, z=2.0, ncols=14, nrows=20, mirror=mirror)
        draw_mod_outline(ax, 8, "B", 15, "K",
                         t_if("СОКЕТИ U16: ESP32-CAM\n(2×ZL262-1×8: 08B..15B і 08K..15K,\nкрок 22,86 мм; об'єктив уперед)"),
                         fc=g_fc("#FFEDD5"), ec="#C2410C", tc="#7C2D12", ls=g_ls, alpha=g_al, fs=5.5,
                         ncols=14, nrows=20, mirror=mirror)
        draw_mod_outline(ax, 19, "H", 20, "K", t_if("R5, R6 (2×330 Ом)"), fc=g_fc("#FFEDD5"), ec="#EA580C", tc="#7C2D12",
                         ls=g_ls, alpha=g_al, fs=5.2, ncols=14, nrows=20, mirror=mirror)
        draw_mod_outline(ax, 1, "E", 2, "I", t_if("J_SG90 (Серво)"), fc=g_fc("#EEF2FF"), ec="#4338CA", tc="#312E81",
                         ls=g_ls, alpha=g_al, fs=5.2, title_dy=-0.45, ncols=14, nrows=20, mirror=mirror)
        draw_mod_outline(ax, 20, "C", 20, "F", "", fc=g_fc("#DCFCE7"), ec="#15803D", ls=g_ls, pad_xy=0.32,
                         ncols=14, nrows=20, mirror=mirror)

        cam_left = [
            (15, "5V", "#FCA5A5"), (14, "GND", "#CBD5E1"), (13, "IO12", "#E2E8F0"), (12, "IO13", "#E2E8F0"),
            (11, "IO15", "#E2E8F0"), (10, "IO14", "#E2E8F0"), (9, "IO2", "#E2E8F0"), (8, "IO4", "#FEF08A"),
        ]
        cam_right = [
            (15, "3V3", "#DDD6FE"), (14, "IO16", "#FEE2E2"), (13, "IO0", "#FBCFE8"), (12, "GND", "#CBD5E1"),
            (11, "VCC", "#DDD6FE"), (10, "U0R", "#FED7AA"), (9, "U0T", "#FED7AA"), (8, "GND", "#CBD5E1"),
        ]

        if not mirror:
            ax.text(pcol_x(6.5, 14, mirror=False), prow_y(4.5, 20), "Габарит ESP32-CAM (27 × 40,5 мм, 03B..18L)",
                    ha="center", va="center", fontsize=5.1, fontweight="bold", color="#9A3412", zorder=3.5)
            for r_c, clbl, cfc in cam_left:
                draw_pin_pad(ax, r_c, "B", clbl, side="R", fc=cfc, fs=4.6, dist=0.34, ncols=14, nrows=20, mirror=False)
            for r_c, clbl, cfc in cam_right:
                draw_pin_pad(ax, r_c, "K", clbl, side="L", fc=cfc, fs=4.6, dist=0.34, ncols=14, nrows=20, mirror=False)
            for sch, slbl, sfc in [("F", "GND", "#CBD5E1"), ("G", "+5V", "#FED7AA"), ("H", "PWM", "#DDD6FE")]:
                draw_pin_pad(ax, 1, sch, slbl, side="T", fc=sfc, fs=4.6, dist=1.22, rot=35, ncols=14, nrows=20, mirror=False)
            for och, olbl, ofc in [("C", "GND", "#CBD5E1"), ("D", "3V3", "#DDD6FE"), ("E", "SCL", "#BAE6FD"), ("F", "SDA", "#BBF7D0")]:
                draw_pin_pad(ax, 20, och, olbl, side="T", fc=ofc, fs=4.5, dist=0.32, ncols=14, nrows=20, mirror=False)
            for rx, mlbl in [(10, "1▲GND"), (11, "3:+5V_L"), (12, "5:SCL"), (13, "7:TX"), (14, "9:+5V_C")]:
                draw_pin_pad(ax, rx, "M", mlbl, side="L", fc="#E0F2FE", fs=4.3, dist=0.58, ncols=14, nrows=20, mirror=False)
                draw_pin_pad(ax, rx, "N", "", fc="#BAE6FD", ncols=14, nrows=20, mirror=False)

            callout_xy(ax, pcol_x("F", 14, mirror=False), prow_y(1.2, 20), -6.2, prow_y(3.2, 20),
                       "Гніздо J_SG90 (01F=GND, 01G=+5V_CAM,\n01H=PWM сервопривода нахилу камери)\nпопереду габариту ESP32-CAM",
                       ec="#4338CA", fc="#EEF2FF", fs=6.2)
            callout_xy(ax, pcol_x("B", 14, mirror=False), prow_y(11.5, 20), -6.2, prow_y(10.0, 20),
                       "Сокети U16 ESP32-CAM (08B..15B і 08K..15K):\nзсунуті на 1 колонку ліворуч, щоб\nповністю звільнити 10M..14N під XF1!",
                       ec="#C2410C", fc="#FFF7ED", fs=6.2)
            callout_xy(ax, pcol_x("A", 14, mirror=False), prow_y(15.0, 20), -6.2, prow_y(16.8, 20),
                       "Буфер C_CAM (470 мкФ у 15A+, 14A−)\nвпритул до ніжок 5V (15B) та GND (14B);\nпозаду — R5, R6 і резерв J_OLED_NOSE",
                       ec="#1D4ED8", fc="#EFF6FF", fs=6.2)
            ax.set_xlim(-11.8, 18.4)
        else:
            # --- BOTTOM OF F2: Soldered ESP32-CAM sockets + +5V_CAM, GND, UART via R5/R6, Servo & I2C ---
            for r_c, clbl, cfc in cam_left:
                draw_pin_pad(ax, r_c, "B", clbl, side="L", fc=cfc, fs=4.5, dist=0.33, ncols=14, nrows=20, mirror=True)
            for r_c, clbl, cfc in cam_right:
                draw_pin_pad(ax, r_c, "K", clbl, side="R", fc=cfc, fs=4.5, dist=0.33, ncols=14, nrows=20, mirror=True)
            draw_pin_pad(ax, 10, "M", "1▲GND", side="R", fc="#CBD5E1", fs=4.3, dist=0.32, ncols=14, nrows=20, mirror=True)
            draw_pin_pad(ax, 14, "M", "9:+5V_C", side="R", fc="#FCA5A5", fs=4.3, dist=0.32, ncols=14, nrows=20, mirror=True)

            # GND bus (Blue): XF1 10M & 14N -> CAM GND (12K, 08K, 14B) -> C_CAM- (14A) -> SG90 (01F) -> OLED_NOSE (20C)
            draw_bus_trace(ax, [(10, "M"), (12, "K"), (8, "K"), (8, "F"), (1, "F")], "#1D4ED8", lw=1.9, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(14, "N"), (14, "L"), (14, "B"), (14, "A")], "#1D4ED8", lw=1.9, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(14, "B"), (20, "C")], "#1D4ED8", lw=1.6, ls="--", ncols=14, nrows=20, mirror=True)

            # +5V_CAM (Crimson): XF1:9 (14M) -> 16.5 -> 15B (CAM 5V) -> 15A (C_CAM+) & up to 01G (SG90 +5V)
            draw_bus_trace(ax, [(14, "M"), (16.4, "M"), (16.4, "B"), (15, "B"), (15, "A")], "#BE123C", lw=2.2, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(15, "B"), (2.2, "B"), (2.2, "G"), (1, "G")], "#BE123C", lw=1.8, ls="--", ncols=14, nrows=20, mirror=True)

            # SERVO PWM: XF1:2 (10N) -> 01H
            draw_bus_trace(ax, [(10, "N"), (2.6, "N"), (2.6, "H"), (1, "H")], "#6366F1", lw=1.6, ncols=14, nrows=20, mirror=True)

            # UART via R5, R6 (19H..20K): XF1:7 (13M CAM_TX) -> 19K -> 19H -> 10K (U0R); 09K (U0T) -> 20H -> 20K -> 13N (CAM_RX)
            draw_bus_trace(ax, [(13, "M"), (19, "K")], "#EA580C", lw=1.7, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(19, "H"), (10, "H"), (10, "K")], "#EA580C", lw=1.7, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(9, "K"), (9, "G"), (20, "H")], "#F97316", lw=1.7, ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(20, "K"), (13, "N")], "#F97316", lw=1.7, ncols=14, nrows=20, mirror=True)

            # Optional I2C + 3V3 to J_OLED_NOSE (20D..20F)
            draw_bus_trace(ax, [(11, "N"), (17.2, "N"), (17.2, "D"), (20, "D")], "#9333EA", lw=1.5, ls=":", ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(12, "M"), (17.6, "M"), (17.6, "E"), (20, "E")], "#0284C7", lw=1.5, ls=":", ncols=14, nrows=20, mirror=True)
            draw_bus_trace(ax, [(12, "N"), (18.0, "N"), (18.0, "F"), (20, "F")], "#16A34A", lw=1.5, ls=":", ncols=14, nrows=20, mirror=True)

            callout_xy(ax, pcol_x("M", 14, mirror=True), prow_y(12.0, 20), 21.2, prow_y(4.5, 20),
                       "Бічний шлейф XF1 (ZL231-10KG + AWP-10):\nобидві вилки зверху в 10M..14N вікнами\nвправо, контакти 1..10 збігаються 1-в-1!",
                       ec="#0284C7", fc="#F0F9FF", fs=6.2)
            callout_xy(ax, pcol_x("B", 14, mirror=True), prow_y(15.0, 20), 21.2, prow_y(11.0, 20),
                       "Живлення +5V_CAM (14M → 15B → 15A):\nширока паяна перемичка 22 AWG просто\nна вивід 5V камери й плюсову ніжку C_CAM",
                       ec="#BE123C", fc="#FFF1F2", fs=6.2)
            callout_xy(ax, pcol_x("J", 14, mirror=True), prow_y(19.5, 20), 21.2, prow_y(17.4, 20),
                       "Захист UART камери (R5, R6 = 2×330 Ом):\n13M (CAM_TX) → R5 → 10K (U0R);\n09K (U0T) → R6 → 13N (CAM_RX)",
                       ec="#EA580C", fc="#FFF7ED", fs=6.2)
            ax.set_xlim(-3.2, 27.0)

        ax.set_ylim(-4.0, 25.8)
        ax.set_aspect("equal")
        ax.axis("off")

    render_f2(ax_f2_top, mirror=False)
    render_f2(ax_f2_bot, mirror=True)
    render_f1(ax_f1_top, mirror=False)
    render_f1(ax_f1_bot, mirror=True)

    out = IMG_DIR / "cada-poc-front-60x40-pinout.png"
    fig.savefig(out, dpi=300, bbox_inches="tight", pad_inches=0.18, facecolor="#FFFFFF")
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
    gen_poc_chassis_stacks_overview()
    gen_poc_main_floor1_pinout()
    gen_poc_main_floor2_pinout()
    gen_poc_front_60x40_pinout()
    gen_floor1_layout()
    gen_floor2_layout()
    print("All CaDA Car engineering figures generated and ERC-verified!")
