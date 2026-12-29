#!/usr/bin/env python3
"""Build project KiCad 11 symbol library (CadaCar.kicad_sym) and footprint library (CadaCar.pretty).

All footprints use exact 2.54 mm perfboard hole pitches and native KiCad 11 Extruded 3D Bodies
(`(model (type extruded) ...)`) derived from their closed F.Fab outlines.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Iterable

from vrml_cadacar import SHAPES_REL, VRML_MM_SCALE, build_component_3d_models, build_perfboard_3d_carrier

ROOT = Path(__file__).resolve().parent
LIBS_DIR = ROOT / "libs"
SYM_PATH = LIBS_DIR / "CadaCar.kicad_sym"
PRETTY_DIR = LIBS_DIR / "CadaCar.pretty"
WRL_MODELS: dict[str, str] = {}

P = 2.54  # 100 mil perfboard pitch


# ==============================================================================
# 1. Symbol Library (CadaCar.kicad_sym)
# ==============================================================================
def make_box_symbol(
    name: str,
    ref_prefix: str,
    w: float,
    h: float,
    pins: list[tuple[str, str, str, str, float]],
) -> str:
    """Create a KiCad symbol whose pins lie strictly on the 1.27/2.54 mm Eeschema grid."""
    hw = round(w / 2.0, 4)
    hh = round(h / 2.0, 4)
    ref_y = round(hh + 2.54, 4)
    val_y = round(-(hh + 2.54), 4)
    pin_lines: list[str] = []
    for num, pname, ptype, side, py in pins:
        if side == "L":
            px, ang = round(-(hw + 2.54), 4), 0
        else:
            px, ang = round(hw + 2.54, 4), 180
        pin_lines.append(
            f'\t\t\t(pin {ptype} line (at {px:g} {py:g} {ang}) (length 2.54)\n'
            f'\t\t\t\t(name "{pname}" (effects (font (face "DejaVu Sans") (size 1.27 1.27))))\n'
            f'\t\t\t\t(number "{num}" (effects (font (face "DejaVu Sans") (size 1.27 1.27))))\n'
            f'\t\t\t)'
        )
    pins_block = "\n".join(pin_lines)
    return (
        f'\t(symbol "{name}"\n'
        f'\t\t(pin_numbers (hide yes))\n'
        f'\t\t(pin_names (offset 1.016))\n'
        f'\t\t(exclude_from_sim no)\n'
        f'\t\t(in_bom yes)\n'
        f'\t\t(on_board yes)\n'
        f'\t\t(property "Reference" "{ref_prefix}" (at 0 {ref_y:g} 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27))))\n'
        f'\t\t(property "Value" "{name}" (at 0 {val_y:g} 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27))))\n'
        f'\t\t(property "Footprint" "" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27)) (hide yes)))\n'
        f'\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27)) (hide yes)))\n'
        f'\t\t(symbol "{name}_0_1"\n'
        f'\t\t\t(rectangle (start {-hw:g} {hh:g}) (end {hw:g} {-hh:g})\n'
        f'\t\t\t\t(stroke (width 0.254) (type default))\n'
        f'\t\t\t\t(fill (type background))\n'
        f'\t\t\t)\n'
        f'\t\t)\n'
        f'\t\t(symbol "{name}_1_1"\n'
        f'{pins_block}\n'
        f'\t\t)\n'
        f'\t\t(embedded_fonts no)\n'
        f'\t)'
    )


def build_symbol_library() -> None:
    LIBS_DIR.mkdir(parents=True, exist_ok=True)
    symbols: list[str] = []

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

    symbols.append(make_box_symbol(
        "MT3608_Boost", "U", 22.86, 15.24,
        [
            ("1", "VIN+", "power_in", "L", 3.81),
            ("2", "VIN-", "power_in", "L", -3.81),
            ("3", "VOUT+", "power_out", "R", 3.81),
            ("4", "VOUT-", "power_in", "R", -3.81),
        ],
    ))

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

    symbols.append(make_box_symbol(
        "Conn_J_STACK_16P", "XP", 25.40, 45.72,
        [
            ("1", "1: GND (03Q)", "passive", "L", 19.05),
            ("2", "2: RSV_D23 (03R)", "passive", "L", 16.51),
            ("3", "3: RSV_D32 (04Q)", "passive", "L", 13.97),
            ("4", "4: RSV_D14 (04R)", "passive", "L", 11.43),
            ("5", "5: FRONT_RX (05Q)", "passive", "L", 8.89),
            ("6", "6: FRONT_TX (05R)", "passive", "L", 6.35),
            ("7", "7: TAIL_STOP (06Q)", "passive", "L", 3.81),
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

    # v2.0 10-pin inter-floor header XP1 on LEFT edge (06A..10B on both BB1 & BB2, mouth facing -X, 1-to-1!)
    xp1_spec = [
        ("1", "1: STR_IN4 (06A)", "passive", 11.43),
        ("2", "2: STR_IN3 (06B)", "passive", 8.89),
        ("3", "3: DRV_IN2 (07A)", "passive", 6.35),
        ("4", "4: DRV_IN1 (07B)", "passive", 3.81),
        ("5", "5: GND (08A)", "passive", 1.27),
        ("6", "6: INA_ALE (08B)", "passive", -1.27),
        ("7", "7: I2C_SCL (09A)", "passive", -3.81),
        ("8", "8: I2C_SDA (09B)", "passive", -6.35),
        ("9", "9: +3V3_IO (10A)", "passive", -8.89),
        ("10", "10: +5V_LOGIC (10B)", "passive", -11.43),
    ]
    xp1_spec_type = {"R": {"5": "power_out"}}  # on BB2, XP1:5 is where ground enters the board
    for xp1_name, xp1_side in (("Conn_J_STACK_10P", "L"), ("Conn_J_STACK_10P_R", "R")):
        symbols.append(make_box_symbol(
            xp1_name, "XP", 27.94, 27.94,
            [(num, lbl, xp1_spec_type.get(xp1_side, {}).get(num, pt), xp1_side, py) for num, lbl, pt, py in xp1_spec],
        ))

    # v2.0 5-pin inter-stack bridge XP2 (BB2 01M..01Q) <-> FB1 (20F..20J), 1-to-1
    symbols.append(make_box_symbol(
        "Conn_Bridge_5P_L", "XP", 25.40, 15.24,
        [
            ("1", "1: GND (01M)", "passive", "L", 5.08),
            ("2", "2: +5V_CAM (01N)", "passive", "L", 2.54),
            ("3", "3: FRONT_TX (01O)", "passive", "L", 0.00),
            ("4", "4: FRONT_RX (01P)", "passive", "L", -2.54),
            ("5", "5: RADAR_OUT (01Q)", "passive", "L", -5.08),
        ],
    ))
    # FB1 receiver side ("R" = rear socket); pins face left toward R9/R10 and the radar.
    symbols.append(make_box_symbol(
        "Conn_Bridge_5P_R", "XP", 25.40, 30.48,
        [
            ("1", "1: GND (20F)", "power_out", "L", 10.16),
            ("2", "2: +5V_CAM (20G)", "power_out", "L", 5.08),
            ("3", "3: FRONT_TX (20H)", "passive", "L", 0.00),
            ("4", "4: FRONT_RX (20I)", "passive", "L", -7.62),
            ("5", "5: RADAR_OUT (20J)", "passive", "L", -12.70),
        ],
    ))

    # v2.0 front stack 10-pin XF1 (ZL231-10KG + AWP-10, 08A..12B on both FB1 and FB2, 1-to-1).
    xf1_pins = [
        ("1", "HEAD_CTRL (08A)"), ("2", "TURN_FL_CTRL (08B)"), ("3", "TURN_FR_CTRL (09A)"), ("4", "GND (09B)"),
        ("5", "NOSE_SCL (10A)"), ("6", "NOSE_SDA (10B)"), ("7", "+3V3_CAM (11A)"), ("8", "CAM_RX0 (11B)"),
        ("9", "CAM_TX0 (12A)"), ("10", "+5V_CAM (12B)"),
    ]
    # FB1: numeric order, pins face right; +3V3 arrives from FB2, so FB1 XF1:7 is the source.
    symbols.append(make_box_symbol(
        "Conn_XF1_10P_R", "XF", 30.48, 50.80,
        [
            (num, f"{num}: {name}", "power_out" if num == "7" else "passive", "R", round(22.86 - 5.08 * i, 2))
            for i, (num, name) in enumerate(xf1_pins)
        ],
    ))
    # FB2: pins face left, placed level with the ESP32-CAM pins; GND and +5V arrive from FB1.
    xf1_fb2_y = {"7": 27.94, "5": 20.32, "6": 17.78, "1": 7.62, "2": 0.0, "3": -5.08,
                 "4": -12.70, "9": -20.32, "8": -25.40, "10": -30.48}
    symbols.append(make_box_symbol(
        "Conn_XF1_10P_L", "XF", 30.48, 66.04,
        [
            (num, f"{num}: {name}", "power_out" if num in ("4", "10") else "passive", "L", xf1_fb2_y[num])
            for num, name in xf1_pins
        ],
    ))

    # v2.0 5-pin front inter-floor header XF1 (10N..14N right edge of F1 & F2, 1-to-1)
    symbols.append(make_box_symbol(
        "Conn_Front_5P", "XF", 25.40, 17.78,
        [
            ("1", "1: GND (10N)", "passive", "L", 5.08),
            ("2", "2: CAM_SERVO (11N)", "passive", "L", 2.54),
            ("3", "3: +5V_CAM (12N)", "passive", "L", 0.00),
            ("4", "4: CAM_TX (13N)", "passive", "L", -2.54),
            ("5", "5: CAM_RX (14N)", "passive", "L", -5.08),
        ],
    ))

    symbols.append(make_box_symbol(
        "Conn_J_NOSE_14P", "XP", 30.48, 40.64,
        [
            ("1", "1: GND (02P/W1)", "passive", "L", 16.51),
            ("2", "2: CAM_TX (01P/W2)", "passive", "L", 13.97),
            ("3", "3: CAM_RX (02O/W3)", "passive", "L", 11.43),
            ("4", "4: CAM_SERVO (01O/W4)", "passive", "L", 8.89),
            ("5", "5: HL1_CTRL (02N/W5)", "passive", "L", 6.35),
            ("6", "6: XSHUT_F (01N/W6)", "passive", "L", 3.81),
            ("7", "7: I2C_SDA (02M/W7)", "passive", "L", 1.27),
            ("8", "8: I2C_SCL (01M/W8)", "passive", "L", -1.27),
            ("9", "9: +3V3_IO (02L/W9)", "passive", "L", -3.81),
            ("10", "10: SR505_OUT (01L/W10)", "passive", "L", -6.35),
            ("11", "11: +5V_LOGIC (02K/W11)", "passive", "L", -8.89),
            ("12", "12: +5V_CAM (01K/W12)", "passive", "L", -11.43),
            ("13", "13: +5V_CAM (02J/W13)", "passive", "L", -13.97),
            ("14", "14: GND (01J/W14)", "passive", "L", -16.51),
        ],
    ))

    # Mirrored pin order on F1 rear under-board header XP2_IN (wire j -> pin 15 - j)
    symbols.append(make_box_symbol(
        "Conn_J_NOSE_14P_IN", "XP", 25.40, 40.64,
        [
            ("1", "1: GND (19D/W14)", "passive", "R", 16.51),
            ("2", "2: +5V_CAM (20D/W13)", "passive", "R", 13.97),
            ("3", "3: +5V_CAM (19E/W12)", "passive", "R", 11.43),
            ("4", "4: +5V_LOGIC (20E/W11)", "passive", "R", 8.89),
            ("5", "5: SR505_OUT (19F/W10)", "passive", "R", 6.35),
            ("6", "6: +3V3_IO (20F/W9)", "passive", "R", 3.81),
            ("7", "7: I2C_SCL (19G/W8)", "passive", "R", 1.27),
            ("8", "8: I2C_SDA (20G/W7)", "passive", "R", -1.27),
            ("9", "9: XSHUT_F (19H/W6)", "passive", "R", -3.81),
            ("10", "10: HL1_CTRL (20H/W5)", "passive", "R", -6.35),
            ("11", "11: CAM_SERVO (19I/W4)", "passive", "R", -8.89),
            ("12", "12: CAM_RX (20I/W3)", "passive", "R", -11.43),
            ("13", "13: CAM_TX (19J/W2)", "passive", "R", -13.97),
            ("14", "14: GND (20J/W1)", "passive", "R", -16.51),
        ],
    ))

    # Front stack 10-pin vertical right-edge IDC header XF1 (10M..14N, 1-to-1)
    symbols.append(make_box_symbol(
        "Conn_J_FRONT_10P", "XF", 25.40, 30.48,
        [
            ("1", "1: GND (10M)", "passive", "L", 11.43),
            ("2", "2: CAM_SERVO (10N)", "passive", "L", 8.89),
            ("3", "3: +5V_LOGIC (11M)", "passive", "L", 6.35),
            ("4", "4: +3V3_IO (11N)", "passive", "L", 3.81),
            ("5", "5: I2C_SCL (12M)", "passive", "L", 1.27),
            ("6", "6: I2C_SDA (12N)", "passive", "L", -1.27),
            ("7", "7: CAM_TX (13M)", "passive", "L", -3.81),
            ("8", "8: CAM_RX (13N)", "passive", "L", -6.35),
            ("9", "9: +5V_CAM (14M)", "passive", "L", -8.89),
            ("10", "10: GND (14N)", "passive", "L", -11.43),
        ],
    ))

    symbols.append(make_box_symbol(
        "Conn_2Pin_R", "XS", 17.78, 10.16,
        [("1", "1 (+)", "passive", "R", 2.54), ("2", "2 (-)", "passive", "R", -2.54)],
    ))
    # Reversible H-bridge outputs: no fixed (+)/(-) on motor connectors or motors.
    symbols.append(
        '\t(symbol "Conn_2Pin_Motor_Inline"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 0) (hide yes))\n'
        '\t\t(exclude_from_sim no)\n'
        '\t\t(in_bom yes)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "J" (at 0 7.62 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27) bold)))\n'
        '\t\t(property "Value" "Motor" (at 0 -7.62 0) (effects (font (face "DejaVu Sans") (size 1.15 1.15))))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(symbol "Conn_2Pin_Motor_Inline_0_1"\n'
        '\t\t\t(rectangle (start -2.54 5.08) (end 2.54 -5.08) (stroke (width 0.254) (type default)) (fill (type background)))\n'
        '\t\t\t(rectangle (start -1.27 3.81) (end 1.27 1.27) (stroke (width 0.22) (type default)) (fill (type background)))\n'
        '\t\t\t(circle (center 0 -2.54) (radius 1.27) (stroke (width 0.22) (type default)) (fill (type background)))\n'
        '\t\t)\n'
        '\t\t(symbol "Conn_2Pin_Motor_Inline_1_1"\n'
        '\t\t\t(pin passive line (at 0 2.54 0) (length 0) (name "1 (±)" (effects (font (face "DejaVu Sans") (size 1.0 1.0)))) (number "1" (effects (font (face "DejaVu Sans") (size 1.0 1.0)))))\n'
        '\t\t\t(pin passive line (at 0 -2.54 0) (length 0) (name "2 (∓)" (effects (font (face "DejaVu Sans") (size 1.0 1.0)))) (number "2" (effects (font (face "DejaVu Sans") (size 1.0 1.0)))))\n'
        '\t\t)\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )
    symbols.append(
        '\t(symbol "Motor_DC_Bi"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 1.016))\n'
        '\t\t(exclude_from_sim no)\n'
        '\t\t(in_bom yes)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "M" (at 7.62 1.27 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27) bold) (justify left)))\n'
        '\t\t(property "Value" "Motor_DC_Bi" (at 7.62 -1.27 0) (effects (font (face "DejaVu Sans") (size 1.15 1.15)) (justify left)))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(symbol "Motor_DC_Bi_0_1"\n'
        '\t\t\t(circle (center 0 0) (radius 5.08) (stroke (width 0.254) (type default)) (fill (type background)))\n'
        '\t\t\t(polyline (pts (xy -5.08 2.54) (xy -4.399 2.54)) (stroke (width 0.152) (type default)) (fill (type none)))\n'
        '\t\t\t(polyline (pts (xy -5.08 -2.54) (xy -4.399 -2.54)) (stroke (width 0.152) (type default)) (fill (type none)))\n'
        '\t\t\t(polyline (pts (xy -1.524 2.54) (xy -1.524 3.556) (xy 1.524 3.556) (xy 1.524 2.54)) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '\t\t\t(polyline (pts (xy -1.524 -2.54) (xy -1.524 -3.556) (xy 1.524 -3.556) (xy 1.524 -2.54)) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '\t\t\t(text "M" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 2.54 2.54) bold)))\n'
        '\t\t)\n'
        '\t\t(symbol "Motor_DC_Bi_1_1"\n'
        '\t\t\t(pin passive line (at -7.62 2.54 0) (length 2.54) (name "±" (effects (font (face "DejaVu Sans") (size 1.27 1.27)))) (number "1" (effects (font (face "DejaVu Sans") (size 1.27 1.27)))))\n'
        '\t\t\t(pin passive line (at -7.62 -2.54 0) (length 2.54) (name "∓" (effects (font (face "DejaVu Sans") (size 1.27 1.27)))) (number "2" (effects (font (face "DejaVu Sans") (size 1.27 1.27)))))\n'
        '\t\t)\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )
    symbols.append(
        '\t(symbol "Conn_2Pin_Bat"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 0) (hide yes))\n'
        '\t\t(exclude_from_sim no)\n'
        '\t\t(in_bom yes)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "J" (at 0 7.62 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27) bold)))\n'
        '\t\t(property "Value" "DT-166-5,0-2P" (at 0 -7.62 0) (effects (font (face "DejaVu Sans") (size 1.15 1.15))))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(symbol "Conn_2Pin_Bat_0_1"\n'
        '\t\t\t(rectangle (start -2.54 5.08) (end 2.54 -5.08) (stroke (width 0.254) (type default)) (fill (type background)))\n'
        '\t\t\t(polyline (pts (xy -2.54 0) (xy 2.54 0)) (stroke (width 0.16) (type default)) (fill (type none)))\n'
        '\t\t\t(circle (center 0 2.54) (radius 1.27) (stroke (width 0.22) (type default)) (fill (type background)))\n'
        '\t\t\t(polyline (pts (xy -0.85 1.69) (xy 0.85 3.39)) (stroke (width 0.18) (type default)) (fill (type none)))\n'
        '\t\t\t(circle (center 0 -2.54) (radius 1.27) (stroke (width 0.22) (type default)) (fill (type background)))\n'
        '\t\t\t(polyline (pts (xy -0.85 -3.39) (xy 0.85 -1.69)) (stroke (width 0.18) (type default)) (fill (type none)))\n'
        '\t\t)\n'
        '\t\t(symbol "Conn_2Pin_Bat_1_1"\n'
        '\t\t\t(pin passive line (at 0 2.54 0) (length 0) (name "1 (+BAT)" (effects (font (face "DejaVu Sans") (size 1.0 1.0)))) (number "1" (effects (font (face "DejaVu Sans") (size 1.0 1.0)))))\n'
        '\t\t\t(pin power_out line (at 0 -2.54 0) (length 0) (name "2 (GND)" (effects (font (face "DejaVu Sans") (size 1.0 1.0)))) (number "2" (effects (font (face "DejaVu Sans") (size 1.0 1.0)))))\n'
        '\t\t)\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )
    symbols.append(make_box_symbol(
        "Conn_3Pin_Bat", "J", 17.78, 12.70,
        [
            ("1", "1 (+BAT)", "passive", "R", 2.54),
            ("2", "2 (GND1)", "passive", "R", 0.00),
            ("3", "3 (GND2)", "passive", "R", -2.54),
        ],
    ))

    symbols.append(make_box_symbol(
        "ESP32_30Pin_Host", "U", 48.26, 53.34,
        [
            ("L15", "VIN [L15]", "power_in", "L", 22.86),
            ("L4", "D34/INA_ALE [L4]", "input", "L", 15.24),
            ("L5", "D35/RADAR [L5]", "input", "L", 12.70),
            ("L6", "D32/BUZZER [L6]", "output", "L", 7.62),
            ("L8", "D25/DRV1 [L8]", "output", "L", 0.00),
            ("L9", "D26/DRV2 [L9]", "output", "L", -2.54),
            ("L10", "D27/STR3 [L10]", "output", "L", -5.08),
            ("L7", "D33/STR4 [L7]", "output", "L", -7.62),
            ("L11", "D14/TURN_RL [L11]", "output", "L", -12.70),
            ("L13", "D13/IMU_INT [L13]", "input", "L", -17.78),
            ("L14", "GND [L14]", "power_in", "L", -22.86),
            ("R15", "3V3 [R15]", "power_out", "R", 22.86),
            ("R2", "D22/SCL [R2]", "output", "R", 15.24),
            ("R5", "D21/SDA [R5]", "bidirectional", "R", 12.70),
            ("R6", "D19/XSH_R [R6]", "output", "R", 5.08),
            ("R8", "D5/TAIL_STOP [R8]", "output", "R", 0.00),
            ("R7", "D18/REV_WHT [R7]", "output", "R", -2.54),
            ("R1", "D23/TURN_RR [R1]", "output", "R", -7.62),
            ("R9", "D17/FRONT_TX [R9]", "output", "R", -15.24),
            ("R10", "D16/FRONT_RX [R10]", "input", "R", -17.78),
            ("R14", "GND [R14]", "power_in", "R", -22.86),
        ],
    ))

    symbols.append(make_box_symbol(
        "Buzzer_Passive_2P", "BZ", 20.32, 10.16,
        [
            ("1", "1 (+ PWM)", "passive", "L", 2.54),
            ("2", "2 (- GND)", "passive", "L", -2.54),
        ],
    ))

    # Inline (pass-through) rear light header: each contact takes the board wire on the left
    # and the off-board LED wire on the right.
    rear_pins = [("1", 15.24), ("2", 7.62), ("3", 0.0), ("4", -7.62), ("5", -15.24)]
    symbols.append(
        '\t(symbol "Conn_Rear_Light_5P_Inline"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 0) (hide yes))\n'
        '\t\t(exclude_from_sim no)\n'
        '\t\t(in_bom yes)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "J" (at 0 20.32 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27) bold)))\n'
        '\t\t(property "Value" "J_REAR" (at 0 -20.32 0) (effects (font (face "DejaVu Sans") (size 1.15 1.15))))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (face "DejaVu Sans") (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(symbol "Conn_Rear_Light_5P_Inline_0_1"\n'
        '\t\t\t(rectangle (start -2.54 17.78) (end 2.54 -17.78) (stroke (width 0.254) (type default)) (fill (type background)))\n'
        + "".join(
            f'\t\t\t(text "{num}" (at 0 {py + 1.27:g} 0) (effects (font (face "DejaVu Sans") (size 1.0 1.0))))\n'
            for num, py in rear_pins
        )
        + '\t\t)\n'
        '\t\t(symbol "Conn_Rear_Light_5P_Inline_1_1"\n'
        + "".join(
            f'\t\t\t(pin passive line (at 0 {py:g} 0) (length 0) (name "{num}" (effects (font (face "DejaVu Sans") (size 1.0 1.0)))) (number "{num}" (effects (font (face "DejaVu Sans") (size 1.0 1.0)))))\n'
            for num, py in rear_pins
        )
        + '\t\t)\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )

    symbols.append(make_box_symbol(
        "ESP32_CAM_Nose", "U", 43.18, 43.18,
        [
            ("5V",   "5V [15L]", "power_in", "L", 17.78),
            ("U0R",  "GPIO3/U0R [10C]", "input", "L", 7.62),
            ("U0T",  "GPIO1/U0T [09C]", "output", "L", 2.54),
            ("IO0",  "GPIO0/BOOT [13C]", "bidirectional", "L", -5.08),
            ("G0",   "GND [08C]", "power_in", "L", -12.70),
            ("G1",   "GND [12C]", "power_in", "L", -15.24),
            ("G2",   "GND [14L]", "power_in", "L", -17.78),
            ("3V3",  "3V3_OUT [15C]", "power_out", "R", 17.78),
            ("IO15", "GPIO15/SCL [11L]", "output", "R", 10.16),
            ("IO13", "GPIO13/SDA [12L]", "bidirectional", "R", 7.62),
            ("IO14", "GPIO14/HEAD [10L]", "output", "R", -2.54),
            ("IO12", "GPIO12/TURN_FL [13L]", "output", "R", -10.16),
            ("IO2",  "GPIO2/TURN_FR [09L]", "output", "R", -15.24),
        ],
    ))

    # v2.0 Front Nose I/O Co-Processor: ESP32-C3 SuperMini (transverse 2x8 sockets at 09C..09J & 15C..15J)
    symbols.append(make_box_symbol(
        "ESP32_C3_SuperMini", "U", 43.18, 43.18,
        [
            ("T1", "5V [09C]", "power_in", "L", 17.78),
            ("T5", "IO3/SR505 [09G]", "input", "L", 7.62),
            ("B7", "IO20/RX0 [15I]", "input", "L", -5.08),
            ("B8", "IO21/TX0 [15J]", "output", "L", -10.16),
            ("T2", "GND [09D]", "power_in", "L", -17.78),
            ("T3", "3V3 [09E]", "power_out", "R", 17.78),
            ("B5", "IO9/SCL [15G]", "output", "R", 10.16),
            ("B4", "IO8/SDA [15F]", "bidirectional", "R", 7.62),
            ("B2", "IO6/XSH_F [15D]", "output", "R", 5.08),
            ("B6", "IO10/HL1 [15H]", "output", "R", -2.54),
            ("B3", "IO7/SERVO [15E]", "output", "R", -7.62),
            ("T7", "IO1/CAM_TX [09I]", "output", "R", -12.70),
            ("T8", "IO0/CAM_RX [09J]", "input", "R", -15.24),
        ],
    ))

    symbols.append(make_box_symbol(
        "GY_MAX4466", "U", 20.32, 12.70,
        [("1", "VCC", "power_in", "L", 3.81), ("2", "GND", "power_in", "L", -3.81), ("3", "OUT", "output", "R", 0.0)],
    ))
    symbols.append(make_box_symbol(
        "SS41F_Hall", "U", 20.32, 12.70,
        [("1", "VCC (5V)", "power_in", "L", 3.81), ("2", "GND", "power_in", "L", -3.81), ("3", "OUT (OC)", "open_collector", "R", 0.0)],
    ))
    symbols.append(make_box_symbol(
        "RCWL_0516_5P", "U", 22.86, 15.24,
        [
            ("1", "3V3 (NC)", "passive", "L", 5.08),
            ("4", "VIN (5V)", "power_in", "L", 0.0),
            ("2", "GND", "power_in", "L", -5.08),
            ("3", "OUT (3V3)", "output", "R", 0.0),
            ("5", "CDS (NC)", "passive", "R", -5.08),
        ],
    ))
    symbols.append(make_box_symbol(
        "SR505_PIR", "U", 20.32, 12.70,
        [("1", "VIN (5V)", "power_in", "L", 3.81), ("2", "OUT (3V3)", "output", "R", 0.0), ("3", "GND", "power_in", "L", -3.81)],
    ))
    symbols.append(make_box_symbol(
        "SG90_Servo", "M", 20.32, 12.70,
        [("1", "GND", "power_in", "L", -3.81), ("2", "+5V_CAM", "power_in", "L", 3.81), ("3", "PWM", "input", "L", 0.0)],
    ))

    symbols.append(make_box_symbol(
        "VL53L0X_ToF", "U", 22.86, 15.24,
        [
            ("1", "VIN", "power_in", "L", 5.08),
            ("3", "SCL", "input", "L", 2.54),
            ("4", "SDA", "bidirectional", "L", 0.0),
            ("6", "XSHUT", "input", "L", -2.54),
            ("2", "GND", "power_in", "L", -5.08),
            ("5", "GPIO1", "output", "R", 0.0),
        ],
    ))
    symbols.append(make_box_symbol(
        "LSM6DS3_IMU", "U", 22.86, 25.40,
        [
            ("2", "3V3", "power_in", "L", 5.08),
            ("4", "SCL", "input", "L", 2.54),
            ("5", "SDA", "bidirectional", "L", 0.0),
            ("10", "INT1", "output", "L", -2.54),
            ("3", "GND", "power_in", "L", -5.08),
            ("6", "CS", "input", "R", 10.16),
            ("1", "VIN", "passive", "R", 5.08),
            ("8", "OCS", "passive", "R", 2.54),
            ("9", "INT2", "passive", "R", 0.0),
            ("11", "SCX", "passive", "R", -2.54),
            ("12", "SDX", "passive", "R", -5.08),
            ("7", "SAO", "input", "R", -10.16),
        ],
    ))
    symbols.append(make_box_symbol(
        "HW127_Compass", "U", 22.86, 12.70,
        [
            ("1", "VCC", "power_in", "L", 3.81),
            ("3", "SCL", "input", "L", 1.27),
            ("4", "SDA", "bidirectional", "L", -1.27),
            ("2", "GND", "power_in", "L", -3.81),
            ("5", "DRDY", "output", "R", 0.0),
        ],
    ))
    symbols.append(make_box_symbol(
        "OLED_SSD1306_4P", "U", 22.86, 12.70,
        [
            ("1", "GND", "power_in", "L", -3.81),
            ("2", "VCC (3V3)", "power_in", "L", 3.81),
            ("3", "SCL", "input", "L", 1.27),
            ("4", "SDA", "bidirectional", "L", -1.27),
        ],
    ))
    symbols.append(make_box_symbol(
        "ESP32_CAM_OV2640", "U", 27.94, 20.32,
        [
            ("1", "5V", "power_in", "L", 7.62),
            ("2", "U0R (GPIO3)", "input", "L", 2.54),
            ("3", "U0T (GPIO1)", "output", "L", -2.54),
            ("4", "GND", "power_in", "L", -7.62),
        ],
    ))

    symbols.append(make_box_symbol(
        "OEM_SY_C51001R_DL", "A", 43.18, 35.56,
        [
            ("1", "B+ (3.6V)", "power_in", "L", 10.16),
            ("2", "B- (GND)", "power_in", "L", -10.16),
            ("3", "M1+ (red)", "output", "R", 12.70),
            ("4", "M1- (blk)", "output", "R", 5.08),
            ("5", "MR (yel)", "output", "R", -5.08),
            ("6", "ML (wht)", "output", "R", -12.70),
        ],
    ))
    symbols.append(make_box_symbol(
        "ESP32_PoC_Bench", "U", 40.64, 43.18,
        [
            ("1", "USB_5V (in)", "power_in", "L", 15.24),
            ("2", "3V3 (out)", "power_out", "R", 15.24),
            ("3", "GND", "power_in", "L", -15.24),
            ("4", "D21 (SDA)", "bidirectional", "R", 7.62),
            ("5", "D22 (SCL)", "output", "R", 10.16),
            ("6", "D25 (IN1)", "output", "R", -2.54),
            ("7", "D26 (IN2)", "output", "R", -7.62),
            ("8", "D27 (IN3)", "output", "R", -12.70),
            ("9", "D33 (IN4)", "output", "R", -17.78),
        ],
    ))
    symbols.append(make_box_symbol(
        "ESP32_PoC_Auto", "U", 40.64, 48.26,
        [
            ("1", "VIN (5V)", "power_in", "L", 17.78),
            ("2", "D34 (INA_ALE)", "input", "L", -2.54),
            ("3", "GND", "power_in", "L", -17.78),
            ("4", "3V3 (out)", "power_out", "R", 17.78),
            ("5", "D22 (SCL)", "output", "R", 10.16),
            ("6", "D21 (SDA)", "bidirectional", "R", 5.08),
            ("7", "D25 (DRV1)", "output", "R", -5.08),
            ("8", "D26 (DRV2)", "output", "R", -10.16),
            ("9", "D27 (STR3)", "output", "R", -15.24),
            ("10", "D33 (STR4)", "output", "R", -20.32),
        ],
    ))
    symbols.append(make_box_symbol(
        "MX1508_PoC_Bench", "U", 30.48, 33.02,
        [
            ("1", "+ (VDD)", "power_in", "L", 12.70),
            ("2", "IN1", "input", "L", 7.62),
            ("3", "IN2", "input", "L", 2.54),
            ("4", "IN3", "input", "L", -2.54),
            ("5", "IN4", "input", "L", -7.62),
            ("6", "- (GND)", "power_in", "L", -12.70),
            ("7", "MOTOR_A1", "output", "R", 10.16),
            ("8", "MOTOR_A2", "output", "R", 5.08),
            ("9", "MOTOR_B1", "output", "R", -5.08),
            ("10", "MOTOR_B2", "output", "R", -10.16),
        ],
    ))

    # Inline schematic-transparent insulated wire jumper (total span 5.08 mm: Pin 1 at -2.54, Pin 2 at +2.54)
    symbols.append(
        '\t(symbol "WireJumper"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 0) (hide yes))\n'
        '\t\t(exclude_from_sim no)\n'
        '\t\t(in_bom no)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "JW" (at 0 1.27 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Value" "WireJumper" (at 0 -1.27 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(symbol "WireJumper_0_1"\n'
        '\t\t\t(polyline (pts (xy -1.27 0) (xy 1.27 0)) (stroke (width 0.1524) (type default)) (fill (type none)))\n'
        '\t\t)\n'
        '\t\t(symbol "WireJumper_1_1"\n'
        '\t\t\t(pin passive line (at -2.54 0 0) (length 1.27) (name "1" (effects (font (size 1.0 1.0)))) (number "1" (effects (font (size 1.0 1.0)))))\n'
        '\t\t\t(pin passive line (at 2.54 0 180) (length 1.27) (name "2" (effects (font (size 1.0 1.0)))) (number "2" (effects (font (size 1.0 1.0)))))\n'
        '\t\t)\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )

    symbols.append(
        '\t(symbol "WireJumper_Pwr"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 0) (hide yes))\n'
        '\t\t(exclude_from_sim no)\n'
        '\t\t(in_bom no)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "JW" (at 0 1.27 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Value" "WireJumper" (at 0 -1.27 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(symbol "WireJumper_Pwr_0_1"\n'
        '\t\t\t(polyline (pts (xy -1.27 0) (xy 1.27 0)) (stroke (width 0.1524) (type default)) (fill (type none)))\n'
        '\t\t)\n'
        '\t\t(symbol "WireJumper_Pwr_1_1"\n'
        '\t\t\t(pin passive line (at -2.54 0 0) (length 1.27) (name "1" (effects (font (size 1.0 1.0)))) (number "1" (effects (font (size 1.0 1.0)))))\n'
        '\t\t\t(pin power_out line (at 2.54 0 180) (length 1.27) (name "2" (effects (font (size 1.0 1.0)))) (number "2" (effects (font (size 1.0 1.0)))))\n'
        '\t\t)\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )

    # Same jumper with pin 1 as the driving side (BB1 JW11: pad 1 sits at U1:VCC 19L).
    symbols.append(
        symbols[-1]
        .replace("WireJumper_Pwr", "WireJumper_Pwr1")
        .replace("(pin passive line (at -2.54", "(pin power_out line (at -2.54")
        .replace("(pin power_out line (at 2.54", "(pin passive line (at 2.54")
    )

    # Native horizontal & vertical resistor symbols with crisp DejaVu Sans labels!
    symbols.append(
        '\t(symbol "R_H"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 0) (hide yes))\n'
        '\t\t(exclude_from_sim no)\n'
        '\t\t(in_bom yes)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "R" (at 0 2.6 0) (effects (font (face "DejaVu Sans") (size 1.15 1.15) bold)))\n'
        '\t\t(property "Value" "R" (at 0 -2.8 0) (effects (font (face "DejaVu Sans") (size 1.05 1.05))))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(symbol "R_H_0_1"\n'
        '\t\t\t(rectangle (start -2.54 1.016) (end 2.54 -1.016) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '\t\t)\n'
        '\t\t(symbol "R_H_1_1"\n'
        '\t\t\t(pin passive line (at -5.08 0 0) (length 2.54) (name "1" (effects (font (size 1.0 1.0)))) (number "1" (effects (font (size 1.0 1.0)))))\n'
        '\t\t\t(pin passive line (at 5.08 0 180) (length 2.54) (name "2" (effects (font (size 1.0 1.0)))) (number "2" (effects (font (size 1.0 1.0)))))\n'
        '\t\t)\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )
    symbols.append(
        '\t(symbol "R_V"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 0) (hide yes))\n'
        '\t\t(exclude_from_sim no)\n'
        '\t\t(in_bom yes)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "R" (at 1.8 1.2 0) (effects (font (face "DejaVu Sans") (size 1.15 1.15) bold) (justify left)))\n'
        '\t\t(property "Value" "R" (at 1.8 -1.2 0) (effects (font (face "DejaVu Sans") (size 1.05 1.05)) (justify left)))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(symbol "R_V_0_1"\n'
        '\t\t\t(rectangle (start -1.016 2.54) (end 1.016 -2.54) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '\t\t)\n'
        '\t\t(symbol "R_V_1_1"\n'
        '\t\t\t(pin passive line (at 0 3.81 270) (length 1.27) (name "1" (effects (font (size 1.0 1.0)))) (number "1" (effects (font (size 1.0 1.0)))))\n'
        '\t\t\t(pin passive line (at 0 -3.81 90) (length 1.27) (name "2" (effects (font (size 1.0 1.0)))) (number "2" (effects (font (size 1.0 1.0)))))\n'
        '\t\t)\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )

    # Right-facing multimeter test point (circle on left, Pin 1 exiting cleanly to the right at +2.54)
    symbols.append(
        '\t(symbol "TestPoint_R"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 0) (hide yes))\n'
        '\t\t(exclude_from_sim no)\n'
        '\t\t(in_bom yes)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "TP" (at -1.0 2.4 0) (effects (font (size 1.27 1.27) bold)))\n'
        '\t\t(property "Value" "TP" (at -1.0 -2.4 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(symbol "TestPoint_R_0_1"\n'
        '\t\t\t(circle (center -0.889 0) (radius 0.889) (stroke (width 0.254) (type default)) (fill (type none)))\n'
        '\t\t)\n'
        '\t\t(symbol "TestPoint_R_1_1"\n'
        '\t\t\t(pin passive line (at 2.54 0 180) (length 2.54) (name "1" (effects (font (size 1.0 1.0)))) (number "1" (effects (font (size 1.0 1.0)))))\n'
        '\t\t)\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )

    # Zero-pin mechanical perfboard carrier sync symbol
    symbols.append(
        '\t(symbol "Mechanical_Sync"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 0))\n'
        '\t\t(exclude_from_sim yes)\n'
        '\t\t(in_bom no)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "H" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Value" "Perfboard" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
        '\t\t(symbol "Mechanical_Sync_0_1")\n'
        '\t\t(symbol "Mechanical_Sync_1_1")\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )

    content = (
        "(kicad_symbol_lib\n"
        "\t(version 20251024)\n"
        '\t(generator "cada_kicad11_libgen")\n'
        '\t(generator_version "11.0")\n'
        + "\n".join(symbols)
        + "\n)\n"
    )
    SYM_PATH.write_text(content, encoding="utf-8")
    print(f"[OK] Generated {SYM_PATH} ({len(symbols)} symbols)")


# ==============================================================================
# 2. Footprint Library (CadaCar.pretty/*.kicad_mod) with Extruded 3D Bodies
# ==============================================================================
def write_footprint(
    name: str,
    ref: str,
    fab_rect: tuple[float, float, float, float],
    pads: Iterable[tuple[str, float, float, str, float, float]],
    *,
    height_mm: float = 8.0,
    gap_mm: float = 0.0,
    color: tuple[float, float, float, float] = (0.15, 0.25, 0.45, 1.0),
    silk_extra: list[str] | None = None,
    fab_extra: list[str] | None = None,
    ref_pos: tuple[float, float] | None = None,
    val_pos: tuple[float, float] | None = None,
    ref_size: float | None = None,
    val_size: float | None = None,
    show_b_fab_text: bool = True,
    crtyd_rect: tuple[float, float, float, float] | None = None,
    joined_pads: bool = False,
    descr: str = "",
) -> None:
    """Write a KiCad 11 .kicad_mod footprint with detailed F.Fab & mirrored B.Fab outlines + Extruded 3D Body.

    pads tuple: (pad_num, x_mm, y_mm, shape['rect'|'circle'|'oval'|'smd'|'smd_oval'], size_mm, drill_mm)
    'smd*' pads are F.Cu only (no drill); 'smd_oval' takes size_mm as (width, height).
    joined_pads: same-numbered pads are connected by the module's own copper.
    Use pad_num="" for unnumbered mechanical socket holes (e.g. unused ESP32 pins).
    """
    x0, y0, x1, y1 = fab_rect
    w_box = x1 - x0
    h_box = y1 - y0
    cx = (x0 + x1) / 2.0
    cy = (y0 + y1) / 2.0
    # Assembly-drawing standard: show ONLY concise Reference designator (U1, C1, XP1, J1...) on F.Fab & mirrored B.Fab.
    # Full nomenclature, values, and soldering guidance live in the documentation tables, keeping the board clean!
    if ref_pos:
        rx, ry = ref_pos
    elif w_box >= 5.0 and h_box >= 4.0:
        rx, ry = cx, cy
    else:
        rx, ry = cx, y0 - 0.9
    vx, vy = val_pos if val_pos else (cx, y1 + 0.9)

    ref_sz = ref_size if ref_size is not None else (1.25 if (w_box >= 8.0 and h_box >= 8.0) else 0.92)
    val_sz = val_size if val_size is not None else 0.72
    if crtyd_rect is not None:
        cx0, cy0, cx1, cy1 = crtyd_rect
    else:
        cx0, cy0, cx1, cy1 = (x0 + 0.05, y0 + 0.05, x1 - 0.05, y1 - 0.05) if w_box > 1.0 else (x0, y0, x1, y1)

    lines = [
        f'(footprint "{name}"',
        '  (version 20241229)',
        '  (generator "cada_kicad11_libgen")',
        '  (generator_version "11.0")',
        '  (layer "F.Cu")',
        f'  (descr "{descr or name}")',
        f'  (property "Reference" "{ref}" (at {rx:.3f} {ry:.3f} 0) (layer "F.Fab") (effects (font (size {ref_sz:.2f} {ref_sz:.2f}) (thickness 0.17))))',
        f'  (property "Value" "{name}" (at {vx:.3f} {vy:.3f} 0) (layer "F.Fab") (hide yes) (effects (font (size {val_sz:.2f} {val_sz:.2f}) (thickness 0.14))))',
        # Front component outline (solid) + Back solder-side ghost outline (dashed on B.Fab so bottom-mirrored.svg shows every module)
        f'  (fp_rect (start {x0:.3f} {y0:.3f}) (end {x1:.3f} {y1:.3f}) (stroke (width 0.18) (type solid)) (fill none) (layer "F.Fab"))',
        f'  (fp_rect (start {x0:.3f} {y0:.3f}) (end {x1:.3f} {y1:.3f}) (stroke (width 0.12) (type dash)) (fill none) (layer "B.Fab"))',
    ]
    if show_b_fab_text:
        # Mirrored Reference only on B.Fab so bottom-mirrored.svg (exported with --mirror) reads left-to-right cleanly!
        lines.append(
            f'  (fp_text user "${{REFERENCE}}" (at {rx:.3f} {ry:.3f} 0) (layer "B.Fab") (effects (font (size {ref_sz:.2f} {ref_sz:.2f}) (thickness 0.17)) (justify mirror)))'
        )
    lines.append(
        f'  (fp_rect (start {cx0:.3f} {cy0:.3f}) (end {cx1:.3f} {cy1:.3f}) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))'
    )
    if silk_extra:
        lines.extend(f"  {s}" for s in silk_extra)
    if fab_extra:
        lines.extend(f"  {s}" for s in fab_extra)

    for pnum, px, py, shape, sz, drill in pads:
        if pnum == "NP":
            lines.append(
                f'  (pad "" np_thru_hole circle (at {px:.3f} {py:.3f}) (size {drill:.3f} {drill:.3f}) '
                f'(drill {drill:.3f}) (layers "*.Cu" "*.Mask"))'
            )
        elif shape == "smd_oval":
            lines.append(
                f'  (pad "{pnum}" smd oval (at {px:.3f} {py:.3f}) (size {sz[0]:.3f} {sz[1]:.3f}) (layers "F.Cu" "F.Mask"))'
            )
        elif shape == "smd":
            lines.append(
                f'  (pad "{pnum}" smd circle (at {px:.3f} {py:.3f}) (size {sz:.3f} {sz:.3f}) (layers "F.Cu" "F.Mask"))'
            )
        else:
            lines.append(
                f'  (pad "{pnum}" thru_hole {shape} (at {px:.3f} {py:.3f}) (size {sz:.3f} {sz:.3f}) '
                f'(drill {drill:.3f}) (layers "*.Cu" "*.Mask"))'
            )

    if name in WRL_MODELS:
        lines.extend([
            f'  (model "{SHAPES_REL}/{WRL_MODELS[name]}"',
            "    (offset (xyz 0 0 0))",
            f"    (scale (xyz {VRML_MM_SCALE} {VRML_MM_SCALE} {VRML_MM_SCALE}))",
            "    (rotate (xyz 0 0 0))",
            "  )",
        ])
    elif height_mm > 0:
        cr, cg, cb, ca = color
        lines.extend([
            "  (model",
            "    (type extruded)",
            f"    (overall_height {height_mm:.2f})",
            f"    (body_pcb_gap {gap_mm:.2f})",
            '    (layer "F.Fab")',
            f"    (color {cr:.3f} {cg:.3f} {cb:.3f} {ca:.3f})",
            "  )",
        ])

    if joined_pads:
        lines.append("  (duplicate_pad_numbers_are_jumpers yes)")
    lines.append(")")
    (PRETTY_DIR / f"{name}.kicad_mod").write_text("\n".join(lines) + "\n", encoding="utf-8")


def build_footprint_library() -> None:
    global WRL_MODELS
    PRETTY_DIR.mkdir(parents=True, exist_ok=True)
    for old in PRETTY_DIR.glob("*.kicad_mod"):
        if not old.stem.startswith(("Jumper_f1_", "Perfboard_FR4_")):
            old.unlink()
    WRL_MODELS = build_component_3d_models()

    # 1. 3-pin blue screw terminal DG301-5.0-3P12 (vertical on right edge: pin 1 top, pin 2 mid, pin 3 bot; pitch 5.08 mm = 2x2.54)
    # Origin at pin 1 (19R): pins at (0,0), (0,5.08), (0,10.16); body extends left (-3.5) to right (+2.2) with wire mouth on +X!
    write_footprint(
        "DG301_5.0_3P_Right", "J",
        (-3.2, -1.3, 2.0, 11.46),
        [
            ("1", 0.0, 0.0, "rect", 1.8, 1.1),
            ("2", 0.0, 2 * P, "circle", 1.8, 1.1),
            ("3", 0.0, 4 * P, "circle", 1.8, 1.1),
        ],
        height_mm=10.2, gap_mm=0.0, color=(0.12, 0.36, 0.85, 1.0),
        ref_pos=(-1.0, -2.5),
        fab_extra=[
            '(fp_line (start -3.2 2.54) (end 2.0 2.54) (stroke (width 0.14) (type solid)) (layer "F.Fab"))',
            '(fp_line (start -3.2 7.62) (end 2.0 7.62) (stroke (width 0.14) (type solid)) (layer "F.Fab"))',
            '(fp_line (start 1.8 -1.3) (end 1.8 11.46) (stroke (width 0.35) (type solid)) (layer "F.Fab"))',
            '(fp_circle (center -1.8 0.0) (end -1.0 0.0) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
            '(fp_circle (center -1.8 5.08) (end -1.0 5.08) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
            '(fp_circle (center -1.8 10.16) (end -1.0 10.16) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
        ],
        descr="3-pin 5.0 mm blue PCB screw terminal DG301-5.0-3P12 (starboard edge, wire mouth +X)",
    )

    # 1b. 2-pin blue screw terminal DT-166-5,0-2P / ВП301-5.0-02P mounted on the BOTTOM (B.Cu) of BB1 at col R.
    # Drawn before flip_items() (X -> -X): origin at pin 1 = 14R (+BAT), pin 2 = 12R (GND); wire mouth -X here -> +X after flip.
    write_footprint(
        "DT166_5.0_2P_Right_Bot", "J",
        (-2.0, -7.08, 3.2, 2.0),
        [
            ("1", 0.0, 0.0, "rect", 1.8, 1.1),
            ("2", 0.0, -2 * P, "circle", 1.8, 1.1),
        ],
        height_mm=0.0, gap_mm=0.0, color=(0.12, 0.36, 0.85, 1.0),
        ref_pos=(1.0, -8.0),
        crtyd_rect=(-2.1, -7.18, 3.3, 2.1),
        fab_extra=[
            '(fp_line (start -2.0 -2.54) (end 3.2 -2.54) (stroke (width 0.14) (type solid)) (layer "F.Fab"))',
            '(fp_line (start -1.8 -7.08) (end -1.8 2.0) (stroke (width 0.35) (type solid)) (layer "F.Fab"))',
            '(fp_circle (center 1.8 0.0) (end 2.6 0.0) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
            '(fp_circle (center 1.8 -5.08) (end 2.6 -5.08) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
        ],
        descr="Bottom-mounted 2-pin 5.0 mm blue PCB screw terminal DT-166-5.0-2P (B.Cu, 12R=GND / 14R=+BAT, wire mouth +X)",
    )

    # 2. 2-pin blue screw terminal DT-166-5,0-2P on LEFT edge (origin at pin 1 top = 11A, pin 2 = 13A; wire mouth -X!)
    write_footprint(
        "DT166_5.0_2P_Left", "J",
        (-2.0, -2.0, 3.2, 7.08),
        [
            ("1", 0.0, 0.0, "rect", 1.8, 1.1),
            ("2", 0.0, 2 * P, "circle", 1.8, 1.1),
        ],
        height_mm=10.2, gap_mm=0.0, color=(0.12, 0.36, 0.85, 1.0),
        fab_extra=[
            '(fp_line (start -2.0 2.54) (end 3.2 2.54) (stroke (width 0.14) (type solid)) (layer "F.Fab"))',
            '(fp_line (start -1.8 -2.0) (end -1.8 7.08) (stroke (width 0.35) (type solid)) (layer "F.Fab"))',
            '(fp_circle (center 1.8 0.0) (end 2.6 0.0) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
            '(fp_circle (center 1.8 5.08) (end 2.6 5.08) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
        ],
        descr="2-pin 5.0 mm blue PCB screw terminal DT-166-5.0-2P (port edge, wire mouth -X)",
    )

    # 3. 2-pin blue screw terminal DT-166-5,0-2P on REAR edge (origin at pin 1 left = 24E/24G, pin 2 right = 24G/24I; wire mouth +Y!)
    write_footprint(
        "DT166_5.0_2P_Rear", "J",
        (-2.0, -3.2, 7.08, 2.0),
        [
            ("1", 0.0, 0.0, "rect", 1.8, 1.1),
            ("2", 2 * P, 0.0, "circle", 1.8, 1.1),
        ],
        height_mm=10.2, gap_mm=0.0, color=(0.12, 0.36, 0.85, 1.0),
        ref_pos=(2.54, -4.1),
        val_pos=(2.54, 3.1),
        fab_extra=[
            '(fp_line (start 2.54 -3.2) (end 2.54 2.0) (stroke (width 0.14) (type solid)) (layer "F.Fab"))',
            '(fp_line (start -2.0 1.8) (end 7.08 1.8) (stroke (width 0.35) (type solid)) (layer "F.Fab"))',
            '(fp_circle (center 0.0 -1.8) (end 0.8 -1.8) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
            '(fp_circle (center 5.08 -1.8) (end 5.88 -1.8) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
        ],
        descr="2-pin 5.0 mm blue PCB screw terminal DT-166-5.0-2P (rear edge, wire mouth +Y)",
    )

    # 4. 2-pin green screw terminal for XS2 J_WPT on REAR edge (origin at pin 2 left 24M=WPT-, pin 1 right 24O=WPT+; wire mouth +Y!)
    write_footprint(
        "DT166_5.0_2P_Rear_WPT", "XS",
        (-2.0, -3.2, 7.08, 2.0),
        [
            ("2", 0.0, 0.0, "circle", 1.8, 1.1),
            ("1", 2 * P, 0.0, "rect", 1.8, 1.1),
        ],
        height_mm=10.2, gap_mm=0.0, color=(0.10, 0.58, 0.28, 1.0),
        ref_pos=(2.54, -4.1),
        val_pos=(2.54, 3.1),
        fab_extra=[
            '(fp_line (start 2.54 -3.2) (end 2.54 2.0) (stroke (width 0.14) (type solid)) (layer "F.Fab"))',
            '(fp_line (start -2.0 1.8) (end 7.08 1.8) (stroke (width 0.35) (type solid)) (layer "F.Fab"))',
            '(fp_circle (center 0.0 -1.8) (end 0.8 -1.8) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
            '(fp_circle (center 5.08 -1.8) (end 5.88 -1.8) (stroke (width 0.12) (type solid)) (fill none) (layer "F.Fab"))',
        ],
        descr="2-pin 5.0 mm green PCB screw terminal XS2 J_WPT (rear edge, pin 2=GND left, pin 1=+ right)",
    )

    # 5. Compact 2-pin 2.54 mm terminal DC308-2.54-02P / JST SM-2P on REAR edge
    # Variant A (Floor 1: 24I=1(+), 24J=2(-)) and Variant B (M1: 24M=2(-), 24N=1(+))
    write_footprint(
        "DC308_2.54_2P_Rear", "XS",
        (-1.2, -3.2, 3.74, 2.0),
        [
            ("1", 0.0, 0.0, "rect", 1.6, 0.95),
            ("2", P, 0.0, "circle", 1.6, 0.95),
        ],
        height_mm=8.5, gap_mm=0.0, color=(0.85, 0.55, 0.08, 1.0),
        ref_pos=(1.27, -4.3),
        descr="2-pin 2.54 mm compact rear terminal DC308-2.54-02P (pin 1 left, pin 2 right)",
    )
    write_footprint(
        "DC308_2.54_2P_Rear_Rev", "XS",
        (-1.2, -3.2, 3.74, 2.0),
        [
            ("2", 0.0, 0.0, "circle", 1.6, 0.95),
            ("1", P, 0.0, "rect", 1.6, 0.95),
        ],
        height_mm=8.5, gap_mm=0.0, color=(0.85, 0.55, 0.08, 1.0),
        descr="2-pin 2.54 mm compact rear terminal DC308-2.54-02P (pin 2 GND left, pin 1 + right)",
    )
    write_footprint(
        "DC308_2.54_2P_Right", "XS",
        (-2.0, -1.2, 3.2, P + 1.2),
        [
            ("2", 0.0, 0.0, "circle", 1.6, 0.95),
            ("1", 0.0, P, "rect", 1.6, 0.95),
        ],
        height_mm=8.5, gap_mm=0.0, color=(0.85, 0.55, 0.08, 1.0),
        crtyd_rect=(-1.5, -1.1, 2.8, P + 1.1),
        descr="2-pin 2.54 mm right-edge manual charge terminal XS1 (20R=GND, 21R=CHG+, mouth facing +X)",
    )

    # 6. Right-angle shrouded IDC box header XP1: ZL231-16KG (03Q..10R) & v2.0 ZL231-14KG on LEFT edge (04A..10B, mouth -X)
    xp1_pads = []
    for k in range(5):
        xp1_pads.append((str(2 * k + 1), 0.0, k * P, "rect" if k == 0 else "circle", 1.65, 0.95))
        xp1_pads.append((str(2 * k + 2), P, k * P, "circle", 1.65, 0.95))
    write_footprint(
        "IDC_RA_2x5_ZL231_10KG_Left", "XP",
        (-9.4, -5.0, P + 1.1, 4 * P + 5.0),
        xp1_pads,
        height_mm=9.0, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        ref_pos=(-5.2, 2.0 * P),
        crtyd_rect=(-9.5, -5.1, P + 1.0, 4 * P + 5.1),
        descr="Right-angle shrouded IDC 2x5 box header ZL231-10KG (BH-10R) on left edge (mouth -X, pin 1 at 06A)",
    )

    # 6b. Compact 2-pin 2.54 mm right-angle motor pairs (ZL263-2SG + ZL211-2KG) & vertical rear-facing 0.96" OLED (ZL263-4SG)
    write_footprint(
        "Conn_Motor_2P_Rear", "J",
        (-1.1, -1.1, P + 1.1, 7.6),
        [
            ("1", 0.0, 0.0, "rect", 1.6, 0.95),
            ("2", P, 0.0, "circle", 1.6, 0.95),
        ],
        height_mm=4.3, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        crtyd_rect=(-1.0, -1.0, P + 1.0, 5.2),
        descr="2-pin 2.54 mm right-angle motor pair J2 M1 (top variant)",
    )
    write_footprint(
        "Conn_Motor_2P_Right_Bot", "J",
        (-7.6, -1.05, 1.1, P + 1.05),
        [
            ("1", 0.0, 0.0, "rect",   1.6, 0.95),
            ("2", 0.0, P,   "circle", 1.6, 0.95),
        ],
        height_mm=0.0, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        crtyd_rect=(-5.2, -0.95, 0.95, P + 0.95),
        descr="Bottom-mounted 2-pin 2.54 mm right-angle motor socket/header at col Q (flip to B.Cu -> mouth +X right, legs soldered straight into the MX1508 MOTOR_A/B holes)",
    )
    write_footprint(
        "Conn_Motor_2P_Rear_Bot", "J",
        (-(P + 1.1), -1.1, 1.1, 7.6),
        [
            ("1", 0.0, 0.0, "rect",   1.6, 0.95),
            ("2", -P,  0.0, "circle", 1.6, 0.95),
        ],
        height_mm=0.0, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        crtyd_rect=(-(P + 1.0), -1.0, 1.0, 5.2),
        descr="Bottom-mounted 2-pin 2.54 mm right-angle motor pair J2 M1 (flip to B.Cu at 23O -> 23O=M1+, 23P=M1-, mouth rear +Y)",
    )
    write_footprint(
        "Conn_Motor_2P_Fwd", "J",
        (-1.1, -7.6, P + 1.1, 1.1),
        [
            ("1", 0.0, 0.0, "rect", 1.6, 0.95),
            ("2", P, 0.0, "circle", 1.6, 0.95),
        ],
        height_mm=4.3, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        crtyd_rect=(-1.0, -5.2, P + 1.0, 1.0),
        descr="2-pin 2.54 mm right-angle motor pair J3 M2 (01H=MR, 01I=ML, mouth forward -Y)",
    )
    write_footprint(
        "OLED_096_Rear_ZL263_4P", "U",
        (-1.15, -1.27, 3 * P + 1.15, 1.27),
        [
            ("1", 0 * P, 0.0, "rect",   1.6, 0.95),  # 24H = GND
            ("2", 1 * P, 0.0, "circle", 1.6, 0.95),  # 24I = +3V3
            ("3", 2 * P, 0.0, "circle", 1.6, 0.95),  # 24J = SCL
            ("4", 3 * P, 0.0, "circle", 1.6, 0.95),  # 24K = SDA
        ],
        height_mm=19.6, gap_mm=0.0, color=(0.10, 0.24, 0.56, 1.0),
        fab_extra=[
            f'(fp_rect (start {1.5 * P - 13.5:.2f} -1.8) (end {1.5 * P + 13.5:.2f} 25.2) (stroke (width 0.16) (type dash)) (fill none) (layer "F.Fab"))',
        ],
        crtyd_rect=(-0.95, -1.20, 3 * P + 0.95, 1.20),
        descr="Horizontal top-facing 0.96 inch OLED SSD1306 (27x27 mm) on ZL262-4SG + 4P riser, body overhanging rearward (24H=GND..24K=SDA)",
    )
    # Origin at pin 1 (03Q): odd pins at x=0 (col Q), even pins at x=+2.54 (col R), rows y=0..7*2.54
    xp1_pads = []
    for k in range(8):
        xp1_pads.append((str(2 * k + 1), 0.0, k * P, "rect" if k == 0 else "circle", 1.65, 0.95))
        xp1_pads.append((str(2 * k + 2), P, k * P, "circle", 1.65, 0.95))
    write_footprint(
        "IDC_RA_2x8_ZL231_16KG", "XP",
        (-1.1, -1.3, 10.5, 7 * P + 1.3),
        xp1_pads,
        height_mm=9.0, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        ref_pos=(6.6, 3.5 * P),
        val_pos=(1.27, 7 * P + 2.3),
        val_size=0.75,
        descr="Right-angle shrouded IDC 2x8 box header ZL231-16KG (mouth +X, pin 1 at 03Q)",
    )

    # 7. Right-angle shrouded IDC box header XP2: ZL231-14KG (2x7, mounted on BOTTOM B.Cu!)
    # Designed in F.Cu coordinates such that after board.flip_items() to B.Cu:
    # - On M1 front edge (01J..02P, mouth -Y forward): origin at pin 1 (02P);
    #   when placed at (col_P, row_02) and flipped vertically/horizontally -> we make dedicated exact footprints
    #   so NO guessing with flip symmetry!
    #   Let's build XP2 directly with exact local coords for B.Cu flip around Y (KiCad flips X -> -X when flipping a footprint!):
    #   Wait: in KiCad, flipping a footprint mirrors X -> -X (keeping Y unchanged)!
    #   Let's verify:
    #   - M1 XP2 (01J..02P, mouth -Y): on board, pin 1=02P (x=col_P, y=row_02), pin 2=01P (x=col_P, y=row_01 = -2.54),
    #     pin 3=02O (x=col_P - 2.54, y=0), ..., pin 13=02J (x=col_P - 6*2.54, y=0), pin 14=01J (x=col_P - 6*2.54, y=-2.54).
    #     If we place it on F.Cu with x = +k*2.54 (so before flip it goes right) and then flip_items() -> X becomes -k*2.54 (goes left from P to J)!
    xp2_m1_pads = []
    for k in range(7):
        xp2_m1_pads.append((str(2 * k + 1), k * P, 0.0, "rect" if k == 0 else "circle", 1.65, 0.95))
        xp2_m1_pads.append((str(2 * k + 2), k * P, -P, "circle", 1.65, 0.95))
    write_footprint(
        "IDC_RA_2x7_ZL231_14KG_M1", "XP",
        (-4.5, -11.2, 6 * P + 4.5, 1.2),
        xp2_m1_pads,
        height_mm=0.0, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        ref_pos=(3.0 * P, -7.8),
        descr="Right-angle IDC 2x7 ZL231-14KG for M1 front under-board (flip to B.Cu -> pin 1 at 02P, pin 14 at 01J, mouth -Y)",
    )

    # - F1 XP2_IN (19D..20J, mouth +Y rear, mounted on B.Cu):
    #   On board (top view): pin 1=19D (x=col_D, y=row_19), pin 2=20D (x=col_D, y=row_20 = +2.54),
    #   pin 3=19E (x=col_D + 2.54, y=0), ..., pin 13=19J (x=col_D + 6*2.54, y=0), pin 14=20J (x=col_D + 6*2.54, y=+2.54).
    #   Before flip_items() (which mirrors X -> -X): put x = -k*2.54, y = 0 / +2.54 -> after flip_items(): x = +k*2.54, y = 0 / +2.54!
    xp2_f1_pads = []
    for k in range(7):
        xp2_f1_pads.append((str(2 * k + 1), -k * P, 0.0, "rect" if k == 0 else "circle", 1.65, 0.95))
        xp2_f1_pads.append((str(2 * k + 2), -k * P, P, "circle", 1.65, 0.95))
    write_footprint(
        "IDC_RA_2x7_ZL231_14KG_F1", "XP",
        (-(6 * P + 4.5), -1.2, 4.5, 11.2),
        xp2_f1_pads,
        height_mm=9.0, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        descr="Right-angle IDC 2x7 ZL231-14KG for F1 rear under-board (flip to B.Cu -> pin 1 at 19D, pin 14 at 20J, mouth +Y)",
    )

    # 8b. v2.0 5-pin right-angle inter-stack sockets (ZL263-5SG cut from ZL263-40SG) & 5-pin XF1 right-edge socket
    bridge_pads = [(str(k + 1), k * P, 0.0, "rect" if k == 0 else "circle", 1.6, 0.95) for k in range(5)]
    write_footprint(
        "Conn_Bridge_5P_Fwd", "XP",
        (-1.2, -5.2, 4 * P + 1.2, 1.2),
        bridge_pads,
        height_mm=5.5, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        ref_pos=(2.0 * P, -6.2),
        crtyd_rect=(-0.95, -5.2, 4 * P + 0.95, 0.95),
        descr="5-pin 2.54 mm right-angle socket XP2 on BB2 front edge (01M..01Q, mouth forward -Y)",
    )
    write_footprint(
        "Conn_Bridge_5P_Rear", "XP",
        (-1.2, -1.2, 4 * P + 1.2, 5.2),
        bridge_pads,
        height_mm=5.5, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        ref_pos=(2.0 * P, 6.2),
        descr="5-pin 2.54 mm right-angle socket XP2 on FB1 rear edge (20F..20J, mouth rear +Y)",
    )

    # RCWL-0516 radar: 35.9 x 17.3 mm PCB standing on a 1x5 header at its short end (antenna at the far end).
    write_footprint(
        "Header_1x5_RCWL0516", "U",
        (-1.5, 2 * P - 8.65, 34.4, 2 * P + 8.65),
        [(str(k + 1), 0.0, k * P, "rect" if k == 0 else "circle", 1.6, 0.95) for k in range(5)],
        height_mm=10.0, gap_mm=8.0, color=(0.10, 0.45, 0.22, 1.0),
        fab_extra=[
            f'(fp_rect (start 18.0 {2 * P - 7.2:.2f}) (end 33.0 {2 * P + 7.2:.2f}) (stroke (width 0.14) (type dash)) (fill none) (layer "F.Fab"))',
            f'(fp_text user "ANT" (at 25.5 {2 * P + 3.5:.2f} 0) (layer "F.Fab") (effects (font (size 0.90 0.90) (thickness 0.15))))',
        ],
        ref_pos=(10.0, 2 * P),
        descr="RCWL-0516 Doppler radar on 1x5 header (1=3V3 NC, 2=GND, 3=OUT, 4=VIN, 5=CDS NC), antenna end +X",
    )
    write_footprint(
        "Conn_Front_5P_Right", "XF",
        (-1.2, -1.2, 5.2, 4 * P + 1.2),
        [
            ("1", 0.0, 0 * P, "rect", 1.6, 0.95),
            ("2", 0.0, 1 * P, "circle", 1.6, 0.95),
            ("3", 0.0, 2 * P, "circle", 1.6, 0.95),
            ("4", 0.0, 3 * P, "circle", 1.6, 0.95),
            ("5", 0.0, 4 * P, "circle", 1.6, 0.95),
        ],
        height_mm=5.5, gap_mm=0.0, color=(0.14, 0.16, 0.20, 1.0),
        ref_pos=(6.4, 2.0 * P),
        descr="5-pin 2.54 mm right-angle socket XF1 on Front F1/F2 right edge (10N..14N, mouth +X)",
    )

    # 9. U1: INA226 (CJMCU-226) in ZL262-1x8 socket!
    # Origin at top socket pin (11K on M1 or 12N on Floor 1):
    # Physical CJMCU-226 1x8 pinout top-to-bottom: VBUS(2), SDA(6), SCL(7), ALE(8), GND(4), VCC(3), IN-(5), IN+(1)
    # Full 8x8 body (M1: 11K..18R) & compact 6x4 Floor-1 footprint (12N..17Q -> 6-pin logic + 2 shunt pads at 16N/17N)
    ina_m1_order = ["2", "6", "7", "8", "4", "3", "5", "1"]
    write_footprint(
        "INA226_CJMCU226_8x8", "U",
        (-1.1, -0.9, 7 * P + 1.1, 7 * P + 0.9),
        [(pnum, 0.0, i * P, "rect" if i == 0 else "circle", 1.6, 0.95) for i, pnum in enumerate(ina_m1_order)],
        height_mm=12.5, gap_mm=8.5, color=(0.42, 0.16, 0.72, 1.0),
        descr="CJMCU-226 INA226 module inserted into ZL262 1x8 socket (8x8 holes, 11K..18R)",
    )
    # On Floor 1 (12N..17Q, 6 rows x 4 cols): 6-pin socket at col N (12N..17N) + IN+/IN- on col Q (17Q/16Q) -> compact 6x4!
    # Let's map 12N..17N: 12N=2(VBUS), 13N=6(SDA), 14N=7(SCL), 15N=8(ALE), 16N=5(IN-), 17N=1(IN+), 15Q=4(GND), 16Q=3(VCC)
    write_footprint(
        "INA226_Compact_6x4", "U",
        (-1.2, -1.2, 3 * P + 1.2, 5 * P + 1.2),
        [
            ("2", 0.0, 0 * P, "circle", 1.6, 0.95),
            ("6", 0.0, 1 * P, "circle", 1.6, 0.95),
            ("7", 0.0, 2 * P, "circle", 1.6, 0.95),
            ("8", 0.0, 3 * P, "circle", 1.6, 0.95),
            ("5", 0.0, 4 * P, "circle", 1.6, 0.95),
            ("1", 0.0, 5 * P, "rect", 1.6, 0.95),
            ("4", 3 * P, 3 * P, "circle", 1.6, 0.95),
            ("3", 3 * P, 4 * P, "circle", 1.6, 0.95),
        ],
        height_mm=12.5, gap_mm=8.5, color=(0.42, 0.16, 0.72, 1.0),
        descr="INA226 module on ZL262 socket (Floor 1 compact 6x4 zone 12N..17Q)",
    )
    # Real measured INA226 module (20.0 x 20.5 mm blue PCB, 1x8 header + 4 large rings 15.24 mm = 6*P right of the header,
    # sitting half a pitch (1.27 mm) below the grid rows). The builder reams each ring upwards into an oval slot so it
    # also covers the whole FR4 hole above it: 12R (GND lead of J1), 14R (IN+), 16R (IN-), 18R.
    # Origin at 12L: 12L..19L = [IN+(hdr), IN-(hdr), VBS(2), ALE(8), SCL(7), SDA(6), GND(4), VS(3)].
    # Pad 1 is an SMD slot on F.Cu lying over J1 pin 1 (14R), so +BAT needs no track; pad 5 takes the V_SHUNT lead at 16R.
    def reamed_slot(cx: float, y_top: float, y_bot: float, r: float = 1.5) -> list[str]:
        pts = [(cx + r * math.cos(math.radians(a)), y_top + r * math.sin(math.radians(a))) for a in range(180, 361, 30)]
        pts += [(cx + r * math.cos(math.radians(a)), y_bot + r * math.sin(math.radians(a))) for a in range(0, 181, 30)]
        return [
            f'(fp_line (start {x0:.3f} {y0:.3f}) (end {x1:.3f} {y1:.3f}) (stroke (width 0.14) (type solid)) (layer "F.Fab"))'
            for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1])
        ]

    write_footprint(
        "INA226_Direct_8plus2", "U",
        (-2.5, -1.35, 6 * P + 2.26, 7 * P + 1.35),
        [
            ("1", 0.0,   0 * P,   "circle", 1.6, 0.95),  # 12L: IN+ header pin, joined to 14R by the module copper
            ("5", 0.0,   1 * P,   "circle", 1.6, 0.95),  # 13L: IN- header pin, joined to 16R by the module copper
            ("2", 0.0,   2 * P,   "circle", 1.6, 0.95),  # 14L: VBS (VBUS)
            ("8", 0.0,   3 * P,   "circle", 1.6, 0.95),  # 15L: ALE (INA_ALERT)
            ("7", 0.0,   4 * P,   "circle", 1.6, 0.95),  # 16L: SCL
            ("6", 0.0,   5 * P,   "circle", 1.6, 0.95),  # 17L: SDA
            ("4", 0.0,   6 * P,   "circle", 1.6, 0.95),  # 18L: GND
            ("3", 0.0,   7 * P,   "rect",   1.6, 0.95),  # 19L: VS / VCC (+3V3)
            ("1", 6 * P, 2 * P,   "smd_oval", (2.2, 3.6), 0.0),  # 14R: IN+ (+BAT) over J1 pin 1
            ("5", 6 * P, 4 * P,   "circle", 2.1, 1.10),  # 16R: IN- (V_SHUNT)
        ],
        height_mm=5.2, gap_mm=2.5, color=(0.12, 0.36, 0.72, 1.0),
        fab_extra=[
            line
            for k in (0, 2, 4, 6)
            for line in reamed_slot(6 * P, k * P, (k + 0.5) * P)
        ],
        crtyd_rect=(-1.0, -1.0, 6 * P - 0.8, 7 * P + 1.0),  # ends before the J1 holes at col R
        joined_pads=True,
        descr="Real INA226 20x20.5 mm module (1x8 header 12L..19L; rings reamed onto col R: 14R=IN+, 16R=IN-)",
    )

    # 10. MX1508 motor driver modules
    # MOTOR_A/B header pins are desoldered: J2/J3 legs go straight into these holes, so pads 7..10 are F.Cu-only here.
    # Real measured MX1508 module (24.8 x 21.0 mm red PCB, chips & 2x 100uF SMD cans facing UP, 10 pins soldered DOWN):
    # Origin at 03D (+ = VDD): 03D=+(1), 04D=-(6), [row 05 empty!], 06E..09E=IN1..IN4(2..5), 06K..09K=Motor A/B(7..10) (15.24 mm between E & K)!
    write_footprint(
        "MX1508_Direct_8x8", "U",
        (-2.4, -1.8, 7 * P + 4.95, 6 * P + 1.8),
        [
            ("1",  0 * P, 0 * P, "rect",   1.65, 0.95),  # 03D: + (VDD = V_SYS)
            ("6",  0 * P, 1 * P, "circle", 1.65, 0.95),  # 04D: - (GND) — 1 empty hole before 06E (IN1)!
            ("2",  1 * P, 3 * P, "circle", 1.65, 0.95),  # 06E: IN1 (DRV_IN1)
            ("3",  1 * P, 4 * P, "circle", 1.65, 0.95),  # 07E: IN2 (DRV_IN2)
            ("4",  1 * P, 5 * P, "circle", 1.65, 0.95),  # 08E: IN3 (STR_IN3)
            ("5",  1 * P, 6 * P, "circle", 1.65, 0.95),  # 09E: IN4 (STR_IN4)
            ("7",   7 * P, 3 * P, "smd",    1.65, 0.0),   # 06Q: MOTOR_A1 (M1+) - hole drilled by J2/J3
            ("8",   7 * P, 4 * P, "smd",    1.65, 0.0),   # 07Q: MOTOR_A2 (M1-) - hole drilled by J2/J3
            ("9",   7 * P, 5 * P, "smd",    1.65, 0.0),   # 08Q: MOTOR_B1 (MR) - hole drilled by J2/J3
            ("10",  7 * P, 6 * P, "smd",    1.65, 0.0),   # 09Q: MOTOR_B2 (ML) - hole drilled by J2/J3
        ],
        height_mm=7.8, gap_mm=2.5, color=(0.82, 0.16, 0.16, 1.0),
        crtyd_rect=(-1.0, -1.0, 7 * P - 1.0, 6 * P + 1.0),  # ends before the J2/J3 holes at col Q
        descr="Real 21x25 mm MX1508 dual H-bridge module at right edge (03J=+, 04J=-, [05 empty], 06K..09K=IN1..4, 06Q..09Q=MOTOR_A/B)",
    )
    write_footprint(
        "MX1508_Floor1_6x6", "U",
        (-1.2, -1.2, 5 * P + 1.2, 5 * P + 1.2),
        [
            ("5", 0.0, 4 * P, "rect", 1.65, 0.95),   # 18E -> M1+
            ("6", 0.0, 3 * P, "circle", 1.65, 0.95), # 17E -> M1-
            ("1", 5 * P, 4 * P, "circle", 1.65, 0.95), # 18J VDD
            ("4", 5 * P, 3 * P, "circle", 1.65, 0.95), # 17J GND
            ("2", 5 * P, 2 * P, "circle", 1.65, 0.95), # 16J IN1+IN3
            ("3", 5 * P, 1 * P, "circle", 1.65, 0.95), # 15J IN2+IN4
        ],
        height_mm=11.0, gap_mm=8.5, color=(0.82, 0.30, 0.08, 1.0),
        crtyd_rect=(-1.0, -1.0, 5 * P + 1.0, 5 * P + 1.0),
        descr="MX1508 dual-channel parallel traction driver on ZL262 sockets (14E..19J)",
    )
    write_footprint(
        "MX1508_Floor1_6x5", "U",
        (-1.2, -1.2, 4 * P + 1.2, 5 * P + 1.2),
        [
            ("5", 0.0, 1 * P, "rect", 1.65, 0.95),   # 05E -> M2 MR
            ("6", 0.0, 2 * P, "circle", 1.65, 0.95), # 06E -> M2 ML
            ("1", 4 * P, 4 * P, "circle", 1.65, 0.95), # 08I VDD
            ("4", 4 * P, 3 * P, "circle", 1.65, 0.95), # 07I GND+IN3/4
            ("2", 4 * P, 2 * P, "circle", 1.65, 0.95), # 06I IN1
            ("3", 4 * P, 1 * P, "circle", 1.65, 0.95), # 05I IN2
        ],
        height_mm=11.0, gap_mm=8.5, color=(0.82, 0.30, 0.08, 1.0),
        crtyd_rect=(-1.0, -1.0, 4 * P + 1.0, 5 * P + 1.0),
        descr="MX1508 steering driver on ZL262 sockets (04E..09I)",
    )
    # PoC M1 U3 (MX1508_PoC_Bench, 10 pins, 03G..10O: left col G 04G..09G, right col O = +8*P 04O..09O)
    write_footprint(
        "MX1508_PoC_8x9", "U",
        (-1.2, -1.2, 8 * P + 1.2, 7 * P + 1.2),
        [
            ("9", 0.0, 1 * P, "circle", 1.65, 0.95),  # 04G B1 (MR)
            ("10", 0.0, 2 * P, "circle", 1.65, 0.95), # 05G B2 (ML)
            ("8", 0.0, 5 * P, "circle", 1.65, 0.95),  # 08G A2- (M1-)
            ("7", 0.0, 6 * P, "rect", 1.65, 0.95),    # 09G A1+ (M1+)
            ("5", 8 * P, 1 * P, "circle", 1.65, 0.95), # 04O IN4
            ("4", 8 * P, 2 * P, "circle", 1.65, 0.95), # 05O IN3
            ("3", 8 * P, 3 * P, "circle", 1.65, 0.95), # 06O IN2
            ("2", 8 * P, 4 * P, "circle", 1.65, 0.95), # 07O IN1
            ("6", 8 * P, 5 * P, "circle", 1.65, 0.95), # 08O GND
            ("1", 8 * P, 6 * P, "circle", 1.65, 0.95), # 09O +VDD
        ],
        height_mm=11.0, gap_mm=8.5, color=(0.82, 0.30, 0.08, 1.0),
        descr="MX1508 2-channel module (Solder) on ZL262 sockets (M1: 03G..10O)",
    )

    # 11. Single flat MT3608 Boost DC-DC converter (17.0 x 36.8 mm PCB, 4x13 perfboard holes = 7.62 x 30.48 mm):
    # TRUE top-view polarity when VIN is at bottom (+Y):
    #   Top-left (0, 0)      = Pin 4: VOUT- (GND)
    #   Top-right (3*P, 0)   = Pin 3: VOUT+ (+5,00 В)
    #   Bot-left (0, 12*P)   = Pin 2: VIN- (GND)
    #   Bot-right (3*P, 12*P)= Pin 1: VIN+ (V_U4)
    # ZERO drilling of MT3608 plated barrels! U4 sits flat on 4 standard header pins in 12D, 12G, 24D, 24G (as built)!
    write_footprint(
        "MT3608_3x13", "U",
        (1.5 * P - 8.5, -3.16, 1.5 * P + 8.5, 12 * P + 3.16),
        [
            ("4", 0 * P, 0 * P,  "circle", 1.75, 1.00),  # 12D: VOUT- (GND)
            ("3", 3 * P, 0 * P,  "rect",   1.75, 1.00),  # 12G: VOUT+ (+5,00 В regulated output)
            ("2", 0 * P, 12 * P, "circle", 1.75, 1.00),  # 24D: VIN-  (GND)
            ("1", 3 * P, 12 * P, "circle", 1.75, 1.00),  # 24G: VIN+  (V_U4 buffered input from C4+)
        ],
        height_mm=8.4, gap_mm=1.8, color=(0.10, 0.32, 0.74, 1.0),
        fab_extra=[
            '(fp_text user "VOUT-" (at -3.0 0.0 0) (layer "F.Fab") (effects (font (size 0.75 0.75) (thickness 0.13))))',
            f'(fp_text user "VOUT+" (at {3 * P + 3.0:.2f} 0.0 0) (layer "F.Fab") (effects (font (size 0.75 0.75) (thickness 0.13))))',
            f'(fp_text user "VIN-" (at -3.0 {12 * P:.2f} 0) (layer "F.Fab") (effects (font (size 0.75 0.75) (thickness 0.13))))',
            f'(fp_text user "VIN+" (at {3 * P + 3.0:.2f} {12 * P:.2f} 0) (layer "F.Fab") (effects (font (size 0.75 0.75) (thickness 0.13))))',
        ],
        crtyd_rect=(-1.0, -0.9, 3 * P + 0.9, 12 * P + 0.9),
        descr="Real 17x37 mm MT3608 DC-DC Boost module — flat on 4 header pins at 12D/12G/24D/24G (no hole drilling)",
    )

    # 12. ESP32 30-pin transverse socket (caliper: 51.0 x 28.5 mm PCB, 53.3 mm with 2.3 mm USB-C overhang, 25.4 mm row spacing)
    # Origin at 13C (L15 = VIN). Active pins match SHR v2.0 ESP32_30Pin_Host; unused socket holes get ""!
    active_esp32 = {
        "L15", "L14", "L13", "L11", "L10", "L9", "L8", "L7", "L6", "L5", "L4",
        "R15", "R14", "R10", "R9", "R8", "R7", "R6", "R5", "R2", "R1",
    }
    esp_pads = []
    for idx in range(15):
        l_num = f"L{15 - idx}"
        r_num = f"R{15 - idx}"
        esp_pads.append((l_num if l_num in active_esp32 else "", idx * P, 0.0, "rect" if idx == 0 else "circle", 1.6, 0.95))
        esp_pads.append((r_num if r_num in active_esp32 else "", idx * P, 10 * P, "circle", 1.6, 0.95))
    # Exact caliper geometry (esp32_devkit30.py): FIRST_PIN=9.3 mm -> left PCB edge at -9.30 mm, right edge at +41.70 mm (51.0 mm),
    # USB-C overhangs 2.3 mm left to -11.60 mm (53.3 mm total), width 28.5 mm -> y = [-1.55 .. +26.95 mm]!
    write_footprint(
        "ESP32_30Pin_Transverse", "U",
        (-9.30, -1.55, 41.70, 26.95),
        esp_pads,
        height_mm=13.5, gap_mm=8.5, color=(0.14, 0.16, 0.20, 1.0),
        fab_extra=[
            '(fp_rect (start -11.60 8.2) (end -5.57 17.2) (stroke (width 0.16) (type solid)) (fill none) (layer "F.Fab"))',
            '(fp_text user "USB" (at -8.6 12.7 90) (layer "F.Fab") (effects (font (size 0.90 0.90) (thickness 0.15))))',
            '(fp_rect (start 35.8 3.7) (end 41.4 21.7) (stroke (width 0.16) (type dash)) (fill none) (layer "F.Fab"))',
            '(fp_text user "ANT" (at 38.6 12.7 90) (layer "F.Fab") (effects (font (size 0.90 0.90) (thickness 0.15))))',
        ],
        ref_pos=(17.78, 12.7),
        # The module stands on two socket strips, so only the strips occupy board area (low parts may lie under it)
        crtyd_rect=(-1.0, -1.0, 14 * P + 1.0, 1.0),
        silk_extra=[
            f'(fp_rect (start -1.0 {10 * P - 1.0:.2f}) (end {14 * P + 1.0:.2f} {10 * P + 1.0:.2f}) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))',
        ],
        descr="ESP32 DevKit 30-pin transverse module (caliper: 51.0x28.5 mm PCB, 53.3 mm w/ USB-C, 25.4 mm row spacing)",
    )

    # 12b. ESP32-C3 SuperMini 16-pin transverse socket (09C..09J top row T1..T8, 15C..15J bottom row B1..B8, spacing 6*P = 15.24 mm)
    active_c3 = {"T1", "T2", "T3", "T5", "T7", "T8", "B2", "B3", "B4", "B5", "B6", "B7", "B8"}
    c3_pads = []
    for idx in range(8):
        t_num = f"T{idx + 1}"
        b_num = f"B{idx + 1}"
        c3_pads.append((t_num if t_num in active_c3 else "", idx * P, 0.0, "rect" if idx == 0 else "circle", 1.6, 0.95))
        c3_pads.append((b_num if b_num in active_c3 else "", idx * P, 6 * P, "circle", 1.6, 0.95))
    write_footprint(
        "ESP32_C3_SuperMini_Transverse", "U",
        (-2.8, -1.4, 7 * P + 2.6, 6 * P + 1.4),
        c3_pads,
        height_mm=11.5, gap_mm=8.5, color=(0.14, 0.16, 0.20, 1.0),
        fab_extra=[
            '(fp_rect (start -4.2 3.2) (end -0.4 12.0) (stroke (width 0.16) (type solid)) (fill none) (layer "F.Fab"))',
            '(fp_text user "USB" (at -2.3 7.62 90) (layer "F.Fab") (effects (font (size 0.85 0.85) (thickness 0.14))))',
            '(fp_rect (start 17.2 1.8) (end 19.8 7.5) (stroke (width 0.16) (type dash)) (fill none) (layer "F.Fab"))',
            '(fp_text user "ANT" (at 18.5 4.65 90) (layer "F.Fab") (effects (font (size 0.80 0.80) (thickness 0.14))))',
        ],
        ref_pos=(3.5 * P, 3.0 * P),
        crtyd_rect=(-1.0, -1.0, 7 * P + 1.0, 6 * P + 1.0),
        descr="ESP32-C3 SuperMini 16-pin transverse module (22.5x18 mm body, sockets 09C..09J & 15C..15J, USB-C left)",
    )

    # 13. AI-Thinker ESP32-CAM 16-pin socket (Unified Front F1: left row 08C..15C, right row 08L..15L, spacing 9*2.54 = 22.86 mm)
    # Exact verified AI-Thinker pinout with camera/flash facing FORWARD (-Y, toward Row 01) and PCB antenna at REAR (+Y, rows 16..18):
    # Left col (08C..15C):  0=G0(GND), 1=U0T(IO1), 2=U0R(IO3), 3=""(VCC), 4=G1(GND), 5=IO0(BOOT), 6=""(IO16 PSRAM), 7=3V3
    # Right col (08L..15L): 0=""(IO4 flash), 1=IO2(TURN_FR), 2=IO14(HEAD), 3=IO15(SCL), 4=IO13(SDA), 5=IO12(TURN_FL), 6=G2(GND), 7=5V
    left_cam_map = {0: "G0", 1: "U0T", 2: "U0R", 4: "G1", 5: "IO0", 7: "3V3"}
    right_cam_map = {1: "IO2", 2: "IO14", 3: "IO15", 4: "IO13", 5: "IO12", 6: "G2", 7: "5V"}
    cam_pads = []
    for r_off in range(8):
        p_l = left_cam_map.get(r_off, "")
        p_r = right_cam_map.get(r_off, "")
        cam_pads.append((p_l, 0.0, r_off * P, "circle", 1.6, 0.95))
        cam_pads.append((p_r, 9 * P, r_off * P, "rect" if p_r == "5V" else "circle", 1.6, 0.95))
    write_footprint(
        "ESP32_CAM_Socket", "U",
        (-2.1, -6.5, 9 * P + 2.1, 7 * P + 9.0),
        cam_pads,
        height_mm=16.5, gap_mm=8.5, color=(0.16, 0.18, 0.22, 1.0),
        fab_extra=[
            f'(fp_circle (center {4.5 * P:.2f} -2.5) (end {4.5 * P + 3.6:.2f} -2.5) (stroke (width 0.18) (type solid)) (fill none) (layer "F.Fab"))',
            f'(fp_text user "CAM" (at {4.5 * P:.2f} -2.5 0) (layer "F.Fab") (effects (font (size 0.85 0.85) (thickness 0.14))))',
            f'(fp_rect (start 3.5 {7 * P + 1.8:.2f}) (end {9 * P - 3.5:.2f} {7 * P + 8.2:.2f}) (stroke (width 0.15) (type dash)) (fill none) (layer "F.Fab"))',
            f'(fp_text user "ANT" (at {4.5 * P:.2f} {7 * P + 5.0:.2f} 0) (layer "F.Fab") (effects (font (size 0.85 0.85) (thickness 0.14))))',
        ],
        ref_pos=(4.5 * P, 3.5 * P),
        crtyd_rect=(-1.0, -1.0, 9 * P + 1.0, 7 * P + 1.0),
        descr="AI-Thinker ESP32-CAM 2x8 socket (08C..15L, fixed forward OV2640 camera, rear antenna)",
    )

    # 14. OLED 0.96" SSD1306 4-pin header (02C..02F: 1=GND, 2=VCC, 3=SCL, 4=SDA; display body 01A..11I)
    write_footprint(
        "OLED_096_SSD1306_4P", "U",
        (-2 * P - 0.8, -1 * P - 0.8, 6 * P + 0.8, 9 * P + 0.8),
        [
            ("1", 0.0, 0.0, "rect", 1.6, 0.95),
            ("2", 1 * P, 0.0, "circle", 1.6, 0.95),
            ("3", 2 * P, 0.0, "circle", 1.6, 0.95),
            ("4", 3 * P, 0.0, "circle", 1.6, 0.95),
        ],
        height_mm=11.5, gap_mm=8.5, color=(0.08, 0.10, 0.14, 1.0),
        fab_extra=[
            '(fp_rect (start -4.5 3.5) (end 14.5 18.5) (stroke (width 0.16) (type solid)) (fill none) (layer "F.Fab"))',
        ],
        ref_pos=(5.0, 11.0),
        descr="OLED 0.96 inch SSD1306 I2C V2 (GND-VCC-SCL-SDA at 02C..02F, body 01A..11I)",
    )

    # 15. Compact I2C / analog / digital sensor headers (exact pin order matching symbols)
    # Module pin order is taken from the silkscreen of the owned modules; socket pin N = module pin N.
    tof_pads = [(str(k + 1), k * P, 0.0, "rect" if k == 0 else "circle", 1.6, 0.95) for k in range(6)]
    write_footprint(
        "ToF_Socket_6P_RA_Fwd", "U",
        (-1.2, -5.2, 5 * P + 1.2, 1.2),
        tof_pads,
        height_mm=5.5, gap_mm=0.0, color=(0.10, 0.52, 0.25, 1.0),
        ref_pos=(2.5 * P, 2.0),
        crtyd_rect=(-0.95, -5.2, 5 * P + 0.95, 0.95),
        descr="1x6 right-angle VL53L0X socket, mouth forward -Y (VIN-GND-SCL-SDA-GPIO1-XSHUT)",
    )
    write_footprint(
        "Header_1x6_ToF_Offboard", "U",
        (-1.2, -1.2, 5 * P + 1.2, 1.2),
        tof_pads,
        height_mm=8.5, gap_mm=0.0, color=(0.14, 0.15, 0.18, 1.0),
        ref_pos=(2.5 * P, -2.0),
        crtyd_rect=(-0.95, -0.95, 5 * P + 0.95, 0.95),
        descr="1x6 straight pin header for the off-board rear VL53L0X (VIN-GND-SCL-SDA-GPIO1-XSHUT)",
    )
    # Long row 1..7 = VIN 3V3 GND SCL SDA CS SAO; short row 8..12 = OCS INT2 INT1 SCX SDX, 4 pitches away.
    lsm_pads = [(str(k + 1), 0.0, k * P, "rect" if k == 0 else "circle", 1.6, 0.95) for k in range(7)]
    lsm_pads += [(str(k + 8), 4 * P, (k + 1) * P, "circle", 1.6, 0.95) for k in range(5)]
    write_footprint(
        "LSM6DS3_Socket_7P5P", "U",
        (-1.3, -1.3, 4 * P + 1.3, 6 * P + 1.3),
        lsm_pads,
        height_mm=10.5, gap_mm=8.0, color=(0.12, 0.36, 0.72, 1.0),
        ref_pos=(2 * P, 3 * P),
        crtyd_rect=(-1.3, -1.3, 4 * P + 1.3, 6 * P + 1.3),
        descr="LSM6DS3 IMU socket 1x7 + 1x5, row spacing 10.16 mm",
    )
    write_footprint(
        "Header_1x5_I2C", "U",
        (-1.2, -1.2, 4 * P + 1.2, 1.2),
        [(str(k + 1), k * P, 0.0, "rect" if k == 0 else "circle", 1.6, 0.95) for k in range(5)],
        height_mm=10.0, gap_mm=8.0, color=(0.12, 0.42, 0.72, 1.0),
        crtyd_rect=(-1.0, -1.0, 4 * P + 1.0, 1.5),
        descr="1x5 2.54 mm HW-127 compass socket (VCC-GND-SCL-SDA-DRDY)",
    )
    write_footprint(
        "Header_1x2_Buzzer", "BZ",
        (-1.1, -1.3, P + 1.1, 1.5),
        [
            ("1", 0.0, 0.0, "rect", 1.55, 0.90),
            ("2", P, 0.0, "circle", 1.55, 0.90),
        ],
        height_mm=8.5, gap_mm=0.0, color=(0.14, 0.15, 0.18, 1.0),
        ref_pos=(0.5 * P, 2.35),
        crtyd_rect=(-1.0, -1.0, P + 1.0, 1.0),
        descr="1x2 2.54 mm header for the off-board passive piezo buzzer (pin 1 +, pin 2 GND)",
    )
    write_footprint(
        "Header_1x5_Rear_Light", "J",
        (-1.1, -1.3, 4 * P + 1.1, 1.5),
        [
            ("1", 0 * P, 0.0, "rect", 1.55, 0.90),
            ("2", 1 * P, 0.0, "circle", 1.55, 0.90),
            ("3", 2 * P, 0.0, "circle", 1.55, 0.90),
            ("4", 3 * P, 0.0, "circle", 1.55, 0.90),
            ("5", 4 * P, 0.0, "circle", 1.55, 0.90),
        ],
        height_mm=8.5, gap_mm=0.0, color=(0.78, 0.16, 0.16, 1.0),
        ref_pos=(2.0 * P, 2.35),
        crtyd_rect=(-1.0, -1.0, 4 * P + 1.0, 1.0),
        descr="5-pin 2.54 mm rear automotive light header J4 (1=GND, 2=TAIL_STOP, 3=REV_WHT, 4=TURN_RL, 5=TURN_RR)",
    )
    write_footprint(
        "Header_1x4_OLED", "U",
        (-1.2, -1.2, 3 * P + 1.2, 1.8),
        [
            ("1", 0 * P, 0.0, "rect", 1.6, 0.95),
            ("2", 1 * P, 0.0, "circle", 1.6, 0.95),
            ("3", 2 * P, 0.0, "circle", 1.6, 0.95),
            ("4", 3 * P, 0.0, "circle", 1.6, 0.95),
        ],
        height_mm=11.0, gap_mm=8.5, color=(0.08, 0.14, 0.24, 1.0),
        descr="1x4 2.54 mm OLED SSD1306 socket (1=GND, 2=+3V3, 3=SCL, 4=SDA at 01B..01E)",
    )
    write_footprint(
        "Header_1x3_Sensor_H", "U",
        (-1.2, -1.2, 2 * P + 1.2, 1.8),
        [
            ("1", 0 * P, 0.0, "rect", 1.6, 0.95),
            ("2", 1 * P, 0.0, "circle", 1.6, 0.95),
            ("3", 2 * P, 0.0, "circle", 1.6, 0.95),
        ],
        height_mm=10.0, gap_mm=8.0, color=(0.68, 0.46, 0.08, 1.0),
        descr="1x3 2.54 mm horizontal sensor header (1-2-3)",
    )
    write_footprint(
        "Header_1x3_SR505_V", "U",
        (-1.2, -1.2, 1 * P + 1.2, 2 * P + 1.2),
        [
            ("3", 0.0, 0 * P, "circle", 1.6, 0.95), # 07A GND
            ("2", 0.0, 1 * P, "circle", 1.6, 0.95), # 08A OUT
            ("1", 0.0, 2 * P, "rect", 1.6, 0.95),   # 09A +5V
        ],
        height_mm=11.0, gap_mm=6.0, color=(0.78, 0.56, 0.08, 1.0),
        descr="1x3 vertical SR-505 PIR sensor header (07A=GND, 08A=OUT, 09A=+5V)",
    )
    write_footprint(
        "Header_1x3_SG90", "M",
        (-1.2, -1.2, 2 * P + 1.2, 1.2),
        [
            ("1", 0 * P, 0.0, "rect", 1.6, 0.95),   # 01F GND
            ("2", 1 * P, 0.0, "circle", 1.6, 0.95), # 01G +5V_CAM
            ("3", 2 * P, 0.0, "circle", 1.6, 0.95), # 01H PWM
        ],
        height_mm=8.5, gap_mm=0.0, color=(0.28, 0.24, 0.72, 1.0),
        descr="1x3 2.54 mm SG90 servo pin header (GND-+5V-PWM)",
    )

    # 16. Passive THT components on exact 2.54 mm perfboard holes!
    # Real Hitano ESX471M16B 470 uF 16V Low-ESR radial electrolytic capacitor: Ø10.0 x 13.0 mm body, 5.08 mm (2-hole) pin pitch!
    write_footprint(
        "Cap_El_10x13_P5.08", "C",
        (-5.0, P - 5.0, 5.0, P + 5.0),
        [("1", 0.0, 0.0, "rect", 1.65, 0.90), ("2", 0.0, 2 * P, "circle", 1.65, 0.90)],
        height_mm=13.6, gap_mm=0.0, color=(0.10, 0.14, 0.24, 1.0),
        fab_extra=[
            f'(fp_circle (center 0.0 {P:.2f}) (end 5.0 {P:.2f}) (stroke (width 0.18) (type solid)) (fill none) (layer "F.Fab"))',
            f'(fp_circle (center 0.0 {P:.2f}) (end 5.0 {P:.2f}) (stroke (width 0.14) (type dash)) (fill none) (layer "B.Fab"))',
            '(fp_text user "+" (at -1.8 -0.6 0) (layer "F.Fab") (effects (font (size 0.85 0.85) (thickness 0.15))))',
        ],
        ref_pos=(-3.2, P),
        ref_size=0.80,
        crtyd_rect=(-5.05, P - 5.05, 5.05, P + 5.05),
        descr="Hitano ESX471M16B 470 uF 16V Low-ESR radial electrolytic (Ø10.0 x 13.0 mm, 5.08 mm 2-hole pitch: pin 1 + top, pin 2 - bottom)",
    )
    # Smaller 100 uF / 10 uF radial electrolytic (2.54 mm pitch)
    write_footprint(
        "Cap_El_P2.54_PlusBot", "C",
        (-1.15, -3.4, 1.15, 0.9),
        [("1", 0.0, 0.0, "rect", 1.6, 0.90), ("2", 0.0, -P, "circle", 1.6, 0.90)],
        height_mm=12.5, gap_mm=0.0, color=(0.10, 0.14, 0.24, 1.0),
        ref_pos=(-2.15, -0.5 * P),
        ref_size=0.80,
        descr="Radial electrolytic capacitor on 2.54 mm pitch (pin 1 + at origin, pin 2 - one row up)",
    )
    write_footprint(
        "Cap_El_P2.54_PlusTop", "C",
        (-1.15, -0.9, 1.15, 3.4),
        [("1", 0.0, 0.0, "rect", 1.6, 0.90), ("2", 0.0, P, "circle", 1.6, 0.90)],
        height_mm=12.5, gap_mm=0.0, color=(0.10, 0.14, 0.24, 1.0),
        ref_pos=(-2.15, 0.5 * P),
        ref_size=0.80,
        val_size=0.56,
        descr="Radial electrolytic capacitor on 2.54 mm pitch (pin 1 + at origin, pin 2 - one row down)",
    )
    write_footprint(
        "Cap_Cer_P2.54", "C",
        (-1.10, -0.9, 1.10, 3.44),
        [("1", 0.0, 0.0, "circle", 1.5, 0.85), ("2", 0.0, P, "circle", 1.5, 0.85)],
        height_mm=5.0, gap_mm=0.0, color=(0.82, 0.62, 0.18, 1.0),
        val_size=0.56,
        val_pos=(0.45, 4.35),
        descr="Ceramic 100 nF capacitor on 2.54 mm pitch",
    )
    write_footprint(
        "Res_THT_V_P2.54", "R",
        (-1.1, -0.9, 1.1, P + 0.9),
        [("1", 0.0, 0.0, "circle", 1.50, 0.85), ("2", 0.0, P, "circle", 1.50, 0.85)],
        height_mm=8.5, gap_mm=0.0, color=(0.24, 0.56, 0.78, 1.0),
        ref_pos=(0.0, -1.75),
        ref_size=0.72,
        descr="Standing 0.25 W metal-film resistor on 2.54 mm (1-hole) vertical pitch",
    )
    write_footprint(
        "Header_1x3_Rear_Light", "J",
        (-1.1, -1.3, 2 * P + 1.1, 1.5),
        [
            ("1", 0 * P, 0.0, "rect", 1.55, 0.90),   # 24B TAIL_RED
            ("2", 1 * P, 0.0, "circle", 1.55, 0.90), # 24C GND
            ("3", 2 * P, 0.0, "circle", 1.55, 0.90), # 24D REV_WHT
        ],
        height_mm=8.5, gap_mm=0.0, color=(0.78, 0.16, 0.16, 1.0),
        ref_pos=(P, 2.5),
        descr="3-pin 2.54 mm rear light header J4 (24B=TAIL_RED, 24C=GND, 24D=REV_WHT)",
    )
    write_footprint(
        "Res_THT_V_P5.08", "R",
        (-1.3, -0.9, 1.3, 2 * P + 0.9),
        [("1", 0.0, 0.0, "circle", 1.55, 0.85), ("2", 0.0, 2 * P, "circle", 1.55, 0.85)],
        height_mm=3.5, gap_mm=0.5, color=(0.24, 0.56, 0.78, 1.0),
        descr="Axial metal-film resistor on 5.08 mm (2-hole) vertical pitch",
    )
    write_footprint(
        "Res_THT_V_P10.16", "R",
        (-1.2, -0.9, 1.2, 4 * P + 0.9),
        [("1", 0.0, 0.0, "circle", 1.55, 0.85), ("2", 0.0, 4 * P, "circle", 1.55, 0.85)],
        height_mm=3.5, gap_mm=0.5, color=(0.24, 0.56, 0.78, 1.0),
        ref_pos=(0.0, -1.75),
        ref_size=0.72,
        descr="Axial 0.25 W resistor lying flat on 10.16 mm (4-hole) vertical pitch",
    )
    write_footprint(
        "Res_THT_H_P7.62", "R",
        (-0.9, -1.2, 3 * P + 0.9, 1.2),
        [("1", 0.0, 0.0, "circle", 1.55, 0.85), ("2", 3 * P, 0.0, "circle", 1.55, 0.85)],
        height_mm=3.5, gap_mm=0.5, color=(0.24, 0.56, 0.78, 1.0),
        descr="Axial metal-film resistor on 7.62 mm (3-hole) horizontal pitch",
    )
    write_footprint(
        "Diode_DO41_H_P5.08", "VD",
        (-0.9, -1.3, 2 * P + 0.9, 1.3),
        [("2", 0.0, 0.0, "circle", 1.6, 0.95), ("1", 2 * P, 0.0, "rect", 1.6, 0.95)],
        height_mm=3.8, gap_mm=0.5, color=(0.12, 0.12, 0.14, 1.0),
        descr="Schottky diode 1N5819 DO-41 (pin 2 anode left, pin 1 cathode right, 5.08 mm pitch)",
    )
    write_footprint(
        "Cap_El_10uF_P2.54", "C",
        (-1.10, -0.9, 1.10, 3.4),
        [("1", 0.0, 0.0, "rect", 1.55, 0.85), ("2", 0.0, P, "circle", 1.55, 0.85)],
        height_mm=7.4, gap_mm=0.0, color=(0.10, 0.14, 0.24, 1.0),
        ref_pos=(-1.95, 0.5 * P),
        ref_size=0.78,
        descr="Compact 10 uF radial electrolytic capacitor on 2.54 mm pitch (pin 1 + top, pin 2 - bottom)",
    )
    write_footprint(
        "LED_5mm_P2.54", "HL",
        (-1.2, -1.3, P + 1.2, 1.3),
        [("2", 0.0, 0.0, "circle", 1.6, 0.90), ("1", P, 0.0, "rect", 1.6, 0.90)],
        height_mm=8.0, gap_mm=0.0, color=(0.95, 0.92, 0.65, 1.0),
        crtyd_rect=(-1.0, -1.0, P + 1.0, 1.0),
        descr="5 mm white headlight LED (pin 2 anode left, pin 1 cathode right)",
    )
    write_footprint(
        "LED_5mm_Amber", "HL",
        (-1.2, -1.3, P + 1.2, 1.3),
        [("2", 0.0, 0.0, "circle", 1.6, 0.90), ("1", P, 0.0, "rect", 1.6, 0.90)],
        height_mm=8.0, gap_mm=0.0, color=(0.98, 0.56, 0.04, 1.0),
        crtyd_rect=(-1.0, -1.0, P + 1.0, 1.0),
        descr="5 mm amber turn-signal LED (pin 2 anode left, pin 1 cathode right)",
    )
    write_footprint(
        "Jumper_1x2_V", "JP",
        (-1.2, -1.2, 1.2, P + 1.2),
        [("1", 0.0, 0.0, "rect", 1.6, 0.95), ("2", 0.0, P, "circle", 1.6, 0.95)],
        height_mm=8.5, gap_mm=0.0, color=(0.75, 0.12, 0.16, 1.0),
        descr="1x2 2.54 mm service jumper JP_VIN",
    )
    write_footprint(
        "TestPoint_1P_2.54", "TP",
        (-0.9, -0.9, 0.9, 0.9),
        [("1", 0.0, 0.0, "circle", 1.6, 0.95)],
        height_mm=4.0, gap_mm=0.0, color=(0.85, 0.15, 0.15, 1.0),
        ref_pos=(2.05, 0.0),
        ref_size=0.78,
        descr="Single-pin 2.54 mm multimeter test point",
    )
    write_footprint(
        "MountingHole_M2.5_FR4", "H",
        (-1.75, -1.75, 1.75, 1.75),
        [("NP", 0.0, 0.0, "circle", 2.5, 2.5)],
        height_mm=4.0, gap_mm=0.0, color=(0.82, 0.68, 0.18, 1.0),
        show_b_fab_text=False,
        descr="Corner M2.5 mounting hole (2.5 mm drill + M2.5x4x3.5 brass knurled sleeve)",
    )

    build_perfboard_3d_carrier("Perfboard_FR4_BB2", 18, 24)
    build_perfboard_3d_carrier("Perfboard_FR4_FB1", 14, 20)
    build_perfboard_3d_carrier("Perfboard_FR4_FB2", 14, 20)

    mods = sorted(PRETTY_DIR.glob("*.kicad_mod"))
    print(f"[OK] Generated {PRETTY_DIR} ({len(mods)} footprints with 3D Models)")


if __name__ == "__main__":
    build_symbol_library()
    build_footprint_library()
