#!/usr/bin/env python3
"""Export progressive step-by-step dual-sided assembly SVG sheets directly via KiCad 11 CLI.

Every stage diagram is rendered natively by `kicad11-cli pcb export svg` from a filtered
stage snapshot of the verified KiCad 11 `.kicad_pcb` board (strictly zero Matplotlib/Pillow
hand-drawn PCB graphics), normalized with `export_views.normalize_svg_for_web`, and placed
side-by-side (Left: Top View A -> R/N, Right: Bottom Mirrored Solder View R/N -> A).
"""

from __future__ import annotations

import html
import re
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Set, Tuple
import math

from export_views import DEFAULT_CLI, normalize_svg_for_web, resolve_cli, strip_sheet_panel
from vrml_cadacar import f1_rc_xy

ROOT = Path(__file__).resolve().parent
OUT_STAGES_DIR = ROOT.parent / "docs" / "kicad11" / "stages"


@dataclass(frozen=True)
class StageSpec:
    out_name: str
    pcb_rel: str
    header_title: str
    right_col_letter: str
    keep_refs: Set[str]
    keep_segment_pred: Callable[[str], bool]
    keep_via_pred: Callable[[str], bool]
    prune_dangling: bool = False


def iter_top_level_sexpr(pcb_text: str) -> Iterable[Tuple[str, str]]:
    """Yield `(kind, chunk)` for top-level children inside `(kicad_pcb ...)`."""
    start_root = pcb_text.find("(kicad_pcb")
    if start_root < 0:
        raise ValueError("Not a valid .kicad_pcb file")
    i = start_root + len("(kicad_pcb")
    n = len(pcb_text)
    while i < n:
        while i < n and pcb_text[i].isspace():
            i += 1
        if i >= n or pcb_text[i] == ")":
            break
        if pcb_text[i] != "(":
            j = i
            while j < n and not pcb_text[j].isspace() and pcb_text[j] not in "()":
                j += 1
            yield ("ATOM", pcb_text[i:j])
            i = j
            continue
        # Scan balanced S-expression
        b_start = i
        depth = 0
        in_q = False
        j = i
        while j < n:
            ch = pcb_text[j]
            if ch == '"' and (j == 0 or pcb_text[j - 1] != "\\"):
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
        chunk = pcb_text[b_start:j]
        m_kw = re.match(r"^\(\s*([^\s()]+)", chunk)
        kw = m_kw.group(1) if m_kw else ""
        yield (kw, chunk)
        i = j


def _extract_footprint_pads_world(fp_chunk: str) -> List[Tuple[float, float]]:
    mt = re.search(r"\(translate\s+([-\d.]+)\s+([-\d.]+)\)", fp_chunk)
    mr = re.search(r"\(rotate\s+([-\d.]+)\)", fp_chunk)
    tx = float(mt.group(1)) if mt else 0.0
    ty = float(mt.group(2)) if mt else 0.0
    rot_deg = float(mr.group(1)) if mr else 0.0
    th = -math.radians(rot_deg)
    ct, st = math.cos(th), math.sin(th)

    pts: List[Tuple[float, float]] = []
    for m_pad in re.finditer(
        r'\(\s*pad\s+"([^"]*)"\s+thru_hole\s+\S+\s+\(at\s+([-\d.]+)\s+([-\d.]+)',
        fp_chunk,
    ):
        pnum = m_pad.group(1)
        if not pnum:
            continue
        px, py = float(m_pad.group(2)), float(m_pad.group(3))
        wx = round(tx + px * ct - py * st, 3)
        wy = round(ty + px * st + py * ct, 3)
        pts.append((wx, wy))
    return pts


def _prune_dangling_segments_and_vias(
    seg_chunks: List[str],
    via_chunks: List[str],
    pad_pts: Sequence[Tuple[float, float]],
    all_pcb_pad_pts: Sequence[Tuple[float, float]],
) -> Tuple[List[str], List[str]]:
    def snap(x: float, y: float) -> Tuple[int, int]:
        return (int(round(x * 400)), int(round(y * 400)))

    def is_kept_pad(pt: Tuple[int, int]) -> bool:
        px, py = pt[0] / 400.0, pt[1] / 400.0
        return any(math.hypot(px - ax, py - ay) <= 0.16 for ax, ay in pad_pts)

    raw_segs = []
    for ch in seg_chunks:
        c = _seg_coords(ch)
        ml = re.search(r'\(layer\s+"([^"]+)"\)', ch)
        mw = re.search(r"\(width\s+([-\d.]+)\)", ch)
        lay = ml.group(1) if ml else "B.Cu"
        w_str = mw.group(1) if mw else "0.35"
        if c:
            raw_segs.append((lay, w_str, snap(c[0], c[1]), snap(c[2], c[3]), _seg_net(ch)))

    vias = []
    for vch in via_chunks:
        mv = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)\)", vch)
        if mv:
            vias.append((vch, snap(float(mv.group(1)), float(mv.group(2))), _seg_net(vch)))

    # Collect all candidate vertices so T-junctions (endpoint/via/pad lying inside a collinear segment)
    # split that segment into proper graph edges before degree counting!
    cand_pts: Set[Tuple[int, int]] = {snap(ax, ay) for ax, ay in all_pcb_pad_pts}
    for _, vp, _ in vias:
        cand_pts.add(vp)
    for _, _, p1, p2, _ in raw_segs:
        cand_pts.add(p1)
        cand_pts.add(p2)

    segs = []
    for lay, w_str, p1, p2, net in raw_segs:
        dx, dy = p2[0] - p1[0], p2[1] - p1[1]
        l2 = dx * dx + dy * dy
        if l2 == 0:
            continue
        splits: List[Tuple[float, Tuple[int, int]]] = [(0.0, p1), (1.0, p2)]
        for q in cand_pts:
            if q == p1 or q == p2:
                continue
            t = ((q[0] - p1[0]) * dx + (q[1] - p1[1]) * dy) / l2
            if 0.001 < t < 0.999:
                proj_x = p1[0] + t * dx
                proj_y = p1[1] + t * dy
                if math.hypot(q[0] - proj_x, q[1] - proj_y) <= 8.0:  # <= 0.02 mm
                    splits.append((t, q))
        splits.sort(key=lambda it: it[0])
        for (_, a), (_, b) in zip(splits, splits[1:]):
            if a != b:
                ax, ay = a[0] / 400.0, a[1] / 400.0
                bx, by = b[0] / 400.0, b[1] / 400.0
                sch = f'(segment (start {ax:.4f} {ay:.4f}) (end {bx:.4f} {by:.4f}) (width {w_str}) (layer "{lay}") (net "{net}"))'
                segs.append((sch, lay, a, b, net))

    # If a full-board net switched layers through an unmounted Stage-2 THT pad on its way
    # between two Stage-1 pads, represent that hole as a candidate via; if it was only a dead-end
    # branch to Stage 2, iterative 3D pruning below deletes both segments and the candidate via!
    unmounted_pts = {snap(ax, ay) for ax, ay in all_pcb_pad_pts if not is_kept_pad(snap(ax, ay))}
    synth_vias = []
    for upt in unmounted_pts:
        f_nets = {net for _, lay, p1, p2, net in segs if lay == "F.Cu" and (p1 == upt or p2 == upt)}
        b_nets = {net for _, lay, p1, p2, net in segs if lay == "B.Cu" and (p1 == upt or p2 == upt)}
        for net in f_nets & b_nets:
            px, py = upt[0] / 400.0, upt[1] / 400.0
            vch = f'(via (at {px:.4f} {py:.4f}) (size 1.5) (drill 0.9) (layers "F.Cu" "B.Cu") (net "{net}"))'
            synth_vias.append((vch, upt, net))

    all_vias = vias + synth_vias
    seg_alive = [True] * len(segs)
    via_alive = [True] * len(all_vias)

    changed = True
    while changed:
        changed = False
        deg: Dict[Tuple[Tuple[int, int], str], int] = {}
        for i, ok in enumerate(seg_alive):
            if not ok:
                continue
            _, lay, p1, p2, _ = segs[i]
            deg[(p1, lay)] = deg.get((p1, lay), 0) + 1
            deg[(p2, lay)] = deg.get((p2, lay), 0) + 1
        for j, ok in enumerate(via_alive):
            if not ok:
                continue
            _, vp, _ = all_vias[j]
            deg[(vp, "F.Cu")] = deg.get((vp, "F.Cu"), 0) + 1
            deg[(vp, "B.Cu")] = deg.get((vp, "B.Cu"), 0) + 1

        for i, ok in enumerate(seg_alive):
            if not ok:
                continue
            _, lay, p1, p2, _ = segs[i]
            if (deg.get((p1, lay), 0) <= 1 and not is_kept_pad(p1)) or (
                deg.get((p2, lay), 0) <= 1 and not is_kept_pad(p2)
            ):
                seg_alive[i] = False
                changed = True

        for j, ok in enumerate(via_alive):
            if not ok:
                continue
            _, vp, _ = all_vias[j]
            if not is_kept_pad(vp):
                if deg.get((vp, "F.Cu"), 0) <= 1 or deg.get((vp, "B.Cu"), 0) <= 1:
                    via_alive[j] = False
                    changed = True

    kept_segs = [segs[i][0] for i, ok in enumerate(seg_alive) if ok]
    kept_vias = [all_vias[j][0] for j, ok in enumerate(via_alive) if ok]
    return kept_segs, kept_vias


def build_stage_pcb(src_pcb: Path, spec: StageSpec, dst_pcb: Path) -> None:
    raw = strip_sheet_panel(src_pcb.read_text(encoding="utf-8"))
    head_items: List[str] = ["(kicad_pcb"]
    seg_candidates: List[str] = []
    via_candidates: List[str] = []
    tail_items: List[str] = []
    kept_pad_pts: List[Tuple[float, float]] = []
    all_pcb_pad_pts: List[Tuple[float, float]] = []
    always_refs = {"H1", "H2", "H3", "H4", "H5"} | spec.keep_refs

    for kw, chunk in iter_top_level_sexpr(raw):
        if kw == "footprint":
            m_ref = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', chunk)
            ref = m_ref.group(1) if m_ref else ""
            fp_pads = _extract_footprint_pads_world(chunk)
            all_pcb_pad_pts.extend(fp_pads)
            if ref in always_refs:
                head_items.append("\t" + chunk)
                if ref in spec.keep_refs:
                    kept_pad_pts.extend(fp_pads)
        elif kw == "gr_text":
            m_layer = re.search(r'\(layer\s+"([^"]+)"\)', chunk)
            layer = m_layer.group(1) if m_layer else ""
            if layer in ("User.3", "User.4"):
                m_txt = re.match(r'^\(\s*gr_text\s+"([^"]+)"', chunk)
                t_val = m_txt.group(1) if m_txt else ""
                if t_val in always_refs:
                    head_items.append("\t" + chunk)
            else:
                head_items.append("\t" + chunk)
        elif kw == "segment":
            if spec.keep_segment_pred(chunk):
                seg_candidates.append(chunk)
        elif kw == "via":
            if spec.keep_via_pred(chunk):
                via_candidates.append(chunk)
        elif kw == "embedded_fonts":
            tail_items.append("\t" + chunk)
        else:
            head_items.append("\t" + chunk)

    if spec.prune_dangling:
        seg_candidates, via_candidates = _prune_dangling_segments_and_vias(
            seg_candidates, via_candidates, kept_pad_pts, all_pcb_pad_pts
        )

    out_lines = (
        head_items
        + ["\t" + s for s in seg_candidates]
        + ["\t" + v for v in via_candidates]
        + tail_items
        + [")\n"]
    )
    dst_pcb.write_text("\n".join(out_lines), encoding="utf-8")


def extract_svg_geom_and_inner(svg_path: Path) -> Tuple[int, int, str, str]:
    txt = svg_path.read_text(encoding="utf-8")
    m = re.search(
        r'<svg[^>]*\bwidth="(\d+)"\s+height="(\d+)"\s+viewBox="([^"]+)"[^>]*>',
        txt,
    )
    if not m:
        raise RuntimeError(f"Could not parse normalized <svg> header in {svg_path}")
    w_px = int(m.group(1))
    h_px = int(m.group(2))
    vbox = m.group(3)
    body_start = m.end()
    body_end = txt.rfind("</svg>")
    inner = txt[body_start:body_end]
    return w_px, h_px, vbox, inner


def compose_dual_stage_svg(
    top_svg: Path,
    bot_svg: Path,
    out_svg: Path,
    header_title: str,
    right_col_letter: str,
) -> None:
    w_t, h_t, vb_t, in_t = extract_svg_geom_and_inner(top_svg)
    w_b, h_b, vb_b, in_b = extract_svg_geom_and_inner(bot_svg)

    panel_w = 750
    panel_h = int(round(panel_w * (max(h_t / w_t, h_b / w_b))))
    pad_outer = 24
    gap_mid = 28
    hdr_h = 84
    ftr_h = 18
    total_w = pad_outer * 2 + panel_w * 2 + gap_mid
    total_h = hdr_h + panel_h + ftr_h

    x_left = pad_outer
    x_right = pad_outer + panel_w + gap_mid
    y_panel = hdr_h

    t_esc = html.escape(header_title)
    sub_l = html.escape(f"А. Вигляд зверху — бік елементів F.Cu (колонки A → {right_col_letter})")
    sub_r = html.escape(f"Б. Дзеркальний вигляд знизу — бік паяння B.Cu (колонки {right_col_letter} → A)")

    doc = f'''<?xml version="1.0" encoding="UTF-8" standalone="no"?>
<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink"
     width="{total_w}" height="{total_h}" viewBox="0 0 {total_w} {total_h}">
  <rect x="0" y="0" width="{total_w}" height="{total_h}" fill="#FAF9F5"/>
  <text x="{pad_outer}" y="30" font-family="DejaVu Sans, Arial, sans-serif" font-size="19" font-weight="bold" fill="#181E26">{t_esc}</text>
  <line x1="{pad_outer}" y1="44" x2="{total_w - pad_outer}" y2="44" stroke="#CBD5E1" stroke-width="1.5"/>

  <rect x="{x_left}" y="52" width="{panel_w}" height="26" rx="5" fill="#E8F0FE" stroke="#BFDBFE" stroke-width="1"/>
  <text x="{x_left + 12}" y="70" font-family="DejaVu Sans, Arial, sans-serif" font-size="14" font-weight="bold" fill="#1E40AF">{sub_l}</text>

  <rect x="{x_right}" y="52" width="{panel_w}" height="26" rx="5" fill="#FEF3C7" stroke="#FDE68A" stroke-width="1"/>
  <text x="{x_right + 12}" y="70" font-family="DejaVu Sans, Arial, sans-serif" font-size="14" font-weight="bold" fill="#92400E">{sub_r}</text>

  <rect x="{x_left - 1}" y="{y_panel - 1}" width="{panel_w + 2}" height="{panel_h + 2}" rx="6" fill="none" stroke="#CBD5E1" stroke-width="1.2"/>
  <svg x="{x_left}" y="{y_panel}" width="{panel_w}" height="{panel_h}" viewBox="{vb_t}">
{in_t}
  </svg>

  <rect x="{x_right - 1}" y="{y_panel - 1}" width="{panel_w + 2}" height="{panel_h + 2}" rx="6" fill="none" stroke="#CBD5E1" stroke-width="1.2"/>
  <svg x="{x_right}" y="{y_panel}" width="{panel_w}" height="{panel_h}" viewBox="{vb_b}">
{in_b}
  </svg>
</svg>
'''
    out_svg.write_text(doc, encoding="utf-8")


def _seg_net(chunk: str) -> str:
    m = re.search(r'\(net\s+"([^"]*)"\)', chunk)
    return m.group(1) if m else ""


def _seg_coords(chunk: str) -> Optional[Tuple[float, float, float, float]]:
    ms = re.search(r"\(start\s+([-\d.]+)\s+([-\d.]+)\)", chunk)
    me = re.search(r"\(end\s+([-\d.]+)\s+([-\d.]+)\)", chunk)
    if not (ms and me):
        return None
    return (float(ms.group(1)), float(ms.group(2)), float(me.group(1)), float(me.group(2)))


def f1_stage1_seg(chunk: str) -> bool:
    net = _seg_net(chunk)
    if net == "GND":
        c = _seg_coords(chunk)
        if not c:
            return False
        x1, y1, x2, y2 = c
        # Star GND main spine along Col I + C4- return (row 23) + J1 minus bridge 12R -> 11R -> 11I
        x_i, y_11 = f1_rc_xy(11, "I")
        x_r, y_12 = f1_rc_xy(12, "R")
        y_23 = f1_rc_xy(23, "I")[1]
        if abs(x1 - x_i) < 0.05 and abs(x2 - x_i) < 0.05:
            return True
        if min(x1, x2) >= x_i - 0.07:
            if any(abs(y1 - y) < 0.05 and abs(y2 - y) < 0.05 for y in (y_11, y_23)):
                return True
            if abs(x1 - x_r) < 0.05 and abs(x2 - x_r) < 0.05 and max(y1, y2) <= y_12 + 0.07:
                return True
    return False


def f1_stage2_seg(chunk: str) -> bool:
    return True


F2_STAGE1_NETS = {
    "GND", "+3V3", "+5V_LOGIC", "/+5V_LOGIC", "/ESP_VIN", "ESP_VIN",
    "/FRONT_TX", "FRONT_TX", "/FRONT_RX", "FRONT_RX", "/RADAR_OUT", "RADAR_OUT",
    "/DRV_IN1", "DRV_IN1", "/DRV_IN2", "DRV_IN2",
    "/STR_IN3", "STR_IN3", "/STR_IN4", "STR_IN4",
    "/INA_ALERT", "INA_ALERT",
}


STAGES: Sequence[StageSpec] = [
    # --- Board MB1 (Middle Board, Floor 1 — Power & Drives, 70x50 mm, A..R) ---
    StageSpec(
        out_name="mb1-stage1.svg",
        pcb_rel="mb1-power-drives/cada-mb1-power-drives.kicad_pcb",
        header_title="Плата MB1 — Етап 1.1: магістраль Star GND (колонка I), нижній правий ввід батареї J1 та контрольні штирі TP1, TP2",
        right_col_letter="R",
        keep_refs={"J1", "TP1", "TP2"},
        keep_segment_pred=f1_stage1_seg,
        keep_via_pred=lambda _: False,
    ),
    StageSpec(
        out_name="mb1-stage2.svg",
        pcb_rel="mb1-power-drives/cada-mb1-power-drives.kicad_pcb",
        header_title="Плата MB1 — Етап 1.2: U1 (INA226), U2 (MX1508 на правому краю), U4 (MT3608 плазом), C1/C4/C5 (Ø10×13 мм) і калібрування +5,00 В на TP2",
        right_col_letter="R",
        keep_refs={
            "U1", "U2", "U4",
            "C1", "C4", "C5",
            "J1", "TP1", "TP2",
            "JW1", "JW12", "JW13", "JW14",
        },
        keep_segment_pred=f1_stage2_seg,
        keep_via_pred=lambda _: False,
        prune_dangling=True,
    ),
    StageSpec(
        out_name="mb1-stage3.svg",
        pcb_rel="mb1-power-drives/cada-mb1-power-drives.kicad_pcb",
        header_title="Плата MB1 — Етап 1.3: роз'єми J2, J3 знизу B.Cu в отворах MOTOR_A/B (06Q..09Q), XP1 (10P) і 14 провідників JW1..JW14",
        right_col_letter="R",
        keep_refs={
            "U1", "U2", "U4",
            "C1", "C4", "C5",
            "J1", "J2", "J3",
            "TP1", "TP2", "XP1",
            *(f"JW{k}" for k in range(1, 15)),
        },
        keep_segment_pred=lambda _: True,
        keep_via_pred=lambda _: True,
    ),

    # --- Board MB2 (Middle Board, Floor 2 — ESP32, Navigation, Rear OLED U19, XP2 Bridge, Rear Lights & Buzzer, 70x50 mm, A..R) ---
    StageSpec(
        out_name="mb2-stage1.svg",
        pcb_rel="mb2-esp32-sensors/cada-mb2-esp32-sensors.kicad_pcb",
        header_title="Плата MB2 — Етап 2.1: підтяжка R3, джампер JP1, штир TP4, фільтр C8/C9, сокети U6 (ESP32), вилка XP1 (10P) та міст XP2 (5P, 01M..01Q)",
        right_col_letter="R",
        keep_refs={"R3", "JP1", "TP4", "C8", "C9", "U6", "XP1", "XP2"},
        keep_segment_pred=lambda ch: _seg_net(ch) in F2_STAGE1_NETS,
        keep_via_pred=lambda ch: _seg_net(ch) in F2_STAGE1_NETS,
        prune_dangling=True,
    ),
    StageSpec(
        out_name="mb2-stage2.svg",
        pcb_rel="mb2-esp32-sensors/cada-mb2-esp32-sensors.kicad_pcb",
        header_title="Плата MB2 — Етап 2.2: навігація U7 (HW-127), U10 (LSM6DS3), штирі U15 (виносний VL53L0X_R), кормовий OLED U19 (24H..24K), колодка зумера BZ1 (04O..04P) + R2 та світло J4 (24M..24Q) + R4..R7",
        right_col_letter="R",
        keep_refs={
            "R3", "JP1", "TP4", "C8", "C9", "U6", "XP1", "XP2",
            "U7", "U10", "U15", "U19",
            "R2", "BZ1",
            "R4", "R5", "R6", "R7", "J4",
        },
        keep_segment_pred=lambda _: True,
        keep_via_pred=lambda _: True,
    ),

    # --- Board FB1 (Front Board, Floor 1 — RCWL-0516 radar, VL53L0X, Headlights & Turn Signals, 60x40 mm, A..N) ---
    StageSpec(
        out_name="fb1-stage1.svg",
        pcb_rel="fb1-sensors/cada-fb1-sensors.kicad_pcb",
        header_title="Плата FB1 — Етап 3.1: міст XP2 (5P, 20F..20J), R9, R10, C2, підтяжки R11..R13 та вилка XF1 (10P, 08A..12B)",
        right_col_letter="N",
        keep_refs={"XP2", "R9", "R10", "C2", "R11", "R12", "R13", "XF1"},
        keep_segment_pred=lambda _: True,
        keep_via_pred=lambda _: True,
        prune_dangling=True,
    ),
    StageSpec(
        out_name="fb1-stage2.svg",
        pcb_rel="fb1-sensors/cada-fb1-sensors.kicad_pcb",
        header_title="Плата FB1 — Етап 3.2: радар U9 (RCWL-0516), далекомір U14 (VL53L0X), фари HL1/HL2 (R4, R5) та поворотники HL3/HL4 (R7, R8)",
        right_col_letter="N",
        keep_refs={
            "XP2", "R9", "R10", "C2", "R11", "R12", "R13", "XF1",
            "U9", "U14", "R4", "R5", "R7", "R8", "HL1", "HL2", "HL3", "HL4",
        },
        keep_segment_pred=lambda _: True,
        keep_via_pred=lambda _: True,
    ),

    # --- Board FB2 (Front Board, Floor 2 — AI-Thinker ESP32-CAM, 60x40 mm, A..N) ---
    StageSpec(
        out_name="fb2-stage1.svg",
        pcb_rel="fb2-camera/cada-fb2-camera.kicad_pcb",
        header_title="Плата FB2 — Етап 4.1: вилка XF1 (10P, 08A..12B), C2 (100 нФ), джампер JP2 та буфер C1 (470 мкФ)",
        right_col_letter="N",
        keep_refs={"XF1", "C1", "C2", "JP2"},
        keep_segment_pred=lambda _: True,
        keep_via_pred=lambda _: True,
        prune_dangling=True,
    ),
    StageSpec(
        out_name="fb2-stage2.svg",
        pcb_rel="fb2-camera/cada-fb2-camera.kicad_pcb",
        header_title="Плата FB2 — Етап 4.2: сокети та камера U16 (ESP32-CAM, 04D..11D / 04M..11M)",
        right_col_letter="N",
        keep_refs={"XF1", "C1", "C2", "JP2", "U16"},
        keep_segment_pred=lambda _: True,
        keep_via_pred=lambda _: True,
    ),
]


def main() -> None:
    cli = resolve_cli(DEFAULT_CLI)
    OUT_STAGES_DIR.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)
        for idx, spec in enumerate(STAGES):
            src_pcb = ROOT / spec.pcb_rel
            stage_pcb = tmp_dir / f"stage_{idx}.kicad_pcb"
            top_svg = tmp_dir / f"stage_{idx}_top.svg"
            bot_svg = tmp_dir / f"stage_{idx}_bot.svg"

            build_stage_pcb(src_pcb, spec, stage_pcb)

            subprocess.run(
                [
                    cli, "pcb", "export", "svg",
                    "--mode-single", "--fit-page-to-board", "--exclude-drawing-sheet",
                    "--sketch-pads-on-fab-layers", "--sketch-pad-numbers", "--drill-shape-opt", "2",
                    "--layers", "F.Cu,User.1,F.SilkS,F.Fab,Edge.Cuts,User.3",
                    "-o", str(top_svg), str(stage_pcb),
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            subprocess.run(
                [
                    cli, "pcb", "export", "svg",
                    "--mode-single", "--mirror", "--fit-page-to-board", "--exclude-drawing-sheet",
                    "--sketch-pads-on-fab-layers", "--sketch-pad-numbers", "--drill-shape-opt", "2",
                    "--layers", "B.Cu,User.2,B.SilkS,B.Fab,Edge.Cuts,User.4",
                    "-o", str(bot_svg), str(stage_pcb),
                ],
                check=True,
                capture_output=True,
                text=True,
            )

            normalize_svg_for_web(top_svg, target_width_px=760, pad_mm=2.5, kind="pcb")
            normalize_svg_for_web(bot_svg, target_width_px=760, pad_mm=2.5, kind="pcb")

            out_svg = OUT_STAGES_DIR / spec.out_name
            compose_dual_stage_svg(top_svg, bot_svg, out_svg, spec.header_title, spec.right_col_letter)
            print(f"[OK] Exported KiCad 11 dual-panel assembly stage: {out_svg.relative_to(ROOT.parent)}")


if __name__ == "__main__":
    main()
