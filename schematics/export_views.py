#!/usr/bin/env python3
"""Run ERC/DRC checks and export schematic + dual-sided PCB views via KiCad 11 CLI."""

from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import sys
from pathlib import Path

DEFAULT_CLI = "/home/mfedchyk/.local/bin/kicad11-cli"


def normalize_svg_for_web(
    svg_path: Path,
    target_width_px: int = 1000,
    pad_mm: float = 2.5,
    kind: str = "pcb",
) -> None:
    """Make KiCad-exported SVG large, scalable, and easy on the eyes.

    - Sets responsive pixel dimensions while preserving exact vector geometry.
    - Adds clean padding around the board and a soft paper-toned background.
    - Replaces harsh red-black PCB contrast (#C83434 / #000000 on #FFFFFF) with a calm
      muted copper-terracotta (#B45D47), steel blue (#3D6E9E), and soft charcoal (#334155)
      on warm off-white (#F7F8FA), with subtle slate-grey FR4 empty hole circles (#BAC6D3).
    """
    if not svg_path.is_file():
        return
    txt = svg_path.read_text(encoding="utf-8")
    m = re.search(
        r'width="[^"]+"\s+height="[^"]+"\s+viewBox="([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)"',
        txt,
    )
    if not m:
        return
    vx, vy, vw, vh = (float(m.group(i)) for i in range(1, 5))
    nx = vx - pad_mm
    ny = vy - pad_mm
    nw = vw + 2.0 * pad_mm
    nh = vh + 2.0 * pad_mm
    target_height_px = max(200, int(round(target_width_px * (nh / nw))))
    new_hdr = (
        f'width="{target_width_px}" height="{target_height_px}" '
        f'viewBox="{nx:.4f} {ny:.4f} {nw:.4f} {nh:.4f}"'
    )
    txt = txt[: m.start()] + new_hdr + txt[m.end() :]
    bg_color = "#F7F8FA" if kind == "pcb" else "#FAF9F6"
    bg_rect = (
        f'\n<rect x="{nx:.4f}" y="{ny:.4f}" width="{nw:.4f}" height="{nh:.4f}" '
        f'fill="{bg_color}" stroke="none"/>\n'
    )
    desc_end = txt.find("</desc>")
    if desc_end != -1:
        ins = desc_end + len("</desc>")
        txt = txt[:ins] + bg_rect + txt[ins:]
    else:
        svg_end = txt.find(">", txt.find("<svg"))
        if svg_end != -1:
            txt = txt[: svg_end + 1] + bg_rect + txt[svg_end + 1 :]

    if kind == "pcb":
        # Soften empty FR4 hole matrix circles (0.05 mm stroke) first before recoloring fab outlines
        txt = re.sub(
            r'(stroke:)#(?:AFAFAF|afafaf|585D84|585d84)(;[^"]*stroke-width:0\.0500)',
            r'\1#B8C4D0\2',
            txt,
        )
        # Calm, low-fatigue engineering palette (muted copper, steel blue, warm charcoal)
        palette = [
            ("#C83434", "#B45D47"),
            ("#c83434", "#B45D47"),
            ("#4D7FC4", "#3D6E9E"),
            ("#4d7fc4", "#3D6E9E"),
            ("#000000", "#334155"),
            ("#AFAFAF", "#475569"),
            ("#afafaf", "#475569"),
            ("#585D84", "#4B5972"),
            ("#585d84", "#4B5972"),
            ("#D0D2CD", "#94A3B8"),
            ("#d0d2cd", "#94A3B8"),
        ]
        for old_c, new_c in palette:
            txt = txt.replace(old_c, new_c)
        # Make pad drill centers match the soft paper background rather than stark white
        txt = txt.replace('fill:#FFFFFF', f'fill:{bg_color}').replace('fill="#FFFFFF"', f'fill="{bg_color}"')

    svg_path.write_text(txt, encoding="utf-8")


def resolve_cli(cli_arg: str) -> str:
    candidate = Path(cli_arg).expanduser()
    found = str(candidate) if candidate.is_file() else (shutil.which(cli_arg) or shutil.which("kicad11-cli"))
    if not found:
        raise FileNotFoundError(
            f"KiCad 11 CLI not found (tried {cli_arg!r} and 'kicad11-cli'; refusing fallback to KiCad 10)"
        )
    ver_proc = subprocess.run([found, "--version"], text=True, capture_output=True)
    ver = ver_proc.stdout.strip()
    if ver_proc.returncode != 0 or not ver.startswith("11."):
        raise RuntimeError(f"Expected KiCad 11 CLI at {found}, got version={ver!r} (rc={ver_proc.returncode})")
    return found


def run_step(cmd: list[str], label: str, *, report_path: Path | None = None) -> bool:
    print(f"[kicad-11] {label}: {' '.join(cmd)}")
    proc = subprocess.run(cmd, text=True, capture_output=True)
    if proc.stdout.strip():
        print(proc.stdout.strip())
    if proc.returncode != 0:
        if proc.stderr.strip():
            print(proc.stderr.strip(), file=sys.stderr)
        extra = f" (see {report_path})" if report_path and report_path.is_file() else ""
        print(f"[kicad-11] FAILED ({proc.returncode}): {label}{extra}", file=sys.stderr)
        return False
    return True


def resolve_targets(input_path: Path) -> tuple[Path | None, Path | None, str]:
    p = input_path.expanduser().resolve()
    if not p.exists():
        raise FileNotFoundError(f"Target path does not exist: {input_path}")
    if p.is_dir():
        pros = sorted(p.glob("*.kicad_pro"))
        stem = pros[0].stem if pros else p.name
        preferred_sch = p / f"{stem}.kicad_sch"
        preferred_pcb = p / f"{stem}.kicad_pcb"
        sch = preferred_sch if preferred_sch.is_file() else next(iter(sorted(p.glob("*.kicad_sch"))), None)
        pcb = preferred_pcb if preferred_pcb.is_file() else next(iter(sorted(p.glob("*.kicad_pcb"))), None)
        return sch, pcb, stem

    stem = p.stem
    parent = p.parent
    if p.suffix == ".kicad_pro":
        sch = parent / f"{stem}.kicad_sch"
        pcb = parent / f"{stem}.kicad_pcb"
        return (sch if sch.is_file() else None), (pcb if pcb.is_file() else None), stem
    if p.suffix == ".kicad_sch":
        pcb = parent / f"{stem}.kicad_pcb"
        return p, (pcb if pcb.is_file() else None), stem
    if p.suffix == ".kicad_pcb":
        sch = parent / f"{stem}.kicad_sch"
        return (sch if sch.is_file() else None), p, stem

    raise ValueError(f"Unsupported KiCad input: {input_path}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Verify ERC/DRC and export schematic + dual-sided PCB SVG & 3D PNG views."
    )
    parser.add_argument("target", type=Path, help="Path to .kicad_pro, .kicad_sch, .kicad_pcb, or dir")
    parser.add_argument("--out-dir", type=Path, required=True, help="Output directory for reports/views")
    parser.add_argument("--cli", default=DEFAULT_CLI, help=f"Path to kicad11-cli (default: {DEFAULT_CLI})")
    parser.add_argument("--width", type=int, default=1600, help="3D render width in px (default: 1600)")
    parser.add_argument("--height", type=int, default=1000, help="3D render height in px (default: 1000)")
    parser.add_argument(
        "--skip-checks",
        action="store_true",
        help="Write ERC/DRC reports without failing exit code on rule violations",
    )
    parser.add_argument("--skip-3d", action="store_true", help="Skip 3D raytraced PNG renders")
    args = parser.parse_args()

    cli = resolve_cli(args.cli)
    sch, pcb, stem = resolve_targets(args.target)
    if sch is None and pcb is None:
        raise SystemExit(f"No .kicad_sch or .kicad_pcb found for {args.target}")

    out_dir = args.out_dir.expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    failures: list[str] = []

    if sch is not None:
        erc_rpt = out_dir / f"{stem}-erc.rpt"
        erc_cmd = [cli, "sch", "erc"]
        if not args.skip_checks:
            erc_cmd.append("--exit-code-violations")
        erc_cmd.extend(["-o", str(erc_rpt), str(sch)])
        if not run_step(erc_cmd, "Schematic ERC", report_path=erc_rpt):
            failures.append("Schematic ERC")

        sch_svg_dir = out_dir / f"{stem}-sch-svg"
        sch_svg_dir.mkdir(parents=True, exist_ok=True)
        if not run_step([cli, "sch", "export", "svg", "-o", str(sch_svg_dir), str(sch)], "Schematic SVG"):
            failures.append("Schematic SVG")
        else:
            for sfile in sch_svg_dir.glob("*.svg"):
                normalize_svg_for_web(sfile, target_width_px=1300, pad_mm=0.0, kind="sch")
        if not run_step(
            [cli, "sch", "export", "pdf", "-o", str(out_dir / f"{stem}-schematic.pdf"), str(sch)],
            "Schematic PDF",
        ):
            failures.append("Schematic PDF")

    if pcb is not None:
        drc_rpt = out_dir / f"{stem}-drc.rpt"
        drc_cmd = [cli, "pcb", "drc", "--refill-zones"]
        if sch is not None:
            drc_cmd.append("--schematic-parity")
        if not args.skip_checks:
            drc_cmd.append("--exit-code-violations")
        drc_cmd.extend(["-o", str(drc_rpt), str(pcb)])
        if not run_step(drc_cmd, "PCB DRC", report_path=drc_rpt):
            failures.append("PCB DRC")

        top_svg = out_dir / f"{stem}-top.svg"
        if not run_step(
            [
                cli,
                "pcb",
                "export",
                "svg",
                "--mode-single",
                "--fit-page-to-board",
                "--exclude-drawing-sheet",
                "--sketch-pads-on-fab-layers",
                "--sketch-pad-numbers",
                "--drill-shape-opt",
                "2",
                "--layers",
                "F.Cu,F.SilkS,F.Fab,Edge.Cuts",
                "-o",
                str(top_svg),
                str(pcb),
            ],
            "PCB Top SVG",
        ):
            failures.append("PCB Top SVG")
        else:
            normalize_svg_for_web(top_svg, target_width_px=1000, pad_mm=10.5)

        bot_svg = out_dir / f"{stem}-bottom-mirrored.svg"
        if not run_step(
            [
                cli,
                "pcb",
                "export",
                "svg",
                "--mode-single",
                "--mirror",
                "--fit-page-to-board",
                "--exclude-drawing-sheet",
                "--sketch-pads-on-fab-layers",
                "--sketch-pad-numbers",
                "--drill-shape-opt",
                "2",
                "--layers",
                "B.Cu,B.SilkS,B.Fab,Edge.Cuts",
                "-o",
                str(bot_svg),
                str(pcb),
            ],
            "PCB Bottom Mirrored SVG",
        ):
            failures.append("PCB Bottom Mirrored SVG")
        else:
            normalize_svg_for_web(bot_svg, target_width_px=1000, pad_mm=10.5)
        if not args.skip_3d:
            if not run_step(
                [
                    cli,
                    "pcb",
                    "render",
                    "--side",
                    "top",
                    "--width",
                    str(args.width),
                    "--height",
                    str(args.height),
                    "-o",
                    str(out_dir / f"{stem}-top-3d.png"),
                    str(pcb),
                ],
                "PCB Top 3D Render",
            ):
                failures.append("PCB Top 3D Render")
            if not run_step(
                [
                    cli,
                    "pcb",
                    "render",
                    "--side",
                    "bottom",
                    "--width",
                    str(args.width),
                    "--height",
                    str(args.height),
                    "-o",
                    str(out_dir / f"{stem}-bottom-3d.png"),
                    str(pcb),
                ],
                "PCB Bottom 3D Render",
            ):
                failures.append("PCB Bottom 3D Render")

    if failures:
        raise SystemExit(f"[kicad-11] Completed exports in {out_dir} with failures: {', '.join(failures)}")
    print(f"[kicad-11] Completed exports in {out_dir}")


if __name__ == "__main__":
    main()
