#!/usr/bin/env python3
"""Run ERC/DRC checks and export schematic + dual-sided PCB views via KiCad 11 CLI."""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path

DEFAULT_CLI = "/home/mfedchyk/.local/bin/kicad11-cli"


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

        if not run_step(
            [
                cli,
                "pcb",
                "export",
                "svg",
                "--mode-single",
                "--fit-page-to-board",
                "--layers",
                "F.Cu,F.SilkS,F.Fab,Edge.Cuts",
                "-o",
                str(out_dir / f"{stem}-top.svg"),
                str(pcb),
            ],
            "PCB Top SVG",
        ):
            failures.append("PCB Top SVG")
        if not run_step(
            [
                cli,
                "pcb",
                "export",
                "svg",
                "--mode-single",
                "--mirror",
                "--fit-page-to-board",
                "--layers",
                "B.Cu,B.SilkS,B.Fab,Edge.Cuts",
                "-o",
                str(out_dir / f"{stem}-bottom-mirrored.svg"),
                str(pcb),
            ],
            "PCB Bottom Mirrored SVG",
        ):
            failures.append("PCB Bottom Mirrored SVG")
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
