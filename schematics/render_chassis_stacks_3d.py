#!/usr/bin/env python3
"""Generate 3 separate high-resolution 3D engineering illustrations of the CaDA Rover
two-stack FR4 assembly and IDC ribbon cables using Blender 5.0 (Cycles) + Pillow.

Usage:
    blender -b --factory-startup -P schematics/render_chassis_stacks_3d.py
    python3 schematics/render_chassis_stacks_3d.py --annotate-only

Outputs in docs/img/:
    1. cada-chassis-stacks-3d-iso.png     (Fig. 6a: 3D overall assembly on CaDA chassis)
    2. cada-chassis-stacks-3d-profile.png (Fig. 6b: 3D right-side elevation, M2.5x40 & clearances)
    3. cada-chassis-idc-cables-3d.png     (Fig. 6c: 3D close-up of IDC connectors XP1, XP2, XF1 & wire 1)
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

SCRIPT_PATH = Path(__file__).resolve()
REPO_ROOT = SCRIPT_PATH.parent.parent
IMG_DIR = REPO_ROOT / "docs" / "img"
TMP_DIR = Path("/tmp/cada_blender_3d")


# ==============================================================================
# PART 1: BLENDER 5.0 CYCLES 3D SCENE & RENDERER (runs inside `blender -b -P`)
# ==============================================================================
def run_inside_blender() -> None:
    import bpy
    import bmesh
    from mathutils import Euler, Matrix, Vector
    from bpy_extras.object_utils import world_to_camera_view

    TMP_DIR.mkdir(parents=True, exist_ok=True)
    IMG_DIR.mkdir(parents=True, exist_ok=True)

    # Clear default scene completely
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"

    # Use multi-threaded CPU (i7-12700H 20 threads + OpenImageDenoise) to avoid CUDA 13.3 PTX mismatch
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "NONE"
    except Exception:
        pass
    scene.cycles.device = "CPU"
    scene.cycles.samples = 96
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.sample_clamp_indirect = 2.5
    scene.cycles.max_bounces = 3
    try:
        scene.cycles.use_denoising = True
    except Exception:
        pass
    scene.render.film_transparent = True
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"

    # World studio lighting (even, bright engineering illumination without harsh dark shadows)
    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg_node = world.node_tree.nodes.get("Background")
    if bg_node:
        bg_node.inputs[0].default_value = (0.94, 0.95, 0.97, 1.0)
        bg_node.inputs[1].default_value = 0.85

    # Collections for selective visibility across the 3 views
    col_lights = bpy.data.collections.new("Lights")
    col_chassis = bpy.data.collections.new("Chassis")
    col_wheels_right = bpy.data.collections.new("WheelsRight")
    col_wheels_left = bpy.data.collections.new("WheelsLeft")
    col_stacks = bpy.data.collections.new("Stacks")
    col_boards_solid = bpy.data.collections.new("BoardsSolid")
    col_boards_ghost = bpy.data.collections.new("BoardsGhost")
    col_idc = bpy.data.collections.new("IdcCables")
    col_ground = bpy.data.collections.new("Ground")
    for c in (
        col_lights,
        col_chassis,
        col_wheels_right,
        col_wheels_left,
        col_stacks,
        col_boards_solid,
        col_boards_ghost,
        col_idc,
        col_ground,
    ):
        scene.collection.children.link(c)

    def link_to(obj, target_col):
        for c in list(obj.users_collection):
            c.objects.unlink(obj)
        target_col.objects.link(obj)

    # Material cache
    mats: Dict[str, bpy.types.Material] = {}

    def get_mat(
        name: str,
        rgba: Tuple[float, float, float, float],
        metallic: float = 0.0,
        roughness: float = 0.45,
        alpha: float = 1.0,
    ) -> bpy.types.Material:
        if name in mats:
            return mats[name]
        m = bpy.data.materials.new(name=name)
        m.use_nodes = True
        bsdf = m.node_tree.nodes.get("Principled BSDF")
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
        if alpha < 1.0:
            bsdf.inputs["Alpha"].default_value = alpha
            if hasattr(m, "blend_method"):
                m.blend_method = "BLEND"
        mats[name] = m
        return m

    # Engineering material palette (high contrast against #FAF9F5 paper background)
    m_abs_chassis = get_mat("AbsChassis", (0.21, 0.23, 0.27, 1.0), metallic=0.08, roughness=0.42)
    m_abs_dark = get_mat("AbsDark", (0.12, 0.13, 0.16, 1.0), metallic=0.08, roughness=0.48)
    m_tire = get_mat("RubberTire", (0.042, 0.045, 0.050, 1.0), metallic=0.0, roughness=0.82)
    m_rim = get_mat("WheelRim", (0.56, 0.59, 0.64, 1.0), metallic=0.68, roughness=0.28)
    m_spring_red = get_mat("ShockRed", (0.82, 0.14, 0.12, 1.0), metallic=0.35, roughness=0.28)
    m_lego_plate = get_mat("LegoDonor", (0.48, 0.52, 0.57, 1.0), metallic=0.0, roughness=0.36)
    m_fr4 = get_mat("Fr4Green", (0.06, 0.36, 0.17, 1.0), metallic=0.05, roughness=0.35)
    m_fr4_ghost = get_mat("Fr4Ghost", (0.08, 0.46, 0.22, 1.0), metallic=0.0, roughness=0.28, alpha=0.40)
    m_fr4_edge = get_mat("Fr4Edge", (0.04, 0.28, 0.13, 1.0), metallic=0.10, roughness=0.32)
    m_cu_gold = get_mat("PadHasl", (0.78, 0.80, 0.82, 1.0), metallic=0.88, roughness=0.22)
    m_steel = get_mat("SteelM25", (0.76, 0.79, 0.83, 1.0), metallic=0.92, roughness=0.20)
    m_brass = get_mat("BrassKnurl", (0.86, 0.66, 0.20, 1.0), metallic=0.88, roughness=0.24)
    m_nylon = get_mat("NylonWasher", (0.95, 0.95, 0.93, 1.0), metallic=0.0, roughness=0.35)
    m_idc_blk = get_mat("IdcBlack", (0.035, 0.040, 0.050, 1.0), metallic=0.12, roughness=0.34)
    m_awp_plug = get_mat("AwpPlug", (0.24, 0.29, 0.37, 1.0), metallic=0.12, roughness=0.32)
    m_ribbon = get_mat("IdcRibbonA", (0.46, 0.49, 0.54, 1.0), metallic=0.08, roughness=0.44)
    m_ribbon_alt = get_mat("IdcRibbonB", (0.58, 0.61, 0.66, 1.0), metallic=0.08, roughness=0.44)
    m_ribbon_red = get_mat("IdcWire1Red", (0.88, 0.05, 0.05, 1.0), metallic=0.0, roughness=0.52)
    m_ribbon_pwr = get_mat("IdcWire5VCam", (0.96, 0.27, 0.01, 1.0), metallic=0.0, roughness=0.55)
    m_key_gold = get_mat("KeyTriangle", (1.00, 0.76, 0.00, 1.0), metallic=0.15, roughness=0.28)
    m_term_blue = get_mat("TermBlue", (0.08, 0.34, 0.74, 1.0), metallic=0.05, roughness=0.34)
    m_term_grn = get_mat("TermGreen", (0.10, 0.52, 0.24, 1.0), metallic=0.05, roughness=0.34)
    m_pcb_blue = get_mat("ModBlue", (0.07, 0.24, 0.58, 1.0), metallic=0.08, roughness=0.36)
    m_pcb_red = get_mat("ModRed", (0.66, 0.11, 0.12, 1.0), metallic=0.08, roughness=0.36)
    m_pcb_purple = get_mat("ModPurple", (0.36, 0.14, 0.52, 1.0), metallic=0.08, roughness=0.36)
    m_pcb_blk = get_mat("EspBlack", (0.10, 0.11, 0.13, 1.0), metallic=0.10, roughness=0.38)
    m_rf_shield = get_mat("RfShield", (0.80, 0.82, 0.85, 1.0), metallic=0.90, roughness=0.22)
    m_cap_blk = get_mat("CapBody", (0.12, 0.14, 0.18, 1.0), metallic=0.15, roughness=0.32)
    m_servo_blue = get_mat("Sg90Blue", (0.10, 0.42, 0.82, 1.0), metallic=0.05, roughness=0.32)
    m_pir_white = get_mat("PirDome", (0.95, 0.96, 0.98, 1.0), metallic=0.0, roughness=0.24)
    m_led_white = get_mat("LedLens", (0.86, 0.93, 1.00, 1.0), metallic=0.10, roughness=0.14)
    m_oled_glass = get_mat("OledGlass", (0.05, 0.16, 0.28, 1.0), metallic=0.25, roughness=0.12)

    # Fast bmesh primitive helpers (1 unit = 1 mm, zero bpy.ops scene-sync overhead)
    def _finish_mesh_obj(
        name: str,
        bm: "bmesh.types.BMesh",
        loc: Tuple[float, float, float],
        mat,
        col,
        rot_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        bevel: float = 0.0,
    ):
        mesh = bpy.data.meshes.new(name)
        bm.to_mesh(mesh)
        bm.free()
        for poly in mesh.polygons:
            poly.use_smooth = True
        obj = bpy.data.objects.new(name, mesh)
        obj.location = loc
        if rot_deg != (0.0, 0.0, 0.0):
            obj.rotation_euler = Euler(tuple(math.radians(a) for a in rot_deg), "XYZ")
        if bevel > 0.0:
            bev = obj.modifiers.new(name="Bevel", type="BEVEL")
            bev.width = bevel
            bev.segments = 2
        obj.data.materials.append(mat)
        col.objects.link(obj)
        return obj

    def add_box(
        name: str,
        cx: float,
        cy: float,
        cz: float,
        sx: float,
        sy: float,
        sz: float,
        mat,
        col,
        bevel: float = 0.25,
        rot_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ):
        bm = bmesh.new()
        bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Diagonal((sx, sy, sz, 1.0)))
        bw = min(bevel, 0.28 * min(sx, sy, sz)) if bevel > 0.0 else 0.0
        return _finish_mesh_obj(name, bm, (cx, cy, cz), mat, col, rot_deg=rot_deg, bevel=bw)

    def add_cyl(
        name: str,
        cx: float,
        cy: float,
        cz: float,
        radius: float,
        depth: float,
        mat,
        col,
        verts: int = 28,
        rot_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ):
        bm = bmesh.new()
        bmesh.ops.create_cone(
            bm,
            cap_ends=True,
            cap_tris=False,
            segments=verts,
            radius1=radius,
            radius2=radius,
            depth=depth,
        )
        return _finish_mesh_obj(name, bm, (cx, cy, cz), mat, col, rot_deg=rot_deg)

    def add_torus(
        name: str,
        cx: float,
        cy: float,
        cz: float,
        major_r: float,
        minor_r: float,
        mat,
        col,
        rot_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ):
        bm = bmesh.new()
        n_maj, n_min = 32, 14
        rings = []
        for i in range(n_maj):
            phi = 2.0 * math.pi * i / n_maj
            cp, sp = math.cos(phi), math.sin(phi)
            ring = []
            for j in range(n_min):
                th = 2.0 * math.pi * j / n_min
                r = major_r + minor_r * math.cos(th)
                z = minor_r * math.sin(th)
                ring.append(bm.verts.new((r * cp, r * sp, z)))
            rings.append(ring)
        for i in range(n_maj):
            inext = (i + 1) % n_maj
            for j in range(n_min):
                jnext = (j + 1) % n_min
                bm.faces.new((rings[i][j], rings[inext][j], rings[inext][jnext], rings[i][jnext]))
        return _finish_mesh_obj(name, bm, (cx, cy, cz), mat, col, rot_deg=rot_deg)

    def add_ribbon_strip(
        name: str,
        path_pts: Sequence[Tuple[float, float, float]],
        width_vec: Tuple[float, float, float],
        n_wires: int,
        pitch: float,
        mat_grey,
        mat_red,
        col,
        red_index: int = 0,
        pwr_indices: Sequence[int] = (),
    ):
        """Build a realistic multi-conductor corrugated IDC ribbon along a 3D polyline."""
        wv = Vector(width_vec).normalized()
        pts = [Vector(p) for p in path_pts]
        half_w = 0.5 * (n_wires - 1) * pitch
        wire_r = 0.45 * pitch
        for w_idx in range(n_wires):
            offset = (-half_w + w_idx * pitch) * wv
            curve_data = bpy.data.curves.new(f"{name}_w{w_idx}", type="CURVE")
            curve_data.dimensions = "3D"
            curve_data.bevel_depth = wire_r * (1.22 if (w_idx == red_index or w_idx in pwr_indices) else 1.0)
            curve_data.bevel_resolution = 3
            spline = curve_data.splines.new("POLY")
            spline.points.add(len(pts) - 1)
            for i, pt in enumerate(pts):
                p = pt + offset
                spline.points[i].co = (p.x, p.y, p.z, 1.0)
            c_obj = bpy.data.objects.new(f"{name}_w{w_idx}", curve_data)
            if w_idx == red_index:
                c_mat = mat_red
            elif w_idx in pwr_indices:
                c_mat = m_ribbon_pwr
            else:
                c_mat = mat_grey if (w_idx % 2 == 0) else m_ribbon_alt
            c_obj.data.materials.append(c_mat)
            link_to(c_obj, col)

    # --------------------------------------------------------------------------
    # Lighting & Shadow Catcher Ground (Crisp sun angles -> zero shadow grain!)
    # --------------------------------------------------------------------------
    bm_g = bmesh.new()
    bmesh.ops.create_grid(bm_g, x_segments=1, y_segments=1, size=145.0)
    ground_mesh = bpy.data.meshes.new("ShadowCatcher")
    bm_g.to_mesh(ground_mesh)
    bm_g.free()
    ground = bpy.data.objects.new("ShadowCatcher", ground_mesh)
    ground.location = (72.0, 0.0, 0.0)
    ground.scale = (1.15, 0.72, 1.0)
    ground.is_shadow_catcher = True
    col_ground.objects.link(ground)

    def add_sun_light(name: str, from_xyz: Tuple[float, float, float], to_xyz: Tuple[float, float, float], energy: float, angle_deg: float):
        ld = bpy.data.lights.new(name=name, type="SUN")
        ld.energy = energy
        ld.angle = math.radians(angle_deg)
        lo = bpy.data.objects.new(name=name, object_data=ld)
        lo.location = from_xyz
        lo.rotation_euler = (Vector(to_xyz) - Vector(from_xyz)).to_track_quat("-Z", "Y").to_euler()
        col_lights.objects.link(lo)

    add_sun_light("KeySun", (240.0, -240.0, 360.0), (80.0, 0.0, 50.0), 2.5, 2.4)
    add_sun_light("FillSun", (90.0, 280.0, 260.0), (80.0, 0.0, 50.0), 1.4, 4.0)
    add_sun_light("SideTunnelSun", (95.0, -280.0, 175.0), (95.0, 0.0, 52.0), 1.35, 3.0)
    add_sun_light("BackRimSun", (-220.0, 140.0, 250.0), (60.0, 0.0, 45.0), 1.05, 3.5)

    # --------------------------------------------------------------------------
    # 1. CaDA C51304W (Smart Power Module 3.6 V) Chassis + Wheels + Mono-Shock
    # --------------------------------------------------------------------------
    # Coordinate convention:
    # +X = forward (nose), X = 0 at rear wall of 6x6 main battery box
    # +Y = left side (Col A), -Y = right side (Col R / Col N)
    # +Z = upward from ground Z = 0 (wheel radius = 26 mm)
    Z_AXLE = 26.0
    X_REAR_AXLE = -20.0
    X_FRONT_AXLE = 160.0

    # Main 6x6 stud battery/receiver box (48 x 48 mm, X=0..48, Z=14..38)
    add_box("ChassisMainBox", 24.0, 0.0, 26.0, 48.0, 48.0, 24.0, m_abs_chassis, col_chassis, bevel=1.2)
    # Stepped front neck (4x5 studs = 32 x 40 mm, X=48..88, Z=15..34.8) + front nose beam (X=88..172)
    add_box("ChassisNeck", 68.0, 0.0, 24.9, 40.0, 32.0, 19.8, m_abs_chassis, col_chassis, bevel=1.0)
    add_box("ChassisNoseBeam", 130.0, 0.0, 24.9, 84.0, 32.0, 18.0, m_abs_chassis, col_chassis, bevel=1.0)
    # Front bumper cross-bar with 3 Technic holes
    add_box("ChassisFrontBumper", 173.0, 0.0, 25.0, 6.0, 56.0, 12.0, m_abs_dark, col_chassis, bevel=1.0)

    # Ribbed side pods (characteristic CaDA Smart Power Module side skirts)
    for side_s in (-1.0, 1.0):
        add_box(f"SidePod_{side_s}", 52.0, side_s * 34.0, 22.0, 86.0, 20.0, 14.0, m_abs_dark, col_chassis, bevel=1.2)
        for r_i in range(6):
            add_box(
                f"SideRib_{side_s}_{r_i}",
                18.0 + r_i * 13.0,
                side_s * 43.5,
                22.5,
                4.5,
                3.0,
                11.0,
                m_abs_chassis,
                col_chassis,
                bevel=0.4,
            )

    # Technic hole bezels on rear 6x6 deck & front neck (8.0 mm LEGO pitch)
    for ix in range(6):
        for iy in range(6):
            if ix in (0, 5) or iy in (0, 5):
                hx = 4.0 + ix * 8.0
                hy = -20.0 + iy * 8.0
                add_cyl(f"TechHoleMain_{ix}_{iy}", hx, hy, 38.1, 2.4, 0.8, m_abs_dark, col_chassis, verts=20)
    for ix in range(5):
        for iy in (-12.0, -4.0, 4.0, 12.0):
            hx = 52.0 + ix * 8.0
            add_cyl(f"TechHoleNeck_{ix}_{iy}", hx, iy, 34.9, 2.4, 0.8, m_abs_dark, col_chassis, verts=20)

    # Rear 260SC motor gearbox & rear mono-shock coil suspension right behind X = 0
    add_box("RearGearbox260", -20.0, 0.0, 24.0, 38.0, 40.0, 20.0, m_abs_dark, col_chassis, bevel=1.5)
    add_cyl("RearAxleShaft", X_REAR_AXLE, 0.0, Z_AXLE, 3.2, 136.0, m_steel, col_chassis, rot_deg=(90.0, 0.0, 0.0))
    # Inclined rear mono-shock right behind X = 0 (Z up to 54 mm -> explains why Floor 1 stops at X = 0!)
    add_cyl("MonoShockDamper", -13.0, 0.0, 42.0, 3.2, 24.0, m_steel, col_chassis, rot_deg=(0.0, 28.0, 0.0))
    for k in range(6):
        t = k / 5.0
        sx = -18.5 + t * 11.0
        sz = 33.5 + t * 17.0
        add_torus(f"ShockCoil_{k}", sx, 0.0, sz, 5.6, 1.15, m_spring_red, col_chassis, rot_deg=(0.0, 28.0, 0.0))
    add_box("ShockTopMount", -5.5, 0.0, 51.5, 7.0, 12.0, 6.0, m_abs_dark, col_chassis, bevel=0.8)

    # Front steering bridge F130 & tie-rods
    add_box("FrontSteerGearbox", 156.0, 0.0, 23.5, 24.0, 42.0, 16.0, m_abs_dark, col_chassis, bevel=1.2)
    add_cyl("FrontSteerAxle", X_FRONT_AXLE, 0.0, Z_AXLE, 3.0, 134.0, m_abs_dark, col_chassis, rot_deg=(90.0, 0.0, 0.0))
    add_box("FrontTieRod", 149.0, 0.0, 24.0, 3.5, 108.0, 3.0, m_steel, col_chassis, bevel=0.4)

    # Four Sport Wheels (Right wheels in col_wheels_right so Side Profile view can hide them!)
    def build_wheel(tag: str, wx: float, wy: float, target_col):
        add_cyl(f"TireCore_{tag}", wx, wy, Z_AXLE, 24.8, 21.0, m_tire, target_col, verts=48, rot_deg=(90.0, 0.0, 0.0))
        for tr in (-7.2, -2.4, 2.4, 7.2):
            add_torus(
                f"TireTread_{tag}_{tr}",
                wx,
                wy + tr,
                Z_AXLE,
                24.6,
                1.6,
                m_tire,
                target_col,
                rot_deg=(90.0, 0.0, 0.0),
            )
        add_cyl(f"RimOuter_{tag}", wx, wy, Z_AXLE, 16.5, 21.8, m_rim, target_col, verts=36, rot_deg=(90.0, 0.0, 0.0))
        add_cyl(f"RimHub_{tag}", wx, wy + (-11.2 if wy < 0 else 11.2), Z_AXLE, 4.5, 2.2, m_steel, target_col, verts=24, rot_deg=(90.0, 0.0, 0.0))

    build_wheel("RR", X_REAR_AXLE, -68.0, col_wheels_right)
    build_wheel("FR", X_FRONT_AXLE, -68.0, col_wheels_right)
    build_wheel("RL", X_REAR_AXLE, 68.0, col_wheels_left)
    build_wheel("FL", X_FRONT_AXLE, 68.0, col_wheels_left)

    # --------------------------------------------------------------------------
    # 2. Lego Donor Plates & M2.5x40 Standoff Assemblies (Ø2.5 mm studs + M2.5x4x3.5)
    # --------------------------------------------------------------------------
    Z_LEGO_MAIN_BOT = 38.0
    Z_LEGO_MAIN_TOP = 41.2   # 1 LEGO plate = 3.2 mm
    Z_LEGO_FRONT_BOT = 34.8
    Z_LEGO_FRONT_TOP = 38.0

    # Both Floor 1 and Front F1 sit at Z = 51.7..53.3 mm (>= 10.5 mm clearance over Lego plate!)
    Z_F1_BOT = 51.7
    Z_F1_TOP = 53.3
    # Floor 2 sits 18.5 mm above Floor 1: Z = 71.8..73.4 mm
    Z_F2_BOT = 71.8
    Z_F2_TOP = 73.4
    # Front F2 optical board sits 16.5 mm above Front F1: Z = 69.8..71.4 mm
    Z_FF2_BOT = 69.8
    Z_FF2_TOP = 71.4

    # Main Lego donor plate (supports 70 x 50 mm stack corners)
    add_box("LegoDonorMain", 35.0, 0.0, 0.5 * (Z_LEGO_MAIN_BOT + Z_LEGO_MAIN_TOP), 70.0, 48.0, 3.2, m_lego_plate, col_stacks, bevel=0.35)
    for lx in range(8):
        for ly in (-16.0, -8.0, 0.0, 8.0, 16.0):
            add_cyl(f"LegoStudM_{lx}_{ly}", 7.0 + lx * 8.0, ly, Z_LEGO_MAIN_TOP + 0.85, 2.4, 1.7, m_lego_plate, col_stacks, verts=20)

    # Front Lego donor plate (supports 60 x 40 mm stack corners, stepped down 3.2 mm on neck)
    add_box("LegoDonorFront", 132.0, 0.0, 0.5 * (Z_LEGO_FRONT_BOT + Z_LEGO_FRONT_TOP), 60.0, 38.0, 3.2, m_lego_plate, col_stacks, bevel=0.35)
    for lx in range(7):
        for ly in (-12.0, -4.0, 4.0, 12.0):
            add_cyl(f"LegoStudF_{lx}_{ly}", 108.0 + lx * 8.0, ly, Z_LEGO_FRONT_TOP + 0.85, 2.4, 1.7, m_lego_plate, col_stacks, verts=20)

    def build_m25_post(tag: str, px: float, py: float, z_plate_bot: float, z_plate_top: float, z_upper_top: float):
        """Countersunk M2.5x40 screw (Ø2.5 mm) melted flush from below + M2.5x4x3.5 brass sleeves + washers + locknut."""
        z_stud_top = z_plate_bot + 40.0
        # Stainless steel M2.5x40 threaded rod (Ø2.5 mm -> r = 1.25 mm)
        add_cyl(f"M25Stud_{tag}", px, py, 0.5 * (z_plate_bot + z_stud_top), 1.25, 40.0, m_steel, col_stacks, verts=24)
        # Flush countersunk head underneath Lego donor plate
        add_cyl(f"M25Head_{tag}", px, py, z_plate_bot + 0.45, 2.35, 0.9, m_steel, col_stacks, verts=24)
        # Lower knurled brass sleeves (M2.5x4x3.5 + M2.5x3x3.5, outer Ø3.5 mm -> r = 1.75 mm) between Lego plate and Floor 1
        z_span_low = Z_F1_BOT - 0.6 - z_plate_top
        n_low = max(2, int(round(z_span_low / 3.6)))
        dz_l = z_span_low / n_low
        for i in range(n_low):
            zc = z_plate_top + (i + 0.5) * dz_l
            add_cyl(f"BrassLow_{tag}_{i}", px, py, zc, 1.75, dz_l - 0.22, m_brass, col_stacks, verts=20)
        # Nylon washers hugging Floor 1
        add_cyl(f"WasherF1B_{tag}", px, py, Z_F1_BOT - 0.3, 2.45, 0.6, m_nylon, col_stacks, verts=20)
        add_cyl(f"WasherF1T_{tag}", px, py, Z_F1_TOP + 0.3, 2.45, 0.6, m_nylon, col_stacks, verts=20)
        # Inter-floor knurled brass sleeves M2.5x4x3.5
        z_u_bot = z_upper_top - 1.6
        z_span_mid = (z_u_bot - 0.6) - (Z_F1_TOP + 0.6)
        n_mid = 4
        dz_m = z_span_mid / n_mid
        for i in range(n_mid):
            zc = Z_F1_TOP + 0.6 + (i + 0.5) * dz_m
            add_cyl(f"BrassMid_{tag}_{i}", px, py, zc, 1.75, dz_m - 0.25, m_brass, col_stacks, verts=20)
        # Nylon washer + B2.5/G spring washer + B2.5/N/H nyloc hex nut on top
        add_cyl(f"WasherF2B_{tag}", px, py, z_u_bot - 0.3, 2.45, 0.6, m_nylon, col_stacks, verts=20)
        add_cyl(f"WasherF2T_{tag}", px, py, z_upper_top + 0.35, 2.55, 0.7, m_steel, col_stacks, verts=20)
        add_cyl(f"LockNut_{tag}", px, py, z_upper_top + 1.65, 2.65, 2.0, m_steel, col_stacks, verts=6)

    MAIN_CORNERS = [(3.0, -22.2), (67.0, -22.2), (3.0, 22.2), (67.0, 22.2)]
    for idx, (mx, my) in enumerate(MAIN_CORNERS):
        build_m25_post(f"Main_{idx}", mx, my, Z_LEGO_MAIN_BOT, Z_LEGO_MAIN_TOP, Z_F2_TOP)

    FRONT_CORNERS = [(105.0, -17.2), (159.0, -17.2), (105.0, 17.2), (159.0, 17.2)]
    for idx, (fx, fy) in enumerate(FRONT_CORNERS):
        build_m25_post(f"Front_{idx}", fx, fy, Z_LEGO_FRONT_BOT, Z_LEGO_FRONT_TOP, Z_FF2_TOP)

    # --------------------------------------------------------------------------
    # 3. Four FR4 Perfboards (Solid for Views 1 & 2, Ghosted for View 3 IDC close-up)
    # --------------------------------------------------------------------------
    def build_fr4_board(name: str, cx: float, cy: float, z_bot: float, sx: float, sy: float):
        cz = z_bot + 0.8
        add_box(f"{name}_Solid", cx, cy, cz, sx, sy, 1.6, m_fr4, col_boards_solid, bevel=0.25)
        add_box(f"{name}_Ghost", cx, cy, cz, sx, sy, 1.6, m_fr4_ghost, col_boards_ghost, bevel=0.25)
        # Crisp dark-emerald perimeter edge frame on Ghost boards so outlines read clearly in View 3
        ew = 0.85
        for dy in (-0.5 * sy + 0.5 * ew, 0.5 * sy - 0.5 * ew):
            add_box(f"{name}_GEdgeX_{dy}", cx, cy + dy, cz, sx, ew, 1.72, m_fr4_edge, col_boards_ghost, bevel=0.1)
        for dx in (-0.5 * sx + 0.5 * ew, 0.5 * sx - 0.5 * ew):
            add_box(f"{name}_GEdgeY_{dx}", cx + dx, cy, cz, ew, sy, 1.72, m_fr4_edge, col_boards_ghost, bevel=0.1)
        # Subtle perimeter copper pad strip hint for perfboard realism
        for side_y in (-0.5 * sy + 2.6, 0.5 * sy - 2.6):
            n_r = int((sx - 8.0) / 2.54)
            for k in range(0, n_r, 2):
                px = (cx - 0.5 * sx + 5.0) + k * 2.54
                add_cyl(f"{name}_Pad_{side_y}_{k}", px, cy + side_y, z_bot + 1.62, 0.72, 0.06, m_cu_gold, col_boards_solid, verts=12)

    build_fr4_board("Floor1_70x50", 35.0, 0.0, Z_F1_BOT, 70.0, 50.0)
    build_fr4_board("Floor2_70x50", 35.0, 0.0, Z_F2_BOT, 70.0, 50.0)
    build_fr4_board("FrontF1_60x40", 132.0, 0.0, Z_F1_BOT, 60.0, 40.0)
    build_fr4_board("FrontF2_60x40", 132.0, 0.0, Z_FF2_BOT, 60.0, 40.0)

    # --------------------------------------------------------------------------
    # 4. Key Electronic Modules & Perimeter Screw Terminals on All 4 Boards
    # --------------------------------------------------------------------------
    # --- Floor 1 (Power & Drives, Z_F1_TOP = 53.3 mm) ---
    # Right-edge power cluster: J1 (DG301-5.0-3P12 at 15R..19R) + XS1 (DC308-2.54-2P at 21R..22R, facing -Y right!)
    add_box("J1_JBAT", 21.0, -21.5, Z_F1_TOP + 5.0, 15.0, 7.5, 10.0, m_term_blue, col_boards_solid, bevel=0.35)
    for k in (-5.0, 0.0, 5.0):
        add_cyl(f"J1_Screw_{k}", 21.0 + k, -21.5, Z_F1_TOP + 10.1, 1.6, 0.5, m_steel, col_boards_solid, verts=16)
    add_box("XS1_CHG", 9.5, -22.2, Z_F1_TOP + 3.8, 6.2, 6.0, 7.6, m_term_grn, col_boards_solid, bevel=0.35)
    # Rear connectors: compact 2-pin J2 (M1 ZL263/ZL211 at 23E..23F), vertical rear-facing U19 OLED (21H..21K), and XS2 (WPT at 24M..24O)
    add_box("J2_M1_ZL263", 4.5, 10.2, Z_F1_TOP + 2.2, 8.4, 5.3, 4.3, m_idc_blk, col_boards_solid, bevel=0.2)
    add_box("U19_OLED_Socket", 8.0, 1.3, Z_F1_TOP + 2.2, 8.5, 10.4, 4.3, m_idc_blk, col_boards_solid, bevel=0.2)
    add_box("U19_OLED_PCB", -1.4, 1.3, Z_F1_TOP + 13.5, 1.5, 27.3, 27.0, m_pcb_blue, col_boards_solid, bevel=0.2)
    add_box("U19_OLED_Glass", -2.4, 1.3, Z_F1_TOP + 15.2, 0.8, 25.8, 19.0, m_oled_glass, col_boards_solid, bevel=0.15)
    add_box("XS2_WPT", 4.0, -11.5, Z_F1_TOP + 4.8, 7.5, 10.2, 9.6, m_term_grn, col_boards_solid, bevel=0.35)
    # Front compact 2-pin J3 (M2 ZL263/ZL211 at 01H..01I, right beside XP2 at 01L..01O!)
    add_box("J3_M2_ZL263", 66.2, 3.8, Z_F1_TOP + 2.2, 8.4, 5.3, 4.3, m_idc_blk, col_boards_solid, bevel=0.2)
    # Single direct-soldered MX1508 (U2 at 03D..10K), MT3608 x 2 (U4, U5), direct-soldered INA226 (U1 at 12J..19P), 5x 470 uF capacitors
    add_box("U2_MX1508", 50.0, 6.5, Z_F1_TOP + 3.4, 24.5, 21.0, 1.8, m_pcb_red, col_boards_solid, bevel=0.2)
    add_box("U4_MT3608", 24.5, 17.8, Z_F1_TOP + 3.4, 17.0, 11.5, 1.8, m_pcb_blue, col_boards_solid, bevel=0.2)
    add_box("U5_MT3608", 52.0, -16.5, Z_F1_TOP + 3.4, 14.5, 11.5, 1.8, m_pcb_blue, col_boards_solid, bevel=0.2)
    add_box("U1_INA226", 28.0, -9.0, Z_F1_TOP + 3.4, 19.5, 18.0, 1.8, m_pcb_purple, col_boards_solid, bevel=0.2)
    for idx, (cx, cy) in enumerate([(61.0, 16.5), (14.0, 21.5), (36.0, 16.5), (47.0, -9.0), (61.5, -16.5)]):
        add_cyl(f"Cap470_{idx}", cx, cy, Z_F1_TOP + 5.6, 3.2, 10.8, m_cap_blk, col_boards_solid, verts=24)
        add_cyl(f"CapTop_{idx}", cx, cy, Z_F1_TOP + 11.05, 2.8, 0.2, m_steel, col_boards_solid, verts=24)

    # --- Floor 2 (ESP32 & Sensors, Z_F2_TOP = 73.4 mm) ---
    # U6: ESP32-DOWD-V3 transverse in rear half (USB-C on +Y left, Wi-Fi PCB antenna overhanging -Y right)
    add_box("U6_SocketsL", 16.0, 0.0, Z_F2_TOP + 4.2, 2.5, 38.0, 8.4, m_idc_blk, col_boards_solid, bevel=0.2)
    add_box("U6_SocketsR", 41.4, 0.0, Z_F2_TOP + 4.2, 2.5, 38.0, 8.4, m_idc_blk, col_boards_solid, bevel=0.2)
    add_box("U6_ESP32_PCB", 28.7, -1.5, Z_F2_TOP + 9.4, 28.0, 51.0, 1.6, m_pcb_blk, col_boards_solid, bevel=0.25)
    add_box("U6_WROOM_Shield", 28.7, -3.5, Z_F2_TOP + 11.6, 16.0, 18.0, 3.0, m_rf_shield, col_boards_solid, bevel=0.3)
    add_box("U6_USBC", 28.7, 22.5, Z_F2_TOP + 11.4, 7.5, 9.0, 3.2, m_steel, col_boards_solid, bevel=0.4)
    # I2C sensors in front half of Floor 2 (OLED U19 moved to Floor 1 rear!)
    add_box("U10_LSM6DS3", 55.0, -5.0, Z_F2_TOP + 5.8, 12.0, 14.0, 1.6, m_pcb_purple, col_boards_solid, bevel=0.2)
    add_box("U11_HW127", 63.0, 11.0, Z_F2_TOP + 5.8, 11.0, 12.0, 1.6, m_pcb_blue, col_boards_solid, bevel=0.2)
    add_box("U12_APDS9960", 63.0, -12.0, Z_F2_TOP + 5.8, 11.0, 14.0, 1.6, m_pcb_purple, col_boards_solid, bevel=0.2)
    add_box("U15_VL53_Rear", 47.0, 9.0, Z_F2_TOP + 6.5, 3.0, 13.0, 10.5, m_pcb_purple, col_boards_solid, bevel=0.2)

    # --- Front F1 v2.0 (ESP32-C3 SuperMini Coprocessor + Nose Sensors, Z_F1_TOP = 53.3 mm) ---
    # U18: ESP32-C3 SuperMini (22.5 x 18.0 mm transverse in 09C..15J: X ~ 129.5 mm, Y ~ +3.8 mm, USB-C on +Y left!)
    add_box("U18_SocketsT", 137.1, 3.8, Z_F1_TOP + 4.2, 2.5, 20.4, 8.4, m_idc_blk, col_boards_solid, bevel=0.2)
    add_box("U18_SocketsB", 121.9, 3.8, Z_F1_TOP + 4.2, 2.5, 20.4, 8.4, m_idc_blk, col_boards_solid, bevel=0.2)
    add_box("U18_C3_PCB", 129.5, 4.2, Z_F1_TOP + 9.2, 18.0, 22.8, 1.6, m_pcb_red, col_boards_solid, bevel=0.25)
    add_box("U18_C3_SoC", 129.5, 3.0, Z_F1_TOP + 10.6, 5.2, 5.2, 1.1, m_idc_blk, col_boards_solid, bevel=0.15)
    add_box("U18_C3_USBC", 129.5, 13.8, Z_F1_TOP + 11.2, 7.2, 7.5, 3.1, m_steel, col_boards_solid, bevel=0.35)
    add_box("U18_C3_Ant", 129.5, -5.2, Z_F1_TOP + 10.6, 3.2, 5.2, 1.2, m_pir_white, col_boards_solid, bevel=0.15)
    # Local 1N5819 Schottky (VD2) + 470 uF hold-up capacitor (C1 at 18B/17B, rear-left of F1)
    add_cyl("C1_F1_470", 110.2, 13.8, Z_F1_TOP + 5.8, 4.0, 11.2, m_cap_blk, col_boards_solid, verts=24)
    add_cyl("C1_F1_Top", 110.2, 13.8, Z_F1_TOP + 11.45, 3.6, 0.2, m_steel, col_boards_solid, verts=24)
    add_cyl("VD2_1N5819", 110.2, 6.4, Z_F1_TOP + 2.2, 1.35, 5.0, m_idc_blk, col_boards_solid, verts=18, rot_deg=(90.0, 0.0, 0.0))

    # U14: Front VL53L0X #1 at nose Row 01 (X = 160.5 mm, facing +X forward)
    add_box("U14_VL53_Front", 160.2, 0.0, Z_F1_TOP + 6.2, 3.2, 13.5, 10.5, m_pcb_purple, col_boards_solid, bevel=0.2)
    add_box("U14_LaserWindow", 162.0, 0.0, Z_F1_TOP + 8.2, 0.8, 5.5, 3.2, m_idc_blk, col_boards_solid, bevel=0.1)
    # Headlights HL1 (left) & HL2 (right) 5 mm white LEDs protruding forward
    for hy in (-14.5, 14.5):
        add_cyl(f"Headlight_{hy}", 162.5, hy, Z_F1_TOP + 4.2, 2.5, 6.5, m_led_white, col_boards_solid, verts=24, rot_deg=(0.0, 90.0, 0.0))
    # Left edge SR-505 PIR dome (06A..08A)
    add_box("U17_SR505_PCB", 145.5, 16.5, Z_F1_TOP + 4.5, 14.0, 5.0, 7.0, m_pcb_blue, col_boards_solid, bevel=0.2)
    bm_s = bmesh.new()
    bmesh.ops.create_uvsphere(bm_s, u_segments=20, v_segments=12, radius=4.2)
    _finish_mesh_obj("U17_SR505_Dome", bm_s, (145.5, 19.2, Z_F1_TOP + 5.5), m_pir_white, col_boards_solid)

    # --- Front F2 v2.0 (Upper Nose Camera + SG-90 Servo, Z_FF2_TOP = 71.4 mm) ---
    # U16: ESP32-CAM in dual 8-pin sockets + forward OV2640 camera lens + SG-90 tilt micro-servo
    add_box("U16_ESPCAM_PCB", 128.0, 2.0, Z_FF2_TOP + 8.5, 40.0, 27.0, 1.6, m_pcb_blk, col_boards_solid, bevel=0.25)
    add_box("U16_CAM_Shield", 124.0, 2.0, Z_FF2_TOP + 10.6, 16.0, 16.0, 2.8, m_rf_shield, col_boards_solid, bevel=0.25)
    add_box("M3_SG90_Body", 154.5, 2.0, Z_FF2_TOP + 9.5, 12.2, 22.5, 16.0, m_servo_blue, col_boards_solid, bevel=0.4)
    add_cyl("OV2640_Barrel", 161.2, 2.0, Z_FF2_TOP + 13.5, 4.4, 5.5, m_idc_blk, col_boards_solid, verts=28, rot_deg=(0.0, 90.0, 0.0))
    add_cyl("OV2640_Glass", 164.1, 2.0, Z_FF2_TOP + 13.5, 3.0, 0.6, m_oled_glass, col_boards_solid, verts=24, rot_deg=(0.0, 90.0, 0.0))
    add_cyl("C_CAM_470", 118.0, 16.5, Z_FF2_TOP + 5.8, 4.0, 11.2, m_cap_blk, col_boards_solid, verts=24)

    # --------------------------------------------------------------------------
    # 5. v2.0 Inter-Board Connectors & Harnesses (`col_idc`):
    #    - XP1: 16-pin IDC (ZL231-16KG + AWP-16) on right edge 03Q..10R
    #    - XP2 <-> XP2_IN: 4-pin 2.54 mm top bridge (01L..01O <-> 20G..20J: GND, +5V_CAM, TX, RX)
    #    - XF1: 5-pin 2.54 mm right-edge bridge (10N..14N: GND, SERVO, +5V_CAM, CAM_TX, CAM_RX)
    # --------------------------------------------------------------------------
    m_wire_tx = get_mat("WireUartTx", (0.10, 0.64, 0.32, 1.0), metallic=0.0, roughness=0.48)
    m_wire_rx = get_mat("WireUartRx", (0.12, 0.42, 0.86, 1.0), metallic=0.0, roughness=0.48)
    m_wire_pwm = get_mat("WireServoPwm", (0.92, 0.72, 0.06, 1.0), metallic=0.0, roughness=0.48)
    m_xh_wht = get_mat("XhHousing", (0.90, 0.91, 0.93, 1.0), metallic=0.05, roughness=0.34)

    def add_discrete_wire(name: str, pts_xyz: Sequence[Tuple[float, float, float]], radius: float, mat):
        curve_data = bpy.data.curves.new(name, type="CURVE")
        curve_data.dimensions = "3D"
        curve_data.bevel_depth = radius
        curve_data.bevel_resolution = 4
        spline = curve_data.splines.new("BEZIER")
        spline.bezier_points.add(len(pts_xyz) - 1)
        for idx_p, p in enumerate(pts_xyz):
            bp = spline.bezier_points[idx_p]
            bp.co = Vector(p)
            bp.handle_left_type = "AUTO"
            bp.handle_right_type = "AUTO"
        c_obj = bpy.data.objects.new(name, curve_data)
        c_obj.data.materials.append(mat)
        link_to(c_obj, col_idc)

    # A) XP1 v2.0 (Main Stack LEFT Side 04A..10B: X centered at 49.0 mm, Y = +24.5 mm, mouth facing +Y left, 14P AWP-14!)
    XP1_X = 49.0
    XP1_LEN = 22.84   # ZL231-14KG outer length
    for tag, z_top in (("F1", Z_F1_TOP), ("F2", Z_F2_TOP)):
        add_box(f"XP1_Hdr_{tag}", XP1_X, 24.5, z_top + 4.5, XP1_LEN, 8.8, 8.8, m_idc_blk, col_idc, bevel=0.3)
        add_box(f"XP1_AWP_{tag}", XP1_X, 30.8, z_top + 4.5, 20.2, 6.6, 7.2, m_awp_plug, col_idc, bevel=0.3)
        add_box(f"XP1_KeyUp_{tag}", XP1_X, 30.8, z_top + 9.0, 5.4, 6.4, 2.2, m_key_gold, col_idc, bevel=0.2)
        add_cyl(f"XP1_Pin1Mark_{tag}", XP1_X + 8.0, 34.2, z_top + 6.2, 1.2, 0.6, m_ribbon_red, col_idc, verts=3, rot_deg=(90.0, 0.0, 0.0))

    xp1_pts = [
        (XP1_X, 33.2, Z_F1_TOP + 4.5),
        (XP1_X, 36.8, Z_F1_TOP + 6.2),
        (XP1_X, 38.0, 0.5 * (Z_F1_TOP + Z_F2_TOP) + 4.5),
        (XP1_X, 36.8, Z_F2_TOP + 2.8),
        (XP1_X, 33.2, Z_F2_TOP + 4.5),
    ]
    add_ribbon_strip("XP1_Ribbon14", xp1_pts, (1.0, 0.0, 0.0), 14, 1.27, m_ribbon, m_ribbon_red, col_idc, red_index=13)

    # B) XF1 v2.0 (Front Stack Right Side 10N..14N: 5-pin 2.54 mm right-angle header + 5-wire 1-to-1 cable!)
    XF1_X = 132.0
    XF1_LEN = 12.8   # 5 x 2.54 mm housing
    for tag, z_top in (("FF1", Z_F1_TOP), ("FF2", Z_FF2_TOP)):
        add_box(f"XF1_Hdr_{tag}", XF1_X, -18.6, z_top + 2.8, XF1_LEN, 5.5, 5.2, m_idc_blk, col_idc, bevel=0.25)
        add_box(f"XF1_Plug_{tag}", XF1_X, -23.2, z_top + 2.8, 12.6, 5.2, 4.6, m_xh_wht, col_idc, bevel=0.25)
        add_cyl(f"XF1_Pin1Mark_{tag}", XF1_X + 5.08, -25.9, z_top + 4.4, 0.95, 0.5, m_ribbon_red, col_idc, verts=3, rot_deg=(90.0, 0.0, 0.0))

    xf1_mats = [m_abs_dark, m_wire_pwm, m_ribbon_red, m_wire_tx, m_wire_rx]  # 1:GND, 2:SERVO, 3:+5V_CAM, 4:CAM_TX, 5:CAM_RX
    for idx_w, w_mat in enumerate(xf1_mats):
        wx = XF1_X + (2 - idx_w) * 2.54   # Pin 1 (10N) forward +X, Pin 5 (14N) rear -X
        add_discrete_wire(
            f"XF1_Wire5_{idx_w + 1}",
            [
                (wx, -25.4, Z_F1_TOP + 2.8),
                (wx, -28.8, Z_F1_TOP + 4.8),
                (wx, -29.8, 0.5 * (Z_F1_TOP + Z_FF2_TOP) + 2.8),
                (wx, -28.8, Z_FF2_TOP + 0.8),
                (wx, -25.4, Z_FF2_TOP + 2.8),
            ],
            0.72,
            w_mat,
        )

    # C) XP2 <-> XP2_IN v2.0 (Top-mounted 4-pin 2.54 mm UART + +5V_CAM Bridge: 01L..01O <-> 20G..20J!)
    Z_XP2_TOP = Z_F1_TOP + 2.8   # 56.1 mm — right on TOP of Floor 1 & Front F1!
    XP2_REAR_Y = -10.16          # Center of 01L..01O on Floor 1
    XP2_FRONT_Y = -2.54          # Center of 20G..20J on Front F1
    add_box("XP2_Hdr_Floor1", 67.6, XP2_REAR_Y, Z_XP2_TOP, 5.5, 10.4, 5.2, m_idc_blk, col_idc, bevel=0.25)
    add_box("XP2_Plug_Rear", 72.4, XP2_REAR_Y, Z_XP2_TOP, 5.4, 10.2, 4.6, m_xh_wht, col_idc, bevel=0.25)
    add_box("XP2_KeyTop_Rear", 72.4, XP2_REAR_Y, Z_XP2_TOP + 2.7, 3.8, 5.0, 1.1, m_key_gold, col_idc, bevel=0.15)

    add_box("XP2IN_Hdr_FrontF1", 104.4, XP2_FRONT_Y, Z_XP2_TOP, 5.5, 10.4, 5.2, m_idc_blk, col_idc, bevel=0.25)
    add_box("XP2IN_Plug_Front", 99.6, XP2_FRONT_Y, Z_XP2_TOP, 5.4, 10.2, 4.6, m_xh_wht, col_idc, bevel=0.25)
    add_box("XP2IN_KeyTop_Front", 99.6, XP2_FRONT_Y, Z_XP2_TOP + 2.7, 3.8, 5.0, 1.1, m_key_gold, col_idc, bevel=0.15)

    # 4 color-coded wires 1-to-1: 1=GND (dark), 2=+5V_CAM (red), 3=FRONT_TX (green), 4=FRONT_RX (blue)
    xp2_mats = [m_abs_dark, m_ribbon_red, m_wire_tx, m_wire_rx]
    for idx_w, w_mat in enumerate(xp2_mats):
        yr = -6.35 - idx_w * 2.54     # 01L (-6.35), 01M (-8.89), 01N (-11.43), 01O (-13.97)
        yf = +1.27 - idx_w * 2.54     # 20G (+1.27), 20H (-1.27), 20I (-3.81), 20J (-6.35)
        ym = 0.5 * (yr + yf)
        add_discrete_wire(
            f"XP2_Wire4_{idx_w + 1}",
            [
                (74.8, yr, Z_XP2_TOP),
                (81.5, 0.72 * yr + 0.28 * yf, Z_XP2_TOP + 1.2),
                (86.0, ym, Z_XP2_TOP + 1.6),
                (90.5, 0.28 * yr + 0.72 * yf, Z_XP2_TOP + 1.2),
                (97.2, yf, Z_XP2_TOP),
            ],
            0.78,
            w_mat,
        )

    # --------------------------------------------------------------------------
    # Helper to aim camera, project 3D anchors, and render high-res unobstructed viewport
    # --------------------------------------------------------------------------
    def render_view(
        view_id: str,
        cam_loc: Tuple[float, float, float],
        look_at: Tuple[float, float, float],
        ortho: bool,
        lens_or_scale: float,
        res_x: int,
        res_y: int,
        vis_flags: Dict[str, bool],
        anchors_3d: Dict[str, Tuple[float, float, float]],
    ) -> None:
        for cname, col_obj in (
            ("Chassis", col_chassis),
            ("WheelsRight", col_wheels_right),
            ("WheelsLeft", col_wheels_left),
            ("Stacks", col_stacks),
            ("BoardsSolid", col_boards_solid),
            ("BoardsGhost", col_boards_ghost),
            ("IdcCables", col_idc),
            ("Ground", col_ground),
        ):
            col_obj.hide_render = not vis_flags.get(cname, True)

        cam_data = bpy.data.cameras.new(name=f"Cam_{view_id}")
        if ortho:
            cam_data.type = "ORTHO"
            cam_data.ortho_scale = lens_or_scale
        else:
            cam_data.type = "PERSP"
            cam_data.lens = lens_or_scale
        cam_data.clip_start = 2.0
        cam_data.clip_end = 2500.0

        cam_obj = bpy.data.objects.new(f"Cam_{view_id}", cam_data)
        scene.collection.objects.link(cam_obj)
        cam_obj.location = Vector(cam_loc)
        direction = Vector(look_at) - Vector(cam_loc)
        cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        scene.camera = cam_obj

        scene.render.resolution_x = res_x
        scene.render.resolution_y = res_y
        scene.render.resolution_percentage = 100
        bpy.context.view_layer.update()

        proj: Dict[str, Tuple[float, float]] = {}
        for k, xyz in anchors_3d.items():
            co_ndc = world_to_camera_view(scene, cam_obj, Vector(xyz))
            u_px = float(co_ndc.x * res_x)
            v_px = float((1.0 - co_ndc.y) * res_y)
            proj[k] = (round(u_px, 1), round(v_px, 1))

        raw_png = TMP_DIR / f"{view_id}_raw.png"
        meta_json = TMP_DIR / f"{view_id}_anchors.json"
        scene.render.filepath = str(raw_png)
        bpy.ops.render.render(write_still=True)
        meta_json.write_text(json.dumps({"res": [res_x, res_y], "anchors": proj}, indent=2), encoding="utf-8")
        print(f"[OK] Rendered {raw_png}")

    # ==========================================================================
    # VIEW 1: Overall 3D Assembly on CaDA Chassis (Pulled back cleanly so all 4
    #         tires, chassis, both stacks & IDC cables fit with generous margin!)
    # ==========================================================================
    render_view(
        view_id="iso",
        cam_loc=(355.0, -365.0, 270.0),
        look_at=(86.0, -18.0, 22.0),
        ortho=False,
        lens_or_scale=35.5,
        res_x=2400,
        res_y=1060,
        vis_flags={
            "Chassis": True,
            "WheelsRight": True,
            "WheelsLeft": True,
            "Stacks": True,
            "BoardsSolid": True,
            "BoardsGhost": False,
            "IdcCables": True,
            "Ground": True,
        },
        anchors_3d={
            "rear_terms": (-2.0, 1.3, Z_F1_TOP + 18.0),
            "floor2": (28.0, 4.0, Z_F2_TOP + 12.5),
            "front_f2": (132.0, 2.0, Z_FF2_TOP + 13.0),
            "steer_wheel": (160.0, 68.0, 48.0),
            "j_bat": (21.0, -25.0, Z_F1_TOP + 5.0),
            "xp1": (XP1_X, 38.0, 0.5 * (Z_F1_TOP + Z_F2_TOP) + 4.5),
            "xp2": (86.0, -7.5, Z_XP2_TOP + 1.6),
            "xf1": (132.0, -29.8, 0.5 * (Z_F1_TOP + Z_FF2_TOP) + 2.8),
        },
    )

    # ==========================================================================
    # VIEW 2: 3D Right-Side Profile (Right wheels hidden; unobstructed cutaway of
    #         rear vertical OLED, M2.5x40 countersunk studs, sleeves & clearances!)
    # ==========================================================================
    render_view(
        view_id="profile",
        cam_loc=(76.0, -340.0, 74.0),
        look_at=(76.0, -6.0, 48.0),
        ortho=True,
        lens_or_scale=276.0,
        res_x=2400,
        res_y=1060,
        vis_flags={
            "Chassis": True,
            "WheelsRight": False,
            "WheelsLeft": True,
            "Stacks": True,
            "BoardsSolid": True,
            "BoardsGhost": False,
            "IdcCables": True,
            "Ground": True,
        },
        anchors_3d={
            "rear_wall": (-2.0, 1.3, Z_F1_TOP + 18.0),
            "locknut_top": (3.0, -22.2, Z_F2_TOP + 2.2),
            "xp1_side": (XP1_X, 38.0, 66.0),
            "nose_optics": (161.2, 2.0, Z_FF2_TOP + 15.5),
            "m25_stud_rear": (3.0, -22.2, Z_LEGO_MAIN_BOT + 0.5),
            "brass_sleeves": (67.0, -22.2, 0.5 * (Z_F1_BOT + Z_LEGO_MAIN_TOP)),
            "tunnel_xp2": (86.0, -7.5, Z_XP2_TOP + 1.6),
            "lego_front_step": (118.0, -19.0, 36.2),
            "z_deck_main": (3.0, -22.2, Z_LEGO_MAIN_TOP),
            "z_f1_bot": (3.0, -22.2, Z_F1_BOT),
            "z_f1_top": (3.0, -22.2, Z_F1_TOP),
            "z_f2_bot": (3.0, -22.2, Z_F2_BOT),
            "scale_0": (20.0, -22.2, 10.0),
            "scale_50": (70.0, -22.2, 10.0),
        },
    )

    # ==========================================================================
    # VIEW 3: 3D Close-Up of v2.0 Connectors XP1 (14P Left), XP2 <-> XP2_IN (4P), XF1 (5P Right)
    # ==========================================================================
    render_view(
        view_id="idc",
        cam_loc=(96.0, -248.0, 136.0),
        look_at=(88.0, 0.0, 60.0),
        ortho=False,
        lens_or_scale=42.0,
        res_x=2400,
        res_y=1060,
        vis_flags={
            "Chassis": False,
            "WheelsRight": False,
            "WheelsLeft": False,
            "Stacks": False,
            "BoardsSolid": False,
            "BoardsGhost": True,
            "IdcCables": True,
            "Ground": False,
        },
        anchors_3d={
            "xp1_top_hdr": (XP1_X - 6.5, 24.5, Z_F2_TOP + 7.5),
            "xp1_top_key": (XP1_X, 30.8, Z_F2_TOP + 9.8),
            "xp2_pwr_cam": (88.0, -5.1, Z_XP2_TOP + 1.6),
            "xf1_top_key": (XF1_X, -23.2, Z_FF2_TOP + 4.8),
            "xp1_red_j1": (XP1_X + 8.0, 38.0, 61.5),
            "xp2_key_down": (72.4, -10.16, Z_XP2_TOP + 3.0),
            "xp2_red_j1": (102.0, -2.54, Z_XP2_TOP + 3.0),
            "xf1_red_j1": (XF1_X + 5.08, -29.8, 61.5),
        },
    )


# ==============================================================================
# PART 2: CRISP PILLOW HEADER/FOOTER CALLOUT SHEET (ZERO OVERLAP, ZERO CLIPPING)
# ==============================================================================
def annotate_all_views() -> None:
    from PIL import Image, ImageDraw, ImageFont

    SHEET_W, SHEET_H = 2400, 1580
    VIEWPORT_Y0 = 256      # 3D render occupies y = 256..1316 (1060 px tall)
    TOP_CARD_Y = 86        # Top callout band: y = 86..218 (strictly ABOVE 3D render!)
    BOT_CARD_Y = 1404      # Bottom callout band: y = 1404..1536 (strictly BELOW 3D render!)

    BG_COLOR = (250, 249, 245, 255)   # #FAF9F5 warm paper matching KiCad 11 3D renders
    CARD_BG = (255, 255, 255, 248)
    TEXT_DARK = (24, 30, 38, 255)
    TEXT_SUB = (72, 82, 96, 255)

    FONT_BOLD_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
    FONT_REG_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    f_h1 = ImageFont.truetype(FONT_BOLD_PATH, 25)
    f_axis = ImageFont.truetype(FONT_REG_PATH, 17)
    f_bold = ImageFont.truetype(FONT_BOLD_PATH, 19)
    f_reg = ImageFont.truetype(FONT_REG_PATH, 17)
    f_badge = ImageFont.truetype(FONT_BOLD_PATH, 17)

    C_GREEN = (20, 118, 58)
    C_BLUE = (22, 88, 178)
    C_RED = (186, 36, 34)
    C_PURPLE = (112, 42, 152)
    C_AMBER = (168, 98, 14)

    def make_sheet(view_id: str, title: str, axis_note: str) -> Tuple[Image.Image, Dict[str, Tuple[float, float]]]:
        meta = json.loads((TMP_DIR / f"{view_id}_anchors.json").read_text(encoding="utf-8"))
        raw = Image.open(TMP_DIR / f"{view_id}_raw.png").convert("RGBA")
        sheet = Image.new("RGBA", (SHEET_W, SHEET_H), BG_COLOR)
        sheet.alpha_composite(raw, (0, VIEWPORT_Y0))

        draw = ImageDraw.Draw(sheet, "RGBA")
        draw.text((36, 24), title, font=f_h1, fill=TEXT_DARK)
        ab = draw.textbbox((0, 0), axis_note, font=f_axis)
        aw = ab[2] - ab[0]
        draw.rounded_rectangle((SHEET_W - aw - 60, 20, SHEET_W - 36, 56), radius=8, fill=(238, 241, 245, 255), outline=(190, 198, 210, 255), width=1)
        draw.text((SHEET_W - aw - 48, 27), axis_note, font=f_axis, fill=TEXT_SUB)
        draw.line([(36, 68), (SHEET_W - 36, 68)], fill=(214, 218, 224, 255), width=2)

        anchors = {k: (v[0], v[1] + VIEWPORT_Y0) for k, v in meta["anchors"].items()}
        return sheet, anchors

    def draw_callout_band(
        sheet: Image.Image,
        items: Sequence[Tuple[Tuple[float, float], str, Sequence[str], Tuple[int, int, int]]],
        band_y: int,
        is_top: bool,
    ) -> None:
        """Auto-size cards to exact text width, sort strictly by anchor X so leader
        lines NEVER cross each other and NEVER touch any card or the 3D object!"""
        draw = ImageDraw.Draw(sheet, "RGBA")
        sorted_items = sorted(items, key=lambda it: it[0][0])

        pad_x, pad_y = 14, 10
        line_h = 22
        measured = []
        for anchor, title, lines, accent in sorted_items:
            tb = draw.textbbox((0, 0), title, font=f_bold)
            max_w = tb[2] - tb[0]
            for ln in lines:
                lb = draw.textbbox((0, 0), ln, font=f_reg)
                max_w = max(max_w, lb[2] - lb[0])
            cw = max_w + pad_x * 2 + 12
            ch = pad_y * 2 + 26 + len(lines) * line_h
            measured.append((anchor, title, lines, accent, cw, ch))

        total_w = sum(m[4] for m in measured)
        avail_w = SHEET_W - 72
        gap = max(16, (avail_w - total_w) // max(1, len(measured) - 1))
        cur_x = max(36, (SHEET_W - (total_w + gap * (len(measured) - 1))) // 2)

        # First draw all leader lines (underneath cards), then draw all cards cleanly
        placed = []
        for anchor, title, lines, accent, cw, ch in measured:
            x0, y0 = cur_x, band_y
            x1, y1 = x0 + cw, y0 + ch
            placed.append((anchor, title, lines, accent, x0, y0, x1, y1))
            cur_x = x1 + gap

        for anchor, title, lines, accent, x0, y0, x1, y1 in placed:
            ax, ay = anchor
            sx = int(max(x0 + 28, min(x1 - 28, ax)))
            sy = y1 if is_top else y0
            mid_y = sy + (26 if is_top else -26)
            pts = [(sx, sy), (sx, mid_y), (int(ax), int(ay))]
            draw.line(pts, fill=(250, 249, 245, 235), width=7, joint="curve")
            draw.line(pts, fill=(*accent, 245), width=3, joint="curve")
            r = 6
            draw.ellipse((ax - r - 2, ay - r - 2, ax + r + 2, ay + r + 2), fill=(250, 249, 245, 255))
            draw.ellipse((ax - r, ay - r, ax + r, ay + r), fill=(*accent, 255))

        for anchor, title, lines, accent, x0, y0, x1, y1 in placed:
            draw.rounded_rectangle((x0 + 3, y0 + 4, x1 + 3, y1 + 4), radius=10, fill=(20, 28, 38, 24))
            draw.rounded_rectangle((x0, y0, x1, y1), radius=10, fill=CARD_BG, outline=(*accent, 215), width=2)
            draw.rounded_rectangle((x0, y0, x0 + 6, y1), radius=3, fill=(*accent, 255))
            draw.text((x0 + pad_x, y0 + pad_y), title, font=f_bold, fill=(*accent, 255))
            ty = y0 + pad_y + 26
            for ln in lines:
                draw.text((x0 + pad_x, ty), ln, font=f_reg, fill=TEXT_DARK)
                ty += line_h

    def draw_scale_bar(sheet: Image.Image, p0: Tuple[float, float], p50: Tuple[float, float], x_right: int, y_draw: int) -> None:
        draw = ImageDraw.Draw(sheet, "RGBA")
        px_30 = max(90, int(round(0.60 * math.hypot(p50[0] - p0[0], p50[1] - p0[1]))))
        x1 = x_right
        x0 = x1 - px_30
        draw.rounded_rectangle((x0 - 16, y_draw - 28, x1 + 16, y_draw + 18), radius=7, fill=(255, 255, 255, 244), outline=(180, 188, 200, 255), width=1)
        draw.line([(x0, y_draw), (x1, y_draw)], fill=TEXT_DARK, width=3)
        for i in range(4):
            tx = x0 + int(round(px_30 * i / 3.0))
            th = 9 if i in (0, 3) else 5
            draw.line([(tx, y_draw - th), (tx, y_draw + th)], fill=TEXT_DARK, width=2)
        lbl = "Масштаб: 30 мм (10 мм)"
        lb = draw.textbbox((0, 0), lbl, font=f_reg)
        draw.text(((x0 + x1 - (lb[2] - lb[0])) // 2, y_draw - 25), lbl, font=f_reg, fill=TEXT_DARK)

    # --------------------------------------------------------------------------
    # 1. Fig 6a: Overall 3D Assembly (`cada-chassis-stacks-3d-iso.png`)
    # --------------------------------------------------------------------------
    s_iso, a_iso = make_sheet(
        "iso",
        "3D-компонування основного (70 × 50 мм) та переднього (60 × 40 мм) стеків v2.0 на шасі CaDA",
        "Осі KiCad шасі: −Y → Ніс (ряд 01)  |  +Y → Корма (ряд 24)  |  +X → Правий борт (R/N)",
    )
    draw_callout_band(
        s_iso,
        [
            (a_iso["rear_terms"], "Корма Плати № 1: U19 OLED і J2", ["Вертикальний OLED 0,96\" (21H..21K)", "екраном назад, J2 (M1) і XS2 (WPT)"], C_RED),
            (a_iso["floor2"], "Плата № 2 (FR4 70 × 50 мм)", ["ESP32 у 13C..23Q (USB ліворуч,", "антена праворуч) та локальні I²C"], C_GREEN),
            (a_iso["front_f2"], "Стек F2 + F1 (FR4 60 × 40 мм)", ["Зверху ESP32-CAM і SG-90; знизу на F1", "співпроцесор ESP32-C3 і сенсори"], C_GREEN),
            (a_iso["steer_wheel"], "Передня рульова вісь F130", ["Роз'єм J3 (01H..01I) поруч XP2;", "повний зазор для вивороту коліс"], C_AMBER),
        ],
        TOP_CARD_Y,
        is_top=True,
    )
    draw_callout_band(
        s_iso,
        [
            (a_iso["j_bat"], "Правий борт: J1 (BAT), XS1 і U1", ["J1 (15R..19R) + XS1 (21R..22R) +", "прямий INA226 (12J..19P) і MX1508"], C_AMBER),
            (a_iso["xp1"], "Лівий шлейф XP1 (IDC 2 × 7, AWP-14)", ["Лівий борт 04A..10B: рівно один", "над одним на Платі № 1 і № 2"], C_BLUE),
            (a_iso["xp2"], "Міст XP2 ↔ XP2_IN (4P UART)", ["Зверху між стеками (01L..O ↔ 20G..J):", "GND, +5V_CAM, FRONT_TX і FRONT_RX"], C_PURPLE),
            (a_iso["xf1"], "Шлейф XF1 (5P 2,54 мм, F1 ↔ F2)", ["Правий борт 10N..14N: GND, SERVO,", "+5V_CAM та UART1 до ESP32-CAM"], C_BLUE),
        ],
        BOT_CARD_Y,
        is_top=False,
    )
    out_iso = IMG_DIR / "cada-chassis-stacks-3d-iso.png"
    s_iso.convert("RGB").save(out_iso, "PNG", optimize=True)
    print(f"[OK] Saved {out_iso}")

    # --------------------------------------------------------------------------
    # 2. Fig 6b: 3D Side Profile (`cada-chassis-stacks-3d-profile.png`)
    # --------------------------------------------------------------------------
    s_prof, a_prof = make_sheet(
        "profile",
        "3D-профіль висот ярусів v2.0, кормового OLED 0,96\", шпильок M2,5×40 і міжплатних з'єднань",
        "Ближні праві колеса приховано для огляду нижнього зазору ≥ 10 мм і сходинки перешийка",
    )
    # Place vertical clearance brackets in the far-left open margin (x = 40..330, with short ticks that NEVER cross rear_wall at x ~ 417!)
    d_prof = ImageDraw.Draw(s_prof, "RGBA")
    x_dim = 325
    for p_hi, p_lo, txt, clr in (
        (a_prof["z_f2_bot"], a_prof["z_f1_top"], "Між поверхами ~18,5 мм", C_GREEN),
        (a_prof["z_f1_bot"], a_prof["z_deck_main"], "Зазор знизу ≥ 10 мм", C_RED),
    ):
        yt, yb = int(min(p_hi[1], p_lo[1])), int(max(p_hi[1], p_lo[1]))
        d_prof.line([(x_dim - 8, yt), (x_dim + 18, yt)], fill=(*clr, 220), width=2)
        d_prof.line([(x_dim - 8, yb), (x_dim + 18, yb)], fill=(*clr, 220), width=2)
        d_prof.line([(x_dim, yt), (x_dim, yb)], fill=(*clr, 255), width=3)
        for yy, d in ((yt, 1), (yb, -1)):
            d_prof.polygon([(x_dim, yy), (x_dim - 5, yy + d * 9), (x_dim + 5, yy + d * 9)], fill=(*clr, 255))
        ym = (yt + yb) // 2
        tb = d_prof.textbbox((0, 0), txt, font=f_badge)
        tw, th = tb[2] - tb[0], tb[3] - tb[1]
        bx1 = x_dim - 14
        bx0 = bx1 - tw - 16
        d_prof.rounded_rectangle((bx0, ym - th // 2 - 5, bx1, ym + th // 2 + 5), radius=6, fill=(255, 255, 255, 246), outline=(*clr, 220), width=2)
        d_prof.text((bx0 + 8, ym - th // 2 - 1), txt, font=f_badge, fill=(*clr, 255))

    # Scale bar in bottom-right empty corner (x = 2070..2344, >180 px away from every leader line!)
    draw_scale_bar(s_prof, a_prof["scale_0"], a_prof["scale_50"], SHEET_W - 56, VIEWPORT_Y0 + 1005)

    draw_callout_band(
        s_prof,
        [
            (a_prof["rear_wall"], "Кормовий OLED U19 (21H..21K)", ["Стоїть вертикально позаду ряду 24", "і вільно минає верхню Плату № 2"], C_RED),
            (a_prof["locknut_top"], "Фіксація B2,5/N/H + B2,5/G", ["Запас висоти шпильок M2,5×40", "дозволяє додати третій ярус"], C_BLUE),
            (a_prof["xp1_side"], "Лівий шлейф XP1 (AWP-14)", ["Вилки ZL231-14KG у 04A..10B;", "пряма петля без перекруту (1-в-1)"], C_BLUE),
            (a_prof["nose_optics"], "Оптика F2 + співпроцесор F1", ["ESP32-CAM і SG-90 над ESP32-C3,", "фарами HL1/HL2 та VL53L0X"], C_GREEN),
        ],
        TOP_CARD_Y,
        is_top=True,
    )
    draw_callout_band(
        s_prof,
        [
            (a_prof["m25_stud_rear"], "Шпильки M2,5×40 у пластині Lego", ["4 потайні гвинти Ø2,5 мм вплавлені", "знизу врівень у пластину 6×6 стадів"], C_AMBER),
            (a_prof["brass_sleeves"], "Латунні втулки M2,5×4×3,5 / 3×3,5", ["Різьба Ø2,5 мм + нейлонові шайби:", "ручне виставлення висот ярусів"], C_AMBER),
            (a_prof["tunnel_xp2"], "Верхній міст XP2 ↔ XP2_IN (4P)", ["4 жили (GND, +5V_CAM, TX, RX) зверху", "F.Cu: вільне відстібання згори"], C_PURPLE),
            (a_prof["lego_front_step"], "Сходинка перешийка (3,2 мм)", ["Передній перешийок (4×5 стадів)", "вирівняно втулками до рівня Плати № 1"], C_GREEN),
        ],
        BOT_CARD_Y,
        is_top=False,
    )
    out_prof = IMG_DIR / "cada-chassis-stacks-3d-profile.png"
    s_prof.convert("RGB").save(out_prof, "PNG", optimize=True)
    print(f"[OK] Saved {out_prof}")

    # --------------------------------------------------------------------------
    # 3. Fig 6c: 3D Close-Up of v2.0 Inter-Board Harnesses (`cada-chassis-idc-cables-3d.png`)
    # --------------------------------------------------------------------------
    s_idc, a_idc = make_sheet(
        "idc",
        "3D-схема міжплатних з'єднань v2.0: лівий шлейф XP1 (IDC-14P), міст XP2 (4P UART) і правий XF1 (5P)",
        "Плати FR4 показано напівпрозоро для огляду орієнтації всіх трьох верхніх роз'ємів (F.Cu)",
    )
    draw_callout_band(
        s_idc,
        [
            (a_idc["xp1_top_hdr"], "Вилки XP1: ZL231-14KG (04A..10B)", ["Зверху F.Cu на лівому борту Плат", "№ 1 і № 2 рівно одна над одною"], C_GREEN),
            (a_idc["xp1_top_key"], "XP1 (14P): ключі AWP-14 ВГОРУ", ["Обидва виступи ключів догори на", "внутрішній площині стрічки (1-в-1)"], C_BLUE),
            (a_idc["xp2_pwr_cam"], "4-жильний міст XP2 ↔ XP2_IN", ["1: GND (чорн.), 2: +5V_CAM (черв.),", "3: FRONT_TX (зел.), 4: FRONT_RX (син.)"], C_AMBER),
            (a_idc["xf1_top_key"], "Роз'єм XF1 (5P, 10N..14N)", ["Однорядний 2,54 мм (ZL263-5SG /", "XH-5P) уздовж правого борту F1 ↔ F2"], C_BLUE),
        ],
        TOP_CARD_Y,
        is_top=True,
    )
    draw_callout_band(
        s_idc,
        [
            (a_idc["xp1_red_j1"], "Червона жила Ж1 XP1 = 1▲ (04A)", ["Подвійна земля 1..2 (04A..04B),", "3..4 UART, 5..8 ШІМ, 11..12 I²C"], C_RED),
            (a_idc["xp2_key_down"], "XP2 на Платі № 1 (01L..01O, F.Cu)", ["01L сидить прямо на шині Star GND;", "01M = +5V_CAM, 01N = TX, 01O = RX"], C_PURPLE),
            (a_idc["xp2_red_j1"], "XP2 на Платі F1 (20G..20J, F.Cu)", ["Зустрічне гніздо до ESP32-C3 крізь", "VD2 (1N5819) та R9, R10 (330 Ом)"], C_PURPLE),
            (a_idc["xf1_red_j1"], "Пряме з'єднання XF1 (1-в-1, 5 жил)", ["10N = GND, 11N = SERVO, 12N = +5V_CAM,", "13N = CAM_TX, 14N = CAM_RX"], C_RED),
        ],
        BOT_CARD_Y,
        is_top=False,
    )
    out_idc = IMG_DIR / "cada-chassis-idc-cables-3d.png"
    s_idc.convert("RGB").save(out_idc, "PNG", optimize=True)
    print(f"[OK] Saved {out_idc}")


def main() -> None:
    if "--annotate-only" in sys.argv:
        annotate_all_views()
        return

    # Check if we are currently inside Blender's embedded Python
    try:
        import bpy  # noqa: F401
        in_blender = True
    except ImportError:
        in_blender = False

    if in_blender:
        run_inside_blender()
        return

    # Orchestrator mode (invoked by regular python3): run Blender headless, then Pillow annotation
    cmd = ["blender", "-b", "--factory-startup", "-P", str(SCRIPT_PATH)]
    print("[3D] Launching Blender Cycles:", " ".join(cmd))
    subprocess.run(cmd, check=True)
    annotate_all_views()


if __name__ == "__main__":
    main()
