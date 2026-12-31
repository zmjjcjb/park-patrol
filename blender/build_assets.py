"""Blender 5.3.1 asset builder for PK-03 4-wheel Ackermann park patrol rover & park props.

Exports all COLLADA 1.4.1 .dae assets to assets/meshes/, renders two diagnostic car stills
(straight & steered +26 deg), and renders a smooth 112-frame Cycles OptiX GPU hero intro
showing PK-03 with its 4 prominent treaded wheels in a sunlit park with trees, bench, and flowers.
"""
import math
import random
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Euler, Matrix, Vector

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "src"))

from collada_export import export_collection_dae
from park_patrol import layout as L

MESHES = L.MESHES
MEDIA = L.MEDIA
TEX = L.TEXTURES
MESHES.mkdir(parents=True, exist_ok=True)
MEDIA.mkdir(parents=True, exist_ok=True)

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
SKIP_HERO = "--no-hero" in ARGS

TAU = 2.0 * math.pi

# ---------------------------------------------------------------------------
# Material specifications (sRGB diffuse + Phong for Gazebo + PBR for Cycles)
# ---------------------------------------------------------------------------
MAT_SPECS = {
    # Vehicle materials
    "car_ivory":    dict(d=(0.94, 0.94, 0.91), a=0.72, s=(0.45, 0.45, 0.44), sh=48, met=0.10, rgh=0.22),
    "car_emerald":  dict(d=(0.08, 0.41, 0.30), a=0.70, s=(0.42, 0.48, 0.44), sh=44, met=0.18, rgh=0.26),
    "car_orange":   dict(d=(0.95, 0.42, 0.10), a=0.72, s=(0.42, 0.34, 0.28), sh=40, met=0.20, rgh=0.28),
    "car_gold":     dict(d=(0.90, 0.72, 0.26), a=0.72, s=(0.68, 0.60, 0.35), sh=56, met=0.78, rgh=0.24),
    "car_basalt":   dict(d=(0.18, 0.22, 0.26), a=0.68, s=(0.35, 0.38, 0.42), sh=36, met=0.68, rgh=0.34),
    "car_dark":     dict(d=(0.10, 0.12, 0.14), a=0.65, s=(0.25, 0.26, 0.28), sh=28, met=0.35, rgh=0.40),
    "car_alloy":    dict(d=(0.76, 0.79, 0.82), a=0.72, s=(0.78, 0.80, 0.84), sh=68, met=0.88, rgh=0.20),
    "car_chrome":   dict(d=(0.90, 0.92, 0.95), a=0.75, s=(0.92, 0.94, 0.96), sh=96, met=0.95, rgh=0.12),
    "car_rubber":   dict(d=(0.12, 0.13, 0.14), a=0.66, s=(0.12, 0.12, 0.13), sh=14, met=0.02, rgh=0.72),
    "car_tread":    dict(d=(0.16, 0.17, 0.19), a=0.68, s=(0.14, 0.14, 0.15), sh=16, met=0.02, rgh=0.62),
    "car_glass":    dict(d=(0.06, 0.11, 0.16), a=0.60, s=(0.82, 0.88, 0.94), sh=96, met=0.25, rgh=0.06),
    "car_headlamp": dict(d=(0.95, 0.99, 1.00), a=0.90, s=(0.60, 0.65, 0.70), sh=64, e=(0.85, 0.92, 1.00), met=0.0, rgh=0.10, em_str=5.0),
    "car_taillamp": dict(d=(0.95, 0.14, 0.10), a=0.90, s=(0.50, 0.25, 0.25), sh=56, e=(0.90, 0.12, 0.08), met=0.0, rgh=0.14, em_str=4.0),
    "car_cyan_led": dict(d=(0.24, 0.88, 0.84), a=0.85, s=(0.45, 0.65, 0.65), sh=48, e=(0.20, 0.85, 0.82), met=0.0, rgh=0.18, em_str=3.0),
    "car_caliper":  dict(d=(0.92, 0.24, 0.08), a=0.72, s=(0.48, 0.32, 0.28), sh=48, met=0.45, rgh=0.28),
    "tex_car_badge": dict(d=(1, 1, 1), s=(0.25, 0.25, 0.25), sh=28, tex="textures/car_badge.png", met=0.1, rgh=0.30),
    # Park materials
    "tex_ground":   dict(d=(1, 1, 1), s=(0.06, 0.06, 0.06), sh=8,  tex="textures/park_ground.png", met=0.0, rgh=0.88),
    "tex_wood":     dict(d=(1, 1, 1), s=(0.14, 0.14, 0.12), sh=18, tex="textures/wood_slat.png", met=0.0, rgh=0.56),
    "tex_bark":     dict(d=(1, 1, 1), s=(0.06, 0.06, 0.05), sh=8,  tex="textures/bark.png", met=0.0, rgh=0.92),
    "tex_sign_park": dict(d=(1, 1, 1), s=(0.15, 0.15, 0.15), sh=18, tex="textures/sign_park.png", met=0.05, rgh=0.42),
    "tex_caution":  dict(d=(1, 1, 1), s=(0.18, 0.18, 0.15), sh=20, tex="textures/sign_caution.png", met=0.05, rgh=0.38),
    "cast_iron":    dict(d=(0.14, 0.17, 0.16), a=0.65, s=(0.35, 0.38, 0.36), sh=32, met=0.72, rgh=0.38),
    "lamp_green":   dict(d=(0.10, 0.24, 0.18), a=0.68, s=(0.32, 0.38, 0.34), sh=36, met=0.60, rgh=0.34),
    "lamp_glow":    dict(d=(1.00, 0.94, 0.72), a=0.92, s=(0.45, 0.42, 0.32), sh=32, e=(0.95, 0.85, 0.55), met=0.0, rgh=0.18, em_str=3.5),
    "stone_light":  dict(d=(0.76, 0.73, 0.67), a=0.72, s=(0.10, 0.10, 0.09), sh=12, met=0.0, rgh=0.82),
    "stone_warm":   dict(d=(0.68, 0.62, 0.54), a=0.70, s=(0.08, 0.08, 0.08), sh=10, met=0.0, rgh=0.86),
    "soil_dark":    dict(d=(0.24, 0.16, 0.11), a=0.65, s=(0.04, 0.04, 0.04), sh=6,  met=0.0, rgh=0.95),
    "fence_white":  dict(d=(0.92, 0.91, 0.87), a=0.75, s=(0.14, 0.14, 0.14), sh=18, met=0.0, rgh=0.52),
    "hedge_green":  dict(d=(0.15, 0.39, 0.16), a=0.70, s=(0.08, 0.10, 0.08), sh=10, met=0.0, rgh=0.82),
    "oak_leaf_1":   dict(d=(0.15, 0.42, 0.14), a=0.72, s=(0.08, 0.12, 0.08), sh=12, met=0.0, rgh=0.76),
    "oak_leaf_2":   dict(d=(0.24, 0.54, 0.18), a=0.74, s=(0.10, 0.14, 0.08), sh=12, met=0.0, rgh=0.74),
    "oak_leaf_3":   dict(d=(0.34, 0.62, 0.22), a=0.76, s=(0.10, 0.14, 0.08), sh=12, met=0.0, rgh=0.72),
    "blossom_1":    dict(d=(0.98, 0.66, 0.76), a=0.80, s=(0.12, 0.10, 0.11), sh=14, met=0.0, rgh=0.66),
    "blossom_2":    dict(d=(0.99, 0.79, 0.86), a=0.82, s=(0.12, 0.10, 0.11), sh=14, met=0.0, rgh=0.64),
    "blossom_3":    dict(d=(0.94, 0.50, 0.64), a=0.78, s=(0.12, 0.10, 0.11), sh=14, met=0.0, rgh=0.68),
    "pine_1":       dict(d=(0.10, 0.30, 0.15), a=0.70, s=(0.06, 0.08, 0.06), sh=10, met=0.0, rgh=0.80),
    "pine_2":       dict(d=(0.14, 0.38, 0.18), a=0.72, s=(0.06, 0.08, 0.06), sh=10, met=0.0, rgh=0.78),
    "shrub_green":  dict(d=(0.18, 0.46, 0.16), a=0.72, s=(0.08, 0.10, 0.08), sh=12, met=0.0, rgh=0.78),
    "stem_green":   dict(d=(0.16, 0.44, 0.14), a=0.70, s=(0.08, 0.10, 0.08), sh=10, met=0.0, rgh=0.72),
    "flw_red":      dict(d=(0.92, 0.18, 0.22), a=0.80, s=(0.18, 0.12, 0.12), sh=18, met=0.0, rgh=0.50),
    "flw_yellow":   dict(d=(0.98, 0.80, 0.14), a=0.82, s=(0.18, 0.16, 0.10), sh=18, met=0.0, rgh=0.48),
    "flw_pink":     dict(d=(0.96, 0.38, 0.62), a=0.82, s=(0.18, 0.12, 0.15), sh=18, met=0.0, rgh=0.50),
    "flw_orange":   dict(d=(0.98, 0.48, 0.12), a=0.82, s=(0.18, 0.14, 0.10), sh=18, met=0.0, rgh=0.48),
    "flw_purple":   dict(d=(0.64, 0.32, 0.88), a=0.80, s=(0.18, 0.12, 0.20), sh=18, met=0.0, rgh=0.52),
    "flw_center":   dict(d=(0.98, 0.72, 0.12), a=0.82, s=(0.15, 0.12, 0.08), sh=16, met=0.0, rgh=0.55),
    "cone_orange":  dict(d=(0.98, 0.32, 0.05), a=0.80, s=(0.30, 0.22, 0.18), sh=30, met=0.0, rgh=0.35),
    "cone_white":   dict(d=(0.95, 0.96, 0.96), a=0.85, s=(0.35, 0.35, 0.35), sh=36, met=0.05, rgh=0.28),
    "timber_arch":  dict(d=(0.48, 0.29, 0.15), a=0.70, s=(0.14, 0.12, 0.10), sh=16, met=0.0, rgh=0.62),
    "default_grey": dict(d=(0.6, 0.6, 0.6), a=0.7, s=(0.15, 0.15, 0.15), sh=16, met=0.0, rgh=0.6),
}

MAT_CACHE = {}


def srgb_lin(c):
    return ((c + 0.055) / 1.055) ** 2.4 if c > 0.04045 else c / 12.92


def get_mat(name):
    if name in MAT_CACHE and MAT_CACHE[name].name in bpy.data.materials:
        return MAT_CACHE[name]
    sp = MAT_SPECS[name]
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    d = sp["d"]
    bsdf.inputs["Base Color"].default_value = (srgb_lin(d[0]), srgb_lin(d[1]), srgb_lin(d[2]), 1.0)
    bsdf.inputs["Metallic"].default_value = sp.get("met", 0.0)
    bsdf.inputs["Roughness"].default_value = sp.get("rgh", 0.5)
    if "tex" in sp:
        tex_path = MESHES / sp["tex"]
        img_node = nt.nodes.new("ShaderNodeTexImage")
        img = bpy.data.images.load(str(tex_path), check_existing=True)
        img_node.image = img
        nt.links.new(img_node.outputs["Color"], bsdf.inputs["Base Color"])
    em = sp.get("e", (0, 0, 0))
    if any(v > 0 for v in em):
        bsdf.inputs["Emission Color"].default_value = (srgb_lin(em[0]), srgb_lin(em[1]), srgb_lin(em[2]), 1.0)
        bsdf.inputs["Emission Strength"].default_value = sp.get("em_str", 2.0)
    MAT_CACHE[name] = m
    return m


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------
def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    MAT_CACHE.clear()


def new_coll(name):
    c = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(c)
    return c


def put_mesh(name, bm, mat_name, coll, smooth=False, recalc=True):
    if recalc:
        bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    if smooth:
        for p in me.polygons:
            p.use_smooth = True
    obj = bpy.data.objects.new(name, me)
    coll.objects.link(obj)
    if mat_name:
        obj.data.materials.append(get_mat(mat_name))
    return obj


def add_box(name, center, size, mat_name, coll, rot=(0, 0, 0), bevel=0.0):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=Vector(size), verts=bm.verts)
    if bevel > 0.0:
        bmesh.ops.bevel(bm, geom=list(bm.edges), offset=bevel, segments=2, affect="EDGES", clamp_overlap=True)
    M = Matrix.Translation(Vector(center)) @ Euler(rot, "XYZ").to_matrix().to_4x4()
    bmesh.ops.transform(bm, matrix=M, verts=bm.verts)
    # Generate simple box UV so wood/bark textures map cleanly
    uvl = bm.loops.layers.uv.new("UVMap")
    for f in bm.faces:
        n = f.normal
        for lp in f.loops:
            co = lp.vert.co
            if abs(n.z) > 0.7:
                lp[uvl].uv = (co.x * 0.8 + 0.5, co.y * 0.8 + 0.5)
            elif abs(n.x) > 0.7:
                lp[uvl].uv = (co.y * 0.8 + 0.5, co.z * 0.8 + 0.5)
            else:
                lp[uvl].uv = (co.x * 0.8 + 0.5, co.z * 0.8 + 0.5)
    return put_mesh(name, bm, mat_name, coll, smooth=(bevel > 0.0))


def add_cyl(name, center, r1, r2, length, mat_name, coll, segs=28, rot=(0, 0, 0), bevel=0.0, smooth=True):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=segs, radius1=r1, radius2=r2, depth=length)
    if bevel > 0.0:
        cap_edges = [e for e in bm.edges if abs(e.verts[0].co.z) > length * 0.45 and abs(e.verts[1].co.z) > length * 0.45]
        bmesh.ops.bevel(bm, geom=cap_edges, offset=bevel, segments=2, affect="EDGES", clamp_overlap=True)
    uvl = bm.loops.layers.uv.new("UVMap")
    for f in bm.faces:
        for lp in f.loops:
            co = lp.vert.co
            ang = math.atan2(co.y, co.x)
            lp[uvl].uv = ((ang + math.pi) / TAU, (co.z / max(length, 1e-4)) + 0.5)
    M = Matrix.Translation(Vector(center)) @ Euler(rot, "XYZ").to_matrix().to_4x4()
    bmesh.ops.transform(bm, matrix=M, verts=bm.verts)
    return put_mesh(name, bm, mat_name, coll, smooth=smooth)


def add_lathe(name, profile, mat_name, coll, center=(0, 0, 0), rot=(0, 0, 0), segs=48):
    bm = bmesh.new()
    rings = []
    for r, z in profile:
        rings.append([bm.verts.new((r * math.cos(TAU * i / segs), r * math.sin(TAU * i / segs), z)) for i in range(segs)])
    n_p = len(profile)
    for j in range(n_p):
        r0 = rings[j]
        r1 = rings[(j + 1) % n_p]
        for i in range(segs):
            i2 = (i + 1) % segs
            bm.faces.new((r0[i], r0[i2], r1[i2], r1[i]))
    M = Matrix.Translation(Vector(center)) @ Euler(rot, "XYZ").to_matrix().to_4x4()
    bmesh.ops.transform(bm, matrix=M, verts=bm.verts)
    return put_mesh(name, bm, mat_name, coll, smooth=True)


def add_ico(name, center, radius, mat_name, coll, scale=(1, 1, 1), subdiv=2, jitter=0.0, seed=0):
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=subdiv, radius=radius)
    if jitter > 0.0:
        rng = random.Random(seed)
        for v in bm.verts:
            v.co *= 1.0 + rng.uniform(-jitter, jitter)
    bmesh.ops.scale(bm, vec=Vector(scale), verts=bm.verts)
    bmesh.ops.translate(bm, vec=Vector(center), verts=bm.verts)
    return put_mesh(name, bm, mat_name, coll, smooth=True)


def add_uv_quad(name, center, width, height, normal_axis, mat_name, coll):
    bm = bmesh.new()
    uvl = bm.loops.layers.uv.new("UVMap")
    hw, hh = width / 2.0, height / 2.0
    if normal_axis == "+Z":
        pts = [(-hw, -hh, 0), (hw, -hh, 0), (hw, hh, 0), (-hw, hh, 0)]
    elif normal_axis == "-Y":
        pts = [(-hw, 0, -hh), (hw, 0, -hh), (hw, 0, hh), (-hw, 0, hh)]
    elif normal_axis == "+Y":
        pts = [(hw, 0, -hh), (-hw, 0, -hh), (-hw, 0, hh), (hw, 0, hh)]
    elif normal_axis == "+X":
        pts = [(0, -hw, -hh), (0, hw, -hh), (0, hw, hh), (0, -hw, hh)]
    elif normal_axis == "-X":
        pts = [(0, hw, -hh), (0, -hw, -hh), (0, -hw, hh), (0, hw, hh)]
    else:
        raise ValueError(normal_axis)
    f = bm.faces.new([bm.verts.new(p) for p in pts])
    for lp, uv in zip(f.loops, [(0, 0), (1, 0), (1, 1), (0, 1)]):
        lp[uvl].uv = uv
    bmesh.ops.translate(bm, vec=Vector(center), verts=bm.verts)
    return put_mesh(name, bm, mat_name, coll, smooth=False, recalc=False)


def rounded_rect_2d(lx, wy, r, n=6):
    r = min(r, lx / 2 - 0.002, wy / 2 - 0.002)
    pts = []
    for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        for j in range(n + 1):
            a = (k + j / n) * math.pi / 2
            pts.append((sx * (lx / 2 - r) + r * math.cos(a), sy * (wy / 2 - r) + r * math.sin(a)))
    return pts


def add_extruded_poly(name, pts_2d, z0, z1, mat_name, coll, bevel=0.0):
    bm = bmesh.new()
    f = bm.faces.new([bm.verts.new((x, y, z0)) for x, y in pts_2d])
    ret = bmesh.ops.extrude_face_region(bm, geom=[f])
    top = [g for g in ret["geom"] if isinstance(g, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, verts=top, vec=(0, 0, z1 - z0))
    if bevel > 0.0:
        bmesh.ops.bevel(bm, geom=list(bm.edges), offset=bevel, segments=2, affect="EDGES", clamp_overlap=True)
    return put_mesh(name, bm, mat_name, coll, smooth=(bevel > 0.0))


def add_lofted_shell(name, sections, mat_name, coll):
    """sections: list of (z, length_x, width_y, corner_r)"""
    bm = bmesh.new()
    rings = []
    for z, lx, wy, r in sections:
        pts = rounded_rect_2d(lx, wy, r, n=6)
        rings.append([bm.verts.new((x, y, z)) for x, y in pts])
    n = len(rings[0])
    bm.faces.new(rings[0][::-1])
    bm.faces.new(rings[-1])
    for j in range(len(rings) - 1):
        r0, r1 = rings[j], rings[j + 1]
        for i in range(n):
            i2 = (i + 1) % n
            bm.faces.new((r0[i], r0[i2], r1[i2], r1[i]))
    return put_mesh(name, bm, mat_name, coll, smooth=True)


# ---------------------------------------------------------------------------
# 1. PK-03 4-Wheel Ackermann Park Patrol Vehicle
# ---------------------------------------------------------------------------
def build_chassis(coll):
    # Narrow waist (|y| <= 0.155 near front & rear axles) so 0.135m front wheels turning +-28 deg NEVER clip!
    add_lofted_shell("LowerFrame", [
        (0.115, 0.80, 0.28, 0.05),
        (0.145, 0.88, 0.30, 0.06),
        (0.205, 0.88, 0.31, 0.06),
    ], "car_basalt", coll)

    # Lower structural emerald accent belt
    add_lofted_shell("EmeraldBelt", [
        (0.205, 0.88, 0.315, 0.065),
        (0.245, 0.87, 0.325, 0.07),
    ], "car_emerald", coll)

    # Glossy ivory main cabin shell (slightly wider between axles above tire clearance)
    add_lofted_shell("UpperShell", [
        (0.245, 0.86, 0.325, 0.07),
        (0.325, 0.82, 0.330, 0.075),
        (0.380, 0.72, 0.305, 0.07),
        (0.405, 0.62, 0.265, 0.06),
    ], "car_ivory", coll)

    # Orange sporty pinstripe along upper waist
    add_box("StripeL", (0.0, 0.167, 0.252), (0.64, 0.008, 0.018), "car_orange", coll, bevel=0.002)
    add_box("StripeR", (0.0, -0.167, 0.252), (0.64, 0.008, 0.018), "car_orange", coll, bevel=0.002)

    # Textured side plaques "PK-03 PARK ROVER"
    add_uv_quad("BadgeL", (0.0, 0.168, 0.295), 0.30, 0.075, "+Y", "tex_car_badge", coll)
    add_uv_quad("BadgeR", (0.0, -0.168, 0.295), 0.30, 0.075, "-Y", "tex_car_badge", coll)

    # Exposed suspension wishbone arms connecting narrow chassis to all 4 wheel hubs (makes 4-wheel stance look rugged!)
    for sx in (1, -1):
        ax_x = sx * (L.WHEELBASE / 2.0)
        for sy in (1, -1):
            # Lower & upper forged wishbone bars
            for z_bar, mat_b in ((0.140, "car_alloy"), (0.195, "car_basalt")):
                for dx_in in (-0.07, 0.07):
                    p0 = Vector((ax_x + dx_in, sy * 0.135, z_bar))
                    p1 = Vector((ax_x, sy * (L.TRACK_WIDTH / 2.0 - 0.055), 0.140 if z_bar < 0.16 else 0.165))
                    vec = p1 - p0
                    mid = (p0 + p1) * 0.5
                    rot = vec.normalized().to_track_quat("Z", "X").to_euler()
                    add_cyl("Wishbone", mid, 0.011, 0.011, vec.length, mat_b, coll, segs=12, rot=rot)
            # Shock absorber coilover strut
            p0 = Vector((ax_x, sy * 0.145, 0.245))
            p1 = Vector((ax_x, sy * (L.TRACK_WIDTH / 2.0 - 0.085), 0.155))
            vec = p1 - p0
            mid = (p0 + p1) * 0.5
            rot = vec.normalized().to_track_quat("Z", "X").to_euler()
            add_cyl("Damper", mid, 0.009, 0.009, vec.length, "car_orange", coll, segs=14, rot=rot)
            add_cyl("DamperCap", mid, 0.015, 0.015, vec.length * 0.48, "car_gold", coll, segs=14, rot=rot)

    # Rear axle differential tube (solid axle visual cue)
    add_cyl("RearAxle", (-L.WHEELBASE / 2.0, 0.0, L.WHEEL_RADIUS), 0.018, 0.018, L.TRACK_WIDTH - 0.06, "car_dark", coll, segs=18, rot=(math.pi / 2, 0, 0))
    # Front steering tie-rod bar
    add_cyl("FrontTieRod", (L.WHEELBASE / 2.0 + 0.03, 0.0, L.WHEEL_RADIUS), 0.012, 0.012, L.TRACK_WIDTH - 0.10, "car_alloy", coll, segs=16, rot=(math.pi / 2, 0, 0))

    # Front & rear protective bumpers
    add_box("FrontBumper", (0.455, 0.0, 0.160), (0.045, 0.34, 0.055), "car_dark", coll, bevel=0.010)
    add_box("RearBumper", (-0.455, 0.0, 0.160), (0.045, 0.34, 0.055), "car_dark", coll, bevel=0.010)
    add_cyl("FrontBullBar", (0.478, 0.0, 0.185), 0.010, 0.010, 0.28, "car_alloy", coll, segs=16, rot=(math.pi / 2, 0, 0))

    # Dual front LED headlights & cyan autonomous status bar
    for sy in (-1, 1):
        add_box("HeadlightHousing", (0.412, sy * 0.102, 0.295), (0.032, 0.072, 0.042), "car_dark", coll, bevel=0.006)
        add_box("HeadlightLens", (0.427, sy * 0.102, 0.295), (0.010, 0.056, 0.028), "car_headlamp", coll, bevel=0.003)
        add_box("TaillightLens", (-0.425, sy * 0.102, 0.295), (0.012, 0.068, 0.028), "car_taillamp", coll, bevel=0.003)
    add_box("StatusLED", (0.422, 0.0, 0.348), (0.012, 0.14, 0.016), "car_cyan_led", coll, bevel=0.003)

    # Front RGB camera housing
    add_box("CamHousing", (0.375, 0.0, 0.382), (0.085, 0.14, 0.048), "car_dark", coll, bevel=0.008)
    for sy in (-0.042, 0.042):
        add_cyl("CamLensRim", (0.418, sy, 0.382), 0.016, 0.016, 0.014, "car_alloy", coll, segs=20, rot=(0, math.pi / 2, 0))
        add_cyl("CamLens", (0.424, sy, 0.382), 0.012, 0.012, 0.008, "car_glass", coll, segs=20, rot=(0, math.pi / 2, 0))

    # Roof sensor pedestal & LiDAR base mount (turret sits at (0.04, 0, 0.46))
    add_cyl("LidarPedestal", (0.04, 0.0, 0.432), 0.088, 0.072, 0.058, "car_basalt", coll, segs=36, bevel=0.004)
    add_cyl("LidarRing", (0.04, 0.0, 0.456), 0.074, 0.074, 0.012, "car_orange", coll, segs=36)

    # Rear roof luggage/battery rack + emerald arch rails
    add_box("BatteryPack", (-0.19, 0.0, 0.415), (0.20, 0.21, 0.050), "car_emerald", coll, bevel=0.009)
    for sy in (-0.115, 0.115):
        add_cyl("RoofRail", (-0.08, sy, 0.415), 0.008, 0.008, 0.44, "car_alloy", coll, segs=12, rot=(0, math.pi / 2, 0))


def build_lidar_turret(coll):
    # Origin at (0, 0, 0) => base of turret (mounted at (0.04, 0, 0.46))
    add_cyl("TurretBase", (0, 0, 0.014), 0.068, 0.068, 0.028, "car_dark", coll, segs=40, bevel=0.002)
    add_cyl("TurretOptic", (0, 0, 0.046), 0.064, 0.064, 0.040, "car_glass", coll, segs=40)
    add_cyl("TurretCap", (0, 0, 0.072), 0.068, 0.065, 0.016, "car_ivory", coll, segs=40, bevel=0.003)
    add_cyl("TurretTopRing", (0, 0, 0.081), 0.046, 0.046, 0.005, "car_orange", coll, segs=36)
    # Asymmetric notch on rotating turret so spinning motion is readable
    add_box("TurretMarker", (0.062, 0.0, 0.072), (0.016, 0.028, 0.018), "car_orange", coll, bevel=0.002)


def build_steer_knuckle(coll, side):
    # side: +1 left (+Y), -1 right (-Y); origin at steering pivot/wheel center
    add_cyl("KnuckleHub", (0, -side * 0.056, 0), 0.036, 0.036, 0.028, "car_alloy", coll, segs=24, rot=(math.pi / 2, 0, 0), bevel=0.003)
    add_cyl("BrakeDisc", (0, -side * 0.038, 0), 0.066, 0.066, 0.010, "car_basalt", coll, segs=32, rot=(math.pi / 2, 0, 0))
    add_box("BrakeCaliper", (-0.045, -side * 0.038, 0.028), (0.048, 0.028, 0.052), "car_caliper", coll, bevel=0.005)
    add_cyl("Kingpin", (0, -side * 0.062, 0.0), 0.014, 0.014, 0.095, "car_chrome", coll, segs=16)


def build_wheel(coll, side):
    """Chunky, unmistakable 4-wheel rubber tire (R=0.135m, W=0.095m) centered at (0,0,0), axis +Y.
    side: +1 left (+Y outer face), -1 right (-Y outer face).
    """
    R = L.WHEEL_RADIUS  # 0.135
    hw = L.WHEEL_WIDTH / 2.0  # 0.0475
    rot_y = (math.pi / 2, 0, 0)

    # Rounded pneumatic rubber tire profile (outer tread r=0.131, lugs reach R=0.135)
    profile = [
        (0.088, -hw + 0.007),
        (0.094, -hw + 0.002),
        (0.112, -hw),
        (0.125, -hw + 0.004),
        (0.131, -hw + 0.014),
        (0.131, hw - 0.014),
        (0.125, hw - 0.004),
        (0.112, hw),
        (0.094, hw - 0.002),
        (0.088, hw - 0.007),
    ]
    add_lathe("Tire", profile, "car_rubber", coll, rot=rot_y, segs=48)

    # 18 bold 3D chevron tread lugs staggered around circumference (very clear rolling motion!)
    n_lugs = 18
    for i in range(n_lugs):
        ang = TAU * i / n_lugs
        for row in (-1, 1):
            a_off = ang + (0.045 if row > 0 else 0.0)
            y_off = row * 0.018
            rm = 0.1305
            pos = (rm * math.sin(a_off), y_off, rm * math.cos(a_off))
            rot_m = Matrix.Rotation(a_off, 3, "Y") @ Matrix.Rotation(row * 0.28, 3, "Z")
            add_box("TreadLug", pos, (0.024, 0.032, 0.011), "car_tread", coll, rot=rot_m.to_euler(), bevel=0.002)

    # Deep gunmetal alloy rim barrel
    rim_profile = [
        (0.072, -hw + 0.008),
        (0.090, -hw + 0.008),
        (0.090, -hw + 0.018),
        (0.080, -hw + 0.024),
        (0.080, hw - 0.024),
        (0.090, hw - 0.018),
        (0.090, hw - 0.008),
        (0.072, hw - 0.008),
    ]
    add_lathe("RimBarrel", rim_profile, "car_basalt", coll, rot=rot_y, segs=40)

    # Outer face bright alloy ring + high-contrast orange rim accent stripe
    outer_y = side * (hw - 0.005)
    stripe_prof = [(0.083, -0.003), (0.091, -0.003), (0.091, 0.003), (0.083, 0.003)]
    add_lathe("RimOrangeStripe", stripe_prof, "car_orange", coll, center=(0, outer_y, 0), rot=rot_y, segs=40)

    # 5 bold metallic silver spokes + 1 bright orange spoke index marker (instant visual cue for wheel rotation!)
    for i in range(5):
        a = TAU * i / 5
        sx = 0.048 * math.sin(a)
        sz = 0.048 * math.cos(a)
        sp_mat = "car_orange" if i == 0 else "car_alloy"
        add_box("Spoke", (sx, side * (hw - 0.016), sz), (0.020, 0.018, 0.068), sp_mat, coll, rot=(0, a, 0), bevel=0.003)

    # Center hub cap & 5 chrome lug bolts
    add_cyl("HubCap", (0, side * (hw - 0.013), 0), 0.028, 0.026, 0.022, "car_dark", coll, segs=24, rot=rot_y, bevel=0.002)
    add_cyl("HubCenter", (0, side * (hw - 0.001), 0), 0.013, 0.013, 0.008, "car_orange", coll, segs=20, rot=rot_y)
    for i in range(5):
        a = TAU * i / 5 + math.pi / 5
        add_cyl("LugBolt", (0.020 * math.sin(a), side * (hw - 0.002), 0.020 * math.cos(a)), 0.0045, 0.0045, 0.008, "car_chrome", coll, segs=10, rot=rot_y)


# ---------------------------------------------------------------------------
# 2. Park Environment Props
# ---------------------------------------------------------------------------
def build_park_ground(coll):
    add_uv_quad("ParkGround", (0, 0, 0.002), L.WORLD_HALF_X * 2.0, L.WORLD_HALF_Y * 2.0, "+Z", "tex_ground", coll)


def build_tree_oak(coll, seed=1):
    rng = random.Random(seed)
    add_cyl("Trunk", (0, 0, 1.05), 0.19, 0.12, 2.1, "tex_bark", coll, segs=14)
    add_cyl("RootFlare", (0, 0, 0.16), 0.27, 0.18, 0.34, "tex_bark", coll, segs=12)
    for k in range(4):
        ang = TAU * k / 4 + 0.3
        dx, dy = math.cos(ang) * 0.48, math.sin(ang) * 0.48
        p0 = Vector((0, 0, 1.55))
        p1 = Vector((dx, dy, 2.35))
        vec = p1 - p0
        rot = vec.normalized().to_track_quat("Z", "X").to_euler()
        add_cyl("Branch", (p0 + p1) * 0.5, 0.08, 0.045, vec.length, "tex_bark", coll, segs=10, rot=rot)
    # Lush layered canopy
    blobs = [
        (0.0, 0.0, 3.05, 0.96, "oak_leaf_2"),
        (0.65, 0.32, 2.68, 0.72, "oak_leaf_1"),
        (-0.62, 0.38, 2.75, 0.74, "oak_leaf_2"),
        (0.32, -0.66, 2.62, 0.70, "oak_leaf_1"),
        (-0.48, -0.58, 2.72, 0.68, "oak_leaf_3"),
        (0.75, -0.25, 2.88, 0.58, "oak_leaf_3"),
        (-0.78, -0.10, 2.85, 0.62, "oak_leaf_1"),
        (0.10, 0.76, 2.82, 0.62, "oak_leaf_3"),
        (0.22, 0.15, 3.68, 0.66, "oak_leaf_3"),
        (-0.28, -0.18, 3.55, 0.58, "oak_leaf_2"),
        (0.0, 0.0, 2.35, 0.62, "oak_leaf_1"),
    ]
    for i, (x, y, z, r, m) in enumerate(blobs):
        add_ico(f"OakLeaf_{i}", (x, y, z), r, m, coll, scale=(1.08, 1.04, 0.88), subdiv=2, jitter=0.14, seed=seed * 17 + i)


def build_tree_blossom(coll, seed=2):
    add_cyl("Trunk", (0, 0, 0.95), 0.16, 0.10, 1.9, "tex_bark", coll, segs=14)
    add_cyl("RootFlare", (0, 0, 0.14), 0.23, 0.16, 0.28, "tex_bark", coll, segs=12)
    for k in range(4):
        ang = TAU * k / 4 + 0.65
        p0 = Vector((0, 0, 1.40))
        p1 = Vector((math.cos(ang) * 0.55, math.sin(ang) * 0.55, 2.25))
        vec = p1 - p0
        rot = vec.normalized().to_track_quat("Z", "X").to_euler()
        add_cyl("Branch", (p0 + p1) * 0.5, 0.068, 0.036, vec.length, "tex_bark", coll, segs=10, rot=rot)
    blobs = [
        (0.0, 0.0, 2.90, 0.88, "blossom_1"),
        (0.68, 0.25, 2.52, 0.68, "blossom_2"),
        (-0.62, 0.35, 2.58, 0.70, "blossom_1"),
        (0.28, -0.68, 2.48, 0.66, "blossom_3"),
        (-0.46, -0.58, 2.55, 0.64, "blossom_2"),
        (0.72, -0.32, 2.75, 0.54, "blossom_2"),
        (-0.74, -0.15, 2.72, 0.58, "blossom_3"),
        (0.05, 0.74, 2.66, 0.58, "blossom_2"),
        (0.18, 0.10, 3.48, 0.60, "blossom_2"),
        (-0.22, -0.14, 3.38, 0.54, "blossom_1"),
        (0.0, 0.0, 2.22, 0.55, "blossom_3"),
    ]
    for i, (x, y, z, r, m) in enumerate(blobs):
        add_ico(f"Blossom_{i}", (x, y, z), r, m, coll, scale=(1.12, 1.06, 0.80), subdiv=2, jitter=0.16, seed=seed * 23 + i)


def build_tree_pine(coll):
    add_cyl("Trunk", (0, 0, 0.85), 0.17, 0.12, 1.7, "tex_bark", coll, segs=12)
    tiers = [
        (1.55, 1.28, 0.08, 1.45, "pine_1"),
        (2.38, 1.04, 0.06, 1.32, "pine_2"),
        (3.12, 0.78, 0.05, 1.18, "pine_1"),
        (3.78, 0.52, 0.02, 0.96, "pine_2"),
    ]
    for i, (z, r1, r2, h, m) in enumerate(tiers):
        add_cyl(f"PineTier_{i}", (0, 0, z), r1, r2, h, m, coll, segs=16, smooth=False)


def build_park_bench(coll):
    """Classic unmistakably recognizable wooden-slat & cast-iron park bench (1.50×0.58×0.85 m), facing +Y."""
    # 3 cast-iron leg/support frames (left, center, right)
    for x in (-0.64, 0.0, 0.64):
        # Front & rear legs
        add_box("LegFront", (x, 0.19, 0.21), (0.048, 0.052, 0.42), "cast_iron", coll, bevel=0.006)
        add_box("LegBack", (x, -0.19, 0.21), (0.048, 0.052, 0.42), "cast_iron", coll, bevel=0.006)
        # Seat horizontal rail
        add_box("SeatRail", (x, 0.0, 0.415), (0.048, 0.48, 0.042), "cast_iron", coll, bevel=0.006)
        # Angled backrest strut
        add_box("BackStrut", (x, -0.23, 0.625), (0.045, 0.046, 0.46), "cast_iron", coll, rot=(-0.22, 0, 0), bevel=0.006)
        # Foot pads
        add_box("FootF", (x, 0.19, 0.015), (0.075, 0.085, 0.03), "cast_iron", coll, bevel=0.004)
        add_box("FootB", (x, -0.19, 0.015), (0.075, 0.085, 0.03), "cast_iron", coll, bevel=0.004)
        if abs(x) > 0.1:
            # Armrests on outer ends
            add_box("ArmRest", (x, 0.01, 0.61), (0.052, 0.46, 0.036), "cast_iron", coll, bevel=0.008)
            add_box("ArmPost", (x, 0.21, 0.515), (0.042, 0.042, 0.19), "cast_iron", coll, bevel=0.005)
    # Cross tie bar underneath
    add_cyl("CrossBar", (0, 0.0, 0.22), 0.016, 0.016, 1.30, "cast_iron", coll, segs=12, rot=(0, math.pi / 2, 0))
    # 4 honey-oak wooden seat slats
    for i, y in enumerate((0.18, 0.07, -0.04, -0.15)):
        add_box(f"SeatSlat_{i}", (0, y, 0.445), (1.50, 0.088, 0.032), "tex_wood", coll, bevel=0.006)
    # 3 angled backrest wooden slats
    for i, (y, z) in enumerate(((-0.21, 0.56), (-0.238, 0.685), (-0.266, 0.81))):
        add_box(f"BackSlat_{i}", (0, y, z), (1.50, 0.032, 0.092), "tex_wood", coll, rot=(-0.22, 0, 0), bevel=0.006)


def add_3d_flower(coll, x, y, z_base, height, petal_mat, scale=1.0, seed=0):
    rng = random.Random(seed)
    add_cyl("Stem", (x, y, z_base + height * 0.5), 0.014 * scale, 0.010 * scale, height, "stem_green", coll, segs=6)
    # 2 small green basal leaves
    for s in (-1, 1):
        a = rng.uniform(0, TAU)
        add_ico("Leaf", (x + s * 0.045 * scale * math.cos(a), y + s * 0.045 * scale * math.sin(a), z_base + height * 0.35),
                0.048 * scale, "shrub_green", coll, scale=(1.5, 0.6, 0.35), subdiv=1)
    # Multi-petal bloom (5 distinct petals + golden center)
    tz = z_base + height + 0.01 * scale
    p_r = 0.046 * scale
    for p in range(5):
        ang = TAU * p / 5 + rng.uniform(-0.1, 0.1)
        px = x + math.cos(ang) * p_r * 0.95
        py = y + math.sin(ang) * p_r * 0.95
        add_ico("Petal", (px, py, tz), p_r * 0.82, petal_mat, coll, scale=(1.0, 1.0, 0.48), subdiv=1)
    add_ico("Center", (x, y, tz + 0.015 * scale), 0.028 * scale, "flw_center", coll, scale=(1, 1, 0.65), subdiv=1)


def build_flowerbed_round(coll):
    """Central circular tiered flowerbed (R=1.95 m) with stone curb, shrubs, urn & ~85 vivid 3D flowers."""
    R = L.CENTRAL_BED_RADIUS
    # Stone curb ring
    curb_prof = [(R - 0.18, 0.0), (R, 0.0), (R, 0.27), (R - 0.03, 0.30), (R - 0.16, 0.30), (R - 0.18, 0.26)]
    add_lathe("Curb", curb_prof, "stone_light", coll, segs=40)
    add_cyl("Soil", (0, 0, 0.14), R - 0.16, R - 0.20, 0.26, "soil_dark", coll, segs=36)
    # Inner decorative stone tier + pedestal urn
    add_cyl("InnerTier", (0, 0, 0.32), 0.82, 0.78, 0.22, "stone_warm", coll, segs=28, bevel=0.01)
    add_cyl("UrnBase", (0, 0, 0.60), 0.24, 0.18, 0.38, "stone_light", coll, segs=20)
    add_cyl("UrnBowl", (0, 0, 0.86), 0.20, 0.46, 0.28, "stone_light", coll, segs=24, bevel=0.01)
    add_cyl("UrnSoil", (0, 0, 0.96), 0.40, 0.40, 0.08, "soil_dark", coll, segs=20)

    rng = random.Random(101)
    palette = ["flw_red", "flw_yellow", "flw_pink", "flw_orange", "flw_purple"]
    # Dense foliage tufts
    for i in range(28):
        a = TAU * i / 28
        rr = rng.uniform(0.95, R - 0.30)
        add_ico(f"Shrub_{i}", (rr * math.cos(a), rr * math.sin(a), 0.28), rng.uniform(0.18, 0.26), "shrub_green", coll, scale=(1.1, 1.1, 0.65), subdiv=1)
    # Outer ring of colorful flowers
    cnt = 0
    for ring_r, n_f, z0, sc in [(1.52, 26, 0.25, 1.18), (1.16, 20, 0.26, 1.12), (0.58, 12, 0.42, 1.05)]:
        for i in range(n_f):
            a = TAU * i / n_f + rng.uniform(-0.08, 0.08)
            rr = ring_r + rng.uniform(-0.10, 0.10)
            pm = palette[(i + int(ring_r * 3)) % len(palette)]
            add_3d_flower(coll, rr * math.cos(a), rr * math.sin(a), z0, rng.uniform(0.20, 0.34), pm, scale=sc, seed=500 + cnt)
            cnt += 1
    # Top urn overflowing blossoms
    for i in range(9):
        a = TAU * i / 9
        rr = 0.22 if i > 0 else 0.0
        add_3d_flower(coll, rr * math.cos(a), rr * math.sin(a), 0.98, rng.uniform(0.16, 0.28), palette[i % len(palette)], scale=1.05, seed=900 + i)


def build_flowerbed_strip(coll):
    """Roadside rectangular stone-bordered flowerbed (2.2 × 0.85 m) packed with vivid 3D flowers."""
    W, D = 2.20, 0.85
    # Four stone border walls
    for sy in (-1, 1):
        add_box("BorderY", (0, sy * (D / 2 - 0.06), 0.11), (W, 0.12, 0.22), "stone_light", coll, bevel=0.01)
    for sx in (-1, 1):
        add_box("BorderX", (sx * (W / 2 - 0.06), 0, 0.11), (0.12, D - 0.24, 0.22), "stone_light", coll, bevel=0.01)
    add_box("Soil", (0, 0, 0.09), (W - 0.22, D - 0.22, 0.16), "soil_dark", coll)

    rng = random.Random(202)
    palette = ["flw_red", "flw_yellow", "flw_pink", "flw_orange", "flw_purple"]
    for i in range(10):
        xx = -0.85 + i * 0.19
        yy = rng.uniform(-0.18, 0.18)
        add_ico(f"Foliage_{i}", (xx, yy, 0.22), 0.17, "shrub_green", coll, scale=(1.1, 1.0, 0.6), subdiv=1)
    cnt = 0
    for row in (-0.20, 0.0, 0.20):
        for col in range(8):
            xx = -0.88 + col * 0.25 + rng.uniform(-0.04, 0.04)
            yy = row + rng.uniform(-0.04, 0.04)
            pm = palette[(col + int(abs(row) * 10)) % len(palette)]
            add_3d_flower(coll, xx, yy, 0.17, rng.uniform(0.18, 0.30), pm, scale=1.08, seed=1200 + cnt)
            cnt += 1


def build_flower_cluster(coll):
    R = 0.78
    prof = [(R - 0.10, 0.0), (R, 0.0), (R, 0.18), (R - 0.02, 0.20), (R - 0.10, 0.20)]
    add_lathe("Edging", prof, "stone_warm", coll, segs=24)
    add_cyl("Soil", (0, 0, 0.09), R - 0.09, R - 0.11, 0.17, "soil_dark", coll, segs=20)
    rng = random.Random(303)
    palette = ["flw_pink", "flw_yellow", "flw_orange", "flw_purple", "flw_red"]
    for i in range(7):
        a = TAU * i / 7
        add_ico(f"Bush_{i}", (0.36 * math.cos(a), 0.36 * math.sin(a), 0.20), 0.20, "shrub_green", coll, scale=(1.0, 1.0, 0.62), subdiv=1)
    for i in range(16):
        a = TAU * i / 16
        rr = 0.48 if i % 2 == 0 else 0.22
        add_3d_flower(coll, rr * math.cos(a), rr * math.sin(a), 0.16, rng.uniform(0.18, 0.30), palette[i % len(palette)], scale=1.12, seed=1500 + i)


def build_park_lamp(coll):
    add_cyl("Base", (0, 0, 0.22), 0.15, 0.09, 0.44, "lamp_green", coll, segs=16, bevel=0.008)
    add_cyl("Pole", (0, 0, 1.32), 0.055, 0.042, 2.0, "lamp_green", coll, segs=16)
    add_cyl("Collar", (0, 0, 2.28), 0.11, 0.06, 0.12, "lamp_green", coll, segs=12)
    add_ico("Globe", (0, 0, 2.48), 0.17, "lamp_glow", coll, scale=(1, 1, 1.1), subdiv=2)
    add_cyl("Cap", (0, 0, 2.68), 0.20, 0.03, 0.12, "lamp_green", coll, segs=12)


def build_park_arch(coll):
    """Timber entrance archway spanning Y ∈ [-1.85, +1.85], open drive-through clearance z=2.55 m."""
    for sy in (-1, 1):
        add_box("PillarBase", (0, sy * 1.85, 0.18), (0.34, 0.34, 0.36), "stone_light", coll, bevel=0.01)
        add_box("Pillar", (0, sy * 1.85, 1.50), (0.20, 0.20, 2.38), "timber_arch", coll, bevel=0.01)
    add_box("CrossBeam", (0, 0, 2.68), (0.26, 4.10, 0.22), "timber_arch", coll, bevel=0.01)
    add_box("RoofL", (-0.18, 0, 2.98), (0.42, 4.35, 0.09), "car_emerald", coll, rot=(0, -0.35, 0), bevel=0.01)
    add_box("RoofR", (0.18, 0, 2.98), (0.42, 4.35, 0.09), "car_emerald", coll, rot=(0, 0.35, 0), bevel=0.01)
    # Double-sided signboard "翠湖生态公园 · PK-03 无人巡游车示范区"
    add_box("SignBack", (0, 0, 2.68), (0.10, 2.38, 0.62), "timber_arch", coll, bevel=0.01)
    add_uv_quad("SignFront", (-0.06, 0, 2.68), 2.32, 0.58, "-X", "tex_sign_park", coll)
    add_uv_quad("SignRear", (0.06, 0, 2.68), 2.32, 0.58, "+X", "tex_sign_park", coll)


def build_fence_seg(coll):
    """2.0 m wide white picket park fence + lush green hedge backing."""
    add_box("RailLow", (0, 0, 0.28), (2.0, 0.05, 0.06), "fence_white", coll)
    add_box("RailHigh", (0, 0, 0.72), (2.0, 0.05, 0.06), "fence_white", coll)
    for i in range(9):
        x = -0.92 + i * 0.23
        add_box("Picket", (x, 0, 0.48), (0.07, 0.04, 0.84), "fence_white", coll, bevel=0.004)
    add_box("Post", (-0.98, 0, 0.52), (0.11, 0.11, 1.04), "fence_white", coll, bevel=0.008)
    add_box("Hedge", (0, -0.34, 0.42), (2.02, 0.52, 0.84), "hedge_green", coll, bevel=0.08)


def build_roadblock(coll):
    """Two orange/white striped cones + striped caution bar facing ±X (width 0.84m along Y)."""
    for sy in (-0.31, 0.31):
        add_box("ConeBase", (0, sy, 0.025), (0.34, 0.34, 0.05), "car_dark", coll, bevel=0.006)
        add_cyl("ConeLower", (0, sy, 0.18), 0.135, 0.095, 0.28, "cone_orange", coll, segs=24)
        add_cyl("ConeStripe1", (0, sy, 0.36), 0.095, 0.078, 0.11, "cone_white", coll, segs=24)
        add_cyl("ConeMid", (0, sy, 0.47), 0.078, 0.062, 0.11, "cone_orange", coll, segs=24)
        add_cyl("ConeStripe2", (0, sy, 0.56), 0.062, 0.050, 0.08, "cone_white", coll, segs=24)
        add_cyl("ConeTop", (0, sy, 0.65), 0.050, 0.030, 0.11, "cone_orange", coll, segs=24)
    # Caution crossbar + double-sided warning plaque placed ABOVE/IN FRONT of cones so cones don't clip letters
    add_box("BarCore", (0, 0, 0.50), (0.04, 0.82, 0.22), "cone_white", coll, bevel=0.005)
    add_uv_quad("SignA", (-0.11, 0, 0.50), 0.78, 0.21, "-X", "tex_caution", coll)
    add_uv_quad("SignB", (0.11, 0, 0.50), 0.78, 0.21, "+X", "tex_caution", coll)
    add_box("SignBack", (0, 0, 0.50), (0.21, 0.80, 0.22), "cone_white", coll, bevel=0.005)


# ---------------------------------------------------------------------------
# Export all standalone DAE assets
# ---------------------------------------------------------------------------
def build_and_export_all():
    assets = [
        ("chassis_body", build_chassis),
        ("lidar_turret", build_lidar_turret),
        ("steer_knuckle_l", lambda c: build_steer_knuckle(c, 1)),
        ("steer_knuckle_r", lambda c: build_steer_knuckle(c, -1)),
        ("wheel_left", lambda c: build_wheel(c, 1)),
        ("wheel_right", lambda c: build_wheel(c, -1)),
        ("park_ground", build_park_ground),
        ("tree_oak", build_tree_oak),
        ("tree_blossom", build_tree_blossom),
        ("tree_pine", build_tree_pine),
        ("park_bench", build_park_bench),
        ("flowerbed_round", build_flowerbed_round),
        ("flowerbed_strip", build_flowerbed_strip),
        ("flower_cluster", build_flower_cluster),
        ("park_lamp", build_park_lamp),
        ("park_arch", build_park_arch),
        ("park_fence_seg", build_fence_seg),
        ("roadblock", build_roadblock),
    ]
    for name, fn in assets:
        clear_scene()
        c = new_coll(name)
        fn(c)
        bpy.context.view_layer.update()
        export_collection_dae(list(c.objects), MESHES / f"{name}.dae", MAT_SPECS)


# ---------------------------------------------------------------------------
# Diagnostic preview stills + 4.48s Blender Cycles OptiX GPU hero intro
# ---------------------------------------------------------------------------
def render_hero_and_previews():
    clear_scene()
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 4
    scene.cycles.use_adaptive_sampling = True
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = -0.25

    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "OPTIX"
        prefs.refresh_devices()
        for dev in prefs.devices:
            dev.use = dev.type == "OPTIX"
        if any(d.use for d in prefs.devices):
            scene.cycles.device = "GPU"
            scene.cycles.denoiser = "OPTIX"
            scene.cycles.denoising_use_gpu = True
            print("Cycles OptiX GPU enabled!", flush=True)
    except Exception as e:
        print("OptiX setup fallback:", e, flush=True)

    # Sunny park sky (Blender 5.3 renamed Nishita -> MULTIPLE_SCATTERING / SINGLE_SCATTERING)
    world = bpy.data.worlds.new("ParkSky")
    scene.world = world
    nt = world.node_tree
    bg = nt.nodes.get("Background")
    sky = nt.nodes.new("ShaderNodeTexSky")
    sky.sky_type = "MULTIPLE_SCATTERING"
    sky.sun_disc = True
    sky.sun_elevation = math.radians(34)
    sky.sun_rotation = math.radians(42)
    sky.air_density = 1.15
    nt.links.new(sky.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 0.28

    # Assemble PK-03 vehicle with articulated front steering & spinning wheels
    car_root = bpy.data.objects.new("PK03", None)
    scene.collection.objects.link(car_root)
    c_body = new_coll("HeroBody")
    build_chassis(c_body)
    for o in c_body.objects:
        o.parent = car_root

    c_tur = new_coll("HeroLidar")
    build_lidar_turret(c_tur)
    tur_p = bpy.data.objects.new("TurretPivot", None)
    tur_p.parent = car_root
    tur_p.location = (0.04, 0.0, 0.46)
    scene.collection.objects.link(tur_p)
    for o in c_tur.objects:
        o.parent = tur_p

    wheel_pivots = {}
    steer_pivots = {}
    for tag, sx, sy in [("fl", 1, 1), ("fr", 1, -1), ("rl", -1, 1), ("rr", -1, -1)]:
        wx, wy, wz = sx * (L.WHEELBASE / 2.0), sy * (L.TRACK_WIDTH / 2.0), L.WHEEL_RADIUS
        parent = car_root
        if sx > 0:
            sp = bpy.data.objects.new(f"{tag}_steer", None)
            sp.parent = car_root
            sp.location = (wx, wy, wz)
            scene.collection.objects.link(sp)
            ck = new_coll(f"HeroKnuckle_{tag}")
            build_steer_knuckle(ck, sy)
            for o in ck.objects:
                o.parent = sp
            steer_pivots[tag] = sp
            parent = sp
            wp_loc = (0, 0, 0)
        else:
            wp_loc = (wx, wy, wz)
        wp = bpy.data.objects.new(f"{tag}_wheel", None)
        wp.parent = parent
        wp.location = wp_loc
        scene.collection.objects.link(wp)
        cw = new_coll(f"HeroWheel_{tag}")
        build_wheel(cw, sy)
        for o in cw.objects:
            o.parent = wp
        wheel_pivots[tag] = wp

    # Showcase sunny park corner around car at (0, 0, 0)
    def place_prop(name, fn, loc, yaw=0.0, scale=1.0):
        pc = new_coll(name)
        fn(pc)
        piv = bpy.data.objects.new(name + "_root", None)
        piv.location = loc
        piv.rotation_euler = (0, 0, yaw)
        piv.scale = (scale, scale, scale)
        scene.collection.objects.link(piv)
        for o in pc.objects:
            o.parent = piv

    # Paving walkway ground & lush lawn backdrop
    c_g = new_coll("HeroGround")
    add_box("PavePath", (0.0, 0.0, -0.02), (16.0, 3.6, 0.04), "stone_light", c_g)
    for sy in (-1, 1):
        add_box("Curb", (0.0, sy * 1.85, 0.01), (16.0, 0.14, 0.06), "stone_warm", c_g)
        add_box("Grass", (0.0, sy * 8.0, -0.03), (26.0, 12.4, 0.04), "oak_leaf_2", c_g)
    # Center dashed line
    for k in range(-10, 11):
        add_box("Dash", (k * 0.72, 0.0, 0.002), (0.36, 0.06, 0.004), "car_ivory", c_g)

    place_prop("Bench1", build_park_bench, (0.2, 2.35, 0.0), math.pi)
    place_prop("Bench2", build_park_bench, (-3.6, 2.35, 0.0), math.pi)
    place_prop("FlowerStrip1", build_flowerbed_strip, (-1.75, 2.35, 0.0), 0.0)
    place_prop("FlowerStrip2", build_flowerbed_strip, (2.25, 2.35, 0.0), 0.0)
    place_prop("FlowerCluster1", build_flower_cluster, (3.2, -2.65, 0.0), 0.0, 1.0)
    place_prop("FlowerCluster2", build_flower_cluster, (-2.8, -2.75, 0.0), 0.0, 1.0)
    place_prop("TreeOak1", lambda c: build_tree_oak(c, 11), (-2.6, 4.1, 0.0), 0.5, 1.0)
    place_prop("TreeBlossom1", lambda c: build_tree_blossom(c, 22), (2.4, 4.0, 0.0), 1.4, 1.05)
    place_prop("TreePine1", build_tree_pine, (5.4, 4.4, 0.0), 0.0, 1.05)
    place_prop("TreeOak2", lambda c: build_tree_oak(c, 33), (-5.8, 4.6, 0.0), 2.1, 0.96)
    place_prop("Lamp1", build_park_lamp, (-0.8, 2.95, 0.0), 0.0)
    place_prop("Lamp2", build_park_lamp, (3.8, 2.95, 0.0), 0.0)
    for k in range(-6, 7):
        place_prop(f"Fence_{k}", build_fence_seg, (k * 2.0, 5.8, 0.0), math.pi)

    # Camera
    cam_data = bpy.data.cameras.new("HeroCam")
    cam_data.lens = 38
    cam_data.clip_start = 0.05
    cam = bpy.data.objects.new("HeroCam", cam_data)
    scene.collection.objects.link(cam)
    scene.camera = cam

    def aim(eye, target):
        cam.location = Vector(eye)
        cam.rotation_euler = (Vector(target) - cam.location).to_track_quat("-Z", "Y").to_euler()

    def set_pose(delta_deg, spin_deg, tur_deg=0.0):
        d = math.radians(delta_deg)
        t = math.tan(d)
        d_fl = math.atan2(L.WHEELBASE * t, L.WHEELBASE - 0.5 * L.TRACK_WIDTH * t)
        d_fr = math.atan2(L.WHEELBASE * t, L.WHEELBASE + 0.5 * L.TRACK_WIDTH * t)
        steer_pivots["fl"].rotation_euler = (0, 0, d_fl)
        steer_pivots["fr"].rotation_euler = (0, 0, d_fr)
        sr = math.radians(spin_deg)
        for wp in wheel_pivots.values():
            wp.rotation_euler = (0, sr, 0)
        tur_p.rotation_euler = (0, 0, math.radians(tur_deg))

    # Diagnostic check stills (1280×720, fast)
    scene.render.image_settings.file_format = "PNG"
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.cycles.samples = 16

    set_pose(0.0, 0.0, 15.0)
    aim((1.45, -1.55, 0.72), (0.0, 0.05, 0.25))
    scene.render.filepath = str(MEDIA / "preview_car_34.png")
    bpy.ops.render.render(write_still=True)

    set_pose(26.0, 52.0, 80.0)
    aim((1.28, 1.05, 0.52), (0.12, 0.02, 0.20))
    scene.render.filepath = str(MEDIA / "preview_car_steered.png")
    bpy.ops.render.render(write_still=True)

    if SKIP_HERO:
        return

    # 112-frame (4.48s @ 25fps) cinematic hero orbit at 1920x1080
    out_dir = MEDIA / "hero_frames"
    out_dir.mkdir(parents=True, exist_ok=True)
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    scene.cycles.samples = 10
    scene.render.use_persistent_data = True
    scene.render.image_settings.file_format = "JPEG"
    scene.render.image_settings.quality = 92

    n_frames = 112
    for f in range(n_frames):
        u = f / (n_frames - 1)
        # Smooth ease camera sweep from front-right 3/4 to front-left low hero angle showcasing wheels, bench, flowers & trees
        u_s = u * u * (3 - 2 * u)
        ang = math.radians(-58 + 78 * u_s)
        rad = 2.15 - 0.20 * math.sin(u_s * math.pi)
        eye = (rad * math.cos(ang), rad * math.sin(ang), 0.74 - 0.14 * u_s)
        aim(eye, (0.0, 0.12, 0.29))
        # Subtle live Ackermann steering sweep + slow wheel spin
        steer_deg = 24.0 * math.sin(u * TAU * 0.85)
        spin_deg = u * 165.0
        tur_deg = u * 720.0
        set_pose(steer_deg, spin_deg, tur_deg)
        scene.render.filepath = str(out_dir / f"f{f:04d}.jpg")
        bpy.ops.render.render(write_still=True)
    print(f"Rendered {n_frames} hero intro frames to {out_dir}", flush=True)


if __name__ == "__main__":
    if "--only-roadblock" in ARGS:
        clear_scene()
        c = new_coll("roadblock")
        build_roadblock(c)
        bpy.context.view_layer.update()
        export_collection_dae(list(c.objects), MESHES / "roadblock.dae", MAT_SPECS)
    else:
        if "--only-hero" not in ARGS:
            build_and_export_all()
        render_hero_and_previews()
