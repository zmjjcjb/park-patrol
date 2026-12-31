"""Blender 5.3.1 compatible COLLADA 1.4.1 exporter for Gazebo 11 OGRE.

Uses evaluated_get(depsgraph) and corner_normals (no deprecated calc_normals_split).
Supports both solid Phong materials and UV-mapped textures stored in textures/<file>.
"""
import xml.etree.ElementTree as ET
from pathlib import Path
import bpy


def export_collection_dae(objects, filepath: Path, mat_specs: dict):
    dg = bpy.context.evaluated_depsgraph_get()
    buckets = {}

    for obj in objects:
        if obj.type not in ("MESH", "CURVE", "FONT"):
            continue
        eval_obj = obj.evaluated_get(dg)
        mesh = eval_obj.to_mesh()
        if mesh is None or len(mesh.vertices) == 0:
            if mesh is not None:
                eval_obj.to_mesh_clear()
            continue

        mesh.calc_loop_triangles()
        cn = mesh.corner_normals
        uv_layer = mesh.uv_layers.active.data if mesh.uv_layers.active else None

        wm = eval_obj.matrix_world.copy()
        nm = wm.to_3x3()

        for tri in mesh.loop_triangles:
            if tri.area < 1e-12:
                continue
            mat_name = "default_grey"
            if obj.material_slots and tri.material_index < len(obj.material_slots):
                slot_mat = obj.material_slots[tri.material_index].material
                if slot_mat and slot_mat.name in mat_specs:
                    mat_name = slot_mat.name
            b = buckets.setdefault(mat_name, {"pos": [], "nrm": [], "uv": [], "count": 0})
            for loop_idx, vert_idx in zip(tri.loops, tri.vertices):
                v = wm @ mesh.vertices[vert_idx].co
                n_vec = (nm @ cn[loop_idx].vector)
                if n_vec.length > 1e-9:
                    n_vec.normalize()
                else:
                    n_vec = (nm @ tri.normal).normalized()
                b["pos"].extend((v.x, v.y, v.z))
                b["nrm"].extend((n_vec.x, n_vec.y, n_vec.z))
                if uv_layer is not None:
                    uv = uv_layer[loop_idx].uv
                    b["uv"].extend((uv.x, uv.y))
                else:
                    b["uv"].extend((0.0, 0.0))
            b["count"] += 1

        eval_obj.to_mesh_clear()

    if not buckets:
        raise RuntimeError(f"No mesh geometry to export for {filepath}")

    NS = "http://www.collada.org/2005/11/COLLADASchema"
    root = ET.Element("COLLADA", xmlns=NS, version="1.4.1")
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "unit", name="meter", meter="1")
    ET.SubElement(asset, "up_axis").text = "Z_UP"

    used_mats = sorted(buckets.keys())
    lib_imgs = ET.SubElement(root, "library_images")
    for m in used_mats:
        tex = mat_specs[m].get("tex")
        if tex:
            img = ET.SubElement(lib_imgs, "image", id=f"img_{m}", name=f"img_{m}")
            ET.SubElement(img, "init_from").text = tex

    lib_effs = ET.SubElement(root, "library_effects")
    for m in used_mats:
        sp = mat_specs[m]
        eff = ET.SubElement(lib_effs, "effect", id=f"eff_{m}")
        prof = ET.SubElement(eff, "profile_COMMON")
        tex = sp.get("tex")
        if tex:
            np_s = ET.SubElement(prof, "newparam", sid=f"surf_{m}")
            surf = ET.SubElement(np_s, "surface", type="2D")
            ET.SubElement(surf, "init_from").text = f"img_{m}"
            np_m = ET.SubElement(prof, "newparam", sid=f"samp_{m}")
            samp = ET.SubElement(np_m, "sampler2D")
            ET.SubElement(samp, "source").text = f"surf_{m}"
        tech = ET.SubElement(prof, "technique", sid="common")
        phong = ET.SubElement(tech, "phong")

        def add_col(parent, tag, rgb):
            el = ET.SubElement(parent, tag)
            ET.SubElement(el, "color").text = f"{rgb[0]:.4f} {rgb[1]:.4f} {rgb[2]:.4f} 1.0000"

        d = sp["d"]
        em = sp.get("e", (0.0, 0.0, 0.0))
        add_col(phong, "emission", em)
        if tex:
            add_col(phong, "ambient", (0.68, 0.68, 0.68))
            diff = ET.SubElement(phong, "diffuse")
            ET.SubElement(diff, "texture", texture=f"samp_{m}", texcoord="UVMap")
        else:
            af = sp.get("a", 0.68)
            add_col(phong, "ambient", (d[0] * af, d[1] * af, d[2] * af))
            add_col(phong, "diffuse", d)
        add_col(phong, "specular", sp.get("s", (0.18, 0.18, 0.18)))
        shin = ET.SubElement(phong, "shininess")
        ET.SubElement(shin, "float").text = f"{sp.get('sh', 24.0):.2f}"

    lib_mats = ET.SubElement(root, "library_materials")
    for m in used_mats:
        mat_el = ET.SubElement(lib_mats, "material", id=f"mat_{m}", name=m)
        ET.SubElement(mat_el, "instance_effect", url=f"#eff_{m}")

    lib_geoms = ET.SubElement(root, "library_geometries")
    all_pos, all_nrm, all_uv = [], [], []
    tri_groups = []
    v_off = 0
    for m in used_mats:
        b = buckets[m]
        all_pos.extend(b["pos"])
        all_nrm.extend(b["nrm"])
        all_uv.extend(b["uv"])
        tri_groups.append((m, b["count"], v_off))
        v_off += b["count"] * 3

    geom = ET.SubElement(lib_geoms, "geometry", id="mesh_geom", name="mesh_geom")
    mesh_el = ET.SubElement(geom, "mesh")

    def add_src(sid, data, stride, params):
        src = ET.SubElement(mesh_el, "source", id=sid)
        fa = ET.SubElement(src, "float_array", id=f"{sid}_arr", count=str(len(data)))
        fa.text = " ".join(f"{x:.5f}" for x in data)
        tc = ET.SubElement(src, "technique_common")
        acc = ET.SubElement(tc, "accessor", source=f"#{sid}_arr",
                            count=str(len(data) // stride), stride=str(stride))
        for p in params:
            ET.SubElement(acc, "param", name=p, type="float")

    add_src("pos_src", all_pos, 3, ("X", "Y", "Z"))
    add_src("nrm_src", all_nrm, 3, ("X", "Y", "Z"))
    add_src("uv_src", all_uv, 2, ("S", "T"))

    verts_el = ET.SubElement(mesh_el, "vertices", id="verts_src")
    ET.SubElement(verts_el, "input", semantic="POSITION", source="#pos_src")

    for m, tri_cnt, off in tri_groups:
        tris = ET.SubElement(mesh_el, "triangles", material=f"sym_{m}", count=str(tri_cnt))
        ET.SubElement(tris, "input", semantic="VERTEX", source="#verts_src", offset="0")
        ET.SubElement(tris, "input", semantic="NORMAL", source="#nrm_src", offset="1")
        ET.SubElement(tris, "input", semantic="TEXCOORD", source="#uv_src", offset="2", set="0")
        tris.append(ET.Element("p"))
        tris.find("p").text = " ".join(f"{i} {i} {i}" for i in range(off, off + tri_cnt * 3))

    lib_scn = ET.SubElement(root, "library_visual_scenes")
    vscn = ET.SubElement(lib_scn, "visual_scene", id="Scene", name="Scene")
    node = ET.SubElement(vscn, "node", id="RootNode", name="RootNode", type="NODE")
    ig = ET.SubElement(node, "instance_geometry", url="#mesh_geom")
    bm_el = ET.SubElement(ig, "bind_material")
    tc_el = ET.SubElement(bm_el, "technique_common")
    for m in used_mats:
        im = ET.SubElement(tc_el, "instance_material", symbol=f"sym_{m}", target=f"#mat_{m}")
        ET.SubElement(im, "bind_vertex_input", semantic="UVMap", input_semantic="TEXCOORD", input_set="0")

    scn = ET.SubElement(root, "scene")
    ET.SubElement(scn, "instance_visual_scene", url="#Scene")

    filepath.parent.mkdir(parents=True, exist_ok=True)
    with filepath.open("wb") as f:
        f.write(b'<?xml version="1.0" encoding="utf-8"?>\n')
        f.write(ET.tostring(root, encoding="utf-8"))
    print(f"Exported {filepath.name}: {v_off // 3} tris, {len(used_mats)} mats", flush=True)
