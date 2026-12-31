"""Assemble the full GT10-R reference roller scene from printed + hardware meshes."""
from __future__ import annotations
import sys, json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEPS = ROOT / "_work" / "pydeps"
if str(DEPS) not in sys.path:
    sys.path.insert(0, str(DEPS))
import numpy as np
import trimesh
from gt10_spec import *
from gt10_csg import trimesh_of
from gt10_parts import build, rim_local
from gt10_hardware import build_hardware, rgb, scene_summary

PROJECT = ROOT / "GT10-R_1-10_RC_Touring_Car"


def print_color(key):
    if key.startswith("lower"):
        return COLORS["lower"]
    if key.startswith("upper"):
        return COLORS["upper"]
    if key.startswith("upright_F"):
        return COLORS["upright_front"]
    if key.startswith("upright_R"):
        return COLORS["upright_rear"]
    return {
        "deck": COLORS["deck"], "front_subframe": COLORS["subframe"],
        "rear_subframe": COLORS["subframe"], "splice": COLORS["splice"],
        "bellcrank": COLORS["bellcrank"], "rim": COLORS["rim"],
    }[key]


def build_assembly(hardware=True):
    """Return list of scene objects: name, mesh, color(rgb 0-1), group, kind, material."""
    objs = []
    for key, stem, label, qty, material in PRINT_PARTS:
        if key == "rim":
            for ax in AXLES:
                for s in (1, -1):
                    r = rim_local()
                    if s > 0:
                        r = r.translate((0, 0, 81.0))
                    else:
                        r = r.rotate((0, 180, 0)).translate((0, 0, -81.0))
                    r = r.translate((ax, WHEEL_Y, 0.0))
                    objs.append(dict(name=f"WH01_Rim_{'F' if ax>0 else 'R'}{'R' if s>0 else 'L'}", mesh=trimesh_of(r),
                                     color=rgb(print_color(key)), color_hex=print_color(key), group="printed", kind="print",
                                     material=material, note=label))
        elif key == "splice":
            for i, (xc, s) in enumerate(((88.0, 1), (-88.0, 1), (88.0, -1), (-88.0, -1))):
                sp = build("splice").translate((xc, SPLICE_INSTALL_Y, SPLICE_INSTALL_Z if s > 0 else -SPLICE_INSTALL_Z - 4.0))
                # The -Z side is mirrored across the X-Y plane: local z 0..4 -> -72..-68.
                if s < 0:
                    sp = build("splice").translate((xc, SPLICE_INSTALL_Y, 0.0))
                    sp = sp.mirror((0, 0, 1)).translate((0, 0, -68.0))
                objs.append(dict(name=f"CH02_Splice_{i+1}", mesh=trimesh_of(sp), color=rgb(print_color(key)), color_hex=print_color(key),
                                 group="printed", kind="print", material=material, note=label))
        else:
            mesh = trimesh_of(build(key))
            objs.append(dict(name=stem, mesh=mesh, color=rgb(print_color(key)), color_hex=print_color(key),
                             group="printed", kind="print", material=material, note=label))
    if hardware:
        for h in build_hardware():
            d = dict(h); d["kind"] = "hardware"; objs.append(d)
    return objs


def merge_groups(objs, groups=None):
    by = {}
    for o in objs:
        if groups is not None and o["group"] not in groups:
            continue
        by.setdefault(o["group"], []).append(o)
    out = []
    for g, items in by.items():
        meshes = []
        for o in items:
            m = o["mesh"].copy()
            # bake color as RGBA vertex color to allow a single vertex-coloured mesh
            rgba = np.tile(np.array([*[int(255*c) for c in o["color"]], 255], dtype=np.uint8), (len(m.vertices), 1))
            m.visual = trimesh.visual.ColorVisuals(mesh=m, vertex_colors=rgba)
            meshes.append(m)
        mm = trimesh.util.concatenate(meshes)
        out.append((g, mm))
    return out


if __name__ == "__main__":
    import time
    t = time.time()
    objs = build_assembly()
    print("objects", len(objs), "tris", sum(len(o["mesh"].faces) for o in objs), "time", round(time.time() - t, 2), flush=True)
    for o in objs:
        if len(o["mesh"].faces) == 0 or not np.isfinite(o["mesh"].vertices).all():
            raise RuntimeError(o["name"])
    print(json.dumps(scene_summary(objs), indent=2), flush=True)
