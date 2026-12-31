"""Export printable GT10-R parts, validation data, per-part 3MF and build plates."""
from __future__ import annotations
import sys, json, zipfile, hashlib, shutil, math, os
from pathlib import Path
from xml.sax.saxutils import escape
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
DEPS = ROOT / "_work" / "pydeps"
if str(DEPS) not in sys.path:
    sys.path.insert(0, str(DEPS))
import trimesh

PROJECT = ROOT / "GT10-R_1-10_RC_Touring_Car"
STL = PROJECT / "STL"
OUT3 = PROJECT / "3MF"
RAW = PROJECT / "Source" / "CAD_world"
PDOCS = PROJECT / "Docs"
for d in (STL, OUT3, RAW, PDOCS):
    d.mkdir(parents=True, exist_ok=True)

from gt10_spec import PRINT_PARTS, COLORS
from gt10_parts import build, rim_local, rim_world


def rx90(v):
    """Proper rotation: world (x,y,z) -> build (x,-z,y). Features rise in +build Z."""
    return np.column_stack([v[:, 0], -v[:, 2], v[:, 1]])


FLAT_KEYS = {"deck", "front_subframe", "rear_subframe",
             "lower_FR", "lower_FL", "lower_RR", "lower_RL",
             "upper_FR", "upper_FL", "upper_RR", "upper_RL", "bellcrank"}


def oriented_mesh(key, world_mesh=None):
    """Return print-oriented vertices, faces.  Local key 'rim' stays in wheel-local frame."""
    if world_mesh is None:
        mesh = build(key).to_mesh()
        v = np.asarray(mesh.vert_properties, dtype=np.float64)[:, :3]
        f = np.asarray(mesh.tri_verts, dtype=np.int64)
    else:
        v, f = world_mesh
    if key in FLAT_KEYS:
        v = rx90(v)
    # recenter footprint, lowest point on the bed
    v = v.copy()
    c = (v[:, :2].min(0) + v[:, :2].max(0)) / 2.0
    v[:, 0] -= c[0]
    v[:, 1] -= c[1]
    v[:, 2] -= v[:, 2].min()
    return v, f


def xml_mesh(v, f, oid, name):
    lines = [f'    <object id="{oid}" type="model" name="{escape(name)}">', '      <mesh>', '        <vertices>']
    for x, y, z in v:
        lines.append(f'          <vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>')
    lines.append('        </vertices>')
    lines.append('        <triangles>')
    for a, b, c in f:
        lines.append(f'          <triangle v1="{int(a)}" v2="{int(b)}" v3="{int(c)}"/>')
    lines += ['        </triangles>', '      </mesh>', '    </object>']
    return lines


def write_3mf(path, objects, metadata=None):
    """objects: list of (name, vertices, faces, (tx,ty,tz) placement in 3MF item)."""
    lines = ['<?xml version="1.0" encoding="UTF-8"?>',
             '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">']
    for k, val in (metadata or {}).items():
        lines.append(f'  <metadata name="{escape(k)}">{escape(str(val))}</metadata>')
    lines.append('  <resources>')
    for i, (name, v, f, xf) in enumerate(objects, 1):
        lines += xml_mesh(v, f, i, name)
    lines.append('  </resources>')
    lines.append('  <build>')
    for i, (name, v, f, xf) in enumerate(objects, 1):
        tx, ty, tz = xf
        lines.append(f'    <item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {tx:.5f} {ty:.5f} {tz:.5f}"/>')
    lines += ['  </build>', '</model>', '']
    model = "\n".join(lines)
    ct = '<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>\n'
    rels = '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>\n'
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        z.writestr("[Content_Types].xml", ct)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", model)


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for b in iter(lambda: fh.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def main():
    records = {}
    oriented = {}
    raw_world = {}
    for key, stem, label, qty, material in PRINT_PARTS:
        solid = build(key)
        msg = solid.to_mesh()
        wv = np.asarray(msg.vert_properties, dtype=np.float64)[:, :3]
        wf = np.asarray(msg.tri_verts, dtype=np.int64)
        raw_world[key] = (wv, wf)
        tm_w = trimesh.Trimesh(vertices=wv, faces=wf, process=True)
        # raw world STL
        tm_w.export(RAW / (stem + "_world.stl"))
        v, f = oriented_mesh(key, (wv, wf))
        oriented[key] = (v, f)
        tm = trimesh.Trimesh(vertices=v, faces=f, process=True)
        tm.export(STL / (stem + ".stl"))
        # single object 3MF centered near a 115,115 origin area
        bounds = tm.bounds
        xf = (115.0, 115.0, 0.0)
        write_3mf(OUT3 / (stem + ".3mf"), [(stem, v, f, xf)], {"Title": "GT10-R " + stem, "Application": "GT10-R CSG pipeline", "Description": "1:10 RC touring prototype; print-ready STL mesh in millimetres"})
        records[key] = {
            "file": stem,
            "label": label,
            "quantity": qty,
            "material": material,
            "color": COLORS.get(key, "#888888"),
            "world_bbox_mm": [round(float(x), 3) for x in tm_w.bounds.reshape(-1)],
            "world_volume_mm3": round(float(solid.volume()), 3),
            "world_area_mm2": round(float(solid.surface_area()), 3),
            "world_bodies": len(solid.decompose()),
            "mesh": {
                "vertices": int(len(v)), "triangles": int(len(f)),
                "watertight": bool(tm.is_watertight),
                "winding_consistent": bool(tm.is_winding_consistent),
                "volume_positive": bool(tm.volume > 0),
                "components": int(len(tm.split(only_watertight=False))),
                "euler": int(tm.euler_number),
                "bounds_mm": [[round(float(x), 3) for x in row] for row in tm.bounds],
                "extents_mm": [round(float(x), 3) for x in tm.extents],
                "volume_mm3": round(float(tm.volume), 3),
                "area_mm2": round(float(tm.area), 3),
                "print_height_mm": round(float(tm.extents[2]), 3),
            },
            "stl_sha256": sha256(STL / (stem + ".stl")),
            "stl_bytes": (STL / (stem + ".stl")).stat().st_size,
        }
        print("PART", key, records[key]["mesh"]["bounds_mm"], "vol", records[key]["mesh"]["volume_mm3"], "wt", tm.is_watertight, "comp", len(tm.split(only_watertight=False)), flush=True)

    # ------------------------------------------------------------------
    # Build plates (bed 230 x 230 mm, centered on 115,115; item translation in mm).
    # ------------------------------------------------------------------
    def add_obj(name, key, tx, ty):
        v, f = oriented[key]
        return (name, v, f, (tx, ty, 0.0))

    plates = []
    # Plate 1: main deck alone.
    plates.append(("GT10_Plate_01_Deck_230x230", [
        add_obj("CH01_Main_Deck", "deck", 115.0, 115.0),
    ], {"Material": "PA6-CF / PETG-CF", "Nozzle": "0.4 mm", "Purpose": "Chassis deck with motor saddles and servo shelf"}))
    # Plate 2: front + rear subframes, base down, towers upright.
    vf, ff = oriented["front_subframe"]
    vr, fr = oriented["rear_subframe"]
    # widths after rotation: front extent x=78.5, v=136; same rear. Place separated by 14 mm.
    plates.append(("GT10_Plate_02_Subframes_230x230", [
        add_obj("F01_Front_Subframe", "front_subframe", 70.0, 115.0),
        add_obj("R01_Rear_Subframe", "rear_subframe", 164.0, 115.0),
    ], {"Material": "PA6-CF / PETG-CF", "Nozzle": "0.4 mm", "Purpose": "Suspension pivots, damper towers and differential cradles"}))
    # Plate 3: 8 arms + 4 uprights.
    objs = []
    # arms: four rows of (R,L) or etc. Use two columns x=60 and150; rows y at 45,95,145,195? Heights ~38/37.
    # Overall bed 230; rows centers at 40,85,130,175,205? Let's target 4 rows spanning 4*39+3*8=180 -> centers 40,87,134,181.
    rows = [40.0, 86.0, 133.0, 180.0]
    cols = [65.0, 160.0]
    for r in rows[:2]:
        pass
    arm_plan = [("lower_FR", "SU01A_Lower_Front_R", 56.0, 38.0), ("lower_FL", "SU01A_Lower_Front_L", 143.0, 38.0),
                ("lower_RR", "SU01B_Lower_Rear_R", 56.0, 82.0), ("lower_RL", "SU01B_Lower_Rear_L", 143.0, 82.0),
                ("upper_FR", "SU02A_Upper_Front_R", 65.0, 127.0), ("upper_FL", "SU02A_Upper_Front_L", 155.0, 127.0),
                ("upper_RR", "SU02B_Upper_Rear_R", 65.0, 171.0), ("upper_RL", "SU02B_Upper_Rear_L", 155.0, 171.0)]
    for key, name, tx, ty in arm_plan:
        objs.append(add_obj(name, key, tx, ty))
    # uprights: four small parts at bottom right in a 2x2 grid around x=203? Not enough; arms occupy y up to~190, width x±26 around155 =>181.
    # Put uprights in a column x=207? footprint 30x32 -> x 192..222, y rows maybe 40,80,120,160, width clear from arms col at x=155 ±26 =>181, gap11.
    for i, (key, name) in enumerate((("upright_FR", "SU03_Front_Upright_R"), ("upright_FL", "SU04_Front_Upright_L"), ("upright_RR", "SU05_Rear_Upright_R"), ("upright_RL", "SU06_Rear_Upright_L"))):
        objs.append(add_obj(name, key, 203.0, 35.0 + i * 51.0))
    plates.append(("GT10_Plate_03_Arms_Uprights_230x230", objs, {"Material": "PA6-CF / PETG-CF", "Nozzle": "0.4 mm", "Purpose": "Eight wishbones and four uprights"}))
    # Plate 4: rims (4), bellcrank (1), splice bars (4).
    objs = []
    rim_pos = [(55.0, 55.0), (115.0, 55.0), (55.0, 115.0), (115.0, 115.0)]
    for i, (tx, ty) in enumerate(rim_pos, 1):
        objs.append(add_obj(f"WH01_Rim_{i}", "rim", tx, ty))
    objs.append(add_obj("ST01_Bellcrank", "bellcrank", 175.0, 160.0))
    sp_pos = [(165.0, 40.0), (165.0, 75.0), (205.0, 40.0), (205.0, 75.0)]
    for i, (tx, ty) in enumerate(sp_pos, 1):
        objs.append(add_obj(f"CH02_Splice_Bar_{i}", "splice", tx, ty))
    plates.append(("GT10_Plate_04_Rims_Bellcrank_Splices_230x230", objs, {"Material": "PETG / PA6-CF; rims may use toughened resin", "Nozzle": "0.4 mm", "Purpose": "Four rims, steering bellcrank, four splice bars"}))

    plate_records = []
    for name, objs, meta in plates:
        p = OUT3 / (name + ".3mf")
        write_3mf(p, objs, {"Title": name, "Application": "GT10-R CSG pipeline", **meta})
        # load back and verify
        sc = trimesh.load(p, process=False)
        geoms = list(sc.geometry.values())
        allwt = all(g.is_watertight for g in geoms)
        bounds = sc.bounds
        plate_records.append({"file": p.name, "objects": len(objs), "geometries": len(geoms),
                              "watertight": bool(allwt), "bounds": [[round(float(x), 2) for x in row] for row in bounds],
                              "extents": [round(float(x), 2) for x in sc.extents],
                              "bytes": p.stat().st_size, "sha256": sha256(p),
                              "description": meta.get("Purpose", "")})
        print("PLATE", p.name, "objects", len(objs), "wt", allwt, "bounds", np.round(bounds, 2).tolist(), "bytes", p.stat().st_size, flush=True)
        if bounds[0, 0] < -0.01 or bounds[0, 1] < -0.01 or bounds[1, 0] > 230.01 or bounds[1, 1] > 230.01 or bounds[0, 2] < -0.01:
            print("  WARNING plate exceeds 230x230 build area or below bed", flush=True)

    summary = {
        "schema": "gt10-r-print-mesh-validation/1",
        "generated_utc": "2026-12-31",
        "units": "mm",
        "design": "GT10-R 1:10 printed touring-car prototype",
        "notice": "Watertight mesh validation is not physical print validation. No physical prototype has been printed or driven in this design pass.",
        "print_area_mm": [230.0, 230.0],
        "parts": records,
        "printed_quantities_total": sum(q for _, _, _, q, _ in PRINT_PARTS),
        "unique_print_files": len(records),
        "plates": plate_records,
        "print_orientation": "Flat plates/arms/bellcrank rotated +90deg about X so world +Y becomes build +Z. Subframes similarly base-down with towers upright. Uprights and rims keep world/local +Z as print +Z. Every mesh is footprint-centred with minimum Z=0.",
    }
    (PDOCS / "GT10_mesh_validation.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print("SUMMARY", PDOCS / "GT10_mesh_validation.json", "parts", len(records), "total printed", summary["printed_quantities_total"], flush=True)


if __name__ == "__main__":
    main()
