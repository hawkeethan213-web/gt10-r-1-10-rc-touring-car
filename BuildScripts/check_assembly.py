"""Check the shipped meshes, not just the nominal CSG dimensions."""
import argparse
import json
from collections import Counter
from itertools import combinations
from pathlib import Path
import numpy as np
import trimesh
from gt10_csg import M, SOLID, cyl_x, cyl_z
from gt10_spec import XF, XR, HUB_X_OFFSET, WHEEL_Y, LOWER_INNER, UPPER_INNER, PRINT_PARTS
from gt10_export import PROJECT, oriented_mesh, sha256


def require(test, detail):
    if not test:
        raise ValueError(detail)


def solid(mesh):
    obj = SOLID(M.Mesh(mesh.vertices.astype('float32'), mesh.faces.astype('uint32')))
    require(obj.status() == M.Error.NoError and obj.volume() > 0, 'invalid manifold')
    return obj


def overlap(a, b):
    result = a ^ b
    require(result.status() == M.Error.NoError, 'intersection failed')
    return round(abs(result.volume()), 6)


def check_mesh(m, label):
    require(m.is_volume and len(m.split(only_watertight=False)) == 1, label)


def geometry_id(m):
    # Compare triangles independent of face ordering and vertex indices.
    pts = np.rint(m.triangles * 1e5).astype(np.int64)
    return tuple(sorted(tuple(sorted(map(tuple, t))) for t in pts))


def read_delivery(root):
    report = json.loads((root/'Docs/GT10_mesh_validation.json').read_text(encoding='utf8'))
    parts = {}
    expected = Counter()
    for key, stem, _, qty, _ in PRINT_PARTS:
        stl = root/'STL'/(stem+'.stl')
        require(sha256(stl) == report['parts'][key]['stl_sha256'], stem+' checksum')
        world = trimesh.load_mesh(root/'Source/CAD_world'/(stem+'_world.stl'))
        check_mesh(world, stem+' world')
        parts[key] = solid(world)
        print_mesh = trimesh.load_mesh(stl)
        check_mesh(print_mesh, stem+' STL')
        v, f = oriented_mesh(key, (world.vertices, world.faces))
        scene = trimesh.load(root/'3MF'/(stem+'.3mf'), process=False)
        require(len(scene.geometry) == 1 and len(scene.graph.nodes_geometry) == 1, stem)
        m = next(iter(scene.geometry.values()))
        check_mesh(m, stem+' 3MF')
        require(abs(scene.bounds[0,2]) < 1e-5 and np.all(scene.bounds[0,:2]>=0) and np.all(scene.bounds[1,:2]<=230), stem+' bed')
        for ref in (print_mesh,trimesh.Trimesh(v, f, process=False)):
            require(len(m.faces)==len(ref.faces) and np.allclose(m.bounds,ref.bounds,atol=0.0001,rtol=0) and abs(m.volume-ref.volume)<0.1, stem+' mismatch')
        expected[geometry_id(m)] += qty
    found = Counter()
    gaps = []
    counts = []
    for plate in report['plates']:
        path = root/'3MF'/plate['file']
        require(sha256(path)==plate['sha256'], path.name)
        sc = trimesh.load(path,process=False)
        bounds = []
        for node in sc.graph.nodes_geometry:
            xf, geom = sc.graph[node]
            require(np.allclose(xf[:3,:3],np.eye(3)), node+' transform')
            m = sc.geometry[geom]
            check_mesh(m, node)
            found[geometry_id(m)] += 1
            lo, hi = m.bounds + xf[:3,3]
            require(abs(lo[2])<1e-5 and min(lo[:2])>=0 and max(hi[:2])<=230, node+' placement')
            bounds.append((lo[:2],hi[:2]))
        counts.append(len(bounds))
        for (a,b),(c,d) in combinations(bounds,2):
            gaps.append(float(np.linalg.norm(np.maximum(0,np.maximum(a-d,c-b)))))
    require(found == expected and counts==[1,2,12,9] and min(gaps)>=5, 'plate contents or spacing')
    return parts, {'single_3mf':len(parts),'plate_counts':counts,'min_xy_bbox_gap_mm':round(min(gaps),4),'stl_pairs':len(parts)}


def measure(parts, rim_origin=81):
    pins, bearings, issues = {}, {}, {}
    for axle, ax, frame in [('F', XF, 'front_subframe'), ('R', XR, 'rear_subframe')]:
        for side, sign in [('R',1),('L',-1)]:
            corner = axle+side
            hub = parts['upright_'+corner]
            bearing = cyl_z(61*sign,78*sign,ax+HUB_X_OFFSET,WHEEL_Y,4.99,64)
            bearings[corner] = overlap(hub,bearing)
            rim = parts['rim'].translate((ax+HUB_X_OFFSET,WHEEL_Y,rim_origin))
            if sign<0:
                rim = rim.mirror((0,0,1))
            for name, (y,z) in [('lower',LOWER_INNER),('upper',UPPER_INNER)]:
                key = name+'_'+corner
                arm = parts[key]
                pin = cyl_x(ax-39,ax+39,y,sign*z,1.5,64)
                pins[key] = {'arm':overlap(arm,pin),'frame':overlap(parts[frame],pin)}
                issues[key] = {'upright':overlap(arm,hub),'rim':overlap(arm,rim)}
    return {'pin_mm3':pins,'hub_mm3':bearings,'static_intersections_mm3':issues}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--baseline', type=Path, help='old delivery folder containing Source/CAD_world')
    args = parser.parse_args()
    parts, files = read_delivery(PROJECT)
    result = measure(parts)
    require(all(v==0 for row in result['pin_mm3'].values() for v in row.values()),'pin path obstructed')
    require(not any(result['hub_mm3'].values()),'hub path obstructed')
    report = {'gauges':'64-sided inscribed cylinders: pin OD3 L78; bearing OD9.98 L17. Intersection volume rounded to 1e-6 mm3. Static only.', 'delivery':files, 'current':result}
    if args.baseline:
        old = {k:solid(trimesh.load_mesh(args.baseline/'Source/CAD_world'/(s+'_world.stl'))) for k,s,*_ in PRINT_PARTS}
        report['baseline'] = measure(old,74)
    report['assembly_blocked'] = any(v>0 for row in result['static_intersections_mm3'].values() for v in row.values())
    require(not report['assembly_blocked'], 'wheel end collision')
    print(json.dumps(report,ensure_ascii=False))
    (PROJECT/'Docs/GT10_assembly.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf8')


if __name__ == '__main__':
    main()
