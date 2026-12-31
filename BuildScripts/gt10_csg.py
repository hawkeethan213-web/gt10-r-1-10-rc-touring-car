"""Small CSG toolkit for the GT10-R prototype using manifold3d."""
from __future__ import annotations
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEPS = ROOT / "_work" / "pydeps"
if str(DEPS) not in sys.path:
    sys.path.insert(0, str(DEPS))

import numpy as np
import manifold3d as M

SOLID = M.Manifold


def box(x0, x1, y0, y1, z0, z1):
    if x1 < x0: x0, x1 = x1, x0
    if y1 < y0: y0, y1 = y1, y0
    if z1 < z0: z0, z1 = z1, z0
    return M.Manifold.cube((x1-x0, y1-y0, z1-z0)).translate((x0, y0, z0))


def _cyl_local(h, r, seg=48, r2=None):
    return M.Manifold.cylinder(float(h), float(r), float(r if r2 is None else r2), quality=seg)


def cyl_x(x0, x1, y, z, r, seg=48, r2=None):
    """Cylinder along world X; x0/x1 are absolute endpoints."""
    if x1 < x0: x0, x1 = x1, x0
    c = _cyl_local(x1-x0, r, seg, r2).rotate((0, 90, 0)).translate((x0, y, z))
    return c


def cyl_y(y0, y1, x, z, r, seg=48, r2=None):
    if y1 < y0: y0, y1 = y1, y0
    # Rotate X by -90 maps local +Z to +Y.
    return _cyl_local(y1-y0, r, seg, r2).rotate((-90, 0, 0)).translate((x, y0, z))


def cyl_z(z0, z1, x, y, r, seg=48, r2=None):
    if z1 < z0: z0, z1 = z1, z0
    return _cyl_local(z1-z0, r, seg, r2).translate((x, y, z0))


def tube_x(x0, x1, y, z, r_out, r_in, seg=48):
    return cyl_x(x0, x1, y, z, r_out, seg) - cyl_x(x0-1, x1+1, y, z, r_in, seg)


def tube_y(y0, y1, x, z, r_out, r_in, seg=48):
    return cyl_y(y0, y1, x, z, r_out, seg) - cyl_y(y0-1, y1+1, x, z, r_in, seg)


def tube_z(z0, z1, x, y, r_out, r_in, seg=48):
    return cyl_z(z0, z1, x, y, r_out, seg) - cyl_z(z0-1, z1+1, x, y, r_in, seg)


def sphere(cx, cy, cz, r, seg=48):
    """Geodesic sphere centred at (cx,cy,cz)."""
    return M.Manifold.sphere(float(r), quality=seg).translate((cx, cy, cz))


def extrude_poly(poly, h):
    pts = [(float(x), float(y)) for x, y in poly]
    area2 = sum(pts[i][0]*pts[(i+1) % len(pts)][1] - pts[(i+1) % len(pts)][0]*pts[i][1] for i in range(len(pts)))
    if area2 < 0:
        pts = pts[::-1]
    return M.Manifold.extrude(M.CrossSection([pts]), float(h))


def prism_xz(poly_xz, y0, y1):
    """Extrude an (X,Z) polygon from y0 to y1."""
    h = y1 - y0
    # local (u,v,w) -> world (x=u, y=-w, z=v); translate y to y1.
    return extrude_poly(poly_xz, h).rotate((90, 0, 0)).translate((0, y1, 0))


def prism_yz(poly_yz, x0, x1):
    """Extrude a (Y,Z) polygon from x0 to x1."""
    h = x1 - x0
    # plane coords (u,v)=(-z,y); after Y90: world x=w, y=v, z=-u.
    return extrude_poly([(-z, y) for y, z in poly_yz], h).rotate((0, 90, 0)).translate((x0, 0, 0))


def prism_xy(poly_xy, z0, z1):
    return extrude_poly(poly_xy, z1-z0).translate((0, 0, z0))


def capsule(p, q, r, n=10):
    """2D capsule polygon around segment p->q with radius r."""
    px, py = p; qx, qy = q
    dx, dy = qx-px, qy-py
    L = math.hypot(dx, dy)
    if L < 1e-9:
        return [(px+r*math.cos(2*math.pi*i/(2*n)), py+r*math.sin(2*math.pi*i/(2*n))) for i in range(2*n)]
    a = math.atan2(dy, dx)
    pts = []
    # p cap wraps around the side away from q; q cap wraps around the far side.
    for i in range(n+1):
        th = a + math.pi/2 + math.pi*i/n
        pts.append((px+r*math.cos(th), py+r*math.sin(th)))
    for i in range(n+1):
        th = a - math.pi/2 + math.pi*i/n
        pts.append((qx+r*math.cos(th), qy+r*math.sin(th)))
    return pts


def fuse_all(parts):
    parts = [p for p in parts if p is not None]
    if not parts:
        return SOLID()
    return SOLID.batch_boolean(parts, M.OpType.Add)


def mesh_of(solid):
    """Return triangle mesh dict/trimesh from a Manifold."""
    mesh = solid.to_mesh()
    v = np.asarray(mesh.vert_properties, dtype=np.float64)[:, :3]
    f = np.asarray(mesh.tri_verts, dtype=np.int64)
    return v, f


def trimesh_of(solid):
    import trimesh
    v, f = mesh_of(solid)
    return trimesh.Trimesh(vertices=v, faces=f, process=True)


def transform_solid(solid, matrix):
    return solid.transform(matrix)
