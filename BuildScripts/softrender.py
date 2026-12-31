"""Small dependency-light z-buffer renderer used for GT10-R preview stills.

Pure NumPy/Pillow software rasterisation of the trimesh scene.  It is intended
for documentation renders only, not photorealistic or physically based output.
"""
from __future__ import annotations
import math, time
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFilter


def norm(v):
    return v / max(1e-12, float(np.linalg.norm(v)))


def camera_basis(eye, target, up=(0.0, 1.0, 0.0)):
    eye = np.asarray(eye, float); target = np.asarray(target, float); up = np.asarray(up, float)
    f = norm(target - eye)
    r = norm(np.cross(f, up))
    u = np.cross(r, f)
    return eye, target, r, u, f


def project(points, eye, r, u, f, width, height, fov_deg):
    d = np.asarray(points, float) - eye
    xc = d @ r; yc = d @ u; zc = d @ f
    fpx = 0.5 * height / math.tan(math.radians(fov_deg) / 2.0)
    sx = width / 2.0 + fpx * xc / np.maximum(zc, 1e-9)
    sy = height / 2.0 - fpx * yc / np.maximum(zc, 1e-9)
    return sx, sy, zc


def make_background(width, height, top=(0.955, 0.965, 0.972), bottom=(0.80, 0.83, 0.86), shadows_px=None, shadow_blur=22):
    t = np.linspace(0.0, 1.0, height)[:, None, None]
    bg = np.array(top)[None, None, :] * (1 - t) + np.array(bottom)[None, None, :] * t
    bg = np.repeat(bg, width, axis=1)
    # subtle radial vignette/light pool around upper centre
    yy, xx = np.mgrid[0:height, 0:width]
    d2 = ((xx - width * 0.52) / (width * 0.65)) ** 2 + ((yy - height * 0.42) / (height * 0.75)) ** 2
    glow = np.clip(1.0 - d2, 0, 1) * 0.035
    bg = bg + glow[:, :, None]
    if shadows_px:
        img = Image.fromarray(np.uint8(np.clip(bg, 0, 1) * 255), "RGB").convert("RGBA")
        layer = Image.new("RGBA", (width, height), (0, 0, 0, 0))
        dr = ImageDraw.Draw(layer)
        for (cx, cy, rx, ry, alpha) in shadows_px:
            dr.ellipse([cx - rx, cy - ry, cx + rx, cy + ry], fill=(20, 24, 30, int(alpha)))
        layer = layer.filter(ImageFilter.GaussianBlur(shadow_blur))
        img.alpha_composite(layer)
        bg = np.asarray(img.convert("RGB"), dtype=np.float64) / 255.0
    return np.clip(bg, 0, 1)


def render_objs(objs, width=1400, height=900, eye=(360, 190, 330), target=(0, 24, 0), fov_deg=28.0,
                light_key=(0.45, 0.8, 0.55), light_fill=(-0.55, 0.35, -0.6), ambient=0.44, diffuse=0.74,
                spec=0.17, shininess=30.0, bg_top=(0.955, 0.965, 0.972), bg_bottom=(0.80, 0.84, 0.88),
                shadows_world=None, shadows_px_extra=None, verbose=True, cull=True, ground_contact=True,
                shadow_blur=20):
    t0 = time.time()
    eye, target, r, u, f = camera_basis(eye, target)
    L1 = norm(np.asarray(light_key, float)); L2 = norm(np.asarray(light_fill, float))
    # contact shadows: world discs projected as screen ellipses using local tangent radii
    shadows_px = []
    if ground_contact:
        if shadows_world is None:
            shadows_world = []
        for (cx, cy, cz, rx, rz, alpha) in shadows_world:
            sx, sy, zc = project([(cx, cy, cz)], eye, r, u, f, width, height, fov_deg)
            # approximate pixel radii from a point moved in world x and z
            px1x, _, _ = project([(cx + rx, cy, cz)], eye, r, u, f, width, height, fov_deg)
            _, px2y, _ = project([(cx, cy, cz + rz)], eye, r, u, f, width, height, fov_deg)
            rx_px = abs(float(px1x[0] - sx[0])); ry_px = abs(float(px2y[0] - sy[0]))
            ry_px = max(ry_px, rx_px * 0.28)
            shadows_px.append((float(sx[0]), float(sy[0]) + ry_px * 0.25, rx_px * 1.18, ry_px * 1.2, alpha))
    if shadows_px_extra:
        shadows_px += list(shadows_px_extra)
    img = make_background(width, height, bg_top, bg_bottom, shadows_px=shadows_px, shadow_blur=shadow_blur)
    zbuf = np.zeros((height, width), dtype=np.float32)  # inverse depth; larger = nearer
    tri_count = 0
    for o in objs:
        mesh = o["mesh"]
        V = np.asarray(mesh.vertices, float)
        F = np.asarray(mesh.faces, int)
        if len(F) == 0:
            continue
        base = np.asarray(o["color"], float)
        # material tweaks
        grp = o.get("group", "")
        spec_o = spec * (0.30 if grp == "tire" else 1.45 if grp in ("wheel", "shock") else 1.0)
        shin_o = 12.0 if grp == "tire" else shininess
        sx, sy, zc = project(V, eye, r, u, f, width, height, fov_deg)
        # world normals
        p0 = V[F[:, 0]]; p1 = V[F[:, 1]]; p2 = V[F[:, 2]]
        nrm = np.cross(p1 - p0, p2 - p0)
        nn = np.linalg.norm(nrm, axis=1)
        cents = (p0 + p1 + p2) / 3.0
        view = eye[None, :] - cents
        facing = np.einsum("ij,ij->i", nrm, view)
        valid_faces = (nn > 1e-11)
        if cull:
            valid_faces &= (facing > 0)
        normals = nrm / np.maximum(nn, 1e-12)[:, None]
        for fi in np.nonzero(valid_faces)[0]:
            a, b, c = F[fi]
            z0, z1, z2 = zc[a], zc[b], zc[c]
            if z0 <= 1.0 or z1 <= 1.0 or z2 <= 1.0:
                continue
            x0, y0 = sx[a], sy[a]; x1, y1 = sx[b], sy[b]; x2, y2 = sx[c], sy[c]
            minx = int(math.floor(min(x0, x1, x2))); maxx = int(math.ceil(max(x0, x1, x2)))
            miny = int(math.floor(min(y0, y1, y2))); maxy = int(math.ceil(max(y0, y1, y2)))
            if maxx < 0 or minx >= width or maxy < 0 or miny >= height:
                continue
            minx = max(0, minx); maxx = min(width - 1, maxx); miny = max(0, miny); maxy = min(height - 1, maxy)
            den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
            if abs(den) < 1e-9:
                continue
            xs = np.arange(minx, maxx + 1, dtype=np.float32) + 0.5
            ys = np.arange(miny, maxy + 1, dtype=np.float32) + 0.5
            X, Y = np.meshgrid(xs, ys)
            w0 = ((y1 - y2) * (X - x2) + (x2 - x1) * (Y - y2)) / den
            w1 = ((y2 - y0) * (X - x2) + (x0 - x2) * (Y - y2)) / den
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -1e-5) & (w1 >= -1e-5) & (w2 >= -1e-5)
            if not inside.any():
                continue
            invz = w0 / z0 + w1 / z1 + w2 / z2
            region = zbuf[miny:maxy + 1, minx:maxx + 1]
            mask = inside & (invz > region + 1e-9)
            if not mask.any():
                continue
            n = normals[fi]
            view_dir = norm(view[fi])
            d1 = max(0.0, float(n @ L1)); d2 = max(0.0, float(n @ L2))
            h1 = norm(L1 + view_dir)
            specular = (max(0.0, float(n @ h1)) ** shin_o) * spec_o
            # slight fresnel-like rim and hemisphere fill
            lighting = ambient + diffuse * (0.78 * d1 + 0.22 * d2)
            col = np.clip(base * lighting + specular * (0.7 + 0.3 * base), 0, 1)
            region[mask] = invz[mask]
            img[miny:maxy + 1, minx:maxx + 1][mask] = col
            tri_count += 1
    if verbose:
        print(f"RENDER {width}x{height} tris={tri_count} time={time.time()-t0:.1f}s", flush=True)
    return np.uint8(np.clip(img, 0, 1) * 255 + 0.5)


def render_still(filename, **kwargs):
    arr = render_objs(**kwargs)
    Image.fromarray(arr, "RGB").save(filename)
    return filename
