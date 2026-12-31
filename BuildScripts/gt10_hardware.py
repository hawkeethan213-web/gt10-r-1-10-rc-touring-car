"""Reference hardware, running gear and electronics envelopes for the GT10-R roller.

These are *reference geometry* for fit checks and renders, not manufacturing
drawings for purchased parts.  The tyres, wheels' printed rims, dampers, motor,
gears, differential, dogbones, bearings, servo, ESC, battery and fasteners are
modelled as representative envelopes to the nominal dimensions in gt10_spec.
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEPS = ROOT / "_work" / "pydeps"
if str(DEPS) not in sys.path:
    sys.path.insert(0, str(DEPS))
import numpy as np
import trimesh
from trimesh.creation import icosphere
from gt10_csg import *
from gt10_spec import *

PROJECT = ROOT / "GT10-R_1-10_RC_Touring_Car"


def rgb(hexstr):
    h = hexstr.lstrip("#")
    return tuple(int(h[i:i+2], 16) / 255.0 for i in (0, 2, 4))


def T_of(solid):
    return trimesh_of(solid)


def cyl_between(p0, p1, r, seg=28):
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float)
    vec = p1 - p0
    length = float(np.linalg.norm(vec))
    m = trimesh.creation.cylinder(radius=r, height=length, sections=seg)
    m.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], vec / length))
    m.apply_translation((p0 + p1) / 2.0)
    return m


def ball(c, r, sub=2):
    m = icosphere(subdivisions=sub, radius=r)
    m.apply_translation(c)
    return m


def torus_x(c, R, r, major=48, minor=12):
    m = trimesh.creation.torus(R, r, major_segments=major, minor_segments=minor)
    # trimesh torus lies in XY plane, axis Z -> rotate axis to X
    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2, [0, 1, 0]))
    m.apply_translation(c)
    return m


def tube_path(points, radius, sections=10):
    pts = np.asarray(points, float)
    n = len(pts)
    tang = np.zeros_like(pts)
    tang[1:-1] = pts[2:] - pts[:-2]
    tang[0] = pts[1] - pts[0]
    tang[-1] = pts[-1] - pts[-2]
    tang /= np.linalg.norm(tang, axis=1)[:, None]
    ref = np.array([0.0, 0.0, 1.0])
    if abs(np.dot(tang[0], ref)) > 0.9:
        ref = np.array([0.0, 1.0, 0.0])
    u = np.cross(tang[0], ref); u /= np.linalg.norm(u)
    v = np.cross(tang[0], u)
    verts = []
    for i in range(n):
        if i > 0:
            # parallel transport
            u = u - tang[i] * np.dot(u, tang[i])
            u /= np.linalg.norm(u)
            v = np.cross(tang[i], u)
        for k in range(sections):
            a = 2 * math.pi * k / sections
            verts.append(pts[i] + radius * (math.cos(a) * u + math.sin(a) * v))
    faces = []
    for i in range(n - 1):
        for k in range(sections):
            a = i * sections + k
            b = i * sections + (k + 1) % sections
            c = (i + 1) * sections + (k + 1) % sections
            d = (i + 1) * sections + k
            faces.append((a, b, c)); faces.append((a, c, d))
    # caps
    c0 = len(verts); verts.append(pts[0])
    c1 = len(verts); verts.append(pts[-1])
    for k in range(sections):
        faces.append((c0, (k + 1) % sections, k))
        faces.append((c1, (n - 1) * sections + k, (n - 1) * sections + (k + 1) % sections))
    m = trimesh.Trimesh(vertices=np.asarray(verts), faces=np.asarray(faces), process=True)
    if m.volume < 0:
        m.invert()
    return m


def gear_solid(center, r_pitch, teeth, module, width, x0):
    """Spur gear in the YZ plane extruded along world X from x0 to x0+width."""
    cy, cz = center
    rt = r_pitch + 1.0 * module
    rr = r_pitch - 1.25 * module
    poly = []
    for k in range(teeth):
        a0 = 2 * math.pi * k / teeth
        # trapezoid tooth: root, flank up, tip, flank down
        for frac, rad in ((0.00, rr), (0.18, rr), (0.30, rt), (0.55, rt), (0.67, rr)):
            a = a0 + frac * 2 * math.pi / teeth
            poly.append((cy + rad * math.cos(a), cz + rad * math.sin(a)))
    return prism_yz(poly, x0, x0 + width)


def build_hardware():
    objs = []

    def add(name, mesh, color, group, material, note=""):
        if isinstance(mesh, SOLID):
            mesh = T_of(mesh)
        objs.append(dict(name=name, mesh=mesh, color=rgb(color), color_hex=color, group=group, material=material, note=note))

    # ---------------- Tyres (four, 64 mm OD, 26 mm wide) ----------------
    profile = [
        (22.8, -10.5), (25.0, -12.5), (29.0, -13.0), (31.2, -11.5), (32.0, -8.5),
        (32.0, -3.8), (31.2, -3.4), (31.2, -3.0), (32.0, -2.6),
        (32.0, -0.6), (31.2, -0.2), (31.2, 0.2), (32.0, 0.6),
        (32.0, 2.6), (31.2, 3.0), (31.2, 3.4), (32.0, 3.8),
        (32.0, 8.5), (31.2, 11.5), (29.0, 13.0), (25.0, 12.5), (22.8, 10.5),
        (22.8, 8.5), (26.0, 8.2), (29.2, 7.2), (30.4, 4.5), (30.4, -4.5),
        (29.2, -7.2), (26.0, -8.2), (22.8, -8.5),
    ]
    tire = M.Manifold.revolve(M.CrossSection([profile]), 96)
    tv, tf = mesh_of(tire)
    tire_mesh = trimesh.Trimesh(vertices=tv, faces=tf, process=True)
    for ax in AXLES:
        for s in (1, -1):
            m = tire_mesh.copy(); m.apply_translation((ax, WHEEL_Y, s * WHEEL_Z))
            add(f"Tyre_{'F' if ax>0 else 'R'}{'R' if s>0 else 'L'}", m, "#18191b", "tire", "Rubber tyre 1:10 touring (64 mm OD, 26 mm wide)", "purchased")

    # ---------------- Wheel shafts, bearings, hexes, M4 screws ----------------
    for ax in AXLES:
        for s in (1, -1):
            tag = f"{'F' if ax>0 else 'R'}{'R' if s>0 else 'L'}"
            z0 = s * 60.0
            # dogbone-side stub r2.0 from |z|60 to 77.2
            add(f"Wheel_Axle_{tag}", cyl_between((ax, 32.0, s * 60.0), (ax, 32.0, s * 77.2), 2.0, 28), COLORS["steel"], "wheel", "Steel wheel axle stub 4 mm", "reference hardware")
            for zc in (65.0, 72.0):
                add(f"Wheel_Bearing_{tag}_{int(zc)}", tube_z(s * zc - 2.0, s * zc + 2.0, ax, 32.0, 5.0, 2.05, 32), COLORS["bearing"], "wheel", "Ball bearing 10 x 4 x 4 mm (sealed)", "purchased")
            # 12 mm hex adapter: across flats 12 -> circumradius 6.928; the printed
            # rim pocket is 12.2 mm across flats (0.2 mm diametral running clearance).
            add(f"Hex_12mm_{tag}", cyl_z(s * 77.25 if s > 0 else -84.15, 84.15 if s > 0 else -77.25, ax, 32.0, 6.9282, 24), COLORS["steel"], "wheel", "12 mm hex adapter", "purchased")
            # M4 wheel screw shank and pan head (from outside)
            if s > 0:
                add(f"Wheel_Screw_{tag}", cyl_z(84.0, 95.2, ax, 32.0, 2.0, 24), COLORS["steel"], "wheel", "M4 x 12 wheel screw / axle cap", "purchased")
                add(f"Wheel_ScrewHead_{tag}", cyl_z(95.2, 97.2, ax, 32.0, 3.4, 24), COLORS["steel"], "wheel", "M4 wheel screw pan head", "purchased")
            else:
                add(f"Wheel_Screw_{tag}", cyl_z(-95.2, -84.0, ax, 32.0, 2.0, 24), COLORS["steel"], "wheel", "M4 x 12 wheel screw / axle cap", "purchased")
                add(f"Wheel_ScrewHead_{tag}", cyl_z(-97.2, -95.2, ax, 32.0, 3.4, 24), COLORS["steel"], "wheel", "M4 wheel screw pan head", "purchased")

    # ---------------- Drive train: central shaft, spur, pinion, diffs ----------------
    add("Central_Driveshaft", cyl_x(-119.0, 119.0, 32.0, 0.0, 2.5, 24), COLORS["steel"], "drivetrain", "Steel central driveshaft 5 mm", "reference hardware")
    # input pinion at front and rear ends of the driveshaft, schematic bevel
    for ax in AXLES:
        sg = 1 if ax > 0 else -1
        if sg > 0:
            add("Bevel_Input_Front", T_of(cyl_x(109.0, 119.0, 32.0, 0.0, 3.4, 28, 6.0)), COLORS["spur"], "drivetrain", "Input bevel pinion (schematic)", "reference geometry")
        else:
            add("Bevel_Input_Rear", T_of(cyl_x(-119.0, -109.0, 32.0, 0.0, 6.0, 28, 3.4)), COLORS["spur"], "drivetrain", "Input bevel pinion (schematic)", "reference geometry")
    # motor can r18 x -48..2 at Y32 Z28
    add("Motor_3650_Can", T_of(cyl_x(-48.0, 2.0, 32.0, 28.0, 18.0, 40)), COLORS["motor"], "motor", "3650 / 540-class brushless motor (approx. 36 x 50 mm)", "purchased envelope")
    add("Motor_RearRing", T_of(cyl_x(-49.5, -46.0, 32.0, 28.0, 18.5, 40)), COLORS["steel"], "motor", "Motor endbell ring", "reference")
    add("Motor_FrontRing", T_of(cyl_x(0.0, 3.6, 32.0, 28.0, 18.3, 40)), COLORS["steel"], "motor", "Motor front endbell", "reference")
    add("Motor_LabelBand", T_of(cyl_x(-28.0, -10.0, 32.0, 28.0, 18.12, 40)), "#8e3b2f", "motor", "Motor label band (visual only)", "visual")
    add("Motor_Shaft", T_of(cyl_x(2.0, 15.0, 32.0, 28.0, 2.5, 28)), COLORS["steel"], "motor", "5 mm motor shaft", "purchased")
    # pinion and spur at x=10 plane; pinion 20T pitch r8 module 0.8
    add("Pinion_20T", T_of(gear_solid((32.0, 28.0), 8.0, 20, 0.8, 5.0, 7.5)), COLORS["pinion"], "drivetrain", "20T module 0.8 pinion, 5 mm bore", "purchased envelope")
    add("Pinion_Hub", T_of(cyl_x(6.0, 14.0, 32.0, 28.0, 3.8, 28)), COLORS["pinion"], "drivetrain", "Pinion hub / grub screw boss", "reference")
    add("Spur_50T", T_of(gear_solid((32.0, 0.0), 20.0, 50, 0.8, 5.0, 7.5)), COLORS["spur"], "drivetrain", "50T module 0.8 spur gear", "purchased envelope")
    add("Spur_Hub", T_of(cyl_x(6.0, 14.0, 32.0, 0.0, 4.8, 28)), COLORS["steel"], "drivetrain", "Spur gear hub / shaft collar", "reference")
    # shaft bearing sleeves at subframe posts x=96.5 and -96.5
    for xc in (96.5, -96.5):
        add(f"Shaft_Bearing_{xc:+.1f}", tube_x(xc - 4.0, xc + 4.0, 32.0, 0.0, 5.0, 2.55, 32), COLORS["bearing"], "drivetrain", "5 mm shaft support bearing / bushing", "reference")
    # differentials at both ends
    for ax in AXLES:
        tag = "F" if ax > 0 else "R"
        add(f"Diff_Housing_{tag}", T_of(cyl_z(-16.0, 16.0, ax, 32.0, 17.5, 48)), COLORS["diff"], "drivetrain", "Gear differential housing approx. dia 35 x 32 mm", "purchased envelope")
        add(f"Diff_Cover_{tag}_L", T_of(cyl_z(-17.2, -16.0, ax, 32.0, 17.0, 48)), "#596066", "drivetrain", "Differential end cover", "reference")
        add(f"Diff_Cover_{tag}_R", T_of(cyl_z(16.0, 17.2, ax, 32.0, 17.0, 48)), "#596066", "drivetrain", "Differential end cover", "reference")
        # ring gear on housing, world x=ax plane -> gear in XY plane (Z axis)
        rt, rr = 20.5 + 0.0, 15.5
        poly = []
        for k in range(40):
            a0 = 2 * math.pi * k / 40
            for frac, rad in ((0.0, rr), (0.16, rr), (0.30, 20.5), (0.56, 20.5), (0.70, rr)):
                a = a0 + frac * 2 * math.pi / 40
                poly.append((ax + rad * math.cos(a), 32.0 + rad * math.sin(a)))
        add(f"Diff_RingGear_{tag}", T_of(prism_xy(poly, -6.0, -1.0)), COLORS["spur"], "drivetrain", "Differential ring gear 40T schematic", "reference geometry")
        # output shafts + outdrive cups on both sides
        for s in (1, -1):
            add(f"Diff_Outdrive_{tag}_{s:+d}", T_of(cyl_z(16.0, 27.5, ax, 32.0, 4.9, 24)), COLORS["steel"], "drivetrain", "Differential outdrive shaft 9.8 mm", "reference")
            add(f"Diff_OutdriveCup_{tag}_{s:+d}", T_of(cyl_z(s * 25.5 - (2.5 if s < 0 else 0), s * 25.5 + (2.5 if s > 0 else 0), ax, 32.0, 7.2, 32)), "#33383d", "drivetrain", "Outdrive cup (dogbone socket)", "reference")
        # hanger bearings at z=+-23.5, OD 15 fits printed r7.55 seat
        for s in (1, -1):
            add(f"Diff_Bearing_{tag}_{s:+d}", tube_z(s * 23.5 - 2.0, s * 23.5 + 2.0, ax, 32.0, 7.5, 4.95, 32), COLORS["bearing"], "drivetrain", "Differential support bearing OD 15 mm", "purchased")

    # ---------------- Dogbones, wheel axles continuation ----------------
    for ax in AXLES:
        for s in (1, -1):
            tag = f"{'F' if ax>0 else 'R'}{'R' if s>0 else 'L'}"
            zin = s * 28.0; zout = s * 60.0
            add(f"Dogbone_{tag}", cyl_between((ax, 32.0, zin), (ax, 32.0, zout), 1.4, 20), COLORS["steel"], "drivetrain", "Steel dogbone 2.8 mm shaft", "reference hardware")
            add(f"Dogbone_InnerBall_{tag}", ball((ax, 32.0, zin), 2.4, 2), COLORS["steel"], "drivetrain", "Dogbone ball 4.8 mm", "reference")
            add(f"Dogbone_OuterBall_{tag}", ball((ax, 32.0, zout), 2.4, 2), COLORS["steel"], "drivetrain", "Dogbone ball 4.8 mm", "reference")
            # blue rubber boot at both ends (visual)
            add(f"Dogbone_BootInner_{tag}", tube_path([(ax, 32.0, s * 27.0), (ax, 32.0, s * 31.0)], 2.9, 10), "#1d3f78", "drivetrain", "Dogbone dust boot (visual)", "visual")
            add(f"Dogbone_BootOuter_{tag}", tube_path([(ax, 32.0, s * 58.0), (ax, 32.0, s * 61.0)], 2.9, 10), "#1d3f78", "drivetrain", "Dogbone dust boot (visual)", "visual")

    # ---------------- Suspension pivot hardware ----------------
    for ax in AXLES:
        tag = "F" if ax > 0 else "R"
        for s in (1, -1):
            side = "R" if s > 0 else "L"
            # inner pivots: axis X, from ax-36 to ax+36; r1.5 steel pin with M3 look
            for y, z, nm in ((20.0, s * 48.0, "Lower"), (42.0, s * 43.0, "Upper")):
                add(f"Pivot_Pin_{tag}_{nm}_{side}", cyl_x(ax - 36.0, ax + 36.0, y, z, 1.5, 20), COLORS["steel"], "suspension_hardware", "M3 x 70 pivot pin / cut screw + locknut", "purchased/reference")
                add(f"Pivot_Head_{tag}_{nm}_{side}_R", cyl_x(ax + 35.0, ax + 37.0, y, z, 2.7, 16), "#737b84", "suspension_hardware", "M3 socket cap head bearing on subframe outer post", "reference")
                add(f"Pivot_Nut_{tag}_{nm}_{side}_L", cyl_x(ax - 37.0, ax - 35.0, y, z, 2.75, 16), "#9ba3aa", "suspension_hardware", "M3 nylon-insert locknut bearing on subframe outer post", "reference")
    # Rear outer hinge: a plain 3 mm steel pin on the X axis.  The arm boss
    # (x=-9..+1) and upright lug (x=+1.2..+8) float on it with 0.2 mm radial
    # clearance; shaft collars retain the pin axially without clamping the joint.
    for ax in (XR,):
        for s in (1, -1):
            side = "R" if s > 0 else "L"
            for y, z, nm in ((20.0, s * 74.0, "Lower"), (42.0, s * 69.0, "Upper")):
                add(f"Rear_Hinge_Pin_{nm}_{side}", cyl_x(ax - 10.5, ax + 9.0, y, z, 1.5, 20), COLORS["steel"], "suspension_hardware", "Ø3 x 20 mm steel hinge pin, rear outboard joint", "purchased/reference")
                add(f"Rear_Hinge_CollarIn_{nm}_{side}", tube_x(ax - 12.7, ax - 10.5, y, z, 2.7, 1.5, 20), "#737b84", "suspension_hardware", "3 mm bore shaft collar with set screw (inboard)", "purchased/reference")
                add(f"Rear_Hinge_CollarOut_{nm}_{side}", tube_x(ax + 9.0, ax + 11.2, y, z, 2.7, 1.5, 20), "#737b84", "suspension_hardware", "3 mm bore shaft collar with set screw (outboard)", "purchased/reference")

    # ---------------- Coilover dampers (four) ----------------
    for ax in AXLES:
        tag = "F" if ax > 0 else "R"
        for s in (1, -1):
            side = "R" if s > 0 else "L"
            # world lower/upper eye centres; arm/tower bosses are along X at those X/Y/Z
            H = np.array([ax + SHOCK_LOWER[0], SHOCK_LOWER[1], s * SHOCK_LOWER[2]])
            U = np.array([ax + SHOCK_TOP[0], SHOCK_TOP[1], s * SHOCK_TOP[2]])
            d = U - H; L = np.linalg.norm(d); u = d / L
            # bottom eye and top eye: cylinders along X, radius 2.6, width 5.2
            for nm, C in (("Lower", H), ("Upper", U)):
                add(f"Shock_Eye_{tag}_{side}_{nm}", cyl_x(C[0] - 2.6, C[0] + 2.6, C[1], C[2], 2.8, 28), "#30353b", "shock", "Damper eyelet 5.6 mm OD", "reference hardware")
            # damper body from 5% to 58% of length, rod 58..95%
            p0 = H + u * (0.07 * L); p1 = H + u * (0.60 * L)
            add(f"Shock_Body_{tag}_{side}", cyl_between(p0, p1, 4.2, 28), "#2c3035", "shock", "Anodised damper body approx. 8.5 mm OD", "reference envelope")
            add(f"Shock_Spring_{tag}_{side}", _spring_path(H, U, r_coil=5.8, wire=0.75, turns=8.0), COLORS["shock"], "shock", "Coil spring, yellow (visual reference)", "reference envelope")
            for nm, frac in (("LowerSeat", 0.135), ("UpperSeat", 0.585)):
                C = H + u * (frac * L)
                add(f"Shock_Seat_{tag}_{side}_{nm}", cyl_between(C - u * 0.8, C + u * 0.8, 6.9, 32), "#d23c2e", "shock", "Spring seat / preload ring", "reference")
            # shaft rod from 60% to 93%
            add(f"Shock_Rod_{tag}_{side}", cyl_between(H + u * (0.60 * L), H + u * (0.982 * L), 1.6, 24), COLORS["steel"], "shock", "Polished damper shaft 3.2 mm", "reference")
            # spring perches etc use axis between eye centers
            # The shock eyes sit just outboard of the printed boss/tower face,
            # with a 0.2 mm axial gap.  The bolt passes through boss + eye and
            # clamps the eye's outer race to the arm/tower (the eye ball/eyelet
            # itself pivots in the usual way).
            for nm, C, start, length_desc in (("Lower", H, ax + 6.0, "M3 x 20"), ("Upper", U, ax + 23.5, "M3 x 16")):
                add(f"Shock_Bolt_{tag}_{side}_{nm}", cyl_x(start, C[0] + 4.2, C[1], C[2], 1.5, 20), COLORS["steel"], "suspension_hardware", f"{length_desc} shock mounting bolt (boss + eye stack)", "purchased/reference")
                add(f"Shock_BoltHead_{tag}_{side}_{nm}", cyl_x(start - 1.6, start, C[1], C[2], 2.7, 16), "#737b84", "suspension_hardware", "M3 socket cap head", "reference")
                add(f"Shock_BoltNut_{tag}_{side}_{nm}", cyl_x(C[0] + 2.6, C[0] + 4.4, C[1], C[2], 2.75, 16), "#9ba3aa", "suspension_hardware", "M3 nylon locknut outboard of shock eye", "reference")
    # ---------------- Steering: bellcrank pivot, ball studs, servo, horn, links ----------------
    # Bellcrank pivot: smooth Ø3 pin retained in the fixed subframe post; the
    # bellcrank runs on the pin and is retained by a shaft collar above it.
    add("Bellcrank_Pivot_Pin", cyl_y(3.0, 24.2, 106.0, 0.0, 1.5, 20), COLORS["steel"], "steering", "Ø3 x 22 mm steel bellcrank pivot pin, threadlocked in subframe post", "purchased/reference")
    add("Bellcrank_Pivot_Head", cyl_y(1.5, 3.2, 106.0, 0.0, 2.7, 20), "#737b84", "steering", "Pin head under subframe base", "reference")
    add("Bellcrank_Pivot_Collar", tube_y(23.8, 26.0, 106.0, 0.0, 2.7, 1.5, 20), "#737b84", "steering", "3 mm bore shaft collar above bellcrank (free play, not clamped)", "purchased/reference")
    # Ball studs at T+,T-,P are mounted from below: ball centre y=15.7,
    # 0.3 mm below the bellcrank bottom face (Y=18.5), shank up through plate.
    for nm, X, Z in (("T_R", BELL_T[0][0], BELL_T[0][1]), ("T_L", BELL_T[1][0], BELL_T[1][1]),
                     ("P", BELL_P[0], BELL_P[1])):
        add(f"BallStud_{nm}", ball((X, BALL_PLANE_Y, Z), 2.5, 2), COLORS["steel"], "steering", "M3 ball stud, 5 mm ball", "purchased/reference")
        add(f"BallStud_Shank_{nm}", cyl_y(BALL_PLANE_Y, 25.6, X, Z, 1.5, 18), COLORS["steel"], "steering", "Ball stud threaded shank through bellcrank", "reference")
        add(f"BallStud_Nut_{nm}", cyl_y(23.6, 25.6, X, Z, 2.7, 16), "#9ba3aa", "steering", "M3 locknut on top of bellcrank", "reference")
    # servo horn / servo output
    Hx, Hy, Hz = HORN_BALL
    # Horn is below the raised, inverted servo body: plate y19.6..21.2; ball
    # centre is below it at y16.9, clear of the deck and the body.
    add("Servo_Horn", T_of(prism_xz(capsule((SERVO_X, SERVO_Z), (Hx, Hz), 2.2), 19.6, 21.2)), "#273f66", "steering", "Servo horn pointing laterally to the neutral ball at 7.5 mm radius", "reference")
    add("Servo_Horn_Hub", T_of(cyl_y(19.2, 24.0, SERVO_X, SERVO_Z, 3.6, 28)), "#3f5f8a", "steering", "Servo horn hub / output spline", "reference")
    add("Servo_Horn_Ball", ball((Hx, Hy, Hz), 2.5, 2), COLORS["steel"], "steering", "M3 ball stud at servo horn", "purchased/reference")
    add("Servo_Horn_BallShank", cyl_y(Hy, 22.3, Hx, Hz, 1.5, 18), COLORS["steel"], "steering", "Horn ball stud shank through horn", "reference")
    add("Servo_Horn_BallNut", cyl_y(21.2, 22.9, Hx, Hz, 2.7, 16), "#9ba3aa", "steering", "M3 locknut on horn ball stud, clear below servo body", "reference")
    # Servo body is raised on four 6 mm standoffs so the inverted output/horn
    # and its ball stud have clearance over the deck; ears sit at body bottom.
    add("Servo_Body", T_of(box(35.0, 75.0, 24.0, 64.0, -48.0, -28.0)), COLORS["servo"], "electronics", "Standard servo approx. 40 x 20 x 40 mm, inverted on 6 mm standoffs", "purchased envelope")
    for i, x0 in enumerate((27.0, 75.0)):
        xs = 30.0 if i == 0 else 80.0
        add(f"Servo_MountEar_{i}", T_of(box(x0, x0 + 8.0, 24.0, 26.4, -41.0, -35.0)), COLORS["servo"], "electronics", "Servo mounting ear (inverted)", "reference envelope")
        add(f"Servo_Standoff_{i}", T_of(tube_y(18.0, 24.0, xs, -38.0, 4.2, 1.65, 28)), "#737b83", "electronics", "6 mm servo standoff / spacer, M3 clearance", "purchased/reference")
        add(f"Servo_MountScrew_{i}", T_of(cyl_y(13.5, 28.2, xs, -38.0, 1.5, 18)), COLORS["steel"], "steering", "M3 x 25 servo mounting screw + locknut", "purchased/reference")
        add(f"Servo_MountNut_{i}", T_of(cyl_y(13.2, 15.0, xs, -38.0, 2.7, 16)), "#9ba3aa", "steering", "M3 locknut under servo shelf", "reference")
        add(f"Servo_MountHead_{i}", T_of(cyl_y(26.4, 28.0, xs, -38.0, 2.7, 16)), "#737b84", "steering", "M3 socket head on servo ear", "reference")
    # servo top cap detail
    add("Servo_TopCap", T_of(cyl_y(64.0, 65.5, 48.0, -38.0, 8.0, 32)), "#1c2f4a", "electronics", "Servo top-case screw cap", "reference")
    # ESC, receiver, battery
    add("ESC_Body", T_of(box(ESC[0][0], ESC[0][1], ESC[1][0], ESC[1][1], ESC[2][0], ESC[2][1])), COLORS["esc"], "electronics", "1:10 brushless ESC approx. 42 x 29 x 32 mm", "purchased envelope")
    add("ESC_Heatsink", T_of(box(17.0, 57.0, 41.5, 42.1, 22.0, 50.0)), "#737b83", "electronics", "ESC heatsink plate", "reference")
    add("Receiver_Body", T_of(box(RECEIVER[0][0], RECEIVER[0][1], RECEIVER[1][0], RECEIVER[1][1], RECEIVER[2][0], RECEIVER[2][1])), COLORS["receiver"], "electronics", "2.4 GHz receiver approx. 45 x 15 x 23 mm", "purchased envelope")
    # receiver short antenna whip (visual)
    add("Receiver_Antenna", tube_path([(30.0, 57.0, 30.0), (31.0, 66.0, 29.5), (34.0, 72.0, 29.0)], 0.8, 8), "#111111", "electronics", "Receiver antenna tube (visual)", "visual")
    add("Battery_2S_Shorty", T_of(box(BATTERY[0][0], BATTERY[0][1], BATTERY[1][0], BATTERY[1][1], BATTERY[2][0], BATTERY[2][1])), COLORS["battery"], "electronics", "2S shorty hardcase LiPo 7.4 V approx. 96 x 47 x 25 mm", "purchased envelope")
    add("Battery_Label", T_of(box(-80.0, -50.0, 38.0, 38.35, -56.0, -24.0)), "#d9dde1", "electronics", "Battery label patch (visual)", "visual")
    # Velcro straps x=-70 and -14, width 18 (x c+-9), thickness .8, top y38..38.8, sides z -64.2/-15.8
    for i, xc in enumerate((-70.0, -14.0)):
        for nm, (x0, x1, y0, y1, z0, z1) in {
            "Top": (xc - 9.0, xc + 9.0, 38.0, 38.8, -64.2, -15.8),
            "Left": (xc - 9.0, xc + 9.0, 13.2, 38.8, -64.2, -63.4),
            "Right": (xc - 9.0, xc + 9.0, 13.2, 38.8, -16.6, -15.8),
        }.items():
            add(f"Battery_Strap_{i}_{nm}", T_of(box(x0, x1, y0, y1, z0, z1)), "#15171a", "electronics", "18 mm hook-and-loop battery strap", "purchased/reference")
    # motor mounting screws through saddle top and motor (M3 at x=-42,-4, z=28, y from 49..58)
    for xc in (-42.0, -4.0):
        add(f"Motor_MountScrew_{xc:+.0f}", T_of(cyl_y(48.0, 58.0, xc, 28.0, 1.5, 18)), COLORS["steel"], "motor", "M3 x 10 motor clamping screw", "purchased/reference")
        add(f"Motor_MountNut_{xc:+.0f}", T_of(cyl_y(37.0, 39.0, xc, 28.0, 2.7, 16)), "#9ba3aa", "motor", "M3 nut on motor clamp", "reference")

    # ---------------- Steering links: tie rods and pushrod ----------------
    def link(name, A, B, rod_r, sleeve_color):
        A = np.asarray(A, float); B = np.asarray(B, float)
        d = B - A; L = np.linalg.norm(d); u = d / L
        add(name + "_Rod", cyl_between(A + u * 3.0, B - u * 3.0, rod_r, 20), COLORS["steel"], "steering", "Turnbuckle link rod (steel)", "reference hardware")
        # central turnbuckle sleeve
        add(name + "_Turnbuckle", cyl_between(A + u * (L * 0.42), B - u * (L * 0.42), rod_r + 0.75, 20), sleeve_color, "steering", "Anodised turnbuckle sleeve", "reference")
        # ball cups around endpoints
        for nm, C in (("A", A), ("B", B)):
            add(f"{name}_Cup_{nm}", ball(C, 3.0, 2), "#20252b", "steering", "Ball cup end (visual envelope)", "reference")
    # Tie rods: bellcrank T (ball below crank) -> steering-arm ball below arm.
    for s in (1, -1):
        side = "R" if s > 0 else "L"
        T = np.array([BELL_T[0][0] if s > 0 else BELL_T[1][0], BALL_PLANE_Y,
                      BELL_T[0][1] if s > 0 else BELL_T[1][1]])
        S = np.array([XF + BODY_STEER_ARM_X, 22.2, s * 72.0])
        link(f"TieRod_Front_{side}", T, S, 1.5, COLORS["tie"])
        # ball stud at steering arm S, ball just under arm, shank up through y32
        add(f"SteerArm_BallStud_{side}", ball(S, 2.5, 2), COLORS["steel"], "steering", "M3 ball stud at steering arm (ball below arm)", "purchased/reference")
        add(f"SteerArm_BallShank_{side}", cyl_y(22.2, 33.5, S[0], S[2], 1.5, 18), COLORS["steel"], "steering", "Steering arm ball stud shank and locknut", "reference")
        add(f"SteerArm_BallNut_{side}", cyl_y(32.0, 34.2, S[0], S[2], 2.7, 16), "#9ba3aa", "steering", "M3 locknut on top of steering arm", "reference")
    # pushrod servo horn -> bellcrank P
    HP = np.array(HORN_BALL); P = np.array([BELL_P[0], BALL_PLANE_Y, BELL_P[1]])
    link("PushRod", HP, P, 1.5, COLORS["tie"])
    return objs


def _spring_path(H, U, r_coil, wire, turns, n=28 * 8 + 1):
    H = np.asarray(H, float); U = np.asarray(U, float)
    u = (U - H) / np.linalg.norm(U - H)
    ref = np.array([1.0, 0.0, 0.0])  # X axis; spring axis has X component but mostly YZ
    nvec = ref - u * np.dot(ref, u); nvec /= np.linalg.norm(nvec)
    bvec = np.cross(u, nvec)
    # spring occupies between spring seats around 14%..58% of length
    start = H + u * (0.15 * np.linalg.norm(U - H))
    end = H + u * (0.57 * np.linalg.norm(U - H))
    length = np.linalg.norm(end - start)
    pts = []
    for i in range(n):
        t = i / (n - 1)
        a = 2 * math.pi * turns * t
        pts.append(start + u * (length * t) + r_coil * (math.cos(a) * nvec + math.sin(a) * bvec))
    return tube_path(pts, wire, 8)


def scene_summary(objs):
    out = {}
    for o in objs:
        g = o["group"]
        out.setdefault(g, {"count": 0, "triangles": 0})
        out[g]["count"] += 1
        out[g]["triangles"] += len(o["mesh"].faces)
    return out


if __name__ == "__main__":
    import json, time
    t0 = time.time()
    objs = build_hardware()
    pm = PROJECT / "Preview"
    pm.mkdir(exist_ok=True)
    print("objects", len(objs), "triangles", sum(len(o["mesh"].faces) for o in objs), "built in", round(time.time() - t0, 2), "s", flush=True)
    print(json.dumps(scene_summary(objs), indent=2), flush=True)
    for o in objs:
        if not np.isfinite(o["mesh"].vertices).all() or len(o["mesh"].faces) == 0:
            raise RuntimeError("Bad mesh " + o["name"])
