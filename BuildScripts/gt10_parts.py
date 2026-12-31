"""Printable GT10-R parts as manifold CSG solids (design coordinates, mm)."""
from __future__ import annotations
import math
from gt10_csg import *
from gt10_spec import *


def _mirror_z(solid, side):
    return solid if side > 0 else solid.mirror((0, 0, 1))


# ---------------------------------------------------------------------------
# Suspension links
# ---------------------------------------------------------------------------
def clear_inner_pivot(solid, ax, pivot, eye_half_width):
    y, z = pivot
    # Open the web between the two eyes so it cannot foul the continuous pin
    # or leave a thin roof over an enclosed horizontal bore.
    span = INNER_X_OFFSET - eye_half_width
    solid -= box(ax - span, ax + span, y - 6, y + 6, z - 6, z + 2.5)
    return solid - cyl_x(ax - ROD_SUPPORT_X, ax + ROD_SUPPORT_X, y, z, 1.70)


def lower_arm(ax, side=1):
    poly = [(-24, 48), (24, 48), (13, 56), (4, 67), (-4, 74), (-10, 67), (-18, 56)]
    body = prism_xz([(ax + x - 9 * max(0, min(1, (z - 54) / 12)), z) for x, z in poly], 18.0, 22.0)
    parts = [body]
    for dx in (-INNER_X_OFFSET, INNER_X_OFFSET):
        parts.append(cyl_x(ax + dx - 4.5, ax + dx + 4.5, LOWER_INNER[0], LOWER_INNER[1], 5.5))
    # Outboard POS3 spherical-bearing boss.
    parts.append(cyl_x(ax - 16, ax - 8, LOWER_OUTER[0], LOWER_OUTER[1], 4.9))
    # Coil-over lower clevis boss, integral with the arm plate.
    parts.append(cyl_x(ax + 9, ax + 37, 23.0, 59.0, 4.3))
    # Connecting saddle between plate and shock eye.
    parts.append(box(ax + 4, ax + 15, 18.5, 23.5, 55.0, 62.0))
    s = fuse_all(parts)
    # Real bores.
    # Rear outboard joint is an X-axis M3 hinge pin (clearance bore r1.70),
    s -= cyl_x(ax - 21, ax - 5, LOWER_OUTER[0], LOWER_OUTER[1], 1.70)
    s -= cyl_x(ax - 6, ax + 40, 23.0, 59.0, 1.65)
    s -= cyl_x(ax-18,ax+6,23,59,3.15)
    s = clear_inner_pivot(s, ax, LOWER_INNER, 4.5)
    return _mirror_z(s, side)


def upper_arm(ax, side=1):
    poly = [(-22, 43), (22, 43), (12, 51), (-4, 60), (-1, 65), (-4, 69), (-9, 62), (-15, 53)]
    body = prism_xz([(ax + x - 9 * max(0, min(1, (z - 54) / 12)), z) for x, z in poly], 40.25, 43.75)
    parts = [body]
    for dx in (-INNER_X_OFFSET, INNER_X_OFFSET):
        parts.append(cyl_x(ax + dx - 4.0, ax + dx + 4.0, UPPER_INNER[0], UPPER_INNER[1], 5.2))
    parts.append(cyl_x(ax - 18, ax - 8, UPPER_OUTER[0], UPPER_OUTER[1], 5.5))
    s = fuse_all(parts)
    s -= cyl_x(ax - 21, ax - 5, UPPER_OUTER[0], UPPER_OUTER[1], 1.70)
    s = clear_inner_pivot(s, ax, UPPER_INNER, 4.0)
    return _mirror_z(s, side)


def lower_front_arm(ax, side=1):
    """Front lower A-arm with an integrated snap ball socket at the outer end.

    The socket replaces the rear arm's through-bored hinge boss.  A 6.8 mm
    printed ball on the front upright is retained by a 6.4 mm throat and runs
    with 0.15 mm radial clearance in a 7.1 mm spherical cavity.
    """
    poly = [(-24, 48), (24, 48), (13, 56), (4, 67), (-4, 74), (-10, 67), (-18, 56)]
    body = prism_xz([(ax + x - 9 * max(0, min(1, (z - 54) / 12)), z) for x, z in poly], 18.0, 22.0)
    parts = [body]
    for dx in (-INNER_X_OFFSET, INNER_X_OFFSET):
        parts.append(cyl_x(ax + dx - 4.5, ax + dx + 4.5, LOWER_INNER[0], LOWER_INNER[1], 5.5))
    parts.append(cyl_x(ax - 16, ax - 8, LOWER_OUTER[0], LOWER_OUTER[1], 4.9))
    parts.append(cyl_x(ax + 9, ax + 37, 23.0, 59.0, 4.3))
    parts.append(box(ax + 4, ax + 15, 18.5, 23.5, 55.0, 62.0))
    s = fuse_all(parts)
    s -= cyl_x(ax - 6, ax + 40, 23.0, 59.0, 1.65)
    s -= cyl_x(ax-18,ax+6,23,59,3.15)
    s = clear_inner_pivot(s, ax, LOWER_INNER, 4.5)
    # Spherical cavity R3.55 at ball centre (ax-11, 20, 74), with a 6.4 mm
    s -= sphere(ax - 11.0, LOWER_OUTER[0], LOWER_OUTER[1], 3.55, 64)
    s -= box(ax-10.5,ax-6,19.55,20.45,74,81)
    s -= cyl_x(ax - 9.6, ax - 6.5, LOWER_OUTER[0], LOWER_OUTER[1], 3.20, 48)
    return _mirror_z(s, side)


def upper_front_arm(ax, side=1):
    """Front upper A-arm with the same snap ball socket as the front lower arm."""
    poly = [(-22, 43), (22, 43), (12, 51), (-4, 60), (-1, 65), (-4, 69), (-9, 62), (-15, 53)]
    body = prism_xz([(ax + x - 9 * max(0, min(1, (z - 54) / 12)), z) for x, z in poly], 40.25, 43.75)
    parts = [body]
    for dx in (-INNER_X_OFFSET, INNER_X_OFFSET):
        parts.append(cyl_x(ax + dx - 4.0, ax + dx + 4.0, UPPER_INNER[0], UPPER_INNER[1], 5.2))
    parts.append(cyl_x(ax - 18, ax - 8, UPPER_OUTER[0], UPPER_OUTER[1], 6.0))
    s = fuse_all(parts)
    s = clear_inner_pivot(s, ax, UPPER_INNER, 4.0)
    s -= sphere(ax - 11.0, UPPER_OUTER[0], UPPER_OUTER[1], 3.55, 64)
    s -= box(ax-10.5,ax-6,41.55,42.45,69,77)
    s -= cyl_x(ax - 9.6, ax - 6.5, UPPER_OUTER[0], UPPER_OUTER[1], 3.20, 48)
    return _mirror_z(s, side)


def upright_front(ax, side=1):
    """Steerable front upright: hub, steering arm and two printed ball studs.

    Each ball is a 6.8 mm sphere centred at (ax-11, Y, Z), with a 3.4 mm neck
    and a support lug fused to the hub.  The two ball centres define the
    kingpin axis; the snap balls run in the cavities of the front A-arms.
    """
    hx = ax + HUB_X_OFFSET
    parts = [
        tube_z(62.0, 77.0, hx, WHEEL_Y, 7.6, 5.0, 64),
    ]
    for y, z in (UPPER_OUTER, LOWER_OUTER):
        parts.append(sphere(ax - 11.0, y, z, 3.4, 64))
        parts.append(cyl_x(ax - 11.0, ax - 3.0, y, z, 1.70, 40))
        parts.append(cyl_x(ax - 3.5, ax + 5.0, y, z, 5.5, 48))
    A = (ax + 4.0, 68.0)
    B = (ax + BODY_STEER_ARM_X, STEER_BALL[1])
    parts.append(prism_xz(capsule(A, B, 3.0), 31.0, 36.0))
    parts.append(cyl_y(31.0, 52.0, B[0], B[1], 3.8))
    s = fuse_all(parts)
    # Cut last so the steering lug cannot obstruct bearing insertion.
    s -= cyl_z(61.0, 78.0, hx, WHEEL_Y, 5.0, 64)
    s -= cyl_y(30.0, 53.0, ax + BODY_STEER_ARM_X, STEER_BALL[1], 1.65)
    return _mirror_z(s, side)


def upright(ax, front=True, side=1):
    hx = ax + HUB_X_OFFSET
    parts = [
        tube_z(62.0, 77.0, hx, WHEEL_Y, 7.6, 5.0, 64),
        cyl_x(ax - 5.5, ax + 6.0, UPPER_OUTER[0], UPPER_OUTER[1], 5.0),
        cyl_x(ax - 5.5, ax + 6.0, LOWER_OUTER[0], LOWER_OUTER[1], 5.5),
    ]
    if front:
        # Steering arm: flat lug at Y 25..31 from hub barrel to S.
        A = (ax + 4.0, 68.0)
        B = (ax + BODY_STEER_ARM_X, STEER_BALL[1])
        parts.append(prism_xz(capsule(A, B, 3.0), 31.0, 36.0))
        parts.append(cyl_y(31.0, 52.0, B[0], B[1], 3.8))
    s = fuse_all(parts)
    # M3 clearance bores at the outer ball joints (bolt axis X).
    for y, z in (UPPER_OUTER, LOWER_OUTER):
        s -= cyl_x(ax - 9.0, ax + 9.0, y, z, 1.70)
    if front:
        s -= cyl_y(30.0, 53.0, ax + BODY_STEER_ARM_X, STEER_BALL[1], 1.65)
    return _mirror_z(s, side)


# ---------------------------------------------------------------------------
# Wheel rim (local coordinates: axis Z, z 0..26)
# ---------------------------------------------------------------------------
def rim_local():
    parts = []
    parts.append(tube_z(2.0, 24.0, 0, 0, 25.8, RIM_INNER_R))
    parts.append(tube_z(0.0, 2.0, 0, 0, 26.0, 23.2))
    parts.append(tube_z(24.0, 26.0, 0, 0, 26.0, 23.2))
    face = cyl_z(15.0, 19.0, 0, 0, 23.4, 96)
    # Ten wedge-shaped lightening apertures between ten spokes.
    for k in range(10):
        a_center = math.radians(k * 36.0 + 18.0)
        half = math.radians(9.5)
        a0, a1 = a_center - half, a_center + half
        r_in, r_out = 10.5, 20.0
        n = 8
        outer = [(r_out * math.cos(a0 + (a1 - a0) * i / n), r_out * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
        inner = [(r_in * math.cos(a1 + (a0 - a1) * i / n), r_in * math.sin(a1 + (a0 - a1) * i / n)) for i in range(n + 1)]
        win = prism_xy(outer + inner, 12.0, 22.0)
        face -= win
    parts.append(face)
    parts.append(cyl_z(3.0, 21.0, 0, 0, 9.2, 64))
    s = fuse_all(parts)
    # 12.2 mm across-flats hex pocket, open on the inboard side.
    R_hex = 12.2 / math.sqrt(3.0)
    hexagon = [(R_hex * math.cos(math.radians(60 * i)), R_hex * math.sin(math.radians(60 * i))) for i in range(6)]
    s -= prism_xy(hexagon, -1.0, 10.2)
    s -= cyl_z(9.0, 21.0, 0, 0, 2.4, 40)      # M4 axle clearance / cap access
    return s


def rim_world(side):
    r = rim_local()
    if side > 0:
        return r.translate((0, 0, 81.0))
    return r.rotate((0, 180, 0)).translate((0, 0, -81.0))


# ---------------------------------------------------------------------------
# Chassis deck and side splice bars
# ---------------------------------------------------------------------------
def splice_bar_local():
    s = box(-16.0, 16.0, 0.0, 16.0, 0.0, 4.0)
    for dx in (-4.0, 4.0):
        s -= cyl_z(-1.0, 5.0, dx, 4.0, 1.65, 32)   # world y = 5 + 4 = 9
    return s


def deck():
    base = box(-88.0, 88.0, 6.0, 12.0, -68.0, 68.0)
    parts = [base]
    # Two closed motor saddle rings integrated with the deck.
    for xc in MOTOR_ARCH_X:
        parts.append(tube_x(xc - 3.0, xc + 3.0, MOTOR_Y, MOTOR_Z, 22.5, 18.25, 64))
    # Servo shelf with a body cutout and four short posts.
    parts.append(box(27.0, 83.0, 15.0, 18.0, -52.0, -24.0))
    for x in (30.0, 80.0):
        for z in (-50.0, -26.0):
            parts.append(cyl_y(11.0, 15.6, x, z, 2.5, 32))
    s = fuse_all(parts)
    # Servo body aperture through shelf, ear holes.
    s -= box(34.5, 75.5, 13.0, 20.0, -48.5, -27.5)
    for x in (30.0, 80.0):
        s -= cyl_y(13.0, 20.0, x, SERVO_Z, 1.70, 32)
    # Motor clamp set-screw bores (M3 grubs or through bolts).
    for xc in MOTOR_ARCH_X:
        s -= cyl_y(49.0, 58.0, xc, MOTOR_Z, 1.65, 32)
    # Battery hook-and-loop strap slots.
    for xc in (-66.0, -14.0):
        for zc in (-65.6, -14.4):
            s -= box(xc - 9.0, xc + 9.0, 5.0, 13.0, zc - 1.5, zc + 1.5)
    # Side bores for the front/rear splice bars.
    for x in (-84.0, 84.0):
        for side in (1, -1):
            s -= cyl_z(min(side * 56.0, side * 70.0), max(side * 56.0, side * 70.0), x, 9.0, 1.65, 32)
    return s - box(6,14,10,13,-9,9)


# ---------------------------------------------------------------------------
# Front / rear subframes
# ---------------------------------------------------------------------------
def subframe(front):
    ax = XF if front else XR
    bx, by, bz = SUBFRAME_BASE_FRONT if front else SUBFRAME_BASE_REAR
    base = box(bx[0], bx[1], by[0], by[1], bz[0], bz[1])
    base -= box(ax-18,ax+18,8,13,66,69)
    base -= box(ax-18,ax+18,8,13,-69,-66)
    base -= cyl_z(-70.0, 70.0, ax, WHEEL_Y, 21.2, 64)
    parts = [base]

    # Four side uprights: each carries the lower and upper longitudinal arm rods.
    for dx in (-ROD_SUPPORT_X, ROD_SUPPORT_X):
        xc = ax + dx
        for side in (1, -1):
            z0, z1 = sorted((side * 39.0, side * 53.0))
            parts.append(box(xc - 3.0, xc + 3.0, 11.0, 48.5, z0, z1))

    # Central pinion-shaft bearing post, on the inboard side of each axle.
    xc_pin = ax - 32.0 if front else ax + 32.0
    parts.append(box(xc_pin - 3.0, xc_pin + 3.0, 11.0, 43.0, -6.7, 6.7))

    # Differential bearing hangers at Z = +-23.5.
    for zc in (-DIFF_BEARING_Z, DIFF_BEARING_Z):
        parts.append(box(ax - 8.0, ax + 8.0, 11.0, 46.0, zc - 2.5, zc + 2.5))

    # Shock tower (right) then mirrored for left.
    tx0, tx1 = ax + 29.0, ax + 35.0
    blade_yz = [
        (11.5, 60.0), (11.5, 64.0), (45.0, 64.0), (55.0, 58.0), (68.0, 52.0),
        (82.0, 52.0), (82.0, 46.0), (74.0, 46.0), (60.0, 50.0), (48.0, 54.0),
        (45.0, 60.0),
    ]
    tower_r = prism_yz([(11,43),(11,51),(70,51),(75,50),(75,46),(68,44)], tx0, tx1)
    tower_r += cyl_x(tx0 - 0.5, ax + 39, SHOCK_TOP[1], SHOCK_TOP[2], 6.5, 48)
    tower_r -= cyl_x(tx0 - 2.0, ax + 41, SHOCK_TOP[1], SHOCK_TOP[2], 1.65, 32)
    tower_l = tower_r.mirror((0, 0, 1))
    parts.extend([tower_r, tower_l])

    # Bell-crank pivot boss on the front subframe only.
    if front:
        # Cantilever off the bearing post, above the central shaft.
        parts.append(box(93.5,99.5,41,53,-6.7,6.7))
        parts.append(box(96,106,45,53,-4,4))
        parts.append(cyl_y(45,55.7,106,0,4.5,48))

    s = fuse_all(parts)

    # Arm rod bores through side uprights.
    for dx in (-ROD_SUPPORT_X, ROD_SUPPORT_X):
        xc = ax + dx
        for side in (1, -1):
            s -= cyl_x(xc - 4.0, xc + 4.0, LOWER_INNER[0], side * LOWER_INNER[1], 1.60, 32)
            s -= cyl_x(xc - 4.0, xc + 4.0, UPPER_INNER[0], side * UPPER_INNER[1], 1.60, 32)
    # Central shaft bearing bore.
    s -= cyl_x(xc_pin - 4.0, xc_pin + 4.0, WHEEL_Y, 0.0, 5.05, 48)
    # Diff bearing seats.
    for zc in (-DIFF_BEARING_Z, DIFF_BEARING_Z):
        s -= cyl_z(zc - 4.0, zc + 4.0, ax, WHEEL_Y, 7.55, 64)
    # Bell-crank pin bore.
    if front:
        s -= cyl_y(44, 57, BELLCRANK[0], 0.0, 1.7, 32)
    # Blind side bores for splice bars (subframe side of each joint).
    xh = 92.0 if front else -92.0
    for side in (1, -1):
        s -= cyl_z(min(side * 56.0, side * 70.0), max(side * 56.0, side * 70.0), xh, 9.0, 1.65, 32)
    return s


# ---------------------------------------------------------------------------
# Steering bellcrank
# ---------------------------------------------------------------------------
def bellcrank():
    B = (106.0, 0.0)
    T_R = (96.0, 16.0)
    T_L = (96.0, -16.0)
    P = INPUTS["sport"]
    # Move the input stud to the outer hole for finer steering resolution.
    precision = INPUTS["fine"]
    K = (103.5, 13.5)
    KP = (103.5, -13.5)
    parts = []
    # The tie-rod pickups sit 10 mm behind the pivot so a bellcrank rotation
    # moves them mainly along Z (the tie-rod direction).  Short doglegs keep
    for A, C, r in ((B, K, 2.7), (K, T_R, 2.7), (B, KP, 2.7),
                    (KP, T_L, 2.7), (KP, P, 3.2)):
        parts.append(prism_xz(capsule(A, C, r), BELL_Y0, BELL_Y1))
    parts.append(cyl_y(BELL_Y0 - 0.2, BELL_Y1 + 0.2, 106.0, 0.0, 5.5, 48))
    for x, z, r in ((96.0, 16.0, 3.0), (96.0, -16.0, 3.0), (92.0, -26.0, 3.2)):
        parts.append(cyl_y(BELL_Y0, BELL_Y1, x, z, r, 40))
    for x, z in ((106.0, 0.0), (96.0, 16.0), (96.0, -16.0), (92.0, -26.0)):
        parts.append(cyl_y(BELL_Y0, BELL_Y1, x, z, 3.4, 40))
    parts.append(prism_xz(capsule(P, precision, 3.4), BELL_Y0, BELL_Y1))
    s = fuse_all(parts)
    for x, z in (B, T_R, T_L, P, precision):
        s -= cyl_y(BELL_Y0 - 1.0, BELL_Y1 + 1.0, x, z, 1.65, 32)
    return s


BUILDERS = {
    "deck": deck,
    "front_subframe": lambda: subframe(True),
    "rear_subframe": lambda: subframe(False),
    "splice": splice_bar_local,
    "lower_FR": lambda: lower_front_arm(XF, 1),
    "lower_FL": lambda: lower_front_arm(XF, -1),
    "lower_RR": lambda: lower_arm(XR, 1),
    "lower_RL": lambda: lower_arm(XR, -1),
    "upper_FR": lambda: upper_front_arm(XF, 1),
    "upper_FL": lambda: upper_front_arm(XF, -1),
    "upper_RR": lambda: upper_arm(XR, 1),
    "upper_RL": lambda: upper_arm(XR, -1),
    "upright_FR": lambda: upright_front(XF, 1),
    "upright_FL": lambda: upright_front(XF, -1),
    "upright_RR": lambda: upright(XR, False, 1),
    "upright_RL": lambda: upright(XR, False, -1),
    "bellcrank": bellcrank,
    "rim": rim_world,
}


def build(key):
    if key == "rim":
        # Canonical printable rim in its local print/design frame (axis Z).
        return rim_local()
    return BUILDERS[key]()
