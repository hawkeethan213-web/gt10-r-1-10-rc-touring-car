"""Engineering checks for the GT10-R printed RC rolling chassis.

The script quantifies the geometry that is encoded in the CAD, not a physical
run or a strength test.  All dimensions are millimetres / degrees.
"""
from __future__ import annotations
import json, math, sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "_build"))
sys.path.insert(0, str(ROOT / "_work" / "pydeps"))
import numpy as np
from gt10_spec import *
from gt10_parts import build, rim_local

PROJECT = ROOT / "GT10-R_1-10_RC_Touring_Car"
DOCS = PROJECT / "Docs"
DOCS.mkdir(exist_ok=True)


def rot_axis(point, origin, axis, deg):
    """Rodrigues rotation of a point about a line through origin."""
    p = np.asarray(point, float) - np.asarray(origin, float)
    a = np.asarray(axis, float); a = a / np.linalg.norm(a)
    th = math.radians(deg); c = math.cos(th); s = math.sin(th)
    return np.asarray(origin, float) + p * c + np.cross(a, p) * s + a * np.dot(a, p) * (1 - c)


def ry_vec(v, deg):
    th = math.radians(deg); c = math.cos(th); s = math.sin(th)
    x, z = v
    return np.array([x * c + z * s, -x * s + z * c])


# ------------------------------------------------------------------ suspension
R_SUS = 26.0
WHEEL_REST = np.array([32.0, 87.0])          # Y, Z of right wheel centre
SUSP_PIVOT = np.array([20.0, 48.0])          # lower inner pivot Y,Z
H_REL = np.array([3.0, 12.0])                # lower shock eye relative to pivot
SHOCK_DX = SHOCK_TOP[0] - SHOCK_LOWER[0]


def suspension_pose(phi_deg):
    phi = math.radians(phi_deg)
    dx = R_SUS * math.sin(phi)
    dz = R_SUS * (math.cos(phi) - 1.0)
    wc = WHEEL_REST + np.array([dx, dz])
    # lower shock eye rotates with the arm
    r = math.hypot(*H_REL); th0 = math.atan2(H_REL[0], H_REL[1])
    H = np.array([SUSP_PIVOT[0] + r * math.sin(th0 + phi),
                  SUSP_PIVOT[1] + r * math.cos(th0 + phi)])
    U = np.array([SHOCK_TOP[1], SHOCK_TOP[2]])
    shock_len = math.sqrt(SHOCK_DX ** 2 + float(np.sum((U - H) ** 2)))
    return {
        "arm_angle_deg": round(phi_deg, 4),
        "wheel_center_y_mm": round(float(wc[0]), 4),
        "wheel_center_z_mm": round(float(wc[1]), 4),
        "wheel_travel_mm": round(float(wc[0] - WHEEL_REST[0]), 4),
        "wheel_lateral_mm": round(float(wc[1] - WHEEL_REST[1]), 4),
        "shock_lower_eye_y_mm": round(float(H[0]), 4),
        "shock_lower_eye_z_mm": round(float(H[1]), 4),
        "shock_length_mm": round(shock_len, 4),
    }


# -------------------------------------------------------------- steering 3-DOF
XF = XF_TEST = 128.5
BELL = np.array([106.0, 0.0])                  # X,Z bellcrank axis
SERVO = np.array([45.0, -38.0])                # X,Z horn axis
HP0 = np.array([HORN_BALL[0], HORN_BALL[2]])   # X,Z horn ball
P0 = np.array([92.0, -26.0])                   # X,Z bellcrank pushrod ball
T_X = BELL_T[0][0]                              # pickups 10 mm behind the pivot
T_Z = abs(BELL_T[0][1])
S_X_OFF = BODY_STEER_ARM_X                     # +13 -> forward steering arm
S_Y = STEER_BALL[0]
S_X = XF + S_X_OFF
T_REST = np.array([T_X, BALL_PLANE_Y, T_Z])    # right-hand pickup at rest
R_TIE = np.linalg.norm(np.array([S_X, S_Y, 72.0]) - T_REST)


def bellcrank_for_servo(sigma_deg, beta0_deg=0.0):
    hp_rel = HP0 - SERVO
    hp = SERVO + ry_vec(hp_rel, sigma_deg)
    p_rel = P0 - BELL
    lh = np.linalg.norm(P0 - HP0)

    def f(b):
        p = BELL + ry_vec(p_rel, b)
        return float(np.sum((p - hp) ** 2) - lh ** 2)

    b = beta0_deg
    for _ in range(50):
        f0 = f(b); h = 1e-5
        d = (f(b + h) - f(b - h)) / (2 * h)
        if abs(d) < 1e-12:
            break
        step = f0 / d
        b -= step
        if abs(step) < 1e-12:
            break
    if abs(f(b)) > 1e-7 * max(1.0, lh * lh):
        return None
    return b


def tie_pose(side, beta_deg, delta0_deg=0.0):
    s = side
    rel = ry_vec([T_X - BELL[0], s * T_Z], beta_deg)
    T = np.array([BELL[0] + rel[0], BALL_PLANE_Y, rel[1]])
    Lb = np.array([XF - 2.0, 20.0, s * 74.0])
    Ub = np.array([XF - 2.0, 42.0, s * 69.0])
    axis = (Ub - Lb) / np.linalg.norm(Ub - Lb)
    S0 = np.array([S_X, S_Y, s * 72.0])

    def S(delta):
        return rot_axis(S0, Lb, axis, delta)

    def g(delta):
        return float(np.sum((S(delta) - T) ** 2) - R_TIE ** 2)

    d = delta0_deg
    for _ in range(60):
        g0 = g(d); h = 1e-5
        dg = (g(d + h) - g(d - h)) / (2 * h)
        if abs(dg) < 1e-12:
            break
        step = g0 / dg
        d -= step
        if abs(step) < 1e-12:
            break
    if abs(g(d)) > 1e-6 * R_TIE ** 2:
        return None
    Sp = S(d)
    # orientation of the upright is the same rotation; outward wheel axis
    o0 = np.array([0.0, 0.0, s])
    o = rot_axis(Lb + o0, Lb, axis, d) - Lb
    steer_left = math.degrees(math.atan2(s * o[0], s * o[2]))
    camber = math.degrees(math.asin(max(-1.0, min(1.0, s * o[1]))))
    return {
        "kingpin_rotation_deg": round(d, 5),
        "steer_left_deg": round(steer_left, 5),
        "camber_from_steer_deg": round(camber, 5),
        "tie_rod_length_error_mm": round(math.sqrt(max(0.0, float(np.sum((Sp - T) ** 2)))) - R_TIE, 9),
        "S": [round(float(x), 4) for x in Sp],
        "T": [round(float(x), 4) for x in T],
    }


def steering_at(sigma_deg, beta0=0.0, dR0=0.0, dL0=0.0):
    beta = bellcrank_for_servo(sigma_deg, beta0)
    if beta is None:
        return None
    R = tie_pose(1, beta, dR0)
    L = tie_pose(-1, beta, dL0)
    if R is None or L is None:
        return None
    return {"servo_deg": sigma_deg, "bellcrank_beta_deg": round(beta, 5),
            "right": R, "left": L}


# ball-joint articulation: neck cylinder passes through the socket mouth
def ball_tilt_limit_deg():
    Lface = 3.0; rneck = 1.70; rmouth = 3.20
    lo, hi = 0.0, 60.0
    for _ in range(60):
        mid = (lo + hi) / 2
        val = Lface * math.tan(math.radians(mid)) + rneck / math.cos(math.radians(mid))
        if val < rmouth:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def main():
    t0 = time.time()
    report = {"schema": "GT10-R-validation/1", "units": "mm, degrees", "generated": time.strftime("%Y-%m-%d %H:%M:%S")}
    report["scope"] = [
        "Geometry / kinematic verification of the printable GT10-R rolling chassis. Not a physical build, crash, fatigue or load test.",
        "Bump model: rigid parallelogram double wishbones; wheel travel is translation of the upright in the Y-Z plane.",
        "Steering model: bellcrank + pushrod + two tie rods + inclined kingpin axes; arms held at ride height.",
    ]
    # Suspension sweep
    sus = [suspension_pose(p) for p in range(-8, 9)]
    report["suspension"] = {
        "sweep_deg": [-8, 8],
        "arm_radius_mm": R_SUS,
        "locus": "circular arc around lower inner pivot (Y20,Z48)",
        "wheel_center_rest_yz_mm": WHEEL_REST.tolist(),
        "shock_rest_length_mm": round(math.sqrt(SHOCK_DX ** 2 + (SHOCK_TOP[1] - 23.0) ** 2 + (SHOCK_TOP[2] - 60.0) ** 2), 4),
        "rows": sus,
        "wheel_travel_minus8_to_plus8_mm": None,
        "shock_compression_at_plus8_mm": None,
        "shock_extension_at_minus8_mm": None,
        "camber_gain_deg": 0.0,
        "kingpin_inclination_deg": round(math.degrees(math.atan2(5.0, 22.0)), 4),
        "caster_deg": 0.0,
    }
    l0 = report["suspension"]["shock_rest_length_mm"]
    report["suspension"]["shock_compression_at_plus8_mm"] = round(l0 - sus[-1]["shock_length_mm"], 4)
    report["suspension"]["shock_extension_at_minus8_mm"] = round(sus[0]["shock_length_mm"] - l0, 4)
    report["suspension"]["wheel_travel_minus8_to_plus8_mm"] = round(sus[-1]["wheel_travel_mm"] - sus[0]["wheel_travel_mm"], 4)
    # steering sweep: continue from rest to positive and negative servo commands
    curves = {}
    for direction in (1, -1):
        rows = []
        bprev = 0.0; dR = 0.0; dL = 0.0
        for mag in range(0, 46, 2):
            sig = direction * mag
            pose = steering_at(sig, bprev, dR, dL)
            if pose is None:
                break
            bprev = pose["bellcrank_beta_deg"]
            dR = pose["right"]["kingpin_rotation_deg"]
            dL = pose["left"]["kingpin_rotation_deg"]
            rows.append(pose)
        curves[direction] = rows
    allrows = sorted(curves[1] + curves[-1], key=lambda r: r["servo_deg"])
    # deduplicate zero
    seen = set(); uniq = []
    for r in allrows:
        if r["servo_deg"] in seen:
            continue
        seen.add(r["servo_deg"]); uniq.append(r)
    report["steering"] = {
        "servo_sweep_attempt_deg": [-45, 45],
        "servo_feasible_range_deg": [min(r["servo_deg"] for r in uniq), max(r["servo_deg"] for r in uniq)],
        "tie_rod_rest_length_mm": round(float(R_TIE), 4),
        "pushrod_length_mm": round(math.sqrt(float(np.sum((P0 - HP0) ** 2)) + (HORN_BALL[1] - BALL_PLANE_Y) ** 2), 4),
        "rows": uniq,
    }
    # max observed steer / kingpin rotation in the modelled range
    max_delta = max(max(abs(r["right"]["kingpin_rotation_deg"]), abs(r["left"]["kingpin_rotation_deg"])) for r in uniq)
    max_steer = max(max(abs(r["right"]["steer_left_deg"]), abs(r["left"]["steer_left_deg"])) for r in uniq)
    tilt_limit = ball_tilt_limit_deg()
    report["ball_joint"] = {
        "socket_sphere_diameter_mm": 7.10, "ball_diameter_mm": 6.80,
        "radial_clearance_sphere_mm": 0.15,
        "mouth_diameter_mm": 6.40, "snap_retention_diametral_interference_mm": 0.40,
        "neck_diameter_mm": 3.40, "mouth_face_distance_from_ball_center_mm": 3.0,
        "approx_articulation_limit_deg": round(tilt_limit, 2),
    }
    # recommended servo EPA that keeps kingpin rotation under limit (if needed)
    ok_rows = [r for r in uniq if max(abs(r["right"]["kingpin_rotation_deg"]), abs(r["left"]["kingpin_rotation_deg"])) <= tilt_limit - 0.5]
    report["steering"]["max_kingpin_rotation_modelled_deg"] = round(max_delta, 3)
    report["steering"]["max_wheel_steer_modelled_deg"] = round(max_steer, 3)
    report["steering"]["servo_geometrically_feasible_deg"] = [min(r["servo_deg"] for r in ok_rows), max(r["servo_deg"] for r in ok_rows)] if ok_rows else [0, 0]
    # Conservative first-power-up EPA; the full feasible window is for bench
    # trials after checking real cup engagement and servo current.
    report["steering"]["servo_recommended_initial_epa_deg"] = [-30, 30]
    # selected table every 10 deg and extremes
    report["steering"]["table"] = [r for r in uniq if r["servo_deg"] % 10 == 0]
    # clearance budget entries
    report["fits"] = [
        {"joint": "Front/rear arm inner pivot (4 arms, 8 arms eyes)", "pin_or_screw": "M3/Ø3.0 mm screw shank", "hole": "Ø3.40 mm printed (r1.70)", "radial_clearance_mm": 0.20, "axial_gap_mm": 2.50, "note": "M3 screw head/nut clamp only the two fixed subframe posts; arms float in 2.5 mm gaps."},
        {"joint": "Rear outer hinge (2 sides ×2 joints)", "pin_or_screw": "Ø3.0 plain steel hinge pin", "hole": "Ø3.40 mm printed (r1.70)", "radial_clearance_mm": 0.20, "axial_gap_mm": 0.20, "note": "Rear arm boss x=ax-9..+1; upright lug starts ax+1.2. Pin retained by collars, not clamping the hinge."},
        {"joint": "Front ball joint (4 sockets)", "pin_or_screw": "printed Ø6.80 ball", "hole": "Ø7.10 socket / Ø6.40 throat", "radial_clearance_mm": 0.15, "snap_interference_mm": 0.40, "note": "Ball snaps through smaller throat; a compliant printed material and light smoothing are required. Ball rotation tilts the neck in the throat."},
        {"joint": "Bellcrank pivot", "pin_or_screw": "Ø3.0 steel pin, r1.50", "hole": "Ø3.40 mm printed; subframe post r1.65", "radial_clearance_mm": 0.20, "axial_gap_mm": 0.50, "note": "Pin retained in fixed post with threadlocker/retaining compound; bellcrank rotates on pin; top collar retained separately, not tightened onto hub."},
        {"joint": "Steering ball studs (6: bellcrank T_R/T_L/P, servo horn, two forward steering arms)", "pin_or_screw": "M3 threaded ball stud, Ø5.0 mm ball", "hole": "Ø3.30 mm printed arms and linkages", "radial_clearance_mm": 0.15, "note": "Ball centres: bellcrank (Y15.7,Z±16 and X92,Y15.7,Z-26), horn (45,16.9,-45.5), arms (axle+13,22.2,±72). Purchased cups require trial fit; arm/horn studs enter from below their plates, bellcrank studs from below."},
        {"joint": "Wheel bearings (8 bearings, 2 per wheel)", "pin_or_screw": "10×4×4 mm flanged/standard bearings", "hole": "hub bore Ø10.0 mm nominal press fit; axle Ø4.0 mm", "note": "Hub bore printed at r5.0 nominal; trial-fit/ream/retaining compound according to printer calibration. Axle stub r2.0."},
        {"joint": "Wheel drive hex", "pin_or_screw": "purchased 12 mm hex adapter (AF12.0)", "hole": "printed rim pocket 12.2 mm across flats", "radial_clearance_mm": 0.10, "note": "0.2 mm diametral running clearance; 0.5 mm thick spokes overlap hex region."},
        {"joint": "Differential output bearings", "pin_or_screw": "purchased bearings, 15 mm nominal OD", "hole": "hanger bore r7.55 mm", "radial_clearance_mm": 0.05, "note": "Loose 0.10 mm diametral fit; use retaining compound or a thin shim; verify purchased bearing actual OD and width before pressing."},
        {"joint": "Front/rear upright hub and printed rim", "pin_or_screw": "printed upright hub r9.0, wheel cavity", "hole": "rim inner radius r23.0 / r26.0", "note": "Wheel center at Z87; rim inner wall at Z74, upright max radial r9.0 at Z69..77; designed clearance radial >14 mm. Visual/reference check only; verify actual print."},
        {"joint": "Shock spring on damper", "pin_or_screw": "coil spring r_coil 5.8, wire Ø0.75 (OD 13.1)", "hole": "damper tube r4.2, seat r6.9", "radial_clearance_mm": 2.35, "note": "Reference spring/damper envelope; actual purchased shock dimensions must be checked before printing seats."},
    ]
    report["drivetrain"] = {
        "wheelbase_mm": 256.0, "track_center_mm": 174.0, "overall_width_mm": 200.0,
        "pinion_teeth": 20, "spur_teeth": 50, "module_mm": 0.8,
        "pitch_radius_pinion_mm": 8.0, "pitch_radius_spur_mm": 20.0,
        "center_distance_mm": 28.0, "primary_reduction": 50.0 / 20.0,
        "drive": "4WD via central shaft and front/rear differentials; motor transverse at (Y32,Z+28).",
        "camber_gain_note": "Parallelogram arms intentionally give zero camber gain in bump; the wheel translates with the upright and keeps its rest orientation.",
    }
    # mesh summary read from generated validation
    mv = json.loads((DOCS / "GT10_mesh_validation.json").read_text(encoding="utf-8"))
    parts_list = list(mv["parts"].values())
    total_vol = sum(p["world_volume_mm3"] for p in parts_list)
    report["mesh_validation"] = {
        "unique_parts": mv["unique_print_files"], "printed_copies": mv["printed_quantities_total"],
        "all_watertight": all(p["mesh"]["watertight"] for p in parts_list),
        "all_single_component": all(p["mesh"]["components"] == 1 for p in parts_list),
        "total_solid_volume_mm3": round(total_vol, 3),
        "total_solid_volume_cm3": round(total_vol / 1000.0, 3),
        "plate_count": len(mv["plates"]),
    }
    report["trace"] = {"script": "_build/gt10_validation.py", "runtime_s": round(time.time() - t0, 3)}
    (DOCS / "GT10_clearance_motion_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print("SUSPENSION rest L", round(l0, 3), "at -8/+8", sus[0]["shock_length_mm"], sus[-1]["shock_length_mm"],
          "wheel travel", sus[0]["wheel_travel_mm"], sus[-1]["wheel_travel_mm"])
    print("STEER feasible", report["steering"]["servo_feasible_range_deg"],
          "max delta", round(max_delta, 3), "max steer", round(max_steer, 3), "tilt limit", round(tilt_limit, 2),
          "feasible", report["steering"]["servo_geometrically_feasible_deg"],
          "initial EPA", report["steering"]["servo_recommended_initial_epa_deg"])
    for r in report["steering"]["table"]:
        print(" S", r["servo_deg"], "beta", r["bellcrank_beta_deg"], "R steer", r["right"]["steer_left_deg"],
              "L steer", r["left"]["steer_left_deg"], "deltaR", r["right"]["kingpin_rotation_deg"],
              "deltaL", r["left"]["kingpin_rotation_deg"])
    print("JSON", DOCS / "GT10_clearance_motion_report.json")


if __name__ == "__main__":
    main()
