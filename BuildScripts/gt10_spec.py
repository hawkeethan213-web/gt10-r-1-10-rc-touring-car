"""GT10-R 1:10 4WD shaft-driven touring-car prototype dimensions (mm).

All coordinates: +X forward, +Y up (Y=0 ground), +Z vehicle right.
These are original engineering-assumption dimensions for a printable
prototype, not OEM data.  Purchased-part envelopes must be checked on the
first article; see Docs/first_article_checklist.md.
"""
from __future__ import annotations

XF = 128.5
XR = -128.5
AXLES = (XF, XR)
WHEEL_Y = 32.0
WHEEL_Z = 87.0
TIRE_OD = 64.0
TIRE_W = 26.0
RIM_R = 26.0
RIM_INNER_R = 22.8

# Independent front and rear double wishbones, identical Y/Z hardpoints.
LOWER_INNER = (20.0, 48.0)     # Y,Z
UPPER_INNER = (42.0, 43.0)
LOWER_OUTER = (20.0, 74.0)     # LB on right; x = axle - 4
UPPER_OUTER = (42.0, 69.0)     # UB on right
BALL_X_OFFSET = -4.0
# The printed hub barrel is coaxial with the wheel and 12 mm hex.
HUB_X_OFFSET = 0.0
INNER_X_OFFSET = 22.0
ROD_SUPPORT_X = 32.0

# Steering.
# Front steering arms lead the axle.  S = (axle + 13, 22.2, +-72) clears the
# side uprights and gives near-symmetric parallel steer when the bellcrank
# pickups sit 10 mm behind its pivot axis.
BODY_STEER_ARM_X = 13.0
# Steering-arm pickup: ball stud is mounted below the arm/boss so the 5 mm
# ball clears the printed material (boss bottom is Y=24).
STEER_BALL = (22.2, 72.0)      # ball centre Y,Z on right
BELLCRANK = (106.0, 20.0, 0.0) # X,Y,Z lower-arm pivot plane
BELL_T = ((96.0, 16.0), (96.0, -16.0))     # X,Z right,left tie-rod inner pickups
BELL_P = (92.0, -26.0)         # X,Z push-rod input pickup
BELL_Y0, BELL_Y1 = 18.5, 23.5
# Bellcrank ball studs are inserted from below; the ball centre sits below the
# printed bellcrank plate (bottom Y=18.5) with 0.3 mm running clearance.
BALL_PLANE_Y = 15.7
SERVO_X = 45.0
SERVO_Z = -38.0
SERVO_OUT_Y = 14.5
SERVO_BODY = ((35.0, 75.0), (-48.0, -28.0), (15.0, 55.0)) # X,Z,Y ranges
HORN_R = 7.5
HORN_BALL = (45.0, 16.9, -45.5) # neutral horn points laterally; ball below horn plate

# Drive line / power.
DIFF_Y = 32.0
DIFF_Z_CENTER = 0.0
DIFF_PATH_R = 20.5
DIFF_BODY_Z = 19.0
DIFF_BEARING_Z = 23.5
# Diff output bearing sits in the hanger at |z|=23.5.  The dogbone ball starts
# outside the outdrive (|z|=28) and runs to the wheel stub at |z|=81.
DOGBONE_OUT_Z = 28.0
DOGBONE_LEN = 32.0
DOGBONE_WHEEL_Z = 60.0
SPUR_X = 10.0                  # gear plane; improved battery clearance
SPUR_T = 50
Pinion_T = 20
MODULE = 0.8
MOTOR_Y = 32.0
MOTOR_Z = 28.0
MOTOR_BODY_X = (-48.0, 2.0)
MOTOR_R = 18.0
MOTOR_ARCH_X = (-42.0, -4.0)
SPUR_R = 20.0
PINION_R = 8.0
AXLE_HALFWIDTH = 87.0

# Shock / tower.
TOWER_X_OFFSET = 27.0
# Eye centres sit just outside the printed tower and lower-arm boss faces,
# with 0.2 mm axial clearance; the M3 bolts pass through boss + eye.
SHOCK_TOP = (33.3, 74.5, 48.0)      # relative to axle X; Y,Z right
SHOCK_LOWER = (20.8, 23.0, 60.0)    # relative to axle X; Y,Z right
SHOCK_BODY_R = 8.5
SHOCK_EYE_R = 2.6
SHOCK_REST = ((SHOCK_TOP[0]-SHOCK_LOWER[0])**2 + (SHOCK_TOP[1]-SHOCK_LOWER[1])**2 + (SHOCK_TOP[2]-SHOCK_LOWER[2])**2) ** 0.5

# Chassis module.
DECK = ((-88.0, 88.0), (6.0, 12.0), (-68.0, 68.0)) # X,Y,Z
SUBFRAME_BASE_FRONT = ((88.0, 166.5), (6.0, 12.0), (-68.0, 68.0))
SUBFRAME_BASE_REAR = ((-166.5, -88.0), (6.0, 12.0), (-68.0, 68.0))
SPLICE_CENTERS = (88.0, -88.0)
SPLICE_BAR = ((-16.0, 16.0), (0.0, 16.0), (0.0, 4.0)) # local X,Y,Z; installed Y=5..21,Z=68..72
SPLICE_INSTALL_Y = 5.0
SPLICE_INSTALL_Z = 68.0

# Battery / electronics reference envelopes (mm).
BATTERY = ((-92.0, 4.0), (13.0, 38.0), (-63.5, -16.5)) # 2S shorty hardcase nominal 96x25x47
ESC = ((16.0, 58.0), (12.5, 41.5), (20.0, 52.0))
RECEIVER = ((16.0, 61.0), (42.0, 57.0), (24.5, 47.5))

# Printing colours used in previews only.
COLORS = {
    "deck": "#39434d", "subframe": "#303a43", "splice": "#52606d",
    "lower": "#c77c32", "upper": "#e0a044", "upright_front": "#aeb8c2",
    "upright_rear": "#8d99a5", "rim": "#b58a48", "bellcrank": "#d34a36",
    "tire": "#18191b", "shock": "#e3b024", "shockbody": "#2c2f33",
    "motor": "#2c3138", "pinion": "#b6bcc4", "spur": "#c9a24b",
    "battery": "#27303a", "esc": "#202b38", "servo": "#2c4e7a",
    "receiver": "#24282c", "diff": "#8f969c", "steel": "#aeb6bd",
    "bearing": "#d0d5da", "tie": "#cf4b3c", "hsp": "#7c848b",
}

PRINT_PARTS = [
    # key, file stem, label, qty, suggested material
    ("deck", "CH01_Main_Deck", "主甲板（含电机鞍座与舵机架）", 1, "PA6-CF / PETG-CF"),
    ("front_subframe", "F01_Front_Subframe", "前副车架（左右摆臂销座/差速器轴承座/避震塔）", 1, "PA6-CF / PETG-CF"),
    ("rear_subframe", "R01_Rear_Subframe", "后副车架（左右摆臂销座/差速器轴承座/避震塔）", 1, "PA6-CF / PETG-CF"),
    ("splice", "CH02_Splice_Bar", "侧向拼接条", 4, "PETG / PA6-CF"),
    ("lower_FR", "SU01A_Lower_Front_R", "前下A臂（右，整体球铰座）", 1, "PA6-CF / PETG-CF"),
    ("lower_FL", "SU01A_Lower_Front_L", "前下A臂（左，整体球铰座）", 1, "PA6-CF / PETG-CF"),
    ("lower_RR", "SU01B_Lower_Rear_R", "后下A臂（右，X向铰轴）", 1, "PA6-CF / PETG-CF"),
    ("lower_RL", "SU01B_Lower_Rear_L", "后下A臂（左，X向铰轴）", 1, "PA6-CF / PETG-CF"),
    ("upper_FR", "SU02A_Upper_Front_R", "前上A臂（右，整体球铰座）", 1, "PA6-CF / PETG-CF"),
    ("upper_FL", "SU02A_Upper_Front_L", "前上A臂（左，整体球铰座）", 1, "PA6-CF / PETG-CF"),
    ("upper_RR", "SU02B_Upper_Rear_R", "后上A臂（右，X向铰轴）", 1, "PA6-CF / PETG-CF"),
    ("upper_RL", "SU02B_Upper_Rear_L", "后上A臂（左，X向铰轴）", 1, "PA6-CF / PETG-CF"),
    ("upright_FR", "SU03_Front_Upright_R", "前转向节（右，双整体球头）", 1, "PA6-CF / PETG-CF"),
    ("upright_FL", "SU04_Front_Upright_L", "前转向节（左，双整体球头）", 1, "PA6-CF / PETG-CF"),
    ("upright_RR", "SU05_Rear_Upright_R", "后转向节（右）", 1, "PA6-CF / PETG-CF"),
    ("upright_RL", "SU06_Rear_Upright_L", "后转向节（左）", 1, "PA6-CF / PETG-CF"),
    ("bellcrank", "ST01_Bellcrank", "转向钟形曲柄", 1, "PA6-CF / PETG-CF"),
    ("rim", "WH01_Rim_52x26", "轮辋 52×26 mm（10辐、12 mm六角榫槽、+3 mm）", 4, "PETG / PA6-CF / 韧性树脂"),
]
