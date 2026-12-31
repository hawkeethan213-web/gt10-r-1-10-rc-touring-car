"""Render the assembled GT10-R design with the in-repo NumPy/Pillow renderer."""
from __future__ import annotations
import sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "_build"))
sys.path.insert(0, str(ROOT / "_work" / "pydeps"))
from gt10_scene import build_assembly, PROJECT
from softrender import render_still

PREV = PROJECT / "Preview"
PREV.mkdir(parents=True, exist_ok=True)


def shadows_full():
    return [(ax, 0.0, s * 87.0, 30.0, 13.0, 42.0) for ax in (128.5, -128.5) for s in (1, -1)] + \
           [(0.0, 0.0, 0.0, 178.0, 58.0, 26.0)]


def main():
    t0 = time.time()
    objs = build_assembly(hardware=True)
    names = {o["name"]: o for o in objs}
    print("SCENE", len(objs), "objects", sum(len(o["mesh"].faces) for o in objs), "triangles", flush=True)
    # 01 full roller hero
    render_still(str(PREV / "01_Full_Roller_3Q_Front.png"), objs=objs, width=1800, height=1125,
                 eye=(395, 195, 345), target=(0, 25, 0), fov_deg=26.5,
                 shadows_world=shadows_full(), shadow_blur=22)
    print("01 done", round(time.time() - t0, 1), flush=True)
    # 02 opposite rear three-quarter
    render_still(str(PREV / "02_Full_Roller_3Q_Rear.png"), objs=objs, width=1800, height=1125,
                 eye=(-385, 175, -350), target=(0, 25, 0), fov_deg=26.5,
                 shadows_world=shadows_full(), shadow_blur=22)
    print("02 done", round(time.time() - t0, 1), flush=True)
    # 03 printed parts only: useful to inspect actual FDM structure/clearances
    printed = [o for o in objs if o["group"] == "printed"]
    render_still(str(PREV / "03_Printed_Parts_Only.png"), objs=printed, width=1800, height=1125,
                 eye=(365, 190, 335), target=(0, 24, 0), fov_deg=27.0,
                 shadows_world=shadows_full(), shadow_blur=22)
    print("03 done", round(time.time() - t0, 1), flush=True)
    # 04 rolling chassis focus: hide bodywork only (none); show front suspension & steering w/o wheel
    focus_groups = {"printed", "suspension_hardware", "shock", "steering", "wheel", "drivetrain", "motor"}
    focus = [o for o in objs if o["group"] in focus_groups and not o["name"].startswith(("WH01_",))]
    render_still(str(PREV / "04_Rolling_Gear_NoTyres.png"), objs=focus, width=1800, height=1125,
                 eye=(300, 140, 270), target=(25, 30, 0), fov_deg=28.0,
                 shadows_world=[(0, 0, 0, 178, 58, 24)], shadow_blur=22)
    print("04 done", round(time.time() - t0, 1), flush=True)
    # 05 steering hardware close-up at front right (wheel and rim removed)
    steer_groups = {"printed", "suspension_hardware", "shock", "steering"}
    steer = [o for o in objs if o["group"] in steer_groups and not o["name"].startswith(("WH01_",))]
    render_still(str(PREV / "05_Front_Steering_Detail.png"), objs=steer, width=1800, height=1125,
                 eye=(270, 125, 220), target=(112, 32, 25), fov_deg=29.0,
                 shadows_world=[(0, 0, 0, 178, 58, 22)], shadow_blur=20)
    print("05 done", round(time.time() - t0, 1), flush=True)
    # 06 direct view of the whole suspension mechanism from above-front
    sus_groups = {"printed", "suspension_hardware", "shock", "steering"}
    sus = [o for o in objs if o["group"] in sus_groups and not o["name"].startswith(("WH01_",))]
    render_still(str(PREV / "06_Suspension_Chassis_NoTyres.png"), objs=sus, width=1800, height=1125,
                 eye=(90, 430, 260), target=(0, 20, 0), fov_deg=29.0,
                 shadows_world=[(0, 0, 0, 178, 58, 22)], shadow_blur=20)
    print("06 done", round(time.time() - t0, 1), flush=True)


if __name__ == "__main__":
    main()
