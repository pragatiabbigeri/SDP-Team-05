import math
import xml.etree.ElementTree as ET
from pathlib import Path

root = Path(r"corrected_intersection\validation_multi_vehicle_priority")
cases = {
    "Baseline": {
        "fcd": root / "baseline_fcd.xml",
        "collisions": root / "baseline_collisions.xml",
    },
    "MEC threshold test": {
        "fcd": root / "outputs" / "mec_fcd.xml",
        "collisions": root / "outputs" / "mec_collisions.xml",
    },
}

L, W = 5.0, 1.8  # vehicle length; width is assumed
HL, HW = L / 2, W / 2

def rect(v):
    x, y = float(v.get("x")), float(v.get("y"))
    a = math.radians(float(v.get("angle")))
    ux, uy = math.sin(a), math.cos(a)
    vx, vy = math.cos(a), -math.sin(a)
    cx, cy = x - HL * ux, y - HL * uy
    p = [(cx+s*HL*ux+t*HW*vx, cy+s*HL*uy+t*HW*vy)
         for s,t in [(1,1),(1,-1),(-1,-1),(-1,1)]]
    return p, [(ux,uy),(vx,vy)]

def gap(a, aa, b, ab):
    for x,y in aa+ab:
        pa=[px*x+py*y for px,py in a]
        pb=[px*x+py*y for px,py in b]
        if max(pa)<min(pb)-1e-9 or max(pb)<min(pa)-1e-9:
            break
    else:
        return 0.0
    best=float("inf")
    for p1,p2 in [(a,b),(b,a)]:
        for px,py in p1:
            for i in range(4):
                x1,y1=p2[i]; x2,y2=p2[(i+1)%4]
                dx,dy=x2-x1,y2-y1
                den=dx*dx+dy*dy
                t=0 if den==0 else max(0,min(1,((px-x1)*dx+(py-y1)*dy)/den))
                best=min(best,math.hypot(px-x1-t*dx,py-y1-t*dy))
    return best

data={}
for name, paths in cases.items():
    fcd=ET.parse(paths["fcd"]).getroot()
    steps=fcd.findall("timestep")
    if not steps:
        raise SystemExit(f"No FCD timesteps found for {name}: {paths['fcd']}")
    data[name]=(steps, paths)

common_end=min(float(steps[-1].get("time")) for steps,_ in data.values())
print(f"Shared horizon: {common_end:.1f} s; assumed vehicle footprint {L} x {W} m")

for name,(steps,paths) in data.items():
    best=float("inf"); best_t=None
    for step in steps:
        if float(step.get("time"))>common_end+1e-9:
            break
        vs={v.get("id"):v for v in step.findall("vehicle")}
        if "car0" not in vs or "car1" not in vs:
            continue
        a,aa=rect(vs["car0"]); b,ab=rect(vs["car1"])
        d=gap(a,aa,b,ab)
        if d<best:
            best,best_t=d,float(step.get("time"))
    if not paths["collisions"].exists():
        count="file missing"
    else:
        count=len(ET.parse(paths["collisions"]).getroot().findall("collision"))
    print(f"{name}: min footprint clearance={best:.3f} m at {best_t}s; collision records={count}")
