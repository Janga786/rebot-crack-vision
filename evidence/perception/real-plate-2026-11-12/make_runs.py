import json, shutil, sys
from pathlib import Path
R = Path("data"); OUT = Path(sys.argv[1])
intr = json.loads((R / "captures/spec04_capture.json").read_text())["color_intrinsics"]
scale = 9.999999747378752e-05
pairs = []
for c in ("print02", "spec02", "spec03", "spec04"):
    col = R / "camera" / c / "input" / f"{c}.png"; dep = R / "camera" / c / f"{c}_depth.png"
    if col.is_file() and dep.is_file():
        pairs.append((f"scan_{c}", col, dep))
for c in ("spec01", "spec02", "spec03", "spec04"):
    for k in range(3):
        col = R / "crack_trace" / f"{c}_smooth" / f"stop_{k:02d}_color.png"; dep = col.with_name(f"stop_{k:02d}_depth.png")
        if col.is_file() and dep.is_file():
            pairs.append((f"stop_{c}_{k}", col, dep))
for name, col, dep in pairs:
    d = OUT / name / "run_001"
    (d / "color").mkdir(parents=True, exist_ok=True); (d / "depth").mkdir(parents=True, exist_ok=True)
    shutil.copy(col, d / "color" / "000000_color.png"); shutil.copy(dep, d / "depth" / "000000_depth.png")
    (d / "session.json").write_text(json.dumps({"color_intrinsics": intr, "depth_scale_m_per_unit": scale,
                                                "note": f"one real 2026-11-11 frame: {col} + {dep}"}))
print(len(pairs), [p[0] for p in pairs])
