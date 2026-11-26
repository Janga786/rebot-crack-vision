#!/usr/bin/env python3
"""tools/trace_correction_basis_check.py — the trace-correction basis (crackvision.trace_tracker_live.correction_basis)
on a real trace segment, both methods, with the forward-kinematics check. Read-only; nothing is sent anywhere.

For spec07's recorded trace (tilt 0, data/crack_trace/spec07_smooth/seg_004.json) and the same crack replanned at
--trace-tilt 30 (as tests/test_smooth_run_options.py plans it): per method ("pose": orientation held, "position":
position rows only) the joint offset per mm, the gripper rotation per mm, the Jacobian's condition number along the
window, and FK(q + c basis_c + h basis_h) - FK(q) against the wanted (c, h) for |c| <= 5, 0 <= h <= 5 mm at every point.

    ./env.sh python tools/trace_correction_basis_check.py [--out DIR]
"""

from __future__ import annotations

import argparse
import json
import logging
import os
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--out", type=Path, default=None)
    p.add_argument("--case", default="spec07")
    a = p.parse_args(argv)
    os.environ.setdefault("CRACKVISION_END_EFFECTOR", str(REPO / "config" / "robot" / "end_effector.handeye_20261115.yaml"))
    from crackvision import crack_trace as ct
    from crackvision import kinematics
    from crackvision import smooth_run as sr
    from crackvision import trace_tracker as tt
    from crackvision import trace_tracker_live as ttl
    from crackvision.arm_ik import ArmIK
    import yaml
    run = REPO / "data" / "crack_trace" / f"{a.case}_smooth"
    rec = json.loads((run / "smooth_run.json").read_text())
    ee_path = kinematics.end_effector_path(REPO)
    ee = kinematics.load_end_effector(ee_path)
    _, T_opt = ct.camera_frames(ee)
    tip = np.asarray(yaml.safe_load(ee_path.read_text())["tool"]["observed_in_camera_optical_m"], float)
    ik = ArmIK(end_effector=ee)
    seg = json.loads((run / "seg_004.json").read_text())
    t0 = np.array([pt["t_s"] for pt in seg["points"]])
    q0 = np.array([pt["positions"] for pt in seg["points"]])
    plans = {"tilt0 (recorded spec07 trace)": (t0, q0, tt.PlannedTrace.from_smooth_run(rec))}
    doc = json.loads((REPO / "data" / "paths3d" / f"{a.case}_paths3d.json").read_text())
    q_start = np.array(json.loads((run / "seg_003.json").read_text())["points"][-1]["positions"])
    args = sr.build_parser().parse_args(["--case", "x", "--chain-dir", "c", "--state-file", "s", "--first", "f",
                                         "--hover-m", "0.04", "--hover-sigma-k", "2", "--trace-tilt", "30"])
    sel = (rec.get("trace") or {}).get("selection") or {}
    t30, q30, plan30 = ct.plan_trace(doc, **sr.trace_plan_kwargs(args, q_start, sel.get("paths_component", 0),
                                                                 logging.getLogger("x")))
    plans["tilt30 (spec07 crack replanned)"] = (t30, q30, tt.PlannedTrace.from_smooth_run({"trace": plan30}))
    out = {}
    for name, (t, q, plan) in plans.items():
        out[name] = {}
        for method in ("pose", "position"):
            block, diag = ttl.correction_basis(ik, T_opt, tip, t, q, plan, method=method)
            chk = ttl.check_basis(block, ik, T_opt, tip, q, plan)
            out[name][method] = {"diag": diag, "check": chk}
            print(f"{name} / {method}: window {diag['window_s']} s, cond max {diag['cond_max']} median "
                  f"{diag['cond_median']}; |dq| per mm c {diag['dq_per_mm_mrad']['c_median']}..{diag['dq_per_mm_mrad']['c_max']} "
                  f"mrad, h {diag['dq_per_mm_mrad']['h_median']}..{diag['dq_per_mm_mrad']['h_max']} mrad; rotation per mm "
                  f"c {diag['rotation_per_mm_mrad']['c_max']} h {diag['rotation_per_mm_mrad']['h_max']} mrad; "
                  f"FK error max {chk['max_error_mm_window']} mm (plateau {chk['max_error_mm_plateau']}), outside "
                  f"{chk['max_displacement_outside_mm']} mm, gripper rotation max {chk['max_rotation_mrad']} mrad")
            print(f"    per-joint max mrad/mm  c {diag['per_joint_max_mrad_per_mm']['c']}  h {diag['per_joint_max_mrad_per_mm']['h']}")
    if a.out:
        a.out.mkdir(parents=True, exist_ok=True)
        (a.out / "trace_correction_basis_check.json").write_text(json.dumps(out, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
