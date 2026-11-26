"""tools/arm_run_summary.py on a synthetic runner log: loop gaps, tracking, holding error, flags."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
ms = importlib.util.spec_from_file_location("arm_run_summary", REPO / "tools" / "arm_run_summary.py")
ars = importlib.util.module_from_spec(ms)
ms.loader.exec_module(ars)


def test_summary_of_a_synthetic_log(tmp_path):
    joints = [f"j{i}" for i in range(1, 8)]
    head = ["t_s", "mode", "seg"] + [f"{j}_{k}" for j in joints for k in ("ref", "pos", "vel", "torq", "ff")]
    lines = [",".join(head)]
    t = 0.0
    for i in range(400):
        mode, seg = ("path", 0) if i < 200 else ("final_hold", 1)
        t += 0.045 if i == 300 else 0.005                      # one 45 ms gap while holding
        vals = []
        for j in range(7):
            ref = 0.1 * j
            pos = ref - (0.085 if (j == 1 and i < 200) else 0.03 if j == 1 else 0.0)   # J2 85 mrad moving, 30 holding
            vals += [ref, pos, 0.0, 1.5 * j, 0.0]
        lines.append(",".join([f"{t:.4f}", mode, str(seg)] + [f"{v:.5f}" for v in vals]))
    p = tmp_path / "traj_x_first_1.csv"
    p.write_text("\n".join(lines) + "\n")
    p.with_suffix(".json").write_text(json.dumps({"outcome": "completed", "slow": 2.0, "gravity_model": {"file": "m"}}))
    s = ars.summarise(ars.load_csv(p), json.loads(p.with_suffix(".json").read_text()))
    assert s["outcome"] == "completed" and s["gravity_model"] is True
    assert abs(s["j2_worst_mrad"] - 85.0) < 0.5 and abs(s["loop"]["max_ms"] - 45.0) < 0.5
    hold = [r for r in s["segments"] if r["seg"] == 1][0]
    assert abs(hold["holding_err_mrad"]["j2"] - 30.0) < 0.5
    assert any("J2 tracking" in f for f in s["flags"]) and any("loop gap" in f for f in s["flags"])
    assert ars.main(["--csv", str(p)]) == 0
