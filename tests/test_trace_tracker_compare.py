"""tools/trace_tracker_compare.py on synthetic eval JSON + frames JSON fixtures (no model, no data)."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
_s = importlib.util.spec_from_file_location("ttc", REPO / "tools" / "trace_tracker_compare.py")
ttc = importlib.util.module_from_spec(_s)
_s.loader.exec_module(ttc)


def row(c_true, h_true, c_joint, h_joint, c_meas, h_meas, on=True):
    return {"on_trace": on, "c_true": c_true, "h_true": h_true, "c_joint": c_joint, "h_joint": h_joint,
            "c_meas": c_meas, "h_meas": h_meas}


def write(folder: Path, cases: dict) -> Path:
    """cases: name -> (hover, rows). Writes trace_tracker_eval.json + <case>_frames.json."""
    folder.mkdir(parents=True, exist_ok=True)
    rep = {"cases": {}}
    for name, (hover, rows) in cases.items():
        (folder / f"{name}_frames.json").write_text(json.dumps({"case": name, "hover_target_mm": hover, "rows": rows}))
        rep["cases"][name] = {"measurement_accuracy": {"on_trace_frames": sum(r["on_trace"] for r in rows)}}
    p = folder / "trace_tracker_eval.json"
    p.write_text(json.dumps(rep))
    return p


# A: true cross-track 1,2,3,4 ; joint 0.5,1,1.5,2 ; meas 1.5,2,2.5,5 ; heights (hover 10) 12,11,10,13 -> 2,1,0,3
A = (10.0, [row(1, 12, 0.5, 2, 1.5, 12), row(2, 11, 1, 1, 2, 11), row(3, 10, 1.5, 0, 2.5, 10), row(4, 13, 2, 3, 5, 13),
            row(9, 99, 9, 9, 9, 99, on=False)])
# B: one frame without truth (None), hover 20: true 6 -> -2, 8 -> 0 ; cross-track -2, 6
B = (20.0, [row(-2, 18, -1, -2, -2, 18), row(6, 20, 3, 0, 7, 21), row(None, None, 0, 0, 1, 20)])


def test_single_group_stats_by_hand(tmp_path):
    p = write(tmp_path, {"a": A})
    res = ttc.compare([f"g1={p}:a", f"g2={p}:a"])
    s = res["groups"]["g1"]["stats"]["cross_track"]
    assert (s["on_trace"], s["with_truth"]) == (4, 4)          # the off-trace row is out
    assert s["true_mean"] == 2.5
    assert s["true_sd"] == pytest.approx(np.std([1, 2, 3, 4]), abs=0.005)      # 1.12
    assert s["true_rms"] == pytest.approx(np.sqrt(30 / 4), abs=0.005)           # 2.74
    assert s["true_median_abs"] == 2.5
    assert s["true_p95_abs"] == pytest.approx(3.85, abs=0.005)
    assert s["joint_rms"] == pytest.approx(np.sqrt((0.25 + 1 + 2.25 + 4) / 4), abs=0.005)
    assert s["rest_mean"] == 1.25 and s["rest_sd"] == pytest.approx(np.std([.5, 1, 1.5, 2]), abs=0.005)
    assert s["var_explained_by_joint"] == pytest.approx(1 - 0.3125 / 1.25, abs=0.005)   # rest var / true var
    assert s["meas_frames"] == 4
    assert s["meas_rms_vs_truth"] == pytest.approx(np.sqrt((0.25 + 0 + 0.25 + 1) / 4), abs=0.005)
    h = res["groups"]["g1"]["stats"]["height"]            # height is relative to the case's hover (10)
    assert h["true_mean"] == 1.5 and h["true_median_abs"] == 1.5


def test_pooling_two_cases_and_grouping(tmp_path):
    p = write(tmp_path / "x", {"a": A, "b": B})
    res = ttc.compare([f"pooled={p}:a,b", f"onlyb={p}:b_smooth"])
    c = res["groups"]["pooled"]["stats"]["cross_track"]
    assert (c["on_trace"], c["with_truth"]) == (7, 6)           # b's frame without truth counts on the trace only
    assert c["true_mean"] == pytest.approx((1 + 2 + 3 + 4 - 2 + 6) / 6, abs=0.005)
    assert c["true_median_abs"] == 2.5                           # |.| = 1,2,3,4,2,6 -> sorted 1,2,2,3,4,6
    assert c["meas_frames"] == 6
    h = res["groups"]["pooled"]["stats"]["height"]
    assert h["true_mean"] == pytest.approx((2 + 1 + 0 + 3 - 2 + 0) / 6, abs=0.005)    # hover removed per case
    assert res["groups"]["onlyb"]["stats"]["cross_track"]["with_truth"] == 2
    assert res["groups"]["onlyb"]["cases"] == ["b"]


def test_two_files_and_outputs(tmp_path, capsys):
    p1, p2 = write(tmp_path / "one", {"a": A}), write(tmp_path / "two", {"b": B})
    out = tmp_path / "out"
    assert ttc.main(["--a", f"base={p1}:a", "--b", f"new={p2}:b", "--out", str(out)]) == 0
    text = capsys.readouterr().out
    assert "cross_track (mm)" in text and "height (mm)" in text and "| base | new |" in text.replace("quantity | ", "")
    assert (out / "trace_tracker_compare.md").read_text().count("| true offset mean |") == 2
    js = json.loads((out / "trace_tracker_compare.json").read_text())
    assert list(js["groups"]) == ["base", "new"]


def test_missing_case_is_a_clear_error(tmp_path, capsys):
    p = write(tmp_path, {"a": A})
    with pytest.raises(ttc.CompareError, match=r"case 'zzz' is not in .*it has: a"):
        ttc.compare([f"x={p}:a", f"y={p}:zzz"])
    assert ttc.main(["--a", f"x={p}:a", "--b", f"y={p}:zzz"]) == 2
    assert "zzz" in capsys.readouterr().err


def test_other_errors(tmp_path):
    p = write(tmp_path, {"a": A})
    (tmp_path / "a_frames.json").unlink()
    with pytest.raises(ttc.CompareError, match="a_frames.json"):
        ttc.compare([f"x={p}:a", f"y={p}:a"])
    with pytest.raises(ttc.CompareError, match="at least two"):
        ttc.compare([f"x={p}:a"])
    with pytest.raises(ttc.CompareError, match="expected LABEL"):
        ttc.parse_group("nolabel")
    with pytest.raises(ttc.CompareError, match="no such file"):
        ttc.compare([f"x={tmp_path / 'no.json'}:a", f"y={p}:a"])
