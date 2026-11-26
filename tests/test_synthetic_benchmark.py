"""The synthetic specimen benchmark as a regression test (the 8-frame subset; scripts/synthetic_benchmark.sh --quick).

Renders the subset if it is not on disk, runs the real crack model + gate + path stage on it, scores it with the
specimen harness and compares with tests/fixtures/synthetic_benchmark_quick.json. Needs the GPU and the checkpoint;
skipped otherwise. Synthetic numbers only.
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import pytest

pytest.importorskip("trimesh")

REPO = Path(__file__).resolve().parents[1]
BASELINE = REPO / "tests" / "fixtures" / "synthetic_benchmark_quick.json"


def _model_ready() -> bool:
    try:
        import torch
        from crackvision.config import load_config
        from crackvision.inference import missing_model_files
        return torch.cuda.is_available() and not missing_model_files(load_config(root=REPO))
    except Exception:  # noqa: BLE001
        return False


def _bench():
    spec = importlib.util.spec_from_file_location("specimen_benchmark", REPO / "tools" / "specimen_benchmark.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_baseline_check_logic():
    b = _bench()
    agg = {"frames": 8, "fp_survivors_total": 1, "registered": 7, "mean": {"main_recall": 0.80, "main_mean_mm": 0.5}}
    base = {"limits": {"mean.main_recall": {"op": ">=", "value": 0.82}, "mean.main_mean_mm": {"op": "<=", "value": 0.55},
                       "fp_survivors_total": {"op": "<=", "value": 0}, "mean.absent": {"op": ">=", "value": 1}}}
    problems = b.check_baseline(agg, base)
    assert len(problems) == 3 and any("main_recall" in p for p in problems) and any("fp_survivors" in p for p in problems)
    made = b.make_baseline({"frames": 8, "fp_survivors_total": 0, "crack_components_rejected_total": 0, "registered": 7,
                            "passed": 3, "mean": {"mask_f1_tol": 0.95, "main_recall": 0.85, "branch_recall": 0.8,
                                                  "main_mean_mm": 0.44, "main_p95_mm": 1.07, "reproj_px": 0.27}},
                           {"label": "synthetic", "frames_dir": "x", "detector": "pipeline", "config_overrides": {},
                            "lift_method": "annulus"})
    assert made["limits"]["mean.main_recall"]["value"] == pytest.approx(0.82)
    assert made["limits"]["fp_survivors_total"]["value"] == 0 and made["frames"] == 8


@pytest.mark.gpu
@pytest.mark.model
@pytest.mark.skipif(not _model_ready(), reason="needs CUDA and the OpenCrack checkpoint")
@pytest.mark.skipif(not BASELINE.is_file(), reason="no quick baseline (scripts/synthetic_benchmark.sh --quick --update)")
def test_quick_synthetic_benchmark_has_not_regressed(tmp_path):
    b = _bench()
    rc = b.main(["--root", str(REPO), "--quick", "--no-overlays", "--tag", "pytest", "--out", str(tmp_path / "eval"),
                 "--check", str(BASELINE)])
    assert rc == 0, "a metric of the quick synthetic benchmark is worse than its stored limit (see the output above)"
    doc = json.loads((tmp_path / "eval" / "summary.json").read_text())
    assert doc["label"] == "synthetic" and doc["groups"]["all"]["frames"] == 8
