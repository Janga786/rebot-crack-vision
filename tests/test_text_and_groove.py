"""The two gates added on 2026-11-05: printed text (crackvision.text_veto) and the groove test (crack_filter).

Synthetic rasters for both; and, when the GPU, the checkpoint and the saved frames are here, the 2026-10-30 search
frames themselves: the caption must be rejected at every stop and the crack kept wherever it was in view.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest
from PIL import Image, ImageDraw, ImageFont
from scipy import ndimage

from crackvision import crack_filter as cf
from crackvision import text_veto as tv

REPO = Path(__file__).resolve().parents[1]
H, W = 300, 420
INTR = {"fx": 436.0, "fy": 436.0, "ppx": W / 2, "ppy": H / 2}
SCALE = 1e-4


# ---- text profile ------------------------------------------------------------------------------------------

def text_image(cap_px: float = 3.5, angle_deg: float = 0.0, blur: float = 0.7) -> tuple[np.ndarray, np.ndarray]:
    """(grey image, mask of the line of print): a caption of small print on light paper, drawn large and reduced
    so the letters are `cap_px` tall, as the D405 sees 2 mm print at 25 cm."""
    k = 8
    big = Image.new("L", (W * k, H * k), 232)
    d = ImageDraw.Draw(big)
    size = int(round(cap_px * k / 0.72))
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", size)
    except OSError:
        font = ImageFont.load_default(size)
    text = "Longitudinal crack in rough render. Photo: A. Example, CC BY-SA 4.0, via Wikimedia"
    d.text((40 * k, 140 * k), text, fill=35, font=font)
    x0, y0, x1, y1 = d.textbbox((40 * k, 140 * k), text, font=font)
    band = Image.new("L", big.size, 0)
    ImageDraw.Draw(band).rectangle([x0, y0 - k, x1, y1 + k], fill=255)
    if angle_deg:
        big = big.rotate(angle_deg, resample=Image.BICUBIC, fillcolor=232)
        band = band.rotate(angle_deg, resample=Image.BICUBIC, fillcolor=0)
    gray = np.asarray(big.resize((W, H), Image.LANCZOS), np.float32)
    gray = ndimage.gaussian_filter(gray, blur) + np.random.default_rng(0).normal(0, 1.5, (H, W))
    mask = np.asarray(band.resize((W, H), Image.BILINEAR)) > 100
    return gray.astype(np.float32), mask


def crack_image(wavy: bool = True) -> tuple[np.ndarray, np.ndarray]:
    gray = 180 + np.random.default_rng(1).normal(0, 2.0, (H, W))
    cols = np.arange(40, 380)
    rows = 150 + (22 * np.sin((cols - 40) / 30.0) if wavy else 0 * cols)
    centre = np.zeros((H, W), bool)
    centre[np.rint(rows).astype(int), cols] = True
    mask = ndimage.distance_transform_edt(~centre) <= 2.5
    gray[mask] = 60
    return ndimage.gaussian_filter(gray, 0.7).astype(np.float32), ndimage.binary_dilation(mask, iterations=2)


def _profile(gray, mask):
    rr, cc = np.nonzero(mask)
    r0, r1, c0, c1 = rr.min(), rr.max() + 1, cc.min(), cc.max() + 1
    return tv.axis_profile(gray, mask[r0:r1, c0:c1], r0, c0)


@pytest.mark.parametrize("cap_px,angle", [(3.0, 0.0), (3.5, 0.0), (4.5, 0.0), (3.5, 40.0), (3.5, -25.0)])
def test_a_line_of_small_print_is_text_like(cap_px, angle):
    gray, mask = text_image(cap_px, angle)
    prof = _profile(gray, mask)
    P = tv.TextParams()
    assert prof["straightness"] <= P.profile_max_straightness
    assert prof["dips_per_h"] >= P.profile_min_dips_per_h, prof
    assert tv.is_text_like(prof, None, P)


def test_a_crack_and_a_straight_seam_are_not_text_like():
    P = tv.TextParams()
    for wavy in (True, False):
        gray, mask = crack_image(wavy)
        prof = _profile(gray, mask)
        assert prof["dips_per_h"] < 0.1, prof                    # a continuous dark ridge has no interruptions
        assert not tv.is_text_like(prof, None, P)
    assert _profile(*crack_image(True))["straightness"] > P.profile_max_straightness      # and a crack is not straight
    assert tv.axis_profile(np.zeros((20, 20), np.float32), np.zeros((5, 5), bool)) is None


def test_the_gate_rejects_text_and_can_be_switched_off():
    gray, mask = text_image(3.5)
    prob = np.zeros((H, W), np.float32)
    prob[mask] = 0.95
    depth = np.full((H, W), 2500, np.uint16)
    kw = dict(gray=gray, depth_u16=depth, depth_scale=SCALE, intrinsics=INTR)
    on = cf.analyse(prob, cf.FilterParams(), **kw)
    assert [c["reject_reasons"] for c in on.components] == [["text_like"]] and not on.accepted
    assert on.components[0]["text_profile"]["dips_per_h"] > 0.4
    off = cf.analyse(prob, cf.FilterParams(text_veto=False), **kw)
    assert off.components[0]["accepted"] and off.components[0]["text_profile"] is not None   # measured either way
    no_gray = cf.analyse(prob, cf.FilterParams(), depth_u16=depth, depth_scale=SCALE, intrinsics=INTR)
    assert "text" in no_gray.summary["gates_skipped"] and no_gray.components[0]["text_profile"] is None


def test_params_come_from_the_config_sections():
    P = cf.FilterParams.from_config({"crack_filter": {"text_veto": False, "groove_filter": True, "groove_sigma": 4.0},
                                     "text_veto": {"profile_min_dips_per_h": 0.5, "regions": True}})
    assert P.text_veto is False and P.groove_filter is True and P.groove_sigma == 4.0
    assert P.text.profile_min_dips_per_h == 0.5 and P.text.regions is True
    d = cf.FilterParams()
    assert d.text_veto is True and d.groove_filter is False          # defaults: text on, groove off (paper prints)
    doc = cf.to_doc(cf.analyse(np.zeros((40, 40), np.float32), P), P)
    json.dumps(doc)                                                   # the table stays serialisable


def test_text_row_detector_finds_a_clear_line_and_nothing_in_texture():
    gray, mask = text_image(4.5)
    lines, tmask = tv.find_text_lines(gray, tv.TextParams(min_blobs=6, min_uniformity=3.0))
    assert len(lines) >= 1 and (tmask & mask).sum() > 0.5 * mask.sum()
    rough = 150 + ndimage.gaussian_filter(np.random.default_rng(2).normal(0, 60, (H, W)), 1.2)
    assert tv.find_text_lines(rough.astype(np.float32))[0] == []


# ---- groove ------------------------------------------------------------------------------------------------

def groove_scene(width_px: float, groove_mm: float, raised_mm: float = 0.0, hole: bool = False, noise_mm: float = 0.15):
    """A wavy dark line on a flat surface 0.20 m away, `groove_mm` lower (or `raised_mm` higher) than it."""
    rng = np.random.default_rng(3)
    cols = np.arange(40, 380)
    rows = np.rint(150 + 22 * np.sin((cols - 40) / 30.0)).astype(int)
    centre = np.zeros((H, W), bool)
    centre[rows, cols] = True
    dist = ndimage.distance_transform_edt(~centre)
    dark = dist <= width_px / 2
    gray = (175 + rng.normal(0, 2, (H, W))).astype(np.float32)
    gray[dark] = 55
    gray = ndimage.gaussian_filter(gray, 0.6)
    mask = dist <= width_px / 2 + 2.0                               # the model's mask is fatter than the dark line
    prob = np.zeros((H, W), np.float32)
    prob[mask] = 0.95
    z = np.full((H, W), 0.20) + rng.normal(0, noise_mm * 1e-3, (H, W))
    z[dark] += groove_mm * 1e-3 - raised_mm * 1e-3
    d16 = np.round(z / SCALE).astype(np.uint16)
    if hole:
        d16[dark] = 0
    return prob, gray, d16


def _one(prob, gray, d16, **kw):
    res = cf.analyse(prob, cf.FilterParams(text_veto=False, **kw), gray=gray, depth_u16=d16, depth_scale=SCALE, intrinsics=INTR)
    assert len(res.components) == 1
    return res.components[0]


def test_a_real_groove_is_verified():
    c = _one(*groove_scene(width_px=8, groove_mm=4.0), groove_filter=True)
    g = c["groove"]
    assert g["verdict"] == "verified" and c["accepted"] and "depth_unverified" not in c["flags"]
    assert g["p90_mm"] == pytest.approx(4.0, abs=0.6)
    assert g["threshold_mm"] == pytest.approx(max(3.0 * 5.46 * 0.2 ** 2, 1.0), abs=0.01)     # 3 sigma of the measured noise, >= 1 mm
    far = _one(*groove_scene(width_px=8, groove_mm=4.0), groove_filter=True, working_range_m=(0.07, 0.6))
    assert far["groove"]["threshold_mm"] >= 1.0


def test_a_flat_dark_line_is_rejected_only_when_the_filter_is_on():
    scene = groove_scene(width_px=8, groove_mm=0.0)
    off = _one(*scene)                                               # default: measured, reported, not enforced
    assert off["groove"]["verdict"] == "flat" and off["accepted"]
    on = _one(*scene, groove_filter=True)
    assert on["reject_reasons"] == ["no_groove"] and not on["accepted"]


def test_a_raised_object_is_rejected_as_raised():
    c = _one(*groove_scene(width_px=8, groove_mm=0.0, raised_mm=3.0), groove_filter=True)
    assert c["groove"]["verdict"] == "raised" and "raised" in c["reject_reasons"]


def test_narrow_or_depthless_lines_are_unverified_not_rejected():
    narrow = _one(*groove_scene(width_px=2, groove_mm=0.0), groove_filter=True)
    assert narrow["groove"]["verdict"] == "unverified_narrow" and narrow["accepted"]
    assert "depth_unverified" in narrow["flags"]
    # a groove the camera returns no depth in: the fat mask's fringe has depth, the dark line does not
    holes = cf.analyse(*(lambda p, g, d: (p,))(*groove_scene(width_px=10, groove_mm=5.0, hole=True)),
                       cf.FilterParams(text_veto=False, groove_filter=True, groove_min_valid_fraction=0.6),
                       gray=groove_scene(width_px=10, groove_mm=5.0, hole=True)[1],
                       depth_u16=groove_scene(width_px=10, groove_mm=5.0, hole=True)[2], depth_scale=SCALE,
                       intrinsics=INTR).components[0]
    assert holes["groove"]["verdict"] == "unverified_no_depth" and holes["accepted"]
    strict = _one(*groove_scene(width_px=2, groove_mm=0.0), groove_filter=True, groove_require_verified=True)
    assert strict["reject_reasons"] == ["groove_unverified"]


def test_without_depth_the_groove_gate_is_skipped_and_named():
    prob, gray, _ = groove_scene(width_px=8, groove_mm=0.0)
    res = cf.analyse(prob, cf.FilterParams(text_veto=False, groove_filter=True), gray=gray)
    assert "groove" in res.summary["gates_skipped"] and res.components[0]["groove"] is None
    assert res.components[0]["accepted"]


# ---- the saved 2026-10-30 frames (GPU + checkpoint + the frames) --------------------------------------------------

def _model_ready() -> bool:
    try:
        import torch
        from crackvision.config import load_config
        from crackvision.inference import missing_model_files
        return torch.cuda.is_available() and not missing_model_files(load_config(root=REPO))
    except Exception:  # noqa: BLE001
        return False


SEARCH = REPO / "data/crack_trace/print01_search"
SESSION = REPO / "data/recordings/preflight_20261030T184653Z/session.json"
LABELS = REPO / "tools/validate_saved_frames.labels.json"


@pytest.mark.gpu
@pytest.mark.model
@pytest.mark.skipif(not _model_ready(), reason="needs CUDA and the OpenCrack checkpoint")
@pytest.mark.skipif(not ((SEARCH / "stop_00_color.png").is_file() and SESSION.is_file()),
                    reason="the 2026-10-30 search frames are not here")
def test_the_oct30_caption_is_rejected_and_the_crack_kept():
    from crackvision.config import load_config
    from crackvision.live_predictor import LivePredictor
    from crackvision.recording import _read_depth_png
    cfg = load_config(root=REPO)
    predictor = LivePredictor(cfg)
    intr = json.loads(SESSION.read_text())["color_intrinsics"]
    labels = json.loads(LABELS.read_text())
    before, after = cf.FilterParams.from_config(cfg), cf.FilterParams.from_config(cfg)
    before.text_veto, after.text_veto = False, True
    before.groove_filter = after.groove_filter = False      # this test is about the text veto alone
    seen_text = seen_crack = 0
    for k in range(4):
        tag = f"stop_{k:02d}"
        rgb = np.asarray(Image.open(SEARCH / f"{tag}_color.png").convert("RGB"))
        depth = _read_depth_png(SEARCH / f"{tag}_depth.png")
        prob = predictor.predict_probs(rgb)
        kw = dict(gray=cf.to_gray(rgb), depth_u16=depth, depth_scale=SCALE, intrinsics=intr)
        was, now = cf.analyse(prob, before, **kw), cf.analyse(prob, after, **kw)
        for c0, c1 in zip(was.components, now.components):
            what = labels[tag].get(str(c1["id"]), "")
            if what == "caption text":
                seen_text += 1
                assert c0["accepted"], f"{tag}: the caption passed every gate on 2026-10-30"
                assert c1["reject_reasons"] == ["text_like"], (tag, c1["text_profile"])
            elif what == "crack":
                seen_crack += 1
                assert c0["accepted"] and c1["accepted"], (tag, c1["reject_reasons"], c1["text_profile"])
    assert seen_text == 4 and seen_crack == 3
