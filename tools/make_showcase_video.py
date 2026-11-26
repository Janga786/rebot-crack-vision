#!/usr/bin/env python3
"""tools/make_showcase_video.py — a presentation video of one real smooth run, from its saved data. Nothing moves.

Scenes (1920x1080, 30 fps): title; 1 find the crack (the sweep stops' images with the crack model's mask); 2 plan in
3D (a clip of the 3D view recorded from tools/replay_run.py --layout 3d, optional); 3 trace it (every trace frame
with the mask, the planned trace and the fingertip drawn in, the camera-measured height and distance to the crack,
a growing plot, the 3D clip inset); 4 a real groove (depth below the plate's own surface, live_viz.groove_layers);
results (numbers from the run's own records: smooth_run.json, trace_accuracy.json, the runner log); next steps.

    ./env.sh python tools/make_showcase_video.py --case spec07 --clip3d raw_3d.mp4 --clip3d-trace 80 125 \\
        --clip3d-plan 15 80 --out evidence/.../spec07_showcase.mp4
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))
sys.path.insert(0, str(REPO / "tools"))

from crackvision import crack_trace as ct  # noqa: E402
from crackvision import kinematics  # noqa: E402
from crackvision import live_viz as lv  # noqa: E402
from crackvision.arm_ik import ArmIK  # noqa: E402
from crackvision.recording import _read_depth_png  # noqa: E402

W, H, FPS = 1920, 1080, 30
BG = (12, 15, 21)
PANEL = (22, 27, 36)
INK = (236, 240, 245)
MUTED = (150, 160, 175)
ACCENT = (64, 214, 186)          # teal
CRACK = (255, 72, 72)
PATH = (70, 230, 120)
AIM = (90, 210, 255)
FONT_DIR = Path("/usr/share/fonts/truetype/lato")


def font(weight: str, size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(str(FONT_DIR / f"Lato-{weight}.ttf"), size)


F = {k: font(*v) for k, v in {"title": ("Heavy", 84), "sub": ("Regular", 34), "small": ("Regular", 26),
                               "head": ("Bold", 46), "num": ("Heavy", 72), "label": ("Medium", 28),
                               "chip": ("Bold", 26), "tiny": ("Regular", 22), "stat": ("Heavy", 56)}.items()}


# ---- drawing helpers ------------------------------------------------------------------------------------------------
def canvas() -> Image.Image:
    return _BG_IMG.copy()


def _background() -> Image.Image:
    """A faint vertical gradient, darker at the top."""
    g = np.linspace(0, 1, H)[:, None, None]
    arr = (np.array(BG, float)[None, None, :] + g * np.array([6.0, 9.0, 14.0])).clip(0, 255).astype(np.uint8)
    return Image.fromarray(np.repeat(arr, W, axis=1))


_BG_IMG = _background()


def text(d: ImageDraw.ImageDraw, xy, s: str, f, fill=INK, anchor="la"):
    d.text(xy, s, font=f, fill=fill, anchor=anchor)


def header(im: Image.Image, step: str, title: str, caption: str | None = None):
    d = ImageDraw.Draw(im)
    d.rounded_rectangle([64, 52, 64 + 64, 52 + 64], radius=14, fill=ACCENT)
    text(d, (96, 84), step, F["head"], fill=BG, anchor="mm")
    text(d, (152, 84), title, F["head"], anchor="lm")
    if caption:
        text(d, (W // 2, H - 58), caption, F["sub"], fill=MUTED, anchor="mm")


def chip(d: ImageDraw.ImageDraw, xy, s: str, fill=(0, 0, 0, 170), fg=INK, f=None):
    f = f or F["chip"]
    x, y = xy
    b = d.textbbox((0, 0), s, font=f)
    d.rounded_rectangle([x, y, x + b[2] - b[0] + 28, y + b[3] - b[1] + 20], radius=10, fill=fill)
    d.text((x + 14, y + 8), s, font=f, fill=fg)


def paste_rounded(im: Image.Image, src: Image.Image, xy, radius=18, border=None):
    m = Image.new("L", src.size, 0)
    ImageDraw.Draw(m).rounded_rectangle([0, 0, src.size[0] - 1, src.size[1] - 1], radius=radius, fill=255)
    if border is not None:
        sh = Image.new("RGBA", (src.size[0] + 40, src.size[1] + 40), (0, 0, 0, 0))
        ImageDraw.Draw(sh).rounded_rectangle([20, 24, src.size[0] + 20, src.size[1] + 24], radius=radius,
                                             fill=(0, 0, 0, 140))
        sh = sh.filter(ImageFilter.GaussianBlur(14))
        im.paste(sh, (xy[0] - 20, xy[1] - 20), sh)
    im.paste(src, xy, m)


def overlay_mask(rgb: np.ndarray, mask: np.ndarray | None, alpha=0.55) -> np.ndarray:
    out = rgb.astype(np.float32).copy()
    if mask is not None and mask.any():
        out[mask] = out[mask] * (1 - alpha) + np.array(CRACK) * alpha
        cnt, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        o = out.astype(np.uint8).copy()
        cv2.drawContours(o, cnt, -1, (255, 140, 140), 1, lineType=cv2.LINE_AA)
        return o
    return out.astype(np.uint8)


def draw_aa(img: np.ndarray, fn, ss: int = 3) -> np.ndarray:
    """Antialiased vector overlay: fn(draw, scale) on an ss-times larger RGBA layer, downsampled and composited."""
    h, w = img.shape[:2]
    layer = Image.new("RGBA", (w * ss, h * ss), (0, 0, 0, 0))
    fn(ImageDraw.Draw(layer), ss)
    layer = layer.resize((w, h), Image.LANCZOS)
    base = Image.fromarray(img).convert("RGBA")
    base.alpha_composite(layer)
    return np.asarray(base.convert("RGB"))


def fade(frames: list[Image.Image], n_in=10, n_out=10) -> list[Image.Image]:
    out = []
    for i, f in enumerate(frames):
        a = min(1.0, (i + 1) / n_in) if n_in else 1.0
        b = min(1.0, (len(frames) - i) / n_out) if n_out else 1.0
        k = min(a, b)
        out.append(f if k >= 1 else Image.blend(Image.new("RGB", (W, H), (0, 0, 0)), f, k))
    return out


# ---- the run's data ---------------------------------------------------------------------------------------------------
class Run:
    def __init__(self, case: str):
        self.case = case
        self.out = ct.trace_dir(REPO) / f"{case}_smooth"
        self.rec = json.loads((self.out / "smooth_run.json").read_text())
        self.ev = {e["what"].split(":")[0]: e for e in self.rec["events"]}
        self.events = self.rec["events"]
        acc = json.loads((self.out / "trace_accuracy.json").read_text())
        self.acc_summary, self.acc = acc["summary"], {r["frame"]: r for r in acc["rows"]}
        fdir = self.out / "trace_frames"
        self.fdir = fdir
        sess = json.loads((fdir / "session.json").read_text())
        self.intr, self.ds = sess["color_intrinsics"], float(sess["depth_scale_m_per_unit"])
        from crackvision import geometry
        ci = self.intr
        self.intr_obj = geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"],
                                                              "intrinsics": ci})
        self.frames = []
        for j in sorted(fdir.glob("[0-9]*.json")):
            f = json.loads(j.read_text())
            f["stem"] = j.stem
            self.frames.append(f)
        self.ik = ArmIK()
        _, self.T_opt = ct.camera_frames(kinematics.load_end_effector())
        segs = (self.rec.get("trace") or {}).get("segments") or []
        self.surface = np.array(segs[0]["surface_points_m"]) if segs else None
        self.merged = (self.rec.get("search") or {}).get("merged") or {}
        from importlib import util
        spec = util.spec_from_file_location("ars", REPO / "tools" / "arm_run_summary.py")
        ars = util.module_from_spec(spec)
        spec.loader.exec_module(ars)
        p = ars.newest_for(case)
        meta = json.loads(p.with_suffix(".json").read_text()) if p and p.with_suffix(".json").is_file() else {}
        self.runner = ars.summarise(ars.load_csv(p), meta) if p else {}
        self.sweeps = [e for e in self.events if e["what"].startswith("sweep stop")]
        self.trace_ev = next((e for e in self.events if e["what"].startswith("tracing the crack")), {})
        self._pred = None

    def predictor(self):
        if self._pred is None:
            from crackvision.config import load_config
            from crackvision.live_predictor import LivePredictor
            self._pred = LivePredictor(load_config())
        return self._pred

    def mask(self, rgb):
        return self.predictor().predict_probs(rgb) > 0.5

    def T_cam(self, q):
        return self.ik.fk(np.asarray(q, float)[:6]) @ self.T_opt


def rgb_of(p: Path) -> np.ndarray:
    return np.asarray(Image.open(p).convert("RGB"))


# ---- scenes -----------------------------------------------------------------------------------------------------------
def scene_title(run: Run, seconds=4.5) -> list[Image.Image]:
    im = canvas()
    d = ImageDraw.Draw(im)
    text(d, (W // 2, 420), "Autonomous Crack Inspection", F["title"], anchor="mm")
    d.rounded_rectangle([W // 2 - 60, 482, W // 2 + 60, 488], radius=3, fill=ACCENT)
    text(d, (W // 2, 545), "A 6-axis arm finds a crack with its wrist camera, locates it in 3D and traces it",
         F["sub"], fill=INK, anchor="mm")
    text(d, (W // 2, 600), "reBot B601-DM arm  ·  Intel RealSense D405  ·  nnU-Net crack segmentation", F["small"],
         fill=MUTED, anchor="mm")
    text(d, (W // 2, H - 90), "Real run, 15 November 2026. Every image is from the robot's own camera and logs.",
         F["tiny"], fill=MUTED, anchor="mm")
    return fade([im] * int(seconds * FPS), 18, 14)


def scene_find(run: Run, seconds=8.0) -> list[Image.Image]:
    tiles = []
    for k, e in enumerate(run.sweeps[:3]):
        p = run.out / f"stop_{k:02d}_color.png"
        if not p.is_file():
            continue
        rgb = rgb_of(p)
        ov = overlay_mask(rgb, run.mask(rgb))
        tiles.append((ov, e))
    tw = 580
    th = int(tw * tiles[0][0].shape[0] / tiles[0][0].shape[1])
    gap = (W - 3 * tw) // 4
    y = (H - th - 130) // 2 + 10
    n = int(seconds * FPS)
    out = []
    for i in range(n):
        im = canvas()
        header(im, "1", "Find the crack",
               "The arm sweeps the table. A neural network finds the crack from every viewpoint.")
        d = ImageDraw.Draw(im, "RGBA")
        for j, (ov, e) in enumerate(tiles):
            t0 = 8 + j * 14                                     # staggered entrance
            if i < t0:
                continue
            k = min(1.0, (i - t0) / 12)
            x = gap + j * (tw + gap)
            yy = int(y + (1 - k) * 40)
            tile = Image.fromarray(ov).resize((tw, th), Image.LANCZOS)
            if k < 1:
                tile = Image.blend(Image.new("RGB", tile.size, BG), tile, k)
            paste_rounded(im, tile, (x, yy), border=True)
            text(d, (x, yy + th + 34), f"View {j + 1}", F["label"], fill=MUTED)
            seen = "seen" in e["what"]
            s = (f"crack {e.get('length_mm', '?')} mm  ·  {round(100 * float(e.get('p', 0)))} % confidence" if seen
                 else "no crack")
            chip(d, (x, yy + th + 72), s, fill=(64, 214, 186, 40) if seen else (90, 90, 90, 90),
                 fg=ACCENT if seen else MUTED)
        out.append(im)
    return fade(out, 10, 10)


def clip_frames(path: Path, t_from: float, t_to: float, seconds: float, crop=(0, 27, 1920, 1016)) -> list[np.ndarray]:
    """Frames of a recorded clip between t_from and t_to (s), resampled to `seconds` of output."""
    cap = cv2.VideoCapture(str(path))
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    n_out = int(seconds * FPS)
    want = np.linspace(t_from * fps, t_to * fps, n_out).astype(int)
    cap.set(cv2.CAP_PROP_POS_FRAMES, int(want[0]))
    cur, frame, out = int(want[0]) - 1, None, []
    for w_ in want:
        while cur < w_:
            ok, f = cap.read()
            if not ok:
                break
            frame, cur = f, cur + 1
        if frame is None:
            break
        x, y, cw, ch = crop
        out.append(cv2.cvtColor(frame[y:y + ch, x:x + cw], cv2.COLOR_BGR2RGB))
    cap.release()
    return out


def scene_plan(run: Run, clip: Path | None, t_from: float, t_to: float, seconds=9.0) -> list[Image.Image]:
    if clip is None:
        return []
    frames = clip_frames(clip, t_from, t_to, seconds, crop=(280, 27 + 190, 1220, 650))
    m = run.merged
    out = []
    pw_, ph_ = 1560, int(1560 * 650 / 1220)
    for f in frames:
        im = canvas()
        header(im, "2", "Locate it in 3D and plan the path",
               "Depth from the camera places the crack in 3D; the arm plans its own approach and path.")
        src = Image.fromarray(f).resize((pw_, ph_), Image.LANCZOS)
        paste_rounded(im, src, ((W - pw_) // 2, 150), border=True)
        d = ImageDraw.Draw(im, "RGBA")
        if m:
            chip(d, ((W - pw_) // 2 + 24, 150 + 24),
                 f"crack located: {round(1000 * float(m.get('length_m', 0)))} mm long, from {m.get('n_views', '?')} views",
                 fill=(0, 0, 0, 160), fg=INK)
        legend = [("sweep path", (70, 150, 255)), ("approach", (255, 150, 40)), ("trace", PATH), ("fingertip trail", INK)]
        x = (W - pw_) // 2 + 24
        yb = 150 + ph_
        wsum = sum(70 + d.textlength(n_, font=F["tiny"]) for n_, _ in legend)
        d.rounded_rectangle([x - 12, yb - 64, x + wsum, yb - 18], radius=10, fill=(0, 0, 0, 170))
        for name, col in legend:
            d.rounded_rectangle([x, yb - 52, x + 22, yb - 30], radius=4, fill=col)
            text(d, (x + 32, yb - 41), name, F["tiny"], fill=INK, anchor="lm")
            x += 40 + d.textlength(name, font=F["tiny"]) + 30
        chip(d, ((W + pw_) // 2 - 190, 150 + 24), f"time-lapse {(t_to - t_from) / seconds:.0f}x", fill=(0, 0, 0, 160),
             f=F["tiny"])
        out.append(im)
    return fade(out, 10, 10)


def _registrations(run: Run, frames: list[dict]) -> dict:
    """The plate's pose in every frame (specimen_eval.register_plate, as tools/trace_accuracy.py scores them)."""
    from crackvision import specimen as sp
    from crackvision import specimen_eval as se
    spec = sp.load_specimen(sp.ensure_extracted(REPO / "specimens", "crack_01"))
    out = {}
    for f in frames:
        row = run.acc.get(f["stem"]) or {}
        if not row.get("registered"):
            continue
        rgb = rgb_of(run.fdir / f"{f['stem']}_color.png")
        depth = _read_depth_png(run.fdir / f"{f['stem']}_depth.png")
        try:
            out[f["stem"]] = se.register_plate(rgb, depth, run.ds, run.intr_obj, spec)
        except se.RegistrationError:
            pass
    return out


def scene_trace(run: Run, clip: Path | None, t_from: float, t_to: float, per_frame_s=0.42) -> list[Image.Image]:
    """Everything drawn here is what the CAMERA measured: the crack the network sees (red), the fingertip (fixed in
    the camera, white ring), the point of the plate straight below it and the path that point took (from the plate's
    registration in each frame, the numbers of tools/trace_accuracy.py). Nothing comes from the robot's own model."""
    from crackvision import specimen_eval as se
    allp = [f for f in run.frames if f["state"].get("mode") == "path"]
    level = (run.acc_summary.get("at_hover") or {}).get("hover_level_mm")
    hov = [i for i, f in enumerate(allp) if level is not None and (run.acc.get(f["stem"]) or {}).get("registered")
           and abs(float(run.acc[f["stem"]]["height_mm"]) - level) <= 15.0]
    i0, i1 = (max(0, hov[0] - 1), min(len(allp), hov[-1] + 2)) if hov else (0, len(allp))
    fr = allp[i0:i1]                                      # the trace itself (+ one frame either side)
    if clip is not None and len(allp) > 1:               # the 3D clip window follows the same share of the motion
        span = t_to - t_from
        t_from, t_to = t_from + span * i0 / len(allp), t_from + span * i1 / len(allp)
    regs = _registrations(run, fr)
    tip_cam = np.asarray(json.loads((run.out / "trace_accuracy.json").read_text())["tip_in_camera_m"], float)
    n_each = max(2, int(per_frame_s * FPS))
    xfade = max(1, n_each // 3)
    cw = 1260
    chh = int(cw * 480 / 848)
    cam_xy = (64, 150)
    renders, heights, offs = [], [], []
    trail_mm: list[np.ndarray] = []                       # plate frame, mm: below the fingertip, frame by frame
    plate = json.loads((REPO / "specimens" / "crack_01" / "crack.json").read_text())["plate"]
    for f in fr:
        rgb = rgb_of(run.fdir / f"{f['stem']}_color.png")
        row = run.acc.get(f["stem"]) or {}
        reg = regs.get(f["stem"])
        mask = run.mask(rgb)
        if reg is not None:                               # the network's detection on the plate (what the
            X, Y = se.plate_xy_of_image(run.intr_obj, reg.R, reg.t)     # pipeline's crack filter keeps)
            on = np.isfinite(X) & (X >= -2) & (X <= plate["length_mm"] + 2) & (Y >= -2) & (Y <= plate["width_mm"] + 2)
            mask = mask & on
        base = overlay_mask(rgb, mask, 0.45)
        at_hover = level is None or abs(float(row.get("height_mm", 1e9)) - level) <= 15.0   # trace_accuracy's band
        if reg is not None and row.get("registered") and at_hover:
            trail_mm.append(np.array([row["tip_plate_mm"][0], row["tip_plate_mm"][1], 0.0]))
        rt, ct_ = se.project_points(run.intr_obj, tip_cam[None])
        tip_px = (float(ct_[0]), float(rt[0]))
        trail_px, below_px = [], None
        if reg is not None and trail_mm:
            pts = np.array(trail_mm) / 1000.0
            r_, c_ = se.project_points(run.intr_obj, (reg.R @ pts.T).T + reg.t)
            trail_px = list(zip(c_.astype(float), r_.astype(float)))
            below_px = trail_px[-1] if (row.get("registered") and at_hover) else None

        def vec(d, s, trail_px=trail_px, below_px=below_px, tip_px=tip_px):
            if len(trail_px) > 1:
                d.line([(x * s, y * s) for x, y in trail_px], fill=(255, 255, 255, 235), width=4 * s, joint="curve")
            tx, ty = tip_px[0] * s, tip_px[1] * s
            if below_px is not None:
                bx, by = below_px[0] * s, below_px[1] * s
                d.line([(tx, ty), (bx, by)], fill=AIM + (220,), width=2 * s)
                d.ellipse([bx - 9 * s, by - 9 * s, bx + 9 * s, by + 9 * s], fill=AIM + (255,),
                          outline=(255, 255, 255, 255), width=2 * s)
            d.ellipse([tx - 12 * s, ty - 12 * s, tx + 12 * s, ty + 12 * s], outline=(255, 255, 255, 255), width=3 * s)
        img = draw_aa(base, vec)
        heights.append(float(row["height_mm"]) if row.get("registered") else np.nan)
        offs.append(float(row["cross_track_mm"]) if row.get("registered") else np.nan)
        renders.append(Image.fromarray(img).resize((cw, chh), Image.LANCZOS))
    clip_fr = clip_frames(clip, t_from, t_to, len(renders) * n_each / FPS, crop=(420, 27 + 200, 880, 550)) \
        if clip is not None else []
    out = []
    total = len(renders) * n_each
    for i in range(total):
        k = i // n_each
        a = renders[k]
        r = i % n_each
        if k + 1 < len(renders) and r >= n_each - xfade:
            a = Image.blend(a, renders[k + 1], (r - (n_each - xfade) + 1) / (xfade + 1))
        im = canvas()
        header(im, "3", "Trace it",
               "The fingertip follows the crack. The camera measures where it really went, independent of the robot.")
        paste_rounded(im, a, cam_xy, border=True)
        d = ImageDraw.Draw(im, "RGBA")
        chip(d, (cam_xy[0] + 20, cam_xy[1] + 20), "wrist camera", fill=(0, 0, 0, 150))
        items = (("crack on the plate (neural network)", CRACK), ("fingertip", (255, 255, 255)),
                 ("point below the fingertip", AIM), ("path it took (camera-measured)", (255, 255, 255)))
        lx, ly = cam_xy[0] + 20, cam_xy[1] + chh - 60
        wsum = sum(60 + d.textlength(n_, font=F["tiny"]) for n_, _ in items)
        d.rounded_rectangle([lx - 10, ly - 12, lx + wsum, ly + 36], radius=10, fill=(0, 0, 0, 165))
        for name, col in items:
            d.rounded_rectangle([lx, ly, lx + 22, ly + 22], radius=4 if name != "fingertip" else 11,
                                fill=col + (255,))
            text(d, (lx + 32, ly + 11), name, F["tiny"], fill=INK, anchor="lm")
            lx += 60 + d.textlength(name, font=F["tiny"])
        rx = cam_xy[0] + cw + 48
        rw = W - rx - 64
        hv = [h for h in heights[:k + 1] if np.isfinite(h)]
        ov = [o for o in offs[:k + 1] if np.isfinite(o)]
        text(d, (rx, 172), "MEASURED BY THE CAMERA", F["tiny"], fill=ACCENT)
        text(d, (rx, 210), "fingertip above the surface", F["label"], fill=MUTED)
        text(d, (rx, 245), f"{hv[-1]:.0f} mm" if hv else "–", F["stat"], fill=INK)
        text(d, (rx, 330), "distance from the crack line", F["label"], fill=MUTED)
        text(d, (rx, 365), f"{ov[-1]:.1f} mm" if ov else "–", F["stat"], fill=INK)
        px0, py0, pw, ph = rx, 470, rw, 170
        d.rounded_rectangle([px0, py0, px0 + pw, py0 + ph], radius=12, fill=PANEL + (255,))
        hs = np.array(heights, float)
        lo, hi = 20.0, 90.0
        pts = [(px0 + 14 + (pw - 28) * j / max(len(hs) - 1, 1), py0 + ph - 14 - (ph - 28) * (h - lo) / (hi - lo))
               for j, h in enumerate(hs[:k + 1]) if np.isfinite(h)]
        if len(pts) > 1:
            d.line(pts, fill=ACCENT + (255,), width=4, joint="curve")
        text(d, (px0 + 14, py0 + 10), "height above the surface, mm", F["tiny"], fill=MUTED)
        if clip_fr:
            c = clip_fr[min(i, len(clip_fr) - 1)]
            ins = Image.fromarray(c).resize((rw, int(rw * c.shape[0] / c.shape[1])), Image.LANCZOS)
            paste_rounded(im, ins, (rx, 670), radius=14)
            chip(d, (rx + 12, 682), "the arm", fill=(0, 0, 0, 150), f=F["tiny"])
        out.append(im)
    return fade(out, 10, 12)


def scene_depth(run: Run, seconds=7.0) -> list[Image.Image]:
    fr = [f for f in run.frames if f["state"].get("mode") == "path" and run.acc.get(f["stem"], {}).get("registered")]
    f = fr[len(fr) // 2]
    rgb = rgb_of(run.fdir / f"{f['stem']}_color.png")
    depth = _read_depth_png(run.fdir / f"{f['stem']}_depth.png")
    mask = run.mask(rgb)
    from crackvision.config import load_config
    g = lv.groove_layers(depth, run.ds, run.intr, mask, load_config(), rgb=rgb)
    ys, xs = np.nonzero(mask)
    y0, y1 = max(0, ys.min() - 70), min(rgb.shape[0], ys.max() + 70)
    x0, x1 = max(0, xs.min() - 70), min(rgb.shape[1], xs.max() + 70)
    left = overlay_mask(rgb, None)[y0:y1, x0:x1]
    right = g["image"][y0:y1, x0:x1].copy()
    cand = g["candidates"][y0:y1, x0:x1]
    cnt, _ = cv2.findContours(cand.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cv2.drawContours(right, cnt, -1, (30, 170, 60), 2, lineType=cv2.LINE_AA)
    pw = 860
    ph = int(pw * left.shape[0] / left.shape[1])
    L = Image.fromarray(left).resize((pw, ph), Image.LANCZOS)
    R = Image.fromarray(right).resize((pw, ph), Image.LANCZOS)
    ev = g["evidence"] or {}
    out = []
    for i in range(int(seconds * FPS)):
        im = canvas()
        header(im, "4", "Check it is a real groove",
               "Depth alone sees the groove, so it is a crack, not a printed line or a shadow.")
        y = 200
        paste_rounded(im, L, (64, y), border=True)
        k = min(1.0, max(0.0, (i - 20) / 15))
        Rk = R if k >= 1 else Image.blend(Image.new("RGB", R.size, BG), R, k)
        paste_rounded(im, Rk, (W - 64 - pw, y), border=True)
        d = ImageDraw.Draw(im, "RGBA")
        text(d, (64, y + ph + 40), "Wrist camera", F["label"], fill=MUTED)
        text(d, (W - 64 - pw, y + ph + 40), "Depth relative to the plate's own surface   (red = deeper)", F["label"],
             fill=MUTED)
        if k >= 1 and ev:
            chip(d, (W - 64 - pw, y + ph + 84),
                 f"depth verdict: {ev.get('verdict', '?').upper()}   ·   about {ev.get('below_median_mm', 0):.1f} mm below "
                 f"the surface along the crack", fill=(64, 214, 186, 40), fg=ACCENT)
        out.append(im)
    return fade(out, 10, 10)


def scene_results(run: Run, seconds=9.0) -> list[Image.Image]:
    s = run.acc_summary.get("at_hover") or run.acc_summary.get("all_frames") or {}
    ct_ = s.get("cross_track_mm", {})
    hh = s.get("height_above_top_mm", {})
    seen = [e for e in run.sweeps if "seen" in e["what"]]
    ps = [round(100 * float(e.get("p", 0))) for e in seen]
    whole = float(run.merged.get("length_m", 0)) * 1000
    dur = run.runner.get("duration_s")
    j2 = run.runner.get("j2_worst_mrad")
    tiles = [
        (f"{len(seen)} / {len(run.sweeps)}", "views found the crack", f"{min(ps)}-{max(ps)} % network confidence" if ps else ""),
        (f"{whole:.0f} mm", "crack located in 3D", f"from {run.merged.get('n_views', '?')} camera views"),
        (f"{run.trace_ev.get('length_mm', '?')} mm", "traced automatically", f"in {run.trace_ev.get('seconds', '?')} s"),
        (f"{ct_.get('median', float('nan')):.1f} mm", "median distance from the crack",
         f"max {ct_.get('max', float('nan')):.0f} mm, measured by the camera"),
        (f"{hh.get('median', float('nan')):.0f} mm", "fingertip above the surface", "safety margin while calibrating"),
        (f"{dur / 60:.0f} min {dur % 60:.0f} s" if dur else "–", "search to home, one go",
         f"no faults, worst joint error {j2:.0f} of 100 mrad" if j2 is not None else ""),
    ]
    out = []
    for i in range(int(seconds * FPS)):
        im = canvas()
        d = ImageDraw.Draw(im, "RGBA")
        text(d, (W // 2, 110), "Result of the real run", F["head"], anchor="mm")
        text(d, (W // 2, 160), "All numbers from the robot's logs and the camera's own measurements", F["small"],
             fill=MUTED, anchor="mm")
        tw_, th_ = 520, 240
        gx = (W - 3 * tw_ - 2 * 40) // 2
        for j, (big, lab, sub) in enumerate(tiles):
            t0 = 6 + j * 6
            if i < t0:
                continue
            k = min(1.0, (i - t0) / 10)
            x = gx + (j % 3) * (tw_ + 40)
            y = 240 + (j // 3) * (th_ + 40) + int((1 - k) * 20)
            alpha = int(255 * k)
            d.rounded_rectangle([x, y, x + tw_, y + th_], radius=20, fill=PANEL + (alpha,))
            d.rounded_rectangle([x, y, x + 8, y + th_], radius=4, fill=ACCENT + (alpha,))
            d.text((x + 40, y + 44), big, font=F["num"], fill=INK + (alpha,))
            d.text((x + 40, y + 140), lab, font=F["label"], fill=INK + (alpha,))
            d.text((x + 40, y + 182), sub, font=F["tiny"], fill=MUTED + (alpha,))
        text(d, (W // 2, H - 80), "Test specimen: a 3D-printed plate with a real crack-shaped groove, 2-12 mm deep.",
             F["tiny"], fill=MUTED, anchor="mm")
        out.append(im)
    return fade(out, 10, 12)


def scene_next(seconds=5.0) -> list[Image.Image]:
    im = canvas()
    d = ImageDraw.Draw(im)
    text(d, (W // 2, 330), "Next", F["head"], anchor="mm")
    lines = ["Tighter camera-to-arm calibration (one joint's angle reading under study)",
             "Fingertip closer to the surface as the calibration improves",
             "Stereo depth from the camera's infrared pair to measure crack depth",
             "Real concrete specimens"]
    for j, s in enumerate(lines):
        d.ellipse([560, 420 + j * 72 - 8, 576, 420 + j * 72 + 8], fill=ACCENT)
        text(d, (600, 420 + j * 72), s, F["sub"], anchor="lm")
    return fade([im] * int(seconds * FPS), 12, 18)


# ---- main ---------------------------------------------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--case", required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--clip3d", type=Path, default=None, help="recording of tools/replay_run.py --layout 3d")
    ap.add_argument("--clip3d-plan", type=float, nargs=2, default=(15.0, 80.0), metavar=("FROM", "TO"))
    ap.add_argument("--clip3d-trace", type=float, nargs=2, default=(80.0, 125.0), metavar=("FROM", "TO"))
    ap.add_argument("--crf", type=int, default=20)
    a = ap.parse_args(argv)
    run = Run(a.case)
    scenes = [("title", lambda: scene_title(run)), ("find", lambda: scene_find(run)),
              ("plan", lambda: scene_plan(run, a.clip3d, *a.clip3d_plan)),
              ("trace", lambda: scene_trace(run, a.clip3d, *a.clip3d_trace)),
              ("depth", lambda: scene_depth(run)), ("results", lambda: scene_results(run)), ("next", scene_next)]
    a.out.parent.mkdir(parents=True, exist_ok=True)
    ff = subprocess.Popen(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                           "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset", "slow",
                           "-crf", str(a.crf), "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(a.out)],
                          stdin=subprocess.PIPE)
    total = 0
    for name, make in scenes:
        frames = make()
        for f in frames:
            ff.stdin.write(np.asarray(f, np.uint8).tobytes())
        total += len(frames)
        print(f"  {name}: {len(frames) / FPS:.1f} s", flush=True)
    ff.stdin.close()
    ff.wait()
    print(f"-> {a.out}  ({total / FPS:.1f} s)")
    return ff.returncode


if __name__ == "__main__":
    raise SystemExit(main())
