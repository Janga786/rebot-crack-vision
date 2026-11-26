"""crackvision.text_veto — tell a line of small print from a crack, without reading it.

On 2026-10-30 the search's final pick was the photo-credit caption under the crack photo: at 0.58 mm per pixel a
line of 2 mm print is a thin dark stripe on a light flat surface, 135-150 mm long, and it passed every gate of
`crackvision.crack_filter`. The letters are three or four pixels tall there, far too small for an OCR engine, so
this module uses what still distinguishes print at that scale:

  text lines   (whole frame) small dark blobs (a word, or a few letters run together) of similar height, in a
               straight row with word-sized gaps, on a background that is uniform compared with their contrast.
               `find_text_lines` returns the rows and a mask of the bands they occupy.
  row profile  (one component) the darkness along the component's own axis. A crack is a continuous dark ridge; a
               line of print goes dark-light-dark at letter and word spacing. `axis_profile` measures how deep
               and how frequent those interruptions are, and how straight the component is.

`crack_filter` rejects a component (`text_like`) when it is straight and its own profile is print-like. That test
is what works at this scale: on the saved frames it separates every caption component from every crack component
(docs/OVERNIGHT_2026-11-05.md has the numbers). The row detector is the classical text-region approach and is kept
as an option (`text_veto.regions: true`): with letters this small it found the caption in 3 of 6 saved real views
and, with looser settings, also "found" rows in rough texture, so it is off by default and strict when on. The
profile is written into the component table whether or not the veto is on.

Limits: handwriting, very large print (letters several mm tall resolve as separate components and are handled by the
length gate), and print on a strongly textured background are not covered. Nothing here is specific to Latin script,
but only Latin print has been tried.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np
from scipy import ndimage


@dataclass
class TextParams:
    hat_px: int = 9                       # black-hat kernel: dark features narrower than this
    blob_min_contrast: float = 14.0       # grey levels above the local background (black-hat response)
    blob_rel_contrast: float = 0.30       # ... and at least this share of the frame's 99.5th percentile response
    min_blob_h: float = 1.5               # blob short side, px
    max_blob_h: float = 14.0
    max_blob_aspect: float = 14.0         # longer than this x its height: a line, a crack, not a word
    min_blobs: int = 8                    # blobs in a row before it counts as a line of print
    max_gap_h: float = 4.0                # gap between neighbours along the row, in row heights
    max_height_ratio: float = 2.0         # neighbours' heights
    max_offset_h: float = 0.7             # a blob's distance from the row's axis, in row heights
    min_length_h: float = 8.0             # a row is at least this many heights long
    fill_range: tuple[float, float] = (0.25, 0.97)    # share of the row's length that is ink (words nearly touch when blurred)
    max_height_cv: float = 0.45
    min_uniformity: float = 4.0           # blob contrast / background std beside the row
    pad_h: float = 1.0                    # the mask band extends this many heights beyond the blobs
    regions: bool = False                 # run find_text_lines in the gate (off: it misses most small print, see module doc)
    veto_overlap: float = 0.5             # share of a component inside text bands that makes it text
    # row profile of one component (thresholds from the 2026-11-05 measurements, docs/OVERNIGHT_2026-11-05.md)
    profile_min_len_px: int = 40
    profile_max_straightness: float = 0.42    # sideways spread / thickness: 0.29 is a straight bar; print 0.30-0.38
    profile_min_dips_per_h: float = 0.40      # interruptions per row height of length: print 0.52-1.11, cracks <= 0.25
    profile_min_dip_depth: float = 0.30       # the typical interruption returns this far toward the background
    profile_min_contrast: float = 6.0         # grey levels between the ink and the background beside the row

    @classmethod
    def from_config(cls, cfg: Any) -> "TextParams":
        raw = cfg if isinstance(cfg, dict) else (getattr(cfg, "raw", {}) or {})
        section = dict(raw.get("text_veto", {}) or {})
        known = {f for f in cls.__dataclass_fields__}
        kw = {k: v for k, v in section.items() if k in known}
        if "fill_range" in kw:
            kw["fill_range"] = tuple(float(v) for v in kw["fill_range"])
        return cls(**kw)


def _black_hat(gray: np.ndarray, k: int) -> np.ndarray:
    k = int(k) | 1
    return cv2.morphologyEx(np.ascontiguousarray(gray, np.float32), cv2.MORPH_BLACKHAT,
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))


def dark_blobs(gray: np.ndarray, P: TextParams) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(blobs (N, 6) [row, col, length, height, angle_rad, contrast], label image, black-hat response)."""
    hat = _black_hat(gray, P.hat_px)
    level = max(P.blob_min_contrast, P.blob_rel_contrast * float(np.percentile(hat, 99.5)))
    n, labels, stats, cents = cv2.connectedComponentsWithStats((hat >= level).astype(np.uint8), connectivity=8)
    out = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if area < 3 or max(w, h) > 12 * P.max_blob_h:
            continue
        sub = labels[y:y + h, x:x + w] == i
        rr, cc = np.nonzero(sub)
        if len(rr) >= 5:
            (_, _), (a, b), ang = cv2.minAreaRect(np.stack([cc, rr], axis=1).astype(np.float32))
            length, height = max(a, b) + 1.0, min(a, b) + 1.0
            theta = math.radians(ang if a >= b else ang + 90.0)
        else:
            length, height, theta = float(max(w, h)), float(min(w, h)), 0.0 if w >= h else math.pi / 2
        if not (P.min_blob_h <= height <= P.max_blob_h) or length > P.max_blob_aspect * height:
            continue
        out.append((cents[i][1], cents[i][0], length, height, theta, float(hat[y:y + h, x:x + w][sub].mean())))
    return np.array(out, dtype=np.float64).reshape(-1, 6), labels, hat


def find_text_lines(gray: np.ndarray, params: TextParams | None = None) -> tuple[list[dict], np.ndarray]:
    """Rows of print in a grey image: ([{"p0", "p1" (row, col), "height_px", "blobs", "fill", "uniformity"}], mask).
    The mask is the union of the rows' bands (their length, their height padded by pad_h on every side)."""
    P = params or TextParams()
    gray = np.asarray(gray, np.float32)
    blobs, _, hat = dark_blobs(gray, P)
    mask = np.zeros(gray.shape, bool)
    lines: list[dict] = []
    n = len(blobs)
    if n < P.min_blobs:
        return lines, mask
    pos, length, height = blobs[:, :2], blobs[:, 2], blobs[:, 3]
    used = np.zeros(n, bool)
    from scipy.spatial import cKDTree
    tree = cKDTree(pos)
    pairs = tree.query_pairs(r=float(np.percentile(height, 90)) * (P.max_gap_h + 6.0), output_type="ndarray")
    cands: list[tuple[int, np.ndarray, np.ndarray, np.ndarray, float]] = []
    for i, j in pairs:
        hm = 0.5 * (height[i] + height[j])
        if max(height[i], height[j]) / max(min(height[i], height[j]), 1e-6) > P.max_height_ratio:
            continue
        d = pos[j] - pos[i]
        dist = float(np.linalg.norm(d))
        if dist < 1e-6 or dist > 0.5 * (length[i] + length[j]) + P.max_gap_h * hm:
            continue
        u = d / dist
        rel = pos - pos[i]
        along, across = rel @ u, rel @ np.array([-u[1], u[0]])
        near = (np.abs(across) <= P.max_offset_h * hm) & (height <= P.max_height_ratio * hm) \
            & (height >= hm / P.max_height_ratio)
        idx = np.flatnonzero(near)
        order = idx[np.argsort(along[idx])]
        # the run of neighbours (gap test) that contains the seed pair
        a = along[order]
        gaps = (a[1:] - 0.5 * length[order][1:]) - (a[:-1] + 0.5 * length[order][:-1])
        breaks = np.flatnonzero(gaps > P.max_gap_h * hm)
        k = int(np.flatnonzero(order == i)[0])
        lo = breaks[breaks < k].max() + 1 if (breaks < k).any() else 0
        hi = breaks[breaks >= k].min() if (breaks >= k).any() else len(order) - 1
        run = order[lo:hi + 1]
        if len(run) >= P.min_blobs and j in run:
            cands.append((len(run), run, u, pos[i], hm))
    cands.sort(key=lambda c: -c[0])
    for _, run, u, origin, hm in cands:
        run = run[~used[run]]
        if len(run) < P.min_blobs:
            continue
        # refit the axis through the run, then test it as a row of print
        c = pos[run].mean(axis=0)
        _, _, vt = np.linalg.svd(pos[run] - c, full_matrices=False)
        u = vt[0]
        nrm = np.array([-u[1], u[0]])
        along, across = (pos[run] - c) @ u, (pos[run] - c) @ nrm
        hmed = float(np.median(height[run]))
        s0, s1 = float((along - 0.5 * length[run]).min()), float((along + 0.5 * length[run]).max())
        L = s1 - s0
        fill = float(length[run].sum() / max(L, 1e-6))
        if (np.sqrt(np.mean(across ** 2)) > P.max_offset_h * hmed or L < P.min_length_h * hmed
                or not P.fill_range[0] <= fill <= P.fill_range[1]
                or float(height[run].std() / max(height[run].mean(), 1e-6)) > P.max_height_cv):
            continue
        p0, p1 = c + s0 * u, c + s1 * u
        band = _band_mask(gray.shape, p0, p1, hmed * (0.5 + P.pad_h))
        ring = _band_mask(gray.shape, p0, p1, hmed * (0.5 + P.pad_h + 2.0)) & ~band
        if ring.sum() < 20:
            continue
        uniformity = float(np.median(blobs[run, 5]) / max(float(gray[ring].std()), 1.0))
        if uniformity < P.min_uniformity:
            continue
        used[run] = True
        mask |= band
        lines.append({"p0": [round(float(p0[0]), 1), round(float(p0[1]), 1)],
                      "p1": [round(float(p1[0]), 1), round(float(p1[1]), 1)], "height_px": round(hmed, 2),
                      "length_px": round(L, 1), "blobs": int(len(run)), "fill": round(fill, 3),
                      "uniformity": round(uniformity, 2)})
    return lines, mask


def _band_mask(shape: tuple[int, int], p0: np.ndarray, p1: np.ndarray, half_width: float) -> np.ndarray:
    """Pixels within half_width of the segment p0-p1 ((row, col) points)."""
    m = np.zeros(shape, np.uint8)
    cv2.line(m, (int(round(p0[1])), int(round(p0[0]))), (int(round(p1[1])), int(round(p1[0]))), 1,
             thickness=max(1, int(round(2 * half_width))))
    return m.astype(bool)


def axis_profile(gray: np.ndarray, comp: np.ndarray, r0: int = 0, c0: int = 0, min_contrast: float = 6.0) -> dict | None:
    """The darkness along a component's own (straight) axis.

    `comp` is the component's mask (a crop at (r0, c0) of the full image `gray`). Its pixels are projected on their
    principal axis; for each 1-px step along it the darkest of the central rows is taken; the profile is compared
    with the background, which is the 75th percentile of the grey levels in a ring just outside the component (so a
    dark neighbour on one side, the table next to a sheet, does not count as background).
    Returns {"straightness", "dips_per_h", "dip_depth", "contrast", "height_px", "length_px"}, or None for a
    component that is too short to say. `straightness` is the sideways spread of the pixels in units of the
    component's thickness (0.29 for a straight bar); `dips_per_h` counts returns toward the background per row
    height of length; `dip_depth` is how far (0-1) the typical return goes."""
    gray = np.asarray(gray, np.float32)
    rr, cc = np.nonzero(comp)
    if len(rr) < 20:
        return None
    pts = np.stack([rr + r0, cc + c0], axis=1).astype(np.float64)
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    u, nrm = vt[0], vt[1]
    along, across = (pts - c) @ u, (pts - c) @ nrm
    L = float(along.max() - along.min())
    if L < 20:
        return None
    height = float(len(pts) / L)                              # mean thickness, px
    straight = float(np.sqrt(np.mean(across ** 2)) / max(height, 1.0))
    s = np.arange(math.floor(along.min()), math.ceil(along.max()) + 1)
    half = max(1, int(round(height / 2)))
    offs = np.arange(-half, half + 1)
    # a slowly varying centre line (the component may bend a little): the median offset in a sliding window
    order = np.argsort(along)
    a_sorted, x_sorted = along[order], across[order]
    win = max(6.0, 2 * height)
    lo = np.searchsorted(a_sorted, s - win)
    hi = np.searchsorted(a_sorted, s + win)
    centre = np.array([float(np.median(x_sorted[i:j])) if j > i else 0.0 for i, j in zip(lo, hi)])
    samp_r = c[0] + s[:, None] * u[0] + (centre[:, None] + offs[None, :]) * nrm[0]
    samp_c = c[1] + s[:, None] * u[1] + (centre[:, None] + offs[None, :]) * nrm[1]
    prof = ndimage.map_coordinates(gray, [samp_r, samp_c], order=1, mode="nearest").min(axis=1)
    # background: a ring 2 px to 2 + max(4, thickness) px outside the component
    pad = int(math.ceil(2 + max(4.0, height))) + 1
    h_img, w_img = gray.shape
    R0, R1 = max(r0 - pad, 0), min(r0 + comp.shape[0] + pad, h_img)
    C0, C1 = max(c0 - pad, 0), min(c0 + comp.shape[1] + pad, w_img)
    big = np.zeros((R1 - R0, C1 - C0), bool)
    big[r0 - R0:r0 - R0 + comp.shape[0], c0 - C0:c0 - C0 + comp.shape[1]] = comp
    dist = ndimage.distance_transform_edt(~big)
    ring = (dist >= 2.0) & (dist <= 2.0 + max(4.0, height))
    if ring.sum() < 10:
        return None
    background = float(np.percentile(gray[R0:R1, C0:C1][ring], 75))
    ink = float(np.percentile(prof, 15))
    contrast = background - ink
    base = {"straightness": round(straight, 3), "contrast": round(contrast, 1), "height_px": round(height, 2),
            "length_px": round(L, 1)}
    if contrast < min_contrast:
        return base | {"dips_per_h": 0.0, "dip_depth": 0.0}
    rel = np.clip((prof - ink) / contrast, 0.0, 1.5)          # 0 = ink, 1 = background
    rel = ndimage.uniform_filter1d(rel, size=max(1, int(round(height / 3))))
    # a dip = a local maximum of `rel` (a return toward the background) rising at least 0.25 above the lowest
    # value within four heights on each side
    reach = int(4 * height) + 1
    peaks = []
    for k in range(1, len(rel) - 1):
        if rel[k] >= rel[k - 1] and rel[k] > rel[k + 1]:
            if rel[k] - max(rel[max(0, k - reach):k].min(), rel[k + 1:k + reach + 1].min()) >= 0.25:
                peaks.append(rel[k])
    dips_per_h = len(peaks) / max(L / max(height, 1.0), 1e-6)
    return base | {"dips_per_h": round(float(dips_per_h), 3),
                   "dip_depth": round(float(np.median(peaks)), 3) if peaks else 0.0}


def is_text_like(profile: dict | None, overlap: float | None, P: TextParams) -> bool:
    """The veto: straight, with a print-like profile; or (regions on) most of the component inside detected rows."""
    if overlap is not None and overlap >= P.veto_overlap:
        return True
    if profile is None:
        return False
    return (profile["straightness"] <= P.profile_max_straightness and profile["length_px"] >= P.profile_min_len_px
            and profile["dips_per_h"] >= P.profile_min_dips_per_h and profile["dip_depth"] >= P.profile_min_dip_depth)
