"""crackvision.ridge — a classical dark-line filter as a second opinion, gap bridging, and a topology score.

The network decides what is a crack; this module never overrules it. It adds three things that do not depend on the
network's training:

  dark_ridge_response  a multi-scale Hessian line filter on the grey image. A crack is a dark line: across it the
                       intensity has a minimum, so the second derivative across is large and positive and the first
                       derivative is zero on the centre line. The response is the scale-normalised largest Hessian
                       eigenvalue (sigma^2 * lambda, grey levels), reduced by the scaled gradient (the test that
                       separates a line from the dark side of a step edge, as in Steger's line detector) and by a
                       Frangi-style factor for blobs. A dark bar of contrast h and width w answers most, up to
                       0.48 * h exactly on its centre line (less half a pixel off it), at sigma = w / 2 (Frangi's own vesselness peaks at w = 2 sqrt2 sigma; this plain
                       eigenvalue measure on a bar profile peaks at w = 2 sigma); bright lines and flat areas answer 0.
  component_support    for each component of the gate (crack_filter.FilterResult): the share of its skeleton that
                       lies on such a ridge. Reported next to the gate's own numbers; nothing is rejected by it.
  bridge_gaps          the network's mask breaks where a crack gets thin; the pieces are then scored, lifted and
                       traced separately. From each skeleton end of an ACCEPTED piece a minimal-cost path is sought
                       to another accepted piece (or to a fragment the gate dropped only for being short) over a
                       cost of ridge response and network probability. The bridge is kept only when the gap is
                       short, it continues the piece's own direction, the grey image shows a ridge along (nearly)
                       the whole gap, and it stays clear of everything the gate rejected (3 px guard, as
                       crack_filter.refine_accepted). Morphological closing is not used: it joins nearby noise as
                       readily as crack pieces (Chatterjee & Tsai, EUSIPCO 2018, who link by fast marching between
                       end points for the same reason). The gate's decisions do not change: only pixels between
                       accepted pieces are added.
  extend_ends          the same evidence used the other way: the mask often stops before a crack's thin tail does.
                       From each skeleton end the ridge is followed pixel by pixel in the end's own direction while
                       the response stays above min_response, the network still gives a little probability
                       (extend_min_prob: it has the last word on what is not a crack at all), and nothing rejected
                       is near. Limited in length; the tail is drawn 3 px wide.
  cldice               centre-line Dice (Shit et al. 2021, arXiv:2003.07311) with hard skeletons: how much of the
                       predicted skeleton lies in the truth and of the true skeleton in the prediction. Unlike IoU
                       it drops when a crack is detected in pieces.

Nothing here reads the camera.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Sequence

import numpy as np
from scipy import ndimage



@dataclass
class RidgeParams:
    sigmas_px: tuple[float, ...] = (1.0, 1.5, 2.0, 3.0, 4.0)   # line widths of about 2 to 8 px (width = 2 sigma)
    gradient_k: float = 1.5                 # response = lambda - k * sigma * |gradient| (0 on the side of a step)
    blob_beta: float = 0.5                  # Frangi's beta: exp(-(l_small / l_big)^2 / (2 beta^2))
    min_response: float = 4.0               # "on a ridge": a line of about 10 grey levels of contrast
    # bridging
    max_gap_px: float = 25.0                # the longest gap bridged (path pixels outside the pieces) ...
    max_gap_mm: float = 6.0                 # ... and in millimetres when the scale is known
    path_percentile: float = 10.0           # this percentile of the response along the gap must reach min_response
    path_min_response: float = 1.0          # ... and no gap pixel may fall below this
    max_turn_deg: float = 60.0              # between the piece's end direction and the bridge's chord
    max_detour: float = 1.6                 # path length over chord length
    tangent_px: int = 10                    # skeleton pixels behind an end that give its direction
    guard_px: int = 3                       # distance kept from rejected components
    prob_weight: float = 0.5                # share of the network probability in the path cost's evidence
    # extending ends along the ridge
    max_extend_px: float = 40.0             # the longest extension of one end ...
    max_extend_mm: float = 10.0             # ... and in millimetres when the scale is known
    extend_min_prob: float = 0.05           # the network must give at least this along the extension
    extend_min_px: int = 3                  # shorter extensions are not worth drawing
    extend_fan_deg: float = 40.0            # the next step is sought within this angle of the current direction

    @classmethod
    def from_config(cls, cfg: Any) -> "RidgeParams":
        raw = (getattr(cfg, "raw", None) or {}).get("ridge", {}) or {}
        d = cls()
        out = {}
        for k in d.__dataclass_fields__:
            v = raw.get(k, getattr(d, k))
            out[k] = tuple(float(s) for s in v) if k == "sigmas_px" else type(getattr(d, k))(v)
        return cls(**out)


def sigmas_for_width(width_px_min: float, width_px_max: float, n: int = 4) -> tuple[float, ...]:
    """Filter scales covering lines from width_px_min to width_px_max (the response peaks at width = 2 sigma)."""
    lo, hi = max(width_px_min / 2.0, 0.7), max(width_px_max / 2.0, 0.7)
    if hi <= lo * 1.05:
        return (round(lo, 3),)
    return tuple(round(float(s), 3) for s in np.geomspace(lo, hi, n))


def dark_ridge_response(gray: np.ndarray, sigmas_px: Sequence[float] = (1.0, 1.5, 2.0, 3.0, 4.0), *,
                        gradient_k: float = 1.5, blob_beta: float = 0.5, return_scale: bool = False):
    """Dark-line response of a grey image (float32, grey levels; 0 = not a dark line), maximum over the scales.
    With return_scale also the sigma that gave the maximum at each pixel."""
    g = np.asarray(gray, np.float32)
    if g.ndim != 2:
        raise ValueError(f"expected a grey image, got {g.shape}")
    best = np.zeros(g.shape, np.float32)
    scale = np.zeros(g.shape, np.float32)
    for s in sigmas_px:
        s = float(s)
        hrr = ndimage.gaussian_filter(g, s, order=(2, 0), mode="nearest") * (s * s)
        hcc = ndimage.gaussian_filter(g, s, order=(0, 2), mode="nearest") * (s * s)
        hrc = ndimage.gaussian_filter(g, s, order=(1, 1), mode="nearest") * (s * s)
        gr = ndimage.gaussian_filter(g, s, order=(1, 0), mode="nearest") * s
        gc = ndimage.gaussian_filter(g, s, order=(0, 1), mode="nearest") * s
        half_tr = 0.5 * (hrr + hcc)
        root = np.sqrt(np.maximum((0.5 * (hrr - hcc)) ** 2 + hrc * hrc, 0.0))
        big, small = half_tr + root, half_tr - root            # big: across a dark line (positive)
        r = big - gradient_k * np.hypot(gr, gc)
        with np.errstate(divide="ignore", invalid="ignore"):
            rb = np.where(big > 1e-6, np.abs(small) / np.maximum(big, 1e-6), np.inf)
        r = np.where(r > 0, r * np.exp(-0.5 * (rb / blob_beta) ** 2), 0.0).astype(np.float32)
        better = r > best
        best = np.where(better, r, best)
        scale = np.where(better, np.float32(s), scale)
    return (best, scale) if return_scale else best


# ---- second opinion per component ---------------------------------------------------------------------------

def component_support(labels: np.ndarray, components: Sequence[dict], response: np.ndarray,
                      P: RidgeParams | None = None) -> dict[int, dict]:
    """{component id: {"ridge_support", "ridge_median", "skeleton_px"}}: the share of the component's skeleton that
    lies on a dark ridge (the response's 3x3 maximum reaches min_response; the mask may sit a pixel off the line)."""
    from skimage.morphology import skeletonize
    P = P or RidgeParams()
    near = ndimage.maximum_filter(np.asarray(response, np.float32), size=3)
    out: dict[int, dict] = {}
    slices = ndimage.find_objects(np.asarray(labels))
    for c in components:
        cid = int(c["id"])
        sl = slices[cid - 1] if 0 < cid <= len(slices) else None
        if sl is None:
            continue
        sk = skeletonize(labels[sl] == cid)
        v = near[sl][sk]
        if len(v) == 0:
            out[cid] = {"ridge_support": None, "ridge_median": None, "skeleton_px": 0}
        else:
            out[cid] = {"ridge_support": round(float((v >= P.min_response).mean()), 3),
                        "ridge_median": round(float(np.median(v)), 2), "skeleton_px": int(len(v))}
    return out


# ---- gap bridging -------------------------------------------------------------------------------------------

@dataclass
class BridgeResult:
    mask: np.ndarray                        # bool: the input mask plus bridges (and fragments reached by one)
    added: np.ndarray                       # bool: pixels that were not in the input mask
    bridges: list[dict] = field(default_factory=list)
    refused: list[dict] = field(default_factory=list)


_NB8 = np.ones((3, 3), int)


def skeleton_endpoints(skel: np.ndarray) -> np.ndarray:
    """(N, 2) (row, col) of skeleton pixels with exactly one 8-neighbour."""
    s = np.asarray(skel, bool)
    nb = ndimage.convolve(s.astype(np.uint8), _NB8, mode="constant") - s
    return np.argwhere(s & (nb == 1))


def _tangent(skel: np.ndarray, end: tuple[int, int], n: int) -> np.ndarray | None:
    """Unit direction (row, col) in which the skeleton arrives at `end`, from the n pixels behind it."""
    h, w = skel.shape
    pts = [end]
    seen = {end}
    cur = end
    for _ in range(n):
        nxt = None
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                q = (cur[0] + dr, cur[1] + dc)
                if q in seen or not (0 <= q[0] < h and 0 <= q[1] < w) or not skel[q]:
                    continue
                nxt = q
                break
            if nxt:
                break
        if nxt is None:
            break
        pts.append(nxt)
        seen.add(nxt)
        cur = nxt
    if len(pts) < 3:
        return None
    v = np.asarray(pts[0], float) - np.asarray(pts[-1], float)
    nrm = float(np.linalg.norm(v))
    return v / nrm if nrm > 0 else None


def bridge_gaps(mask: np.ndarray, response: np.ndarray, prob: np.ndarray | None = None, *,
                blocked: np.ndarray | None = None, fragments: np.ndarray | None = None,
                mm_per_px: float | None = None, P: RidgeParams | None = None) -> BridgeResult:
    """Join pieces of `mask` (the accepted crack mask) across short gaps that the grey image shows as a dark ridge.

    response   dark_ridge_response of the frame's grey image
    prob       the network's crack probability (optional): lowers the path cost where the network half-agrees
    blocked    bool: what the gate rejected (text, flat lines ...). No path enters it or `guard_px` around it.
    fragments  bool: components the gate dropped only for being too short. A bridge may end on one; the fragment
               is then added to the mask. They are never a starting point.
    mm_per_px  the image scale at the crack, for the millimetre limit on the gap
    """
    from skimage.graph import MCP_Geometric
    from skimage.morphology import skeletonize
    P = P or RidgeParams()
    m = np.asarray(mask, bool)
    resp = np.asarray(response, np.float32)
    h, w = m.shape
    out = m.copy()
    res = BridgeResult(mask=out, added=np.zeros_like(m))
    if not m.any():
        return res
    frag = np.asarray(fragments, bool) & ~m if fragments is not None else np.zeros_like(m)
    forbid = np.zeros_like(m)
    if blocked is not None:
        b = np.asarray(blocked, bool) & ~m & ~frag
        if b.any():
            forbid = ndimage.binary_dilation(b, iterations=max(int(P.guard_px), 1))
    lab, _ = ndimage.label(m, structure=_NB8)
    flab, _ = ndimage.label(frag, structure=_NB8)
    max_gap = float(P.max_gap_px)
    if mm_per_px:
        max_gap = min(max_gap, P.max_gap_mm / float(mm_per_px))
    reach = int(math.ceil(max_gap * P.max_detour)) + 2
    ridge_n = np.clip(resp / max(P.min_response * 2.0, 1e-6), 0.0, 1.0)
    pw = float(np.clip(P.prob_weight, 0.0, 1.0)) if prob is not None else 0.0
    evid = (1.0 - pw) * ridge_n + (pw * np.clip(np.asarray(prob, np.float32), 0.0, 1.0) if prob is not None else 0.0)
    cost_full = 1.0 / (0.05 + evid)                          # 1 on strong evidence, 20 on none
    skel = skeletonize(m)
    edt = ndimage.distance_transform_edt(m)
    joined: set[tuple[int, int]] = set()
    for er, ec in skeleton_endpoints(skel):
        a = int(lab[er, ec])
        r0, r1, c0, c1 = max(er - reach, 0), min(er + reach + 1, h), max(ec - reach, 0), min(ec + reach + 1, w)
        sub_lab, sub_f = lab[r0:r1, c0:c1], flab[r0:r1, c0:c1]
        target = ((sub_lab > 0) & (sub_lab != a)) | (sub_f > 0)
        if not target.any():
            continue
        tan = _tangent(skel, (int(er), int(ec)), P.tangent_px)
        cost = cost_full[r0:r1, c0:c1].astype(np.float64).copy()
        own = sub_lab == a
        s = (int(er - r0), int(ec - c0))
        # a bridge leaves its piece near the end point only: the skeleton stops about half a width short of the
        # piece's tip, so the piece is passable within that distance of the end and nowhere else
        yy, xx = np.indices(own.shape)
        near_end = np.hypot(yy - s[0], xx - s[1]) <= float(edt[er, ec]) + 2.5
        cost[own & ~near_end] = -1.0
        cost[own & near_end] = 1.0
        cost[forbid[r0:r1, c0:c1]] = -1.0
        cost[target] = 1.0
        cost[s] = 1.0
        mcp = MCP_Geometric(cost)
        cum, _ = mcp.find_costs([s])
        cand = np.where(target, cum, np.inf)
        if not np.isfinite(cand).any():
            continue
        t = np.unravel_index(int(np.argmin(cand)), cand.shape)        # the first target pixel reached
        path = np.asarray(mcp.traceback(t))
        outside = ~own[path[:, 0], path[:, 1]]
        k_exit = max(int(np.argmax(outside)) - 1, 0) if outside.any() else 0
        s = (int(path[k_exit, 0]), int(path[k_exit, 1]))               # where the path leaves the piece
        path = path[k_exit:]
        gap = path[1:-1] if len(path) > 2 else np.empty((0, 2), int)
        gap = gap[~target[gap[:, 0], gap[:, 1]]] if len(gap) else gap
        b_id = ("m", int(sub_lab[t])) if sub_lab[t] > 0 else ("f", int(sub_f[t]))
        info: dict[str, Any] = {"from": [int(er), int(ec)], "to": [int(t[0] + r0), int(t[1] + c0)],
                                "from_piece": a, "to_piece": f"{b_id[0]}{b_id[1]}", "gap_px": int(len(gap))}
        chord = np.asarray(t, float) - np.asarray(s, float)
        chord_len = float(np.linalg.norm(chord))
        step = np.linalg.norm(np.diff(path, axis=0), axis=1).sum() if len(path) > 1 else 0.0
        info["path_px"] = round(float(step), 1)
        if mm_per_px:
            info["gap_mm"] = round(float(step) * float(mm_per_px), 2)
        why = None
        if step > max_gap:
            why = "too_long"
        elif chord_len > 0 and step / chord_len > P.max_detour:
            why = "detour"
        elif tan is not None and chord_len >= 2.0:
            turn = math.degrees(math.acos(float(np.clip(tan @ (chord / chord_len), -1.0, 1.0))))
            info["turn_deg"] = round(turn, 1)
            if turn > P.max_turn_deg:
                why = "turn"
        if why is None and len(gap):
            v = resp[gap[:, 0] + r0, gap[:, 1] + c0]
            info["response_p"] = round(float(np.percentile(v, P.path_percentile)), 2)
            info["response_min"] = round(float(v.min()), 2)
            if info["response_p"] < P.min_response or info["response_min"] < P.path_min_response:
                why = "no_ridge"
        if why is not None:
            res.refused.append({**info, "why": why})
            continue
        key = (min(a, -b_id[1] if b_id[0] == "f" else b_id[1]), max(a, -b_id[1] if b_id[0] == "f" else b_id[1]))
        if b_id[0] == "f":
            out |= flab == b_id[1]
        if len(gap):
            line = np.zeros_like(m)
            line[gap[:, 0] + r0, gap[:, 1] + c0] = True
            line = ndimage.binary_dilation(line, structure=_NB8) & ~forbid      # 3 px wide, as thin cracks are drawn
            out |= line
        info["duplicate"] = key in joined
        joined.add(key)
        res.bridges.append(info)
    res.mask = out
    res.added = out & ~m
    return res


def extend_ends(mask: np.ndarray, response: np.ndarray, prob: np.ndarray | None = None, *,
                blocked: np.ndarray | None = None, mm_per_px: float | None = None, P: RidgeParams | None = None
                ) -> BridgeResult:
    """Follow the dark ridge beyond each skeleton end of `mask` (see the module docstring). `bridges` lists the
    extensions kept ({"from", "to", "length_px", "stopped"}), `refused` those shorter than extend_min_px."""
    from skimage.morphology import skeletonize
    P = P or RidgeParams()
    m = np.asarray(mask, bool)
    resp = np.asarray(response, np.float32)
    h, w = m.shape
    out = m.copy()
    res = BridgeResult(mask=out, added=np.zeros_like(m))
    if not m.any():
        return res
    forbid = np.zeros_like(m)
    if blocked is not None:
        b = np.asarray(blocked, bool) & ~m
        if b.any():
            forbid = ndimage.binary_dilation(b, iterations=max(int(P.guard_px), 1))
    limit = float(P.max_extend_px)
    if mm_per_px:
        limit = min(limit, P.max_extend_mm / float(mm_per_px))
    near = ndimage.maximum_filter(resp, size=3)
    fan = np.radians(np.linspace(-P.extend_fan_deg, P.extend_fan_deg, 5))
    skel = skeletonize(m)
    for er, ec in skeleton_endpoints(skel):
        d = _tangent(skel, (int(er), int(ec)), P.tangent_px)
        if d is None:
            continue
        pos = np.array([er, ec], float)
        pts: list[tuple[int, int]] = []
        stopped = "length"
        inside = True
        walked = 0.0
        while len(pts) < limit:
            best, best_v = None, -1.0
            for a in fan:
                ca, sa = math.cos(a), math.sin(a)
                q = pos + np.array([ca * d[0] - sa * d[1], sa * d[0] + ca * d[1]])
                r, c = int(round(q[0])), int(round(q[1]))
                if not (0 <= r < h and 0 <= c < w):
                    continue
                v = float(resp[r, c]) - 0.02 * abs(a) * max(float(resp[r, c]), 1.0)      # straight ahead wins ties
                if v > best_v:
                    best, best_v = q, v
            if best is None:
                stopped = "image_border"
                break
            r, c = int(round(best[0])), int(round(best[1]))
            step = best - pos
            pos = best
            d = 0.7 * d + 0.3 * step / max(float(np.linalg.norm(step)), 1e-9)
            d /= np.linalg.norm(d)
            if m[r, c]:
                walked += 1.0
                if inside and walked <= 4.0 * max(float(P.tangent_px), 1.0):
                    continue                              # still leaving the piece (the skeleton ends inside it)
                stopped = "reached_mask"
                break
            inside = False
            if forbid[r, c]:
                stopped = "rejected_component_near"
                break
            if near[r, c] < P.min_response:
                stopped = "ridge_ends"
                break
            if prob is not None and float(prob[r, c]) < P.extend_min_prob:
                stopped = "network_says_no"
                break
            if not pts or pts[-1] != (r, c):
                pts.append((r, c))
        info = {"from": [int(er), int(ec)], "to": [int(round(pos[0])), int(round(pos[1]))], "length_px": len(pts), "stopped": stopped}
        if mm_per_px:
            info["length_mm"] = round(len(pts) * float(mm_per_px), 2)
        if len(pts) < P.extend_min_px:
            res.refused.append({**info, "why": "too_short"})
            continue
        line = np.zeros_like(m)
        rr, cc = np.asarray(pts).T
        line[rr, cc] = True
        out |= ndimage.binary_dilation(line, structure=_NB8) & ~forbid
        res.bridges.append(info)
    res.mask = out
    res.added = out & ~m
    return res


def short_fragments(result: Any) -> np.ndarray:
    """The gate's components that were rejected for nothing but their length (crack_filter.FilterResult): possible
    stepping stones for a bridge."""
    size_only = {"too_short_px", "too_short_mm"}
    ids = [c["id"] for c in result.components
           if not c["accepted"] and c.get("reject_reasons") and set(c["reject_reasons"]) <= size_only]
    return np.isin(result.labels, ids) if ids else np.zeros(result.labels.shape, bool)


def bridge_result(result: Any, gray: np.ndarray, prob: np.ndarray | None = None, *, accepted_mask: np.ndarray | None = None,
                  P: RidgeParams | None = None, use_fragments: bool = True, response: np.ndarray | None = None
                  ) -> BridgeResult:
    """bridge_gaps for a crack_filter.FilterResult: accepted pieces (or `accepted_mask`, e.g. the refined outline)
    are joined; every other candidate component is blocked except, with use_fragments, those dropped only for
    being short."""
    P = P or RidgeParams()
    acc = np.asarray(result.accepted_mask if accepted_mask is None else accepted_mask, bool)
    frag = short_fragments(result) if use_fragments else np.zeros_like(acc)
    blocked = np.asarray(result.candidate, bool) & ~np.asarray(result.accepted_mask, bool) & ~frag
    scales = [c["mm_per_px"] for c in result.accepted if c.get("mm_per_px")]
    resp = dark_ridge_response(gray, P.sigmas_px, gradient_k=P.gradient_k, blob_beta=P.blob_beta) if response is None else response
    return bridge_gaps(acc, resp, prob, blocked=blocked, fragments=frag,
                       mm_per_px=float(np.median(scales)) if scales else None, P=P)


def extend_result(result: Any, gray: np.ndarray, prob: np.ndarray | None = None, *, accepted_mask: np.ndarray | None = None,
                  P: RidgeParams | None = None, response: np.ndarray | None = None) -> BridgeResult:
    """extend_ends for a crack_filter.FilterResult: every candidate component that is not accepted is blocked."""
    P = P or RidgeParams()
    acc = np.asarray(result.accepted_mask if accepted_mask is None else accepted_mask, bool)
    blocked = np.asarray(result.candidate, bool) & ~np.asarray(result.accepted_mask, bool)
    scales = [c["mm_per_px"] for c in result.accepted if c.get("mm_per_px")]
    resp = dark_ridge_response(gray, P.sigmas_px, gradient_k=P.gradient_k, blob_beta=P.blob_beta) if response is None else response
    return extend_ends(acc, resp, prob, blocked=blocked, mm_per_px=float(np.median(scales)) if scales else None, P=P)


# ---- topology score -----------------------------------------------------------------------------------------

def cldice(pred: np.ndarray, truth: np.ndarray, tolerance_px: int = 0) -> dict:
    """Centre-line Dice with hard skeletons: {"tprec", "tsens", "cldice"}. tolerance_px grows each mask before its
    skeleton is tested against it (a detection one pixel beside a thin true line still counts). None when a mask
    is empty on the side that needs it."""
    from skimage.morphology import skeletonize
    p, t = np.asarray(pred, bool), np.asarray(truth, bool)
    sp, st = skeletonize(p), skeletonize(t)
    if tolerance_px > 0:
        t_g = ndimage.binary_dilation(t, iterations=int(tolerance_px))
        p_g = ndimage.binary_dilation(p, iterations=int(tolerance_px))
    else:
        t_g, p_g = t, p
    tprec = float((sp & t_g).sum()) / float(sp.sum()) if sp.any() else None
    tsens = float((st & p_g).sum()) / float(st.sum()) if st.any() else None
    if tprec is None or tsens is None:
        cl = None if (tprec is None and tsens is None) else 0.0
    else:
        cl = 2 * tprec * tsens / (tprec + tsens) if (tprec + tsens) > 0 else 0.0
    return {"tprec": tprec, "tsens": tsens, "cldice": cl}
