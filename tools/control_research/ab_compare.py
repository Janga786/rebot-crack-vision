"""Compare real runs of the same trajectory (the A/B of CONTROL_RESEARCH_2026-11-17.md section 10). OFFLINE ONLY: reads
the runner's CSV logs (+ <base>.json summary and <base>.aux.csv when present); nothing here talks to the arm.

Per run: the flags it ran with (from the summary), per joint path rms / max |ref - pos| (mrad) and the hold offset
(mean |ref - pos| where the reference has stood still for >= 0.5 s, ignoring the first 0.5 s of each stand-still,
average over those holds, mrad), the gripper-frame error from the joint errors (forward kinematics of ref vs measured,
mm, over all path rows), and the motor temperatures from the aux file (max t_mos / t_rotor per joint, deg C).

  python3 ab_compare.py RUN.csv [RUN.csv ...]        (run names as in ~/rebot_setup/runs are accepted too: the newest
                                                     main log of that name, by the UTC stamp in its name; the side files
                                                     <run>.aux.csv / <run>.tc.csv are never taken for a run; the file
                                                     chosen is printed; a name that fits two runs stops: load.resolve)

--trace (2026-11-18, smooth runs = runner --chain runs): the same numbers on the CRACK TRACE only, so two smooth runs
(today's feed-forward vs --friction-model, ...) can be compared. The trace segment is the chain segment of purpose
crack_task (the summary's chain list); its rows are the matching "path" block of the run CSV, and the trace window
(stop to stop: the crack itself, not the transit / approach / retract) is found in the segment file by
predict_tracking.find_trace_window. Per run: per joint rms / max / mean (ref - pos, mrad) in the trace window, the
gripper-frame error (FK of measured - FK of reference: rms, max, height rms / mean, horizontal rms, mm), the hold
offsets of the capture holds before the trace (the sweep stops and the scan pose) and of the hold at the trace's end,
and from the aux file the observer / friction state at the start of the trace. With two runs it ends with B - A.

  python3 ab_compare.py --trace RUN_A.csv RUN_B.csv [--seg-a FILE] [--seg-b FILE]
      (--seg-X: the trace segment file when the chain directory of that run is gone, e.g.
       data/crack_trace/CASE_smooth/seg_004.json; its sha256 is checked against the summary)
"""
import sys, os, csv, json, numpy as np
from load import load
import kin

JA = ["j1", "j2", "j3", "j4", "j5", "j6"]


def holds(d, still_s=0.5):
    ref = np.vstack([d[j + "_ref"] for j in JA]).T; t = d["t"]
    moved = np.r_[True, np.any(np.diff(ref, axis=0) != 0, axis=1)]
    ok = np.isin(d["mode"], ["path", "chain_hold", "final_hold"])
    out = []; last = t[0]; s = None
    for i in range(len(t) + 1):
        still = i < len(t) and ok[i] and not moved[i]
        if i < len(t) and moved[i]:
            last = t[i]
        if still and t[i] - last >= still_s:
            s = i if s is None else s
        elif s is not None:
            if i - s >= 20: out.append((s, i))
            s = None
    return out


def summarise(path):
    d = load(path); s = d["summary"]; p = d["mode"] == "path"
    flags = {k: s.get(k) for k in ("version", "gains_override", "friction_override") if k in s}
    for k in ("gravity_model", "friction_model", "observer"):
        v = s.get(k)
        flags[k] = (os.path.basename(v.get("file", "")) if isinstance(v, dict) else v) if v else None
    out = {"run": os.path.basename(d["path"]), "flags": flags, "joints": {}}
    H = holds(d)
    for j in JA:
        e = (d[j + "_ref"] - d[j + "_pos"]) * 1e3
        ho = [abs(np.mean(e[a:b])) for a, b in H]
        out["joints"][j] = dict(path_rms=float(np.sqrt(np.mean(e[p] ** 2))) if p.any() else float("nan"),
                                path_max=float(np.abs(e[p]).max()) if p.any() else float("nan"),
                                hold=float(np.mean(ho)) if ho else float("nan"), n_holds=len(ho))
    if p.any():
        dd = np.linalg.norm(kin.tip({j: d[j + "_ref"][p] for j in JA}) - kin.tip({j: d[j + "_pos"][p] for j in JA}), axis=1) * 1e3
        out["gripper_mm"] = (float(np.sqrt(np.mean(dd ** 2))), float(dd.max()))
    aux = d["path"][:-4] + ".aux.csv"
    if os.path.exists(aux):
        rows = list(csv.DictReader(open(aux)))
        out["temps_max_c"] = {j: (max(float(r[j + "_t_mos"]) for r in rows if r[j + "_t_mos"] not in ("", "nan")),
                                  max(float(r[j + "_t_rotor"]) for r in rows if r[j + "_t_rotor"] not in ("", "nan")))
                              for j in JA if rows and r_has(rows, j)}
    return out


def r_has(rows, j):
    return any(r.get(j + "_t_mos") not in (None, "", "nan") for r in rows)


# ---- --trace: the crack trace of a smooth (chain) run --------------------------------------------------------------

def path_blocks(mode):
    """[(i0, i1)] of the contiguous "path" rows: block 0 = the first file, then one per accepted chain segment, then the
    return to the fold."""
    out, s = [], None
    for i, m in enumerate(list(mode) + [None]):
        if m == "path":
            s = i if s is None else s
        elif s is not None:
            out.append((s, i)); s = None
    return out


def _window(times, q, length_m, slow):
    import predict_tracking as P
    P.tip_xyz = lambda Q, local=(0.0, 0.0, 0.0): kin.tip({j: Q[:, i] for i, j in enumerate(JA)}, local=local)
    return P.find_trace_window(np.asarray(times), np.asarray(q), {"crack_trace": {"segments": [{"length_m": length_m}]}}, slow)


def trace_summary(path, seg=None):
    import hashlib
    d = load(path); s = d["summary"]
    acc = [c for c in (s.get("chain") or []) if not c.get("problems")]
    ks = [i for i, c in enumerate(acc) if c.get("purpose") == "crack_task"]
    if not ks:
        raise ValueError(f"{os.path.basename(d['path'])}: no accepted crack_task segment in the summary's chain (trace "
                         "refused, or not a smooth run)")
    k = ks[-1]
    blocks = path_blocks(d["mode"])
    if len(blocks) < k + 2:
        raise ValueError(f"{os.path.basename(d['path'])}: only {len(blocks)} path blocks in the csv (the run ended early?)")
    b0, b1 = blocks[1 + k]
    seg = seg or acc[k]["file"]
    raw = open(seg, "rb").read()
    note = "" if hashlib.sha256(raw).hexdigest() == acc[k].get("sha256") else " (sha256 differs from the summary's!)"
    doc = json.loads(raw)
    times = [p["t_s"] for p in doc["points"]]; q = [p["positions"] for p in doc["points"]]
    length = doc.get("crack_trace", {}).get("segments", [{}])[0].get("length_m")
    slow = float(s.get("slow", 1.0))
    w = _window(times, q, length, slow)
    tb = d["t"][b0:b1] - d["t"][b0]
    i0, i1 = (b0 + int(x) for x in np.searchsorted(tb, [w["trace"][0] * slow, w["trace"][1] * slow]))
    sl = slice(i0, i1)
    out = {"run": os.path.basename(d["path"]), "seg": seg + note, "slow": slow,
           "block_s": round(float(d["t"][b1 - 1] - d["t"][b0]), 2), "segment_played_s": acc[k].get("duration_s"),
           "window_s": [round(float(d["t"][i0] - d["t"][b0]), 2), round(float(d["t"][i1 - 1] - d["t"][b0]), 2)],
           "joints": {}}
    for j in JA:
        e = (d[j + "_ref"][sl] - d[j + "_pos"][sl]) * 1e3
        out["joints"][j] = dict(rms=float(np.sqrt(np.mean(e ** 2))), max=float(np.abs(e).max()), mean=float(e.mean()))
    dd = (kin.tip({j: d[j + "_pos"][sl] for j in JA}) - kin.tip({j: d[j + "_ref"][sl] for j in JA})) * 1e3
    nn = np.linalg.norm(dd, axis=1)
    out["gripper_mm"] = dict(rms=float(np.sqrt(np.mean(nn ** 2))), max=float(nn.max()),
                             height_rms=float(np.sqrt(np.mean(dd[:, 2] ** 2))), height_mean=float(dd[:, 2].mean()),
                             horiz_rms=float(np.sqrt(np.mean(np.sum(dd[:, :2] ** 2, 1)))))
    H = [(a, b) for a, b in holds(d) if (d["mode"][a:b] == "chain_hold").any()]      # the runner holding between segments
    for name, hs in (("capture_holds", [(a, b) for a, b in H if a < b0]), ("trace_end_hold", [(a, b) for a, b in H if a >= i1][:1])):
        out[name] = {j: float(np.mean([abs(np.mean((d[j + "_ref"][a:b] - d[j + "_pos"][a:b]) * 1e3)) for a, b in hs]))
                     if hs else float("nan") for j in JA} | {"n": len(hs)}
    aux = d["path"][:-4] + ".aux.csv"
    if os.path.exists(aux):
        rows = [r for r in csv.DictReader(open(aux))]
        t_start = d["t"][i0]
        r0 = min(rows, key=lambda r: abs(float(r["t_s"]) - t_start)) if rows else None
        if r0 is not None and any(r0.get(j + "_obs_ff") or r0.get(j + "_dahl_u") for j in JA):
            out["laws_at_trace_start"] = {j: (r0.get(j + "_obs_ff") or "-", r0.get(j + "_dahl_u") or "-") for j in JA}
            out["laws_at_trace_start_t_s"] = float(r0["t_s"])
    return out


def print_trace(o):
    print(f"== {o['run']}  trace segment {o['segment_played_s']} s played (csv block {o['block_s']} s), window "
          f"{o['window_s'][0]} to {o['window_s'][1]} s into it (slow {o['slow']:g})\n   segment file {o['seg']}")
    print("   trace window rms / max / mean (ref - pos), mrad: " + "  ".join(
        f"{j} {v['rms']:.1f}/{v['max']:.1f}/{v['mean']:+.1f}" for j, v in o["joints"].items()))
    g = o["gripper_mm"]
    print(f"   gripper frame (measured - reference FK), mm: rms {g['rms']:.2f}, max {g['max']:.2f}, height rms {g['height_rms']:.2f} "
          f"(mean {g['height_mean']:+.2f}), horizontal rms {g['horiz_rms']:.2f}")
    for name in ("capture_holds", "trace_end_hold"):
        h = o[name]
        print(f"   {name.replace('_', ' ')} ({h['n']}), mean |offset| mrad: " + "  ".join(f"{j} {h[j]:.1f}" for j in JA))
    if o.get("laws_at_trace_start"):
        print(f"   aux at the trace start (t {o['laws_at_trace_start_t_s']:.1f} s), observer Nm / friction state u: " + "  ".join(
            f"{j} {a_}/{b_}" for j, (a_, b_) in o["laws_at_trace_start"].items()))


def main_trace(argv):
    segs, files, i = {}, [], 0
    while i < len(argv):
        if argv[i] in ("--seg-a", "--seg-b"):
            segs[argv[i][-1]] = argv[i + 1]; i += 2
        else:
            files.append(argv[i]); i += 1
    outs = [trace_summary(f, segs.get("ab"[k]) if k < 2 else None) for k, f in enumerate(files)]
    for o in outs:
        print_trace(o)
    if len(outs) == 2:
        a, b = outs
        print("== B - A (negative = B tracks better)")
        print("   trace rms mrad: " + "  ".join(f"{j} {b['joints'][j]['rms'] - a['joints'][j]['rms']:+.1f}" for j in JA))
        print(f"   gripper rms {b['gripper_mm']['rms'] - a['gripper_mm']['rms']:+.2f} mm, max "
              f"{b['gripper_mm']['max'] - a['gripper_mm']['max']:+.2f} mm, height rms "
              f"{b['gripper_mm']['height_rms'] - a['gripper_mm']['height_rms']:+.2f} mm")
        print("   capture-hold offsets mrad: " + "  ".join(
            f"{j} {b['capture_holds'][j] - a['capture_holds'][j]:+.1f}" for j in JA))
    return outs


if __name__ == "__main__" and "--trace" in sys.argv[1:]:
    main_trace([x for x in sys.argv[1:] if x != "--trace"])
elif __name__ == "__main__":
    for a in sys.argv[1:]:
        o = summarise(a)
        print(f"== {o['run']}  flags: " + ", ".join(f"{k}={v}" for k, v in o["flags"].items() if v))
        print("   path rms / max / hold offset, mrad: " + "  ".join(
            f"{j} {v['path_rms']:.1f}/{v['path_max']:.1f}/{v['hold']:.1f}" for j, v in o["joints"].items()))
        if "gripper_mm" in o:
            print(f"   gripper frame from joint errors, path rows: rms {o['gripper_mm'][0]:.1f} mm, max {o['gripper_mm'][1]:.1f} mm"
                  f"   (holds found: {o['joints']['j2']['n_holds']})")
        if o.get("temps_max_c"):
            print("   max temperature t_mos/t_rotor, C: " + "  ".join(f"{j} {a_:.0f}/{b_:.0f}" for j, (a_, b_) in o["temps_max_c"].items()))
        elif "temps_max_c" not in o:
            print("   no aux file (runs before demo_move.py 2026-11-17.1 have none)")
