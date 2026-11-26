"""Validate predict_tracking.py against the two real runs of 2026-11-15 (OFFLINE; reads D.pkl, the trajectory files and the
run logs only).  For spec06 and spec07: predict data/crack_trace/<case>_smooth/seg_004.json with law (a) (what ran) and compare
with the logged error (ref - pos) over the whole played segment (the longest "path" block of the log, candidates.trace_block)
and over the trace window (stop to stop, and the constant-speed cruise).

  1. reference check: the reference rebuilt from the file at the logged cycle times vs the logged jN_ref (max |difference|);
     law (a) rebuilt at the reference pose vs the logged feed-forward jN_ff.
  2. predictions: P1 = as a planned run would be predicted (uniform 5 ms cycles, joints start on the reference);
     P3 = P1 with the friction/gravity fit refitted WITHOUT spec06 and spec07 (the shipped fit saw them);
     P2 = the same with the LOGGED cycle times and the logged start position (what the start offset and timing jitter cost).
  3. per joint: real rms / max, predicted rms / max (mrad), correlation of the two error series (predicted resampled onto the
     logged times, aligned at the start of the path block); gripper frame (FK of reference vs joints) rms / max, height, horizontal.

  python3 validate_predictor.py [--data DIR] [--json out.json]
"""
import argparse, json, os, sys
import numpy as np
import predict_tracking as P

R = os.path.join(P.REPO, "data", "crack_trace")
CASES = {"spec06": "spec06_first", "spec07": "spec07_first"}
J1_OFFSET = 0.00591278076171875        # both runs' summary json: j1_offset (logged J1 = file J1 + this)


def tipd(ref, sim):
    kin = P.stack()["kin"]
    return (kin.tip({j: sim[:, i] for i, j in enumerate(P.JA)}) - kin.tip({j: ref[:, i] for i, j in enumerate(P.JA)})) * 1e3


def block_stats(ref, real_q, pred_q, sl):
    """per joint rms/max (mrad) real & predicted, correlation, gripper frame real/predicted."""
    out = {}
    er = (ref[sl] - real_q[sl]) * 1e3
    ep = (ref[sl] - pred_q[sl]) * 1e3
    for i, j in enumerate(P.JA):
        c = float(np.corrcoef(er[:, i], ep[:, i])[0, 1]) if er[:, i].std() > 0 and ep[:, i].std() > 0 else float("nan")
        out[j] = dict(real_rms=float(np.sqrt(np.mean(er[:, i] ** 2))), pred_rms=float(np.sqrt(np.mean(ep[:, i] ** 2))),
                      real_max=float(np.abs(er[:, i]).max()), pred_max=float(np.abs(ep[:, i]).max()), corr=c,
                      real_mean=float(er[:, i].mean()), pred_mean=float(ep[:, i].mean()))
    dr, dp = tipd(ref[sl], real_q[sl]), tipd(ref[sl], pred_q[sl])
    for nm, d in (("real", dr), ("pred", dp)):
        out["tip_" + nm] = dict(rms=float(np.sqrt(np.mean(np.sum(d ** 2, 1)))), max=float(np.linalg.norm(d, axis=1).max()),
                                height_rms=float(np.sqrt(np.mean(d[:, 2] ** 2))), height_mean=float(d[:, 2].mean()),
                                height_range=[float(d[:, 2].min()), float(d[:, 2].max())],
                                horiz_rms=float(np.sqrt(np.mean(np.sum(d[:, :2] ** 2, 1)))))
    out["tip_corr_height"] = float(np.corrcoef(dr[:, 2], dp[:, 2])[0, 1])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=".")
    ap.add_argument("--json")
    a = ap.parse_args()
    S = P.stack(a.data); I = S["I"]
    import candidates as C
    allres = {}
    import time; t0 = time.time()
    loo = P.loo_fit(tuple(CASES.values())); print(f"leave-both-out fit (spec06_first and spec07_first excluded) in {time.time() - t0:.0f} s")
    for case, run in CASES.items():
        r = [x for x in I.D if x["name"] == run][0]
        b0, b1 = C.trace_block(r)
        tl = r["t"][b0:b1] - r["t"][b0]
        ref_log = np.stack([r[j]["ref"][b0:b1] for j in P.JA], 1)
        q_log = np.stack([r[j]["q"][b0:b1] for j in P.JA], 1)
        ff_log = np.stack([r[j]["ff"][b0:b1] for j in P.JA], 1)
        hdr, times, q = P.load_trajectory(os.path.join(R, f"{case}_smooth", "seg_004.json"))
        ref_mine, vref_mine = P.reference_at(times, q, 2.0, tl, J1_OFFSET)
        mism = np.abs(ref_mine - ref_log).max(0) * 1e3
        # P1: planned-run prediction.  P2: logged times + logged start.
        p1 = P.predict(times, q, 2.0, laws=("a",), j1_offset=J1_OFFSET)
        p2 = P.predict(times, q, 2.0, laws=("a",), j1_offset=J1_OFFSET, t_grid=tl, q0=q_log[0])
        p3 = P.predict(times, q, 2.0, laws=("a",), j1_offset=J1_OFFSET, fit=loo)     # P3 = P1 with a fit that never saw these runs
        sim3 = np.stack([np.interp(tl, p3["t"], p3["sim"]["a"][:, i]) for i in range(6)], 1)
        # feed-forward check at the logged times (law a), vs the logged ff
        ffd = {j: np.abs(p2["ff"]["a"][:, i] - ff_log[:, i]) for i, j in enumerate(P.JA)}
        # P1 resampled onto the logged times
        sim1 = np.stack([np.interp(tl, p1["t"], p1["sim"]["a"][:, i]) for i in range(6)], 1)
        sim2 = p2["sim"]["a"]
        wd = P.find_trace_window(times, q, hdr, 2.0)
        wins = {"whole segment": slice(0, len(tl)),
                "trace window (stop to stop)": slice(*np.searchsorted(tl, [wd["trace"][0] * 2, wd["trace"][1] * 2])),
                "cruise (constant speed)": slice(*np.searchsorted(tl, [wd["cruise"][0] * 2, wd["cruise"][1] * 2]))}
        res = {"ref_mismatch_mrad": dict(zip(P.JA, map(float, mism))), "ff_diff_nm_max": {j: float(v.max()) for j, v in ffd.items()},
               "ff_diff_nm_p99": {j: float(np.percentile(v, 99)) for j, v in ffd.items()},
               "ff_diff_nm_rms": {j: float(np.sqrt(np.mean(v ** 2))) for j, v in ffd.items()},
               "n": int(len(tl)), "windows": {k: [float(tl[s.start]), float(tl[min(s.stop, len(tl)) - 1])] for k, s in wins.items()},
               "P1": {}, "P2": {}, "P3": {}}
        for wn, sl in wins.items():
            res["P1"][wn] = block_stats(ref_log, q_log, sim1, sl)
            res["P2"][wn] = block_stats(ref_log, q_log, sim2, sl)
            res["P3"][wn] = block_stats(ref_log, q_log, sim3, sl)
        # real start offset at the block start
        res["start_offset_mrad"] = dict(zip(P.JA, map(float, (ref_log[0] - q_log[0]) * 1e3)))
        allres[case] = res
        print(f"==== {case}: {len(tl)} cycles, reference vs logged jN_ref: max |diff| mrad " + " ".join(f"{m:.3f}" for m in mism))
        print("  ff law (a) vs logged jN_ff (at the logged times): max / p99 / rms Nm: " + " | ".join(
            f"{j} {res['ff_diff_nm_max'][j]:.2f}/{res['ff_diff_nm_p99'][j]:.2f}/{res['ff_diff_nm_rms'][j]:.2f}" for j in P.JA))
        print("  real start offset (ref - pos) mrad: " + " ".join(f"{j} {v:+.1f}" for j, v in res["start_offset_mrad"].items()))
        for pn in ("P1", "P2", "P3"):
            for wn in wins:
                s = res[pn][wn]
                print(f"  [{pn}] {wn}: joint rms real/pred mrad (corr): " + "  ".join(
                    f"{j} {s[j]['real_rms']:.1f}/{s[j]['pred_rms']:.1f} ({s[j]['corr']:+.2f})" for j in P.JA))
                print(f"        max real/pred: " + "  ".join(f"{j} {s[j]['real_max']:.1f}/{s[j]['pred_max']:.1f}" for j in P.JA))
                tr, tp = s["tip_real"], s["tip_pred"]
                print(f"        gripper frame mm real/pred: rms {tr['rms']:.2f}/{tp['rms']:.2f}  max {tr['max']:.2f}/{tp['max']:.2f}  height rms "
                      f"{tr['height_rms']:.2f}/{tp['height_rms']:.2f} (mean {tr['height_mean']:+.1f}/{tp['height_mean']:+.1f}, corr {s['tip_corr_height']:+.2f})"
                      f"  horiz rms {tr['horiz_rms']:.2f}/{tp['horiz_rms']:.2f}")
    if a.json:
        json.dump(allres, open(a.json, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
