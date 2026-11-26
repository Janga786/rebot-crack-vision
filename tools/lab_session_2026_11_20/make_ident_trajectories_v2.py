"""tools/lab_session_2026_11_20/make_ident_trajectories_v2.py — Block D of the 2026-11-20 session, inside the 2026-11-18
reach (development data, not the held-out test set).

v1 (make_ident_trajectories.py, unchanged) kept only the J2 load inside the 2026-11-18 trace's (worst_ff_gravity j2
<= 8.17 N m); its poses reached gripper_link x 0.32-0.49 m, far beyond the 2026-11-18 run. The operator's rule reads
"keep all paths inside the reach where J2 stayed under its cap on 11-18 (crack centre x about 0.28 m or closer)", so
v2 builds the same files (same sweeps, excitation, survey, timing and checks: v1's functions, imported) with a stricter
reach rule on every sample, taken from the 2026-11-18 C1 run itself (traj_tr18_fric_first_20261118T214809Z, its
commanded reference over the whole run: fold, search, scan, trace, home):

  gripper_link x <= 0.298 m and fingertip x <= 0.288 m  (that run's largest)
  worst_ff_gravity j2 <= 8.17 N m and j3 <= 8.18 N m      (the trace's, as smooth_run checked it: 0.05 rad sag box)
  every body box (camera housing, mount, wrist) >= 0.05 m above the table (3 cm over the crack_01 plate top, z 0.022)

The rule enters v1's pose choice, transit and excitation checks through Reach.j2 (a score: the largest of the four
ratios above, times the J2 bound, so v1's "> bound" tests read "breaks a rule"); every file is then checked again
sample by sample with the plain quantities (check_strict). Files go to data/lab20/trajectories_blockD_v2/ under the v1
names (d_sweep_{L,M,H}_{j123,j456}, d_excite, d_survey); report data/lab20/ident_trajectories_v2_report.json.

    ./env.sh python tools/lab_session_2026_11_20/make_ident_trajectories_v2.py
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_ident_trajectories as m1  # noqa: E402
from crackvision import gravity_model as gmod  # noqa: E402
from crackvision.arm_ik import IKError, min_body_z, body_boxes  # noqa: E402

ROOT = m1.ROOT
OUT = ROOT / "data" / "lab20" / "trajectories_blockD_v2"
REPORT = ROOT / "data" / "lab20" / "ident_trajectories_v2_report.json"
GL_X_MAX = 0.298
TIP_X_MAX = 0.288
J2_MAX = 8.17
J3_MAX = 8.18
BODY_Z_MIN = 0.05


class StrictReach(m1.Reach):
    """j2(Q) -> a score per sample: J2_MAX x the largest of (j2 / J2_MAX, j3 / J3_MAX, gl_x / GL_X_MAX, tip_x / TIP_X_MAX),
    so v1's tests `score > bound` (bound = J2_MAX) mean "breaks one of the four"."""

    def __init__(self, risk, ik) -> None:
        super().__init__(risk)
        self.ik = ik
        doc = gmod.load_model(gmod.DEFAULT_MODEL, urdf=self.ug.path)
        self.s3 = float((doc.get("scale") or {}).get("j3", 1.0))

    def j2(self, Q):
        Q = np.atleast_2d(np.asarray(Q, dtype=float))
        w2 = np.zeros(len(Q))
        w3 = np.zeros(len(Q))
        for d in self.deltas:
            QQ = Q.copy()
            QQ[:, 1:4] += d
            tau = self.ug.hold_torques(QQ, self.extra)
            w2 = np.maximum(w2, np.abs(tau[:, 1] * self.s2))
            w3 = np.maximum(w3, np.abs(tau[:, 2] * self.s3))
        glx = self.ug.fk(Q).t["gripper_link"][:, 0]
        tipx = np.array([self.ik.fk(q)[0, 3] for q in Q])
        r = np.max(np.vstack([w2 / J2_MAX, w3 / J3_MAX, glx / GL_X_MAX, tipx / TIP_X_MAX]), axis=0)
        return r * J2_MAX


def check_strict(chk, t: np.ndarray, q: np.ndarray, name: str) -> dict:
    """Every sample, plain quantities: worst_ff_gravity j2 / j3, gripper_link x, fingertip x, body boxes z."""
    w = gmod.worst_ff_gravity(q)
    glx = chk.ug.fk(q).t["gripper_link"][:, 0]
    tipx = np.array([chk.ik.fk(qq)[0, 3] for qq in q])
    boxes = body_boxes(chk.ik)
    bz = np.array([min_body_z(chk.ik, qq, boxes)[0] for qq in q[:: max(1, len(q) // 1500)]])
    out = {"worst_ff_gravity_j2_nm": round(w["j2"]["nm"], 3), "worst_ff_gravity_j3_nm": round(w["j3"]["nm"], 3),
           "max_gripper_link_x_m": round(float(glx.max()), 4), "max_tip_x_m": round(float(tipx.max()), 4),
           "min_body_z_m": round(float(bz.min()), 4)}
    bad = []
    if w["j2"]["nm"] > J2_MAX + 1e-9:
        bad.append(f"j2 {w['j2']['nm']:.3f} > {J2_MAX}")
    if w["j3"]["nm"] > J3_MAX + 1e-9:
        bad.append(f"j3 {w['j3']['nm']:.3f} > {J3_MAX}")
    if glx.max() > GL_X_MAX + 1e-9:
        bad.append(f"gripper_link x {glx.max():.4f} at t={t[int(glx.argmax())]:.2f} s > {GL_X_MAX}")
    if tipx.max() > TIP_X_MAX + 1e-9:
        bad.append(f"tip x {tipx.max():.4f} at t={t[int(tipx.argmax())]:.2f} s > {TIP_X_MAX}")
    if bz.min() < BODY_Z_MIN:
        bad.append(f"body z {bz.min():.3f} < {BODY_Z_MIN}")
    if bad:
        raise IKError(f"{name}: strict reach: " + "; ".join(bad))
    return out


def main() -> int:
    if OUT.exists() and any(OUT.iterdir()):
        print(f"{OUT} is not empty: nothing is overwritten in place")
        return 2
    OUT.mkdir(parents=True, exist_ok=True)
    chk = m1.ms.Checker()
    ik = chk.ik
    orig = m1.Reach
    m1.Reach = lambda risk: StrictReach(risk, ik)            # v1's make() builds its Reach through this name
    m1.trace_j2_bound = lambda path=m1.TRACE_RUN: J2_MAX
    try:
        rep = m1.make(OUT)
    except IKError as e:
        print(f"REFUSED: {e}")
        return 1
    finally:
        m1.Reach = orig
    rep["rule_v2"] = {"gripper_link_x_max_m": GL_X_MAX, "tip_x_max_m": TIP_X_MAX, "worst_ff_j2_max_nm": J2_MAX,
                      "worst_ff_j3_max_nm": J3_MAX, "body_z_min_m": BODY_Z_MIN,
                      "source": "evidence/operator/lab-session-2026-11-18/runner_logs/traj_tr18_fric_first_20261118T214809Z.csv "
                                "(commanded reference, whole run) and its smooth_run.json trace_gravity"}
    ok = True
    for f in sorted(OUT.glob("d_*.json")):
        d = json.load(open(f))
        t = np.array([p["t_s"] for p in d["points"]])
        q = np.array([p["positions"] for p in d["points"]])
        try:
            s = check_strict(chk, t, q, f.stem)
            print(f"{f.stem}: sha256 {hashlib.sha256(f.read_bytes()).hexdigest()[:12]}, {t[-1]:.1f} s file "
                  f"({t[-1] * 2:.1f} s at slow 2), strict OK {s}")
        except IKError as e:
            ok = False
            s = {"strict_failed": str(e)}
            print(f"{f.stem}: STRICT FAIL {e}")
        key = "survey" if f.stem == "d_survey" else None
        (rep["survey"] if key else rep["files"].setdefault(f.stem, {}))["strict_check"] = s
    for k, v in rep["poses"].items():
        print(f"pose {k}: q {v['q']}, model gravity J2/J3/J4 {v['model_gravity_j2_j3_j4_nm']} N m, gripper {v['gripper_xyz_m']}")
    sv = rep["survey"]
    print(f"survey: {sv['result']}; dropped {sorted(sv.get('dropped', {}))}; kept {len(sv.get('kept_source_pose_ids', []))}")
    if REPORT.exists():
        print(f"{REPORT} exists: report not written")
        return 2
    REPORT.write_text(json.dumps(rep, indent=1, default=str) + "\n")
    print(f"report -> {REPORT}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
