"""The runner's own --chain segment check, offline (OFFLINE ONLY: imports ~/rebot_setup/demo_move.py read-only and calls
its chain_validate / gravity_sag_check on segment files; never opens the bus, never starts the control loop).

For each segment file in order (the hold before segment k is the last point of segment k-1; the first hold is the last
point of FIRST): accepted or the problems, the wall time the check took here (single thread, no 200 Hz loop beside it:
the runner's in-run check takes longer, 2026-11-15 real runs: about 1.0-1.3 x this), and the worst |feed-forward| per
joint the pre-flight's gravity check finds (gravity at the reference and +-0.05 rad of J2-J4 sag, plus the
--friction-model / --observer terms at their limits, trimmed at the cap) against the cap.

The flags are given as the runner gets them (DEMO_EXTRA style): --gains, --gravity-model, --friction-model, --observer,
--trace-correction (2026-11-18: a segment that carries a `trace_correction` basis is then also checked over the whole
correction envelope, as the runner does with that flag; the row gets the runner's envelope report).

  ~/miniconda3/envs/rebot/bin/python tools/control_research/chain_check.py --first FIRST.json SEG.json [SEG.json ...]
      --slow 2 --flags "--gains j2=100/4,j3=80/4 --gravity-model config/robot/gravity_model.yaml [--friction-model F]
      [--observer F] [--trace-correction config/robot/trace_correction.yaml]" [--repeat 1] [--json out.json]
"""
import argparse, json, os, shlex, sys, time
from types import SimpleNamespace

RUNNER = os.path.expanduser(os.environ.get("REBOT_RUNNER", "~/rebot_setup"))
sys.path.insert(0, RUNNER)


def configure(dm, flags: str) -> dict:
    """The runner's per-run globals for these flags, exactly as demo_move._run_main sets them (same loaders)."""
    import ff_laws
    ap = argparse.ArgumentParser()
    for f in ("--gains", "--gravity-model", "--friction-model", "--observer", "--trace-correction"):
        ap.add_argument(f)
    a = ap.parse_args(shlex.split(flags))
    gm = dm.gravity.GravityModel()
    used = {"flags": flags}
    if a.gravity_model:
        g = dm.load_gravity_model(a.gravity_model)
        gm = dm.gravity.GravityModel(extra=tuple(g["extra"]))
        dm.GM_PLAIN = dm.gravity.GravityModel()
        dm.GM_COVERED.update(g["scale"])
        dm.GRAV_SCALE.update(g["scale"])
        used["gravity_model_sha256"] = g["sha256"]
    if a.gains:
        dm.GAINS.update(dm.parse_gains(a.gains))
    if a.friction_model:
        joints, sha = ff_laws.load_friction_model(a.friction_model)
        dm.FF_FRICTION_MODEL.update(joints)
        used["friction_model_sha256"] = sha
    if a.observer:
        joints, top, sha = ff_laws.load_observer(a.observer)
        dm.FF_OBSERVER.update({"joints": joints} | top)
        used["observer_sha256"] = sha
    dm.TC_CONFIG.clear()                      # --trace-correction: the runner's per-run config (empty = off)
    if a.trace_correction:
        import trace_correction as tcm
        tcfg, sha = tcm.load_config(a.trace_correction)
        dm.TC_CONFIG.update(tcfg)
        used["trace_correction_sha256"] = sha
    from arm_guard import config as agc
    dm.GUARD = SimpleNamespace(cfg=agc.load())
    return {"gm": gm, **used}


def last_point(dm, f):
    _, _, qs = dm.load_trajectory(f)
    return qs[-1]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("segments", nargs="+")
    ap.add_argument("--first", required=True)
    ap.add_argument("--slow", type=float, default=2.0)
    ap.add_argument("--flags", default="")
    ap.add_argument("--j1-offset", type=float, default=0.0, help="the run's J1 offset (real runs: the summary's j1_offset)")
    ap.add_argument("--repeat", type=int, default=1, help="time each check this many times (the median is reported)")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    import demo_move as dm
    dm.J1_OFFSET = a.j1_offset
    cfg = configure(dm, a.flags)
    gm = cfg.pop("gm")
    start = {n: 0.0 for n in dm.NAMES}
    hold = dict(start) | last_point(dm, a.first)
    hold["j1"] += dm.J1_OFFSET
    caps = {n: dm.fm.FF_CAP_BY_MODEL[dm.fm.MODEL_OF[n]] for n in dm.NAMES}
    out = {"config": cfg, "slow": a.slow, "segments": []}
    for f in a.segments:
        times = []
        for _ in range(max(1, a.repeat)):
            t0 = time.perf_counter()
            path, info = dm.chain_validate(f, hold, start, start, gm, a.slow)
            times.append(time.perf_counter() - t0)
        p = dm.TrajPath(hold, *dm.load_trajectory(f)[1:], a.slow, ret=False)
        _, worst = dm.gravity_sag_check(p, gm)
        row = {"file": os.path.basename(f), "accepted": path is not None, "problems": info["problems"],
               "duration_s": info.get("duration_s"), "check_s": round(sorted(times)[len(times) // 2], 2),
               "worst_ff_nm": {n: round(worst[n]["nm"], 2) for n in ("j2", "j3", "j4")},
               "cap_nm": {n: caps[n] for n in ("j2", "j3", "j4")},
               "guard": info.get("guard")}
        if info.get("trace_correction") is not None:              # only with --trace-correction and a basis
            row["trace_correction"] = info["trace_correction"]
        out["segments"].append(row)
        print(json.dumps(row))
        hold = dict(p.end)                                       # the next segment starts where this one holds
    if a.json:
        open(a.json, "w").write(json.dumps(out, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
