"""tools/lab_session_2026_11_20/read_ot_values.py — READ-ONLY: each motor's firmware protection registers.

Reads, per motor (j1-j7), Damiao registers 2 OT_Value (over-temperature protection, the firmware switches the motor
off above it; allowed range [80, 200) per motorbridge/damiao_registers.py), 0 UV_Value and 3 OC_Value, plus one
feedback frame's temperatures. Uses ~/rebot_setup/readonly_bus.py (only register READS and refresh frames; no enable,
no write; the bus is closed without disable frames). Never while a runner holds the bus.

    env -u PYTHONPATH ~/miniconda3/envs/rebot/bin/python tools/lab_session_2026_11_20/read_ot_values.py [--json OUT]
"""
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path.home() / "rebot_setup"))
from readonly_bus import close_readonly, open_readonly  # noqa: E402


def main() -> int:
    out_path = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
    ctrl, motors = open_readonly()
    rows = {}
    try:
        for name, mid, _fid, model, m in motors:
            r = {"model": model}
            for rid, key in ((2, "OT_Value_C"), (0, "UV_Value_V"), (3, "OC_Value")):
                for attempt in range(3):
                    try:
                        r[key] = round(float(m.get_register_f32(rid, 200)), 3)
                        break
                    except Exception as e:  # a dropped reply: try again (read-only)
                        r[key] = f"read failed: {e}"
                        time.sleep(0.05)
            m.request_feedback()
            time.sleep(0.02)
            st = m.get_state()
            r["t_mos_C"] = getattr(st, "t_mos", None)
            r["t_rotor_C"] = getattr(st, "t_rotor", None)
            rows[name] = r
            print(f"{name} {model}: OT_Value {r['OT_Value_C']} C, UV {r['UV_Value_V']} V, OC {r['OC_Value']}, "
                  f"now MOS {r['t_mos_C']} C / rotor {r['t_rotor_C']} C")
    finally:
        close_readonly(ctrl, motors)
    if out_path:
        Path(out_path).write_text(json.dumps({"utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "motors": rows},
                                             indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
