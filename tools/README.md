# tools

Scripts that study, measure or prepare something. Most never touch the arm. The exceptions are in
[`lab_session_2026_11_20/`](lab_session_2026_11_20): `drive.sh` and `session_loop.sh` start runs, and
`read_ot_values.py` reads the motors' settings.

Most need `./env.sh`, saved camera images or files from the lab machine. These run from a fresh clone:

| Script | What it shows |
|---|---|
| [`loop_stats.py`](loop_stats.py) | The 200 Hz loop's timing in the October logs |
| [`loop_read_check.py`](loop_read_check.py) | Where the slow cycles fall, against the read inside the loop |
| [`count_full_runs_2026-11-15_18.py`](count_full_runs_2026-11-15_18.py) | The 9 full runs of 15 and 18 November, one line each |
| [`run_runner_tests.sh`](run_runner_tests.sh) | The 200 Hz program's tests on a simulated motor bus. Needs [`requirements-test.txt`](../requirements/requirements-test.txt) |

Good ones to read next:

| Script | What it does |
|---|---|
| [`trace_accuracy.py`](trace_accuracy.py) | Measures the fingertip's distance to the crack from camera images alone |
| [`control_research/`](control_research) | The study that predicted the new friction model's error before it ran on the arm |
| [`lab_session_2026_11_20/`](lab_session_2026_11_20) | The run order, driver and tables of the 21 November session |
