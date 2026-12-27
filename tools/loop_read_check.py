#!/usr/bin/env python3
"""Do the 12 to 17 ms cycles of the 200 Hz loop line up with the register read inside it? October's seven-motor logs.

What the loop does (class Freshness in first_move_j1.py): each cycle, for each motor, if the feedback has not changed
for 50 ms and the last try is 50 ms old, it asks that motor for a register and waits up to 10 ms for the answer. The
reads are not in the logs. The feedback is, so this script works out when each read was due and compares that with the
cycles that took over 10 ms.

It prints how many slow cycles had a read due, the same share for all cycles, and for the cycles in which some motor
had been quiet for 50 ms. The last one is the fair comparison: a still arm triggers more reads, so anything that
happens more often on a still arm would line up with them by chance.

    python3 tools/loop_read_check.py     standard library only, a few seconds
"""

from loop_stats import october_logs

JOINTS = [f"j{i}" for i in range(1, 8)]
WAIT_S = 0.050 - 0.00015     # both 50 ms limits, less the rounding of t_s (0.1 ms)
ANSWER_S = 0.0023            # an answered read takes a little over 2 ms: the motor library looks for it every 2 ms
SLOW_MS = 10.0


def reads_due(t, frames):
    """For each row: how many reads fell due, and whether some motor had been quiet for 50 ms."""
    due, quiet = [0] * len(t), [False] * len(t)
    for m in range(len(JOINTS)):
        changed = fresh = tried = t[0]
        for i in range(1, len(t)):
            if t[i] < t[i - 1]:                              # the log's clock restarts once, at a park
                changed = fresh = tried = t[i]
            if frames[i][m] != frames[i - 1][m]:
                changed = fresh = t[i]
                continue
            quiet[i] = quiet[i] or t[i] - changed >= WAIT_S
            if t[i] - fresh >= WAIT_S and t[i] - tried >= WAIT_S:
                due[i] += 1
                tried, fresh = t[i], t[i] + ANSWER_S
    return due, quiet


def main():
    cycles = slow = reads = 0
    near = near_slow = quiet_cycles = quiet_near = quiet_slow = 0
    for _, rows in october_logs():
        t = [float(r["t_s"]) for r in rows]
        frames = [[(r[f"{j}_pos"], r[f"{j}_vel"], r[f"{j}_torq"]) for j in JOINTS] for r in rows]
        due, quiet = reads_due(t, frames)
        reads += sum(due)
        for i in range(len(t) - 1):
            step = round((t[i + 1] - t[i]) * 1000, 1)
            if step <= 0:
                continue
            is_slow = step > SLOW_MS
            # 50 ms is exactly 10 cycles, so the read lands on the 10th or the 11th: accept this cycle or the one before
            is_near = due[i] > 0 or (i > 0 and due[i - 1] > 0)
            cycles += 1
            slow += is_slow
            near += is_near
            near_slow += is_near and is_slow
            quiet_cycles += quiet[i]
            quiet_near += quiet[i] and is_near
            quiet_slow += quiet[i] and is_slow
    print(f"{cycles} cycles, {slow} over {SLOW_MS:.0f} ms, {reads} reads worked out from the feedback")
    print(f"some motor quiet for 50 ms: {quiet_slow} of {slow} slow cycles, {100 * quiet_cycles / cycles:.1f} % of all")
    print(f"a read due in that cycle or the one before: {near_slow} of {slow} slow cycles "
          f"({100 * near_slow / slow:.1f} %)")
    print(f"  the same for all cycles: {100 * near / cycles:.1f} %")
    print(f"  the same for cycles with a quiet motor: {100 * quiet_near / quiet_cycles:.1f} %")
    print(f"slow cycles per read: {100 * slow / reads:.1f} %, about 1 read in {reads / slow:.0f}")


if __name__ == "__main__":
    main()
