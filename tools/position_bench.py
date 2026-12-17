"""Passive bench helper: emit a 200 Hz reference or score a recorded run.

python3 position_bench.py registers.json 1.30 > profile.txt
python3 position_bench.py registers.json 1.30 motion.log --rotor rotor.txt --camera camera.txt

Input: one node's Yakut register-batch JSON, center in radians, optional log
(seconds, command rad, position rad, velocity rad/s, current A; whitespace).
Optional synchronized traces (same time origin): seconds and raw AS5047P code
or unwrapped optical angle in degrees. Only relative spreads are compared.
The 500 ms medians use 450–550 ms; hold medians use the last 500 ms of 4 s.
settle_s is the worst continuous ±0.05° settling time (null if not reached).
Spreads are max minus min across the four medians, in output degrees.
Use an unloaded axis with a separately supervised drive runner. No bus access.
"""

import argparse
import json
import math
import statistics
from pathlib import Path


HOLDS = (5, 13, 21, 29)


def target(i, center):
    leg, tick = divmod(max(0, i - 200), 1600)
    u = max(0.0, min(1.0, tick / 300, (800 - tick) / 300))
    return center + (-1) ** leg * math.radians(3) * u * u * (3 - 2 * u)


def profile(cfg, center):
    if (
        cfg["is_on"] is not False
        or cfg["gear"] not in (10, 36)
        or cfg["ang_dir"] not in (-1, 1)
        or cfg["ang_enc"] != 1
    ):
        raise ValueError("expected disabled R10/R36 with shaft feedback")
    lo, hi = cfg["min_ang"], cfg["max_ang"]
    if not (
        math.isfinite(lo)
        and math.isfinite(hi)
        and lo + math.radians(4) <= center <= hi - math.radians(4)
    ):
        raise ValueError("need 3 degrees travel and 1 degree margin on each side")
    # 1 s at center, then four returns alternating the approach direction.
    # Each excursion: 1.5 s out, 1 s dwell, 1.5 s back, 4 s at center.
    return [target(i, center) for i in range(6601)]


def rotor_degrees(codes, cfg):
    """Unwrap AS5047P samples before referring motion to the output shaft."""
    if not codes or any(not 0 <= code < 16384 or int(code) != code for code in codes):
        raise ValueError("expected 14-bit rotor codes")
    angle = [0.0]
    for a, b in zip(codes, codes[1:]):
        delta = (b - a + 8192) % 16384 - 8192
        angle.append(angle[-1] - cfg["ang_dir"] * delta * 360 / 16384 / cfg["gear"])
    return angle


def returns(samples):
    if (
        not samples
        or samples[0][0] > 0.1
        or samples[-1][0] < 32.9
        or any(not math.isfinite(t) or not math.isfinite(q) for t, q in samples)
        or any(not 0 < b[0] - a[0] <= 0.1 for a, b in zip(samples, samples[1:]))
    ):
        raise ValueError("incomplete or unsynchronized auxiliary trace")
    medians, early = [], []
    for sign, start in zip((1, -1, 1, -1), HOLDS):
        excursion = statistics.median(
            q for t, q in samples if start - 2.25 <= t < start - 1.75
        )
        end = statistics.median(q for t, q in samples if start + 3.5 <= t < start + 4)
        if not 1.5 < sign * (excursion - end) < 4.5:
            raise ValueError("check auxiliary trace scale, direction and timing")
        medians.append(end)
        early.append(
            statistics.median(q for t, q in samples if start + 0.45 <= t < start + 0.55)
        )
    return dict(
        relative_deg=[q - medians[0] for q in medians],
        spread_500ms_deg=max(early) - min(early),
        spread_deg=max(medians) - min(medians),
    )


def settle(holds, limit):
    # Require at least half a second in band, including every individual sample.
    worst = 0.0
    for hold in holds:
        last = max((i for i, (_, e) in enumerate(hold) if abs(e) > limit), default=-1)
        if last == len(hold) - 1:
            return None
        if last >= 0:
            worst = max(worst, hold[last + 1][0])
    return worst if worst <= 3.5 else None


def report(rows, center):
    if (
        not rows
        or any(len(row) != 5 or not all(map(math.isfinite, row)) for row in rows)
        or not 0 <= rows[0][0] <= 0.02
        or not 32.98 <= rows[-1][0] <= 33.02
        or any(not 0 < b[0] - a[0] <= 0.016 for a, b in zip(rows, rows[1:]))
    ):
        raise ValueError("missing or invalid motion samples")
    # A runner may blend in from its measured start for the first 0.5 s.
    # Allow one 5 ms sample for timestamp rounding.
    if any(
        abs(q - target(int(t * 200), center)) > 0.00027 for t, q, *_ in rows if t >= 0.5
    ):
        raise ValueError("commands do not match the return profile")
    bias, holds, ripple, early = [], [], [], []
    for start in HOLDS:
        hold = [
            (t - start, math.degrees(pos - center))
            for t, q, pos, _, _ in rows
            if start <= t < start + 4
        ]
        if any(abs(q - center) >= 1e-6 for t, q, *_ in rows if start <= t < start + 4):
            raise ValueError("expected four complete center holds")
        tail = [e for t, e in hold if t >= 3.5]
        bias.append(statistics.median(tail))
        ripple.append(statistics.pstdev(tail))
        early.append(statistics.median(e for t, e in hold if 0.45 <= t < 0.55))
        holds.append(hold)
    return dict(
        bias_deg=bias,
        worst_hold_deg=max(map(abs, bias)),
        spread_deg=max(bias) - min(bias),
        worst_noise_deg=max(ripple),
        worst_500ms_deg=max(map(abs, early)),
        settle_s=settle(holds, 0.05),
        peak_after_500ms_deg=max(abs(e) for hold in holds for t, e in hold if t >= 0.5),
        settle_100mdeg_s=settle(holds, 0.10),
        peak_current_A=max(abs(row[4]) for row in rows),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("registers", type=Path)
    parser.add_argument("center", type=float)
    parser.add_argument("log", type=Path, nargs="?")
    parser.add_argument("--rotor", type=Path)
    parser.add_argument("--camera", type=Path)
    args = parser.parse_args()
    (cfg,) = json.loads(args.registers.read_text()).values()
    targets = profile(cfg, args.center)
    if args.log:
        samples = [
            tuple(map(float, line.split()))
            for line in args.log.read_text().splitlines()
            if line.strip() and not line.startswith(("J", "Off6 confirmed"))
        ]
        result = report(samples, args.center)
        for name, path in [("rotor", args.rotor), ("camera", args.camera)]:
            if path:
                pairs = [
                    tuple(map(float, line.split()))
                    for line in path.read_text().splitlines()
                ]
                if name == "rotor":
                    times, codes = zip(*pairs, strict=True)
                    pairs = list(zip(times, rotor_degrees(codes, cfg)))
                result[name] = returns(pairs)
        print(json.dumps(result, indent=2))
    elif args.rotor or args.camera:
        parser.error("auxiliary traces require a motion log")
    else:
        for value in targets:
            print(f"{value:.9f}")
