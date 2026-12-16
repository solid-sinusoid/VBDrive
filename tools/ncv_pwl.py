"""Offline J3 sector fit. Input: two run directories with the same starting pose.

Signed codes straddle the NCV wrap. The unmeasured arc and mechanical zero
are unknown: the result is for replay only, not an EEPROM image.
"""
import json
import statistics
import struct
import sys
from pathlib import Path

TURN = 65535
DEG = 360 / TURN


def unwrap(samples, gear):
    previous = samples[0][1]
    rotor = previous
    points = []
    for shaft, raw in samples:
        step = (raw - previous + 8192) % 16384 - 8192
        if abs(step) >= 4096 or raw >= 16384:
            raise ValueError("ambiguous rotor step")
        previous = raw
        rotor += step
        x = shaft if shaft < 32768 else shaft - TURN
        if points and abs(x - points[-1][0]) > 120:
            raise ValueError("shaft discontinuity")
        points.append((x, rotor * TURN / (gear * 16384)))
    return points


def split_sweep(points, split):
    out, back = points[:split], points[split:]
    # An aborted one-way run can also have an odd number of holds.
    if not out or not back or (out[-1][0]-out[0][0]) * (back[-1][0]-back[0][0]) >= 0:
        raise ValueError("missing return sweep")
    if abs(back[-1][0]-out[0][0]) > 200:
        raise ValueError("incomplete return sweep")
    return out, back


def capture(folder):
    profile = json.loads((folder / "passive.json").read_text())
    holds = [float(line.split()[1]) for line in (folder / "cycle.log").read_text().splitlines()
             if line.startswith("held ")]
    if len(holds) < 3 or len(holds) % 2 == 0 or any(b <= a for a, b in zip(holds, holds[1:])):
        raise ValueError("expected an out-and-back cycle")
    samples = []
    registers = {}
    previous = None
    with (folder / "wire.can").open() as stream:
        for line in stream:
            if "146EE403##" not in line:
                continue
            t = float(line.split()[0][1:-1])
            if not holds[0] - 2 < t < holds[-1]:
                continue
            payload = bytes.fromhex(line.split("##")[1][1:])
            tag, r, x, error, index, high, programmed, low, tail = struct.unpack("<B7HB", payload)
            if tag != 7 or error or programmed != 1 or index >= 42 or tail >> 5 != 7:
                raise ValueError("invalid NCV diagnostic")
            if previous is not None and not (0 < t - previous < .12 and (tail - last) % 32 == 1):
                raise ValueError("diagnostic stream gap")
            previous, last = t, tail
            if 2 <= index <= 39 and registers.setdefault(index, high) != high:
                raise ValueError("changed sensor snapshot")
            samples.append((t, x, r))
    # Startup snapshot: RT flags, CAL, identity POS1, empty POS2..4 with memory CRCs.
    expected = [0, 0xfea6, 4, 0, 0, 0, 0x2daf, 0, TURN, TURN] + [0]*5
    expected += ([0x20dc] + [0]*8)*2 + [0xb32] + [0]*4
    if [registers.get(i) for i in range(2, 40)] != expected:
        raise ValueError("missing or non-identity NCV profile")
    if samples[0][0] > holds[0]-1.88 or samples[-1][0] < holds[-1]-.12:
        raise ValueError("truncated capture")
    points = unwrap([(x, r) for t, x, r in samples], 36)
    split = sum(t < holds[len(holds)//2] for t, x, r in samples)
    return profile["uid"][2], *split_sweep(points, split)


def predict(knots, x):
    for (a, b), (c, d) in zip(knots, knots[1:]):
        if a <= x <= c:
            return round(b + (x-a)*(d-b)/(c-a))
    raise ValueError("outside measured sector")


def fit(out, back):
    points = out + back
    xs = sorted(set(x for x, y in points))
    if not xs or not xs[0] < 0 < xs[-1] or max(b-a for a, b in zip(xs, xs[1:])) > 120:
        raise ValueError("need continuous measurements across zero")
    for rows in (out, back):
        codes = sorted(x for x, y in rows)
        if not codes or max(b-a for a, b in zip([xs[0]] + codes, codes + [xs[-1]])) > 200:
            raise ValueError("incomplete directional sweep")

    # Fit each direction separately so unequal dwell times don't bias the midpoint.
    # Signed zero becomes both endpoints (0 and 65535) in the sensor.
    span = xs[-1] - xs[0]
    best = None
    for count in range(4, 14):
        left = min(count-1, max(1, round(-xs[0]*count/span)))
        right = count - left
        grid = [round(-xs[0]*i/left) for i in range(-left, 0)]
        grid += [round(xs[-1]*i/right) for i in range(right+1)]
        knots = []
        for x in grid:
            estimates = []
            for rows in (out, back):
                local = [(a-x, b) for a, b in rows if abs(a-x) < .8*span/count]
                if len({a for a, b in local}) < 3:
                    break
                u, v = map(statistics.mean, zip(*local))
                slope = sum((a-u)*(b-v) for a, b in local) / sum((a-u)**2 for a, b in local)
                estimates.append(v-u*slope)
            if len(estimates) != 2:
                break
            knots.append((x, round(statistics.mean(estimates))))
        if len(knots) != len(grid) or knots[-1][1]-knots[0][1] >= TURN:
            continue
        if any(a >= c or b >= d for (a, b), (c, d) in zip(knots, knots[1:])):
            continue
        errors = sorted(abs(predict(knots, x)-y) for x, y in points)
        score = errors[-1], errors[int(.95*len(errors))]
        if best is None or score < best[0]:
            origin = knots[left][1]
            best = score, [(x, y-origin) for x, y in knots], origin
    if best is None:
        raise ValueError("no monotone fit within the NCV knot budget")
    return best[1:]


def replay(train, check):
    uid, out, back = capture(train)
    other, first, second = capture(check)
    if uid != other or (train / "wire.can").samefile(check / "wire.can"):
        raise ValueError("need a separate recording of the same drive")
    knots, offset = fit(out, back)
    # Resolve whole rotor turns only; never refit the offset on validation data.
    period = TURN / 36
    turns = round((first[0][1] - predict(knots, first[0][0]) - offset) / period)
    print(uid, "signed knots", knots, "rotor origin", offset)
    for label, rows, origin in (("train", out+back, offset), ("out", first, offset+turns*period),
                                ("back", second, offset+turns*period),
                                ("validation", first+second, offset+turns*period)):
        errors = sorted(abs(predict(knots, x) + origin - y)*DEG for x, y in rows)
        print(label, len(rows), "MAE/P95/max deg:", statistics.mean(errors),
              errors[int(.95*len(errors))], errors[-1], "above 0.1:", sum(e > .1 for e in errors))


if __name__ == "__main__":
    replay(Path(sys.argv[1]), Path(sys.argv[2]))
