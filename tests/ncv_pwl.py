import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from ncv_pwl import fit, predict, split_sweep, unwrap

one_way = [(x, x) for x in range(7000, -22001, -10)]
for points, split in [(one_way, len(one_way)//2), (one_way + one_way[:50:-1], len(one_way))]:
    try:
        split_sweep(points, split)
    except ValueError:
        continue
    raise AssertionError("incomplete return sweep accepted")
assert split_sweep(one_way + one_way[::-1], len(one_way)) == (one_way, one_way[::-1])

for gear in (10, 36):
    for sign in (-1, 1):
        samples = [(i % 65535, round(i * gear * 16384 / 65535) % 16384)
                   for i in range(-500 * sign, 501 * sign, 5 * sign)]
        points = unwrap(samples, gear)
        assert abs(points[-1][1] - points[0][1] - sign * 1000) < 1

data = [(x, 400 + x + x / 10 + noise)
        for x in range(-500, 3001, 10) for noise in (-3, 3)]
knots, offset = fit(data[::2], data[1::2])
assert (0, 0) in knots and len(knots) <= 14
assert max(abs(predict(knots, x) + offset - y) for x, y in data) <= 4
curve = [(x, x + x*x/50000) for x in range(-2000, 7001, 10)]
knots, offset = fit(curve, curve[::-1])
assert max(abs(predict(knots, x) + offset - y) for x, y in curve) < 10
for bad in (data[:20], data[:60] + data[-60:], [(x, -y) for x, y in curve]):
    try:
        fit(bad, bad)
    except ValueError:
        continue
    raise AssertionError("missing coverage accepted")
