import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from position_bench import profile, rotor_degrees, report, returns

for gear in (10, 36):
    for direction in (1, -1):
        config = dict(
            gear=gear,
            ang_dir=direction,
            min_ang=-1.0,
            max_ang=1.0,
            is_on=False,
            ang_enc=1,
        )
        goals = profile(config, 0.0)
        assert len(goals) == 6601
        assert abs(max(goals) - math.radians(3)) < 1e-8
        assert goals[0] == goals[-1] == 0.0
        assert max(abs(a - b) for a, b in zip(goals, goals[1:])) < 0.00027
        assert rotor_degrees([16380, 4, 16380], config) == [
            0,
            -direction * 8 * 360 / 16384 / gear,
            0,
        ]
        codes = [round(-direction * q * gear * 8192 / math.pi) % 16384 for q in goals]
        angles = rotor_degrees(codes, config)
        assert abs(angles[600] - 3.0) < 0.002 and abs(angles[2200] + 3.0) < 0.002
        aux = returns([(i * 0.005, a) for i, a in enumerate(angles)])
        assert aux["spread_deg"] < 1e-8 and aux["spread_500ms_deg"] < 1e-8
        for field, value in [
            ("is_on", True),
            ("gear", 1),
            ("ang_enc", 0),
            ("max_ang", 0.04),
            ("min_ang", float("nan")),
        ]:
            try:
                profile({**config, field: value}, 0.0)
            except ValueError:
                continue
            raise AssertionError(field)

rows = [
    (i * 0.005, q, q + math.radians(0.02 * (-1) ** (i // 1600)), 0.0, 0.1)
    for i, q in enumerate(goals)
]
stats = report(rows, 0.0)
assert abs(stats["worst_hold_deg"] - 0.02) < 1e-6
assert abs(stats["spread_deg"] - 0.04) < 1e-6
assert stats["settle_s"] == 0
assert abs(stats["worst_500ms_deg"] - 0.02) < 1e-6
assert stats["settle_100mdeg_s"] == 0
rows[1400] = (7.0, 0.0, 0.005, 0.0, 0.1)
assert 2 < report(rows, 0.0)["settle_s"] < 2.01
assert abs(report(rows, 0.0)["peak_after_500ms_deg"] - math.degrees(0.005)) < 1e-8
rows[6500] = (32.5, 0.0, 0.005, 0.0, 0.1)
assert report(rows, 0.0)["settle_s"] is None
for bad in [
    rows[:-200],
    rows[:300] + rows[340:],
    [(0, 0, float("nan"), 0, 0)] + rows[1:],
    [(t, -q, p, v, i) for t, q, p, v, i in rows],
    [()] + rows[1:],
]:
    try:
        report(bad, 0.0)
    except ValueError:
        continue
    raise AssertionError("invalid trace accepted")

for bad in [
    [],
    [(0.0, 0.0), (33.0, 0.0)],
    [(i * 0.01, float("nan")) for i in range(3301)],
    [(i * 0.01, 0.0) for i in range(3301)],
    [(i * 0.005, -a) for i, a in enumerate(angles)],
]:
    try:
        returns(bad)
    except ValueError:
        continue
    raise AssertionError("invalid auxiliary trace accepted")
