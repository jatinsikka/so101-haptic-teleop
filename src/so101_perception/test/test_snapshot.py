from pathlib import Path

import numpy as np
import pytest

from so101_perception import snapshot

OBJECTS = Path(__file__).resolve().parents[1] / "config" / "demo_objects.yaml"


def test_objects_file():
    objs = snapshot.load_objects(OBJECTS)
    assert set(objs) == {"bowl", "candle", "tupperware"}
    tray = 0.01905
    assert objs["candle"][0] == pytest.approx((0.0524, 0.0279 + tray))
    assert objs["candle"][1] == pytest.approx((0.03005, 0.3810 + tray))


def test_match_rough_camera_view(tmp_path):
    # camera radii run ~1 cm large, the candle's top is cut at z_range 0.30, plus one phantom
    dets = [(0.20, 0.00, 0.060, 0.300),   # candle (sees the base's width)
            (0.25, 0.15, 0.080, 0.065),   # bowl
            (0.24, -0.15, 0.075, 0.170),  # tupperware
            (0.10, 0.30, 0.020, 0.020)]   # junk
    out = tmp_path / "obstacles.yaml"
    lines = snapshot.take(dets, OBJECTS, 0.30, out)
    flat = snapshot.load(out)
    assert len(flat) == 4 * 4  # bowl, candle base + body, tupperware
    rows = [tuple(flat[i:i + 4]) for i in range(0, len(flat), 4)]
    candle = [r for r in rows if r[:2] == (0.20, 0.00)]
    assert sorted(r[3] for r in candle) == pytest.approx([0.0279 + 0.01905, 0.3810 + 0.01905], abs=1e-4)
    assert any("unknown" in ln for ln in lines)
    assert "# not found" not in out.read_text()


def test_missing_object_is_reported(tmp_path):
    dets = [(0.25, 0.15, 0.08, 0.06)]
    out = tmp_path / "o.yaml"
    lines = snapshot.take(dets, OBJECTS, 0.30, out)
    assert "NOT FOUND: candle" in lines and "NOT FOUND: tupperware" in lines
    assert len(snapshot.load(out)) == 4


def test_nothing_like_an_object_matches_nothing(tmp_path):
    out = tmp_path / "o.yaml"
    snapshot.take([(0.2, 0.0, 0.01, 0.02)], OBJECTS, 0.30, out)
    assert snapshot.load(out) == []


# ---- touch_measure maths
TUPPERWARE_TOUCHES = [(0.2546, -0.1546), (0.2544, -0.2181), (0.3142, -0.1213), (0.261, -0.1572), (0.3053, -0.124),
                      (0.2581, -0.2378), (0.344, -0.1137), (0.3411, -0.1131)]  # 2026-12-07, last 3 with a jaw's side


def test_fit_circle_exact():
    c, r = np.array([0.30, -0.10]), 0.05
    pts = [(*(c + r * np.array([np.cos(a), np.sin(a)])), r) for a in np.radians([120, 170, 220])]
    est, rms = snapshot.fit_circle(pts, (0.33, -0.08))
    assert est == pytest.approx(c, abs=1e-6) and rms < 1e-6


def test_robust_centre_real_tupperware():
    pts = [(x, y, 0.06825) for x, y in TUPPERWARE_TOUCHES]
    c, rms, kept, dropped = snapshot.robust_centre(pts, (0.334, -0.186))
    assert dropped == 3 and kept == 5 and rms < 0.003
    assert c == pytest.approx([0.317, -0.190], abs=0.002)


def test_layer_radius_candle():
    candle = snapshot.load_objects(OBJECTS)["candle"]
    assert snapshot.layer_radius(candle, 0.03) == candle[0][0]  # on the base
    assert snapshot.layer_radius(candle, 0.20) == candle[1][0]  # on the body


def test_layout_round_trip(tmp_path):
    objs = snapshot.load_objects(OBJECTS)
    centres = {"bowl": (0.325, 0.156), "candle": (0.302, -0.010), "tupperware": (0.317, -0.190)}
    out = tmp_path / "o.yaml"
    snapshot.write_layout(out, centres, objs, "test")
    assert snapshot.load_centres(out) == pytest.approx(centres)
    assert len(snapshot.load(out)) == 4 * 4  # candle = 2 layers


def test_repo_demo_layout_loads():
    layout = Path(__file__).resolve().parents[1] / "config" / "demo_obstacles.yaml"
    assert set(snapshot.load_centres(layout)) == {"bowl", "candle", "tupperware"}
    assert len(snapshot.load(layout)) == 4 * 4
