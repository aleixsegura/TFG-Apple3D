"""Stage 2: sun and light model, and the binary formats read by the web viewer."""
from datetime import UTC, datetime

import numpy as np
import pytest
from apple3d import light
from apple3d.site import export_web

LAT, LON = 41.66, 0.39  # Gimenells


@pytest.mark.parametrize('day, declination', [((6, 21), 23.44), ((12, 21), -23.44), ((3, 20), 0.0)])
def test_noon_sun_matches_declination(day, declination):
    noon = max(light.sun_position(datetime(2024, *day, h, m, tzinfo=UTC), LAT, LON) for h in (11, 12) for m in range(0, 60, 2))
    assert noon[0] == pytest.approx(90 - LAT + declination, abs=0.3)
    assert noon[1] == pytest.approx(180, abs=1.5)


def test_sun_rises_in_the_east():
    el, az = light.sun_position(datetime(2024, 6, 21, 6, tzinfo=UTC), LAT, LON)
    assert el > 0 and 60 < az < 90


def test_lit_area_of_a_plate():
    g = np.stack(np.meshgrid(np.arange(20), np.arange(20)), -1).reshape(-1, 2) * 0.05 + 0.025
    plate = np.column_stack((g, np.zeros(len(g))))
    assert light.lit_area(plate, np.ones(len(g), int), 1, 89.999, 180)[0] == pytest.approx(1.0, abs=0.06)


def test_upper_tree_shades_the_lower_one():
    g = np.stack(np.meshgrid(np.arange(20), np.arange(20)), -1).reshape(-1, 2) * 0.05 + 0.025
    pts = np.vstack([np.column_stack((g, np.full(len(g), z))) for z in (0.0, 1.0)])
    a = light.lit_area(pts, np.repeat([1, 2], len(g)), 2, 89.999, 180)
    assert a[1] > 0.9 and a[0] < 0.05


def test_no_light_at_night():
    assert light.clear_sky_dni(-1) == 0
    assert 800 < light.clear_sky_dni(60) < 1050


def test_chunks_round_trip(tmp_path):
    rng = np.random.default_rng(1)
    xyz = rng.uniform([-40, 0, -30], [40, 4, 30], (5000, 3))
    tree = rng.integers(0, 60, 5000)
    f = tmp_path / 'c.bin'
    meta = export_web.chunks(xyz, np.full(5000, 7), tree, xyz[:, 0], 5.0, f)
    raw = np.frombuffer(f.read_bytes(), '<u2').reshape(-1, 4)
    back = raw[:, :3] * meta['scale'] + meta['min']
    assert sum(c['count'] for c in meta['chunks']) == meta['points'] == 5000
    a, b = np.lexsort(xyz.T), np.lexsort(np.round(back, 6).T)
    assert np.abs(np.sort(xyz[a], 0) - np.sort(back[b], 0)).max() < meta['scale']
    # The viewer reads the fourth uint16 as tree * 256 + attribute.
    assert (raw[:, 3] & 255 == 7).all() and np.array_equal(np.bincount(raw[:, 3] >> 8), np.bincount(tree))
    for c in meta['chunks']:
        q = back[c['start']:c['start'] + c['count']]
        assert (q >= np.array(c['min']) - 0.02).all() and (q <= np.array(c['max']) + 0.02).all()
