"""Stage 2: sun and light model, and the binary formats read by the web viewer."""
from datetime import UTC, datetime

import numpy as np
import pytest
from apple3d import light
from apple3d.site import export_web, ground, shade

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


def test_sheds_are_flattened_and_banks_kept():
    y, x = np.mgrid[0:200, 0:200] * 0.5
    z = 0.02 * x + np.where(y > 60, 1.5, 0.0)                    # slope and a wide bank
    shed = (abs(x - 30) < 3) & (abs(y - 30) < 4)
    out = ground.remove_bumps(z + 3 * shed, 0.5)
    assert np.abs(out - z)[shed].max() < 0.3
    assert np.allclose(out[~shed], z[~shed])


def test_infrared_separates_grass_from_soil():
    img = np.array([[[200, 80, 60], [150, 145, 140]]], np.uint8)  # near infrared, red, green
    assert ground.vegetation(img)[0] == pytest.approx([1, 0], abs=0.01)


def test_relief_keeps_a_rut_and_ignores_trunks():
    rng = np.random.default_rng(2)
    rc = np.column_stack((rng.uniform(0, 10, 900_000), rng.uniform(*ground.ACROSS, 900_000)))
    z = np.where(abs(rc[:, 1] - 2) < 0.12, -0.05, 0.0)
    trunk = np.column_stack((rng.normal(5, 0.02, 500), rng.normal(0, 0.02, 500)))
    img = ground.relief(np.vstack((rc, trunk)), np.concatenate((z, rng.uniform(0.3, 1, 500))), np.ones(900_500), 10)
    height = (img[..., 0] - 0.5) * 2 * ground.DEPTH
    row = lambda c: round((c - ground.ACROSS[0]) / ground.CELL)
    assert height[row(2), 200] < height[row(3), 200] - 0.03
    assert np.abs(height[row(-0.2):row(0.2), 180:220]).max() < 0.01


def test_dense_cloud_stays_inside_the_measured_trees():
    rng = np.random.default_rng(3)
    tree = rng.uniform([0, 0, 0], [0.3, 0.3, 0.3], (60_000, 3)) + [283000, 4615000, 260]
    grass = rng.uniform([1, 0, 0], [1.3, 0.3, 0.3], (60_000, 3)) + [283000, 4615000, 260]
    raw = {'xyz': np.vstack((tree, grass)), 'intensity': np.full(120_000, 20.0)}
    xyz, inten, tid = export_web.dense(raw, tree[:20_000], np.full(20_000, 7))
    assert 20_000 < len(xyz) <= 30 ** 3 * 1.2
    assert xyz[:, 0].max() < 283000.35 and (tid == 7).all()
    assert inten == pytest.approx(20)


def test_packed_byte_keeps_both_values_on_average():
    b = export_web.nibbles(np.full(20_000, 0.3), np.full(20_000, 0.8)).astype(int)
    assert (b // 16).mean() / 15 == pytest.approx(0.3, abs=0.01)
    assert (b % 16).mean() / 15 == pytest.approx(0.8, abs=0.01)


def test_canopy_shades_what_lies_behind_it():
    g = np.stack(np.meshgrid(*[np.arange(0, 1, 0.03)] * 3), -1).reshape(-1, 3) + [0, 1, 0]
    canopy = shade.Canopy(g)
    behind, clear = np.array([0.5, 1.5, 0.5]) - shade.SUN * 1.5, np.array([5.0, 0, 5.0])
    light = canopy.sun(np.array([behind, clear]))
    assert light[0] < 0.2 and light[1] == pytest.approx(1)
    own = canopy.on_itself(g)
    assert own[g[:, 1] > 1.9].mean() > own[g[:, 1] < 1.1].mean() + 0.2
