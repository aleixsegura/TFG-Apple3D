"""Stage 2 (apple3d): frames, timing, GNSS columns and registration."""
from pathlib import Path

import main as thesis
import numpy as np
import pytest
from apple3d import deskew, io, register, trajectory, transform

DATA = Path(__file__).resolve().parent / 'data'


@pytest.mark.parametrize('heading, left_of_travel', [(0, (-1, 0)), (90, (0, 1)), (180, (1, 0)), (270, (0, -1))])
def test_left_stays_left(heading, left_of_travel):
    out = transform.world_from_body(0, 0, heading).apply([[0, 1, 0]])[0]
    np.testing.assert_allclose(out[:2], left_of_travel, atol=1e-12)


@pytest.mark.parametrize('rpy', [(0, 0, 0), (-7.8, 2.6, 126), (3, -2, 306)])
def test_transform_is_a_rotation(rpy):
    assert np.linalg.det(transform.world_from_body(*rpy).as_matrix()[0]) == pytest.approx(1)


def test_thesis_transform_is_a_reflection():
    """Documents the original error: determinant -1 for any heading."""
    pts = np.zeros((4, 5))
    pts[1:, 1:4] = np.eye(3)
    imu = np.zeros((2, 10))
    imu[1, 0], imu[:, 3] = 1, 126
    out = thesis.transform_points(pts, imu, np.full(4, 0.5), 0.0, 0.0, 0.0)[:, 1:4]
    north_east_up = (out[1:] - out[0]).T
    assert np.linalg.det(north_east_up[[1, 0, 2]]) == pytest.approx(-1)


def test_roll_sign():
    """Positive roll (right-handed about x forward) lowers the right side, i.e. raises the left one."""
    assert transform.world_from_body(10, 0, 0).apply([[0, 1, 0]])[0][2] > 0


@pytest.mark.parametrize('order', [(1, 2), (2, 1)])
def test_gnss_columns_in_both_orders(tmp_path, order):
    rows = np.zeros((3, 4))
    rows[:, 0] = [0, 1, 2]
    rows[:, order[0]], rows[:, order[1]] = 0.3938, 41.6574
    np.savetxt(tmp_path / 'g.txt', rows, header='h', comments='')
    enu = io.read_gnss(tmp_path / 'g.txt').enu
    np.testing.assert_allclose(enu[0, :2], [282997.992, 4615020.494], atol=1e-2)


def test_gnss_outside_study_area_is_rejected():
    with pytest.raises(ValueError):
        io.lonlat_columns('h', np.array([[0, 100.0, 80.0, 0]]))


def test_real_track_is_in_gimenells():
    e, n, _ = io.read_gnss(DATA / 'gnss_go.txt').enu.T
    assert ((282990 < e) & (e < 283070)).all() and ((4614965 < n) & (n < 4615025)).all()


def test_heading_follows_gnss_course():
    traj = trajectory.build(io.read_gnss(DATA / 'gnss_go.txt'), _synthetic_imu())
    moving = traj.speed > 0.6
    assert np.median(traj.heading[moving] % 360) == pytest.approx(126.5, abs=1)


def _synthetic_imu():
    g = io.read_gnss(DATA / 'gnss_go.txt')
    t = np.arange(g.t[0], g.t[-1], 0.05)
    z = np.zeros((len(t), 3))
    return io.Imu(t, np.column_stack((z[:, 0], z[:, 0], np.full(len(t), 162.0))), z, z)


def test_sweep_time_straight_ahead_is_mid_sweep():
    xyz = np.array([[1.0, 0, 0], [0, 1.0, 0], [0, -1.0, 0]])  # ahead, left, right; spins clockwise
    np.testing.assert_allclose(deskew.sweep_fraction(xyz), [0.5, 0.25, 0.75])
    np.testing.assert_allclose(deskew.point_times(np.full(3, 10.0), xyz, 0.16, 0.05), [9.84, 9.8275, 9.8525])


def test_lidar_conversion_round_trip(tmp_path):
    io.convert_lidar(DATA / 'lidar_go.txt', tmp_path, workers=1)
    cloud, raw = io.load_lidar(tmp_path), np.loadtxt(DATA / 'lidar_go.txt', skiprows=1)
    np.testing.assert_allclose(cloud.xyz, raw[:, 1:4], atol=1e-4)
    np.testing.assert_array_equal(cloud.scan_t[cloud.scan], raw[:, 0])


def test_laz_keeps_crs_and_coordinates(tmp_path):
    import laspy
    xyz = np.array([[283000.123, 4615000.456, 261.789]] * 2)
    io.write_laz(tmp_path / 'a.laz', xyz, np.array([5, 6]), tree_id=np.array([1, 2]))
    las = laspy.read(tmp_path / 'a.laz')
    np.testing.assert_allclose(las.xyz, xyz, atol=1e-3)
    assert las.header.parse_crs().to_epsg() == 25831 and las.tree_id.tolist() == [1, 2]


def test_registration_recovers_a_small_shift():
    rng = np.random.default_rng(1)
    base = np.vstack((np.column_stack((rng.uniform(0, 4, 30000), rng.uniform(0, 4, 30000), np.zeros(30000))),
                      np.column_stack((np.zeros(15000), rng.uniform(0, 4, 15000), rng.uniform(0, 2, 15000))),
                      np.column_stack((rng.uniform(0, 4, 15000), np.zeros(15000), rng.uniform(0, 2, 15000)))))
    moved = base[::4] + [0.04, -0.03, 0.02]
    pts, group = np.vstack((base, moved)), np.r_[np.zeros(len(base), int), np.ones(len(moved), int)]
    xi, ok, _ = register.group_corrections(pts, group, np.tile(pts.mean(0), (2, 1)), threads=2)
    assert ok[1]
    np.testing.assert_allclose(xi[1, 3:], [-0.04, 0.03, -0.02], atol=0.015)
