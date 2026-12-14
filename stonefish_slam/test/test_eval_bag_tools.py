"""Evaluation-bag tooling (tools/eval_dataset): the DVL outage transform and the clear-water window rule."""
import importlib.util
import math
import pathlib
from types import SimpleNamespace

import numpy as np
import pytest

from stonefish_slam.eval.trajectory import wrap_angle

TOOLS = pathlib.Path(__file__).resolve().parents[2] / 'tools' / 'eval_dataset'


def _load(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / f'{name}.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_outage_transform_changes_only_covariance_and_velocity():
    mk = _load('make_eval_bag')
    m = SimpleNamespace(velocity=SimpleNamespace(x=0.1, y=-0.2, z=0.0), velocity_covariance=[0.0] * 9,
                        altitude=4.2, header='h')
    out = mk.mark_dvl_invalid(m)
    assert out.velocity_covariance == [-1.0] * 9
    assert (out.velocity.x, out.velocity.y, out.velocity.z) == (99.0, 99.0, 99.0)
    assert (out.altitude, out.header) == (4.2, 'h')


def test_clear_window_is_first_stamp_after_offset_with_altitude_held():
    fc = _load('find_clear_outage').first_clear_start
    dvl = [float(t) for t in range(0, 400)]
    alt = [(t + 0.5, 1.0 if 150 <= t < 160 else 5.0) for t in range(0, 400)]
    # offset 120 s -> candidates from 120; windows [t, t+60] touching 150..160 are rejected -> first clear is 160
    assert fc(dvl, alt, 120.0, 60.0, 3.0) == 160.0
    assert fc(dvl, [(t, 5.0) for t, _ in alt], 120.0, 60.0, 3.0) == 120.0
    assert fc(dvl, alt, 120.0, 60.0, 9.0) is None            # never clear enough
    assert fc(dvl[:150], alt[:150], 120.0, 60.0, 3.0) is None  # window not covered by data


def test_clear_window_needs_altitude_over_its_whole_length_not_only_at_its_end():
    fc = _load('find_clear_outage').first_clear_start
    dvl = [float(t) for t in range(0, 400)]
    late = [(float(t), 5.0) for t in range(130, 400)]                   # altitude record starts at 130
    assert fc(dvl, late, 120.0, 60.0, 3.0) == 129.0   # first stamp within one period (1 s) of the record
    hole = [(float(t), 5.0) for t in range(0, 400) if not 150 <= t < 160]   # no samples in 150..160
    assert fc(dvl, hole, 120.0, 60.0, 3.0) == 159.0


def _quat(yaw, pitch=0.1, roll=-0.2):
    cy, sy, cp, sp, cr, sr = (math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2),
                              math.cos(roll / 2), math.sin(roll / 2))
    return SimpleNamespace(w=cr * cp * cy + sr * sp * sy, x=sr * cp * cy - cr * sp * sy,
                           y=cr * sp * cy + sr * cp * sy, z=cr * cp * sy - sr * sp * cy)


def _third_row(q):
    return [2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)]


@pytest.mark.parametrize('mode', ['constant', 'deviation'])
def test_sensor_bias_matches_the_nav_bias_realisation(mode):
    from stonefish_slam.eval.nav_bias import heading_error, realisations
    mk = _load('make_eval_bag')
    bias = realisations(mode, 1, 3)[0]
    sb = mk.SensorBias(bias, t0=100.0, yaw0=0.4)
    # DVL: every axis scaled by 1 + s, covariance kept; invalid samples (covariance -1, non-finite) untouched
    m = SimpleNamespace(velocity=SimpleNamespace(x=0.2, y=-0.1, z=0.05), velocity_covariance=[0.0] * 9, beams=[])
    sb.dvl(m)
    assert [m.velocity.x, m.velocity.y, m.velocity.z] == pytest.approx([c * (1 + bias['s']) for c in (0.2, -0.1, 0.05)])
    assert m.velocity_covariance == [0.0] * 9
    bad = SimpleNamespace(velocity=SimpleNamespace(x=99.0, y=99.0, z=99.0), velocity_covariance=[-1.0] * 9, beams=[])
    sb.dvl(bad)
    assert (bad.velocity.x, bad.velocity.y, bad.velocity.z) == (99.0, 99.0, 99.0)
    # IMU: yaw moves by nav_bias.heading_error of the unbiased relative heading, the vertical row (roll, pitch) and the norm do not
    for k, yaw in enumerate(np.linspace(-3.0, 3.0, 13)):
        q = _quat(yaw)
        row, stamp = _third_row(q), 100.0 + 90.0 * k
        im = SimpleNamespace(orientation=q, header=SimpleNamespace(stamp=SimpleNamespace(
            sec=int(stamp), nanosec=int(round((stamp % 1) * 1e9)))))
        psi = float(wrap_angle(mk.quat_yaw(q) - 0.4))
        want = float(heading_error(np.array([100.0, stamp]), np.array([psi, psi]), bias)[1])
        before = mk.quat_yaw(q)
        mk.SensorBias(bias, 100.0, 0.4).imu(im)
        assert float(wrap_angle(mk.quat_yaw(q) - before)) == pytest.approx(want, abs=1e-12)
        assert _third_row(q) == pytest.approx(row, abs=1e-12)
        assert q.w ** 2 + q.x ** 2 + q.y ** 2 + q.z ** 2 == pytest.approx(1.0, abs=1e-12)


def test_bag_roundtrip_unbiased_is_byte_identical_and_biased_follows_the_model(tmp_path):
    rosbag2_py = pytest.importorskip('rosbag2_py')
    pytest.importorskip('stonefish_msgs')
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import FluidPressure, Imu
    from stonefish_msgs.msg import DVL
    from stonefish_slam.eval.nav_bias import heading_error, realisations
    mk = _load('make_eval_bag')
    n, t_first = 40, 1000.0
    types = {'/bluerov2/dvl': ('stonefish_msgs/msg/DVL', DVL), '/bluerov2/imu': ('sensor_msgs/msg/Imu', Imu),
             '/bluerov2/pressure': ('sensor_msgs/msg/FluidPressure', FluidPressure)}
    src = str(tmp_path / 'src')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=src, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    for name, (typ, _) in types.items():
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr',
                                                offered_qos_profiles=''))
    yaws = np.linspace(0.0, 3.5, n)
    for k in range(n):
        t = t_first + 0.1 * k
        stamp = dict(sec=int(t), nanosec=int(round((t % 1) * 1e9)))
        d = DVL()
        d.header.stamp.sec, d.header.stamp.nanosec = stamp['sec'], stamp['nanosec']
        d.velocity.x, d.velocity.y, d.velocity.z = 0.3, 0.01 * k, -0.02
        i = Imu()
        i.header.stamp.sec, i.header.stamp.nanosec = stamp['sec'], stamp['nanosec']
        q = _quat(yaws[k])
        i.orientation.w, i.orientation.x, i.orientation.y, i.orientation.z = q.w, q.x, q.y, q.z
        p = FluidPressure()
        p.fluid_pressure = 101325.0 + k
        for name, msg in (('/bluerov2/dvl', d), ('/bluerov2/imu', i), ('/bluerov2/pressure', p)):
            w.write(name, serialize_message(msg), int(t * 1e9))
    del w

    def read(path):
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
        out = []
        while r.has_next():
            out.append(r.read_next())
        return out

    topics = ['--topics', *types]
    mk.main([src, str(tmp_path / 'plain'), *topics])
    assert read(src) == read(str(tmp_path / 'plain'))               # no bias: every message byte for byte
    mk.main([src, str(tmp_path / 'b'), *topics, '--bias-mode', 'deviation', '--bias-seed', '0'])
    bias = realisations('deviation', 1, 0)[0]
    a, b = read(src), read(str(tmp_path / 'b'))
    assert [(x[0], x[2]) for x in a] == [(x[0], x[2]) for x in b]    # same topics, order, receive stamps
    imu_e = []
    for (topic, d0, _), (_, d1, _) in zip(a, b):
        if topic == '/bluerov2/pressure':
            assert d0 == d1
            continue
        m0, m1 = deserialize_message(d0, types[topic][1]), deserialize_message(d1, types[topic][1])
        if topic == '/bluerov2/dvl':
            assert m1.velocity.x == pytest.approx(0.3 * (1 + bias['s']), rel=1e-12)
            assert list(m1.velocity_covariance) == list(m0.velocity_covariance)
        else:
            imu_e.append(float(wrap_angle(mk.quat_yaw(m1.orientation) - mk.quat_yaw(m0.orientation))))
    # the first DVL stamp and first IMU sample coincide here, so t_ref = t_first and yaw_ref = yaws[0]
    t = t_first + 0.1 * np.arange(n)
    assert imu_e == pytest.approx(heading_error(t, wrap_angle(yaws - yaws[0]), bias), abs=1e-9)

    # --bias-scale K: the same realisation with every magnitude K times, written into the README
    mk.main([src, str(tmp_path / 'b4'), *topics, '--bias-mode', 'deviation', '--bias-seed', '0', '--bias-scale', '4'])
    bias4 = realisations('deviation', 1, 0, 4.0)[0]
    assert bias4['s'] == pytest.approx(4.0 * bias['s']) and bias4['phi'] == bias['phi']
    for (topic, d0, _), (_, d1, _) in zip(a, read(str(tmp_path / 'b4'))):
        if topic == '/bluerov2/dvl':
            assert deserialize_message(d1, DVL).velocity.x == pytest.approx(0.3 * (1 + bias4['s']), rel=1e-12)
    assert 'scale 4 x the datasheet values' in (tmp_path / 'b4' / 'README.md').read_text()
    with pytest.raises(SystemExit):
        mk.main([src, str(tmp_path / 'b5'), *topics, '--bias-scale', '4'])          # scale without a mode
