"""Evaluation-bag tooling (tools/eval_dataset): the DVL outage transform and the clear-water window rule."""
import importlib.util
import pathlib
from types import SimpleNamespace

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
