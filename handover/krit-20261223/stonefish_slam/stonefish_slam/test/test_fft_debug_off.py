"""FFT debug output is off by default (krit tracks/sonar-main-code.md 2, 2026-12-19).

fft_localization.verbose true prints a block per keyframe and writes PNG / npy files to /tmp/fft_debug
on every rotation estimate (core/localization_fft.py). slam.yaml had it on since the operator's version;
a product run must not write debug files. Every node that declares it defaults to off, and slam.yaml
says off.
"""
import ast
import pathlib

import pytest

yaml = pytest.importorskip('yaml')
PKG = pathlib.Path(__file__).resolve().parents[1]


def _declared(rel):
    tree = ast.parse((PKG / rel).read_text(encoding='utf-8'))
    return {n.args[0].value: n.args[1] for n in ast.walk(tree) if isinstance(n, ast.Call)
            and isinstance(n.func, ast.Attribute) and n.func.attr == 'declare_parameter'
            and len(n.args) > 1 and isinstance(n.args[0], ast.Constant)}


def test_slam_yaml_turns_fft_debug_off():
    with open(PKG.parent / 'config' / 'slam.yaml') as fh:
        p = next(iter(yaml.safe_load(fh).values()))['ros__parameters']
    assert p['fft_localization']['verbose'] is False


@pytest.mark.parametrize('rel', ['core/slam.py', 'nodes/fft_localization_node.py'])
def test_code_defaults_turn_fft_debug_off(rel):
    d = _declared(rel)['fft_localization.verbose']
    assert isinstance(d, ast.Constant) and d.value is False


def test_debug_files_are_written_only_under_verbose():
    """Every '/tmp/fft_debug' in the FFT module sits inside an `if self.verbose:` body."""
    tree = ast.parse((PKG / 'core' / 'localization_fft.py').read_text(encoding='utf-8'))
    found = []

    def visit(node, guarded):
        if isinstance(node, ast.Constant) and node.value == '/tmp/fft_debug':
            found.append(guarded)
        for child in ast.iter_child_nodes(node):
            visit(child, guarded or (isinstance(node, ast.If) and ast.unparse(node.test) == 'self.verbose'
                                     and child in node.body))
    visit(tree, False)
    assert found and all(found)
