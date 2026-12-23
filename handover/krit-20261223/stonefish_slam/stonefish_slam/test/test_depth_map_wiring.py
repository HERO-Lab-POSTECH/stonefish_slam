"""`depth_map.enable` off (the default) leaves the node as it was: the module is not imported or built, and every
use of `self.depth_map` in the node sits under an `is not None` test, so the map update takes no new branch.

Read through the AST like test_loop_enable_wiring.py: slam.py pulls rclpy, gtsam and cv_bridge in at import time.
"""
import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TREE = ast.parse((ROOT / 'core/slam.py').read_text(encoding='utf-8'), filename='core/slam.py')
PARENT = {child: node for node in ast.walk(TREE) for child in ast.iter_child_nodes(node)}


def _is_depth_map(node):
    """`self.depth_map` or `node.depth_map`."""
    return isinstance(node, ast.Attribute) and node.attr == 'depth_map' and isinstance(node.value, ast.Name)


def _guards(node):
    """The source of the `if` tests a node sits under (its body, not its else)."""
    out = []
    while node in PARENT:
        parent = PARENT[node]
        if isinstance(parent, ast.If) and node in parent.body:
            out.append(ast.unparse(parent.test))
        node = parent
    return out


def test_the_parameter_is_declared_off():
    declared = [n for n in ast.walk(TREE) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                and n.func.attr == 'declare_parameter' and n.args and isinstance(n.args[0], ast.Constant)
                and n.args[0].value == 'depth_map.enable']
    assert len(declared) == 1
    assert isinstance(declared[0].args[1], ast.Constant) and declared[0].args[1].value is False


def test_the_parameter_keeps_out_of_the_mapping_3d_set():
    # the run tools compare the node's mapping_3d parameters with a registered set: a new name there stops them
    names = {n.args[0].value for n in ast.walk(TREE) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
             and n.func.attr == 'declare_parameter' and n.args and isinstance(n.args[0], ast.Constant)
             and isinstance(n.args[0].value, str)}
    assert not any(name.startswith('mapping_3d.') and 'depth' in name for name in names)


def test_the_module_is_imported_and_built_only_under_the_parameter():
    imports = [n for n in ast.walk(TREE) if isinstance(n, ast.ImportFrom) and n.module
               and n.module.endswith('depth_map_input')]
    assert len(imports) == 1
    assert any("get_parameter('depth_map.enable').value" in g for g in _guards(imports[0]))
    built = [n for n in ast.walk(TREE) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
             and n.func.id == 'DepthMapInput']
    assert len(built) == 1
    assert any("get_parameter('depth_map.enable').value" in g for g in _guards(built[0]))


def test_it_starts_as_none():
    assigned = [n for n in ast.walk(TREE) if isinstance(n, ast.Assign) and any(_is_depth_map(t) for t in n.targets)]
    plain = [n for n in assigned if not _guards(n) or not any('depth_map.enable' in g for g in _guards(n))]
    assert plain and all(isinstance(n.value, ast.Constant) and n.value.value is None for n in plain)


def test_every_use_is_under_an_is_not_none_test():
    uses = [n for n in ast.walk(TREE) if isinstance(n, ast.Attribute) and _is_depth_map(n.value)]
    assert uses                                             # .map_lock, .keyframe, .close
    for use in uses:
        guards = _guards(use)
        assert any('depth_map' in g and 'is not None' in g for g in guards), ast.unparse(use)
