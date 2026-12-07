"""The main slam_node must actually forward the 3D update-method parameters.

`config/slam.yaml` (mapping_3d.update_method) sets `'iwlo'` and
`launch/slam.launch.py` loads `config/mapping/method_{update_method}.yaml`
accordingly, but `SonarMapping3D` reads the method from the config DICT that
`core/slam.py` builds (`config.get('update_method', 'log_odds')` at
mapping_3d.py:161). If slam.py never puts the key there, every main-pipeline
run silently falls back to log_odds and the whole IWLO branch - including
`set_iwlo_params` and the intensity weighting - is unreachable, no matter what
the YAML says. The standalone node (`nodes/mapping_3d_standalone_node.py`)
does forward it, which is why the method appeared to work when tested there.

slam.py imports rclpy at module top so it cannot be loaded in this
environment (CONVENTIONS.md §2.8). This gate is therefore static AST: it
checks that each parameter SonarMapping3D looks for is both declared and
placed into the config dict, and that the 3D mapper is not fed the 2D
intensity threshold.
"""
import ast
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
SLAM_PY = REPO_ROOT / "stonefish_slam" / "core" / "slam.py"

# Keys SonarMapping3D reads for the non-default update methods
# (mapping_3d.py:161 update_method, :199-205 set_iwlo_params, :251-255
# ray_config IWLO fields, :116 intensity_threshold).
METHOD_KEYS = ("update_method", "sharpness", "decay_rate", "min_alpha")
# Not method-specific, but they fell to `config.get` defaults for months because
# slam.py declared them without forwarding — hold the forwarding too.
FORWARDED_KEYS = METHOD_KEYS + ("propagation_radius", "propagation_sigma")


def _slam_tree():
    return ast.parse(SLAM_PY.read_text())


def _declared_parameters(tree):
    """Every name passed to self.declare_parameter('<name>', ...)."""
    names = set()
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "declare_parameter"
            and node.args
            and isinstance(node.args[0], ast.Constant)
        ):
            names.add(node.args[0].value)
    return names


MAPPING_3D_SRC = REPO_ROOT / "stonefish_slam" / "core" / "mapping_3d.py"


def _forwarded_mapping_3d_keys():
    """Keys `mapping_3d_config_from_params` reads as `mapping_3d.<key>` (its table)."""
    for node in ast.walk(ast.parse(MAPPING_3D_SRC.read_text())):
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == "_MAPPING_3D_PARAMS":
                    return {e.value for e in node.value.elts}
    pytest.fail("_MAPPING_3D_PARAMS table not found in core/mapping_3d.py")


def _slam_builds_config_from_the_table(tree):
    """core/slam.py assigns `mapping_3d_config = mapping_3d_config_from_params(...)`."""
    for node in ast.walk(tree):
        if (isinstance(node, ast.Assign) and isinstance(node.value, ast.Call)
                and isinstance(node.value.func, ast.Name)
                and node.value.func.id == "mapping_3d_config_from_params"):
            return any(isinstance(t, ast.Name) and t.id == "mapping_3d_config"
                       for t in node.targets)
    return False


@pytest.mark.parametrize("key", FORWARDED_KEYS)
def test_method_parameter_is_declared(key):
    """A parameter the launch file supplies must be declared, or ROS drops it."""
    declared = _declared_parameters(_slam_tree())
    assert f"mapping_3d.{key}" in declared, (
        f"core/slam.py never declares mapping_3d.{key}; the value in "
        f"config/mapping/method_*.yaml cannot reach the node"
    )


@pytest.mark.parametrize("key", FORWARDED_KEYS)
def test_method_parameter_reaches_the_mapper(key):
    """The declared parameter must also be put into mapping_3d_config.

    Since C2 the dict is built by `mapping_3d_config_from_params` from one table
    (`_MAPPING_3D_PARAMS`); slam.py must use it and the table must carry the key.
    """
    assert _slam_builds_config_from_the_table(_slam_tree()), (
        "core/slam.py no longer builds mapping_3d_config with mapping_3d_config_from_params"
    )
    assert key in _forwarded_mapping_3d_keys(), (
        f"'{key}' is missing from _MAPPING_3D_PARAMS, so SonarMapping3D falls "
        f"back to its default and the configured update method is ignored"
    )


def test_launch_override_uses_the_declared_parameter_name():
    """slam.launch.py's runtime override must name mapping_3d.update_method.

    A bare top-level 'update_method' key is not a parameter the node declares,
    so the launch argument would be dropped and the method could never be
    overridden from the command line.
    """
    launch_py = REPO_ROOT / "launch" / "slam.launch.py"
    tree = ast.parse(launch_py.read_text())
    keys = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and isinstance(node.value, ast.Dict):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == "param_dict":
                    keys = {
                        k.value for k in node.value.keys if isinstance(k, ast.Constant)
                    }
    assert keys, "param_dict literal not found in launch/slam.launch.py"
    assert "mapping_3d.update_method" in keys
    assert "update_method" not in keys, (
        "bare 'update_method' is not declared by the node and is silently dropped"
    )


def test_launch_default_method_comes_from_mapping_yaml():
    """The launch default must not hardcode a method that contradicts the config."""
    yaml = pytest.importorskip("yaml")
    mapping_yaml = REPO_ROOT / "config" / "slam.yaml"
    with open(mapping_yaml) as fh:
        configured = (
            yaml.safe_load(fh)["/**"]["ros__parameters"]["mapping_3d"]
        )["update_method"]

    source = (REPO_ROOT / "launch" / "slam.launch.py").read_text()
    tree = ast.parse(source)
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == "DeclareLaunchArgument"
            and node.args
            and isinstance(node.args[0], ast.Constant)
            and node.args[0].value == "update_method"
        ):
            for kw in node.keywords:
                if kw.arg == "default_value":
                    assert not isinstance(kw.value, ast.Constant), (
                        f"update_method default is hardcoded; config/slam.yaml "
                        f"selects {configured!r} and would be overridden"
                    )
                    return
    pytest.fail("update_method DeclareLaunchArgument not found")


def test_every_mapping_3d_yaml_key_is_declared():
    """Category gate: no mapping_3d.* YAML key may be silently dropped.

    The IWLO fix closed four instances of this defect class; this test closes
    the class. Any key advertised under slam_node.ros__parameters.mapping_3d
    in config/slam.yaml or config/mapping/method_*.yaml must be declared
    by core/slam.py, or ROS discards it without a sound.
    """
    yaml = pytest.importorskip("yaml")
    declared = _declared_parameters(_slam_tree())
    yaml_files = [REPO_ROOT / "config" / "slam.yaml"] + sorted(
        (REPO_ROOT / "config" / "mapping").glob("method_*.yaml")
    )
    missing = []
    for path in yaml_files:
        with open(path) as fh:
            params = yaml.safe_load(fh)["/**"]["ros__parameters"]
        for key in params.get("mapping_3d", {}):
            if f"mapping_3d.{key}" not in declared:
                missing.append(f"{path.name}: mapping_3d.{key}")
    assert not missing, (
        "YAML advertises mapping_3d keys core/slam.py never declares "
        f"(silently dropped): {missing}"
    )


def test_3d_mapper_gets_the_3d_intensity_threshold():
    """The 3D config must not be fed the 2D grid's intensity threshold.

    The shared table only reads `mapping_3d.<key>`, so listing the key there is the guarantee.
    """
    assert "intensity_threshold" in _forwarded_mapping_3d_keys()
    assert _slam_builds_config_from_the_table(_slam_tree())


# ---------------------------------------------------------------------------
# P1-7: a knob forwarded to one C++ config but not the other
# ---------------------------------------------------------------------------

MAPPING_3D_PY = REPO_ROOT / "stonefish_slam" / "core" / "mapping_3d.py"


def _fields_assigned_on(obj_name):
    """Every `<obj_name>.<field> = ...` target in mapping_3d.py.

    ray_config is a local, dda_config is reached as self.dda_config — accept both.
    """
    tree = ast.parse(MAPPING_3D_PY.read_text())
    fields = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Assign):
            continue
        for target in node.targets:
            if not isinstance(target, ast.Attribute):
                continue
            base = target.value
            if isinstance(base, ast.Name) and base.id == obj_name:
                fields.add(target.attr)
            elif isinstance(base, ast.Attribute) and base.attr == obj_name:
                fields.add(target.attr)
    return fields


def test_gaussian_sigma_factor_reaches_the_ray_processor():
    """The DDA path forwarded this knob; the RayProcessor path did not.

    RayProcessorConfig carries its own C++ default, so a missing assignment is
    silent — the operator's YAML value simply never applies on the production
    path (mapping_3d.py:226-252), which is the one slam_node uses.
    """
    ray_fields = _fields_assigned_on("ray_config")
    dda_fields = _fields_assigned_on("dda_config")

    assert "gaussian_sigma_factor" in dda_fields, "test premise moved"
    assert "gaussian_sigma_factor" in ray_fields, (
        "ray_config never receives gaussian_sigma_factor, so the C++ default "
        "wins and the knob is inert on the production path"
    )


def test_ray_processor_default_matches_the_python_default():
    """The two defaults must agree, or the knob's meaning depends on the path.

    Every Python-side default is 2.5 (mapping_3d.py, the standalone node, and
    test_mapping_3d_characterization.py); ray_processor.h shipped 3.0.
    """
    ray_processor = pytest.importorskip(
        "stonefish_slam.ray_processor",
        reason="ray_processor extension not staged",
    )
    assert ray_processor.RayProcessorConfig().gaussian_sigma_factor == pytest.approx(2.5)


def test_no_launch_file_reads_the_yaml_by_the_old_root_key():
    """config/slam.yaml 의 루트는 `/**` — `slam_node` 로 읽으면 조용히 폴백으로 떨어진다.

    config 6 → 1 통합에서 루트 키가 `slam_node:` 에서 `/**:` 로 바뀌었다.
    `.get('slam_node', {})` 는 예외 없이 `{}` 를 내므로 뒤따르는 폴백 기본값이
    yaml 의 실제 값을 조용히 이긴다 — mapping_3d_standalone 에서 실제로
    `update_method` 가 'iwlo' 대신 'log_odds' 로 떨어졌다.

    값이 아니라 *읽는 경로* 를 가드한다. launch 파일은 import 시점에
    get_package_share_directory 를 부르므로 테스트에서 로드할 수 없다.
    """
    offenders = []
    for launch_file in sorted((REPO_ROOT / "launch").glob("*.launch.py")):
        source = launch_file.read_text()
        for pattern in ("get('slam_node'", 'get("slam_node"',
                        "['slam_node']", '["slam_node"]'):
            if pattern in source:
                offenders.append(f"{launch_file.name}: {pattern}")
    assert not offenders, (
        "launch 가 yaml 을 옛 루트 키로 읽는다 (루트는 `/**`): " + ", ".join(offenders)
    )
