# SPDX-FileCopyrightText: 2025 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later

"""FFT 의 스레드 수는 이 프로세스가 실제로 쓸 수 있는 CPU 수여야 한다.

`workers=-1` 은 `os.cpu_count()` — 호스트의 모든 CPU(krit 서버 28)다. 컨테이너가
`--cpus=N` (CFS 할당량)으로 묶이면 그만큼의 스레드가 주기마다 할당량을 먼저 써 버리고,
커널은 다음 주기까지 그룹의 모든 스레드를 세운다 — 항법 출력 스레드와 DDS 스레드까지.
1 CPU 오프라인 재생에서 FFT 시드가 28 스레드로 1 스레드의 두 배 걸렸고 결과는 비트까지
같았다(krit 작업 폴더 tracks/throughput.md).

여기서 고정하는 것:
  1. `usable_cpu_count` 가 cgroup v2 `cpu.max` 할당량(자기와 조상 중 가장 작은 것, 내림)으로
     친화 CPU 수를 줄인다. 할당량이 없거나 읽을 수 없으면 친화 CPU 수 그대로.
  2. 이 모듈의 모든 scipy.fft 호출이 그 수(`_fft_workers()`)를 쓴다 — 상수 -1 이 남지 않는다.
  3. 전제: 스레드 수가 변환 결과를 바꾸지 않는다(비트 같음). 이것이 깨지면 이 고침은
     결과를 바꾸는 고침이 된다.
"""
import ast
import os
import sys
import types
from pathlib import Path

import numpy as np
import pytest

# Loaded before the fixture snapshots sys.modules, so its teardown does not drop them.
pytest.importorskip("scipy.fft")
pytest.importorskip("scipy.interpolate")

ROOT = Path(__file__).resolve().parents[1]
REL = "stonefish_slam/core/localization_fft.py"


@pytest.fixture
def fft_module(load_module):
    preexisting = set(sys.modules)
    for name in ("stonefish_slam", "stonefish_slam.utils", "stonefish_slam.utils.sonar"):
        if name not in sys.modules:
            sys.modules[name] = types.ModuleType(name)
    if "stonefish_slam.utils.sonar" not in preexisting:          # a stub of ours, not the real module
        sys.modules["stonefish_slam.utils.sonar"].OculusProperty = object
    try:
        yield load_module(REL, "localization_fft_workers")
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


def _tree(tmp_path, membership, files):
    """가짜 cgroup v2 트리: `/proc/self/cgroup` 한 줄과 경로별 cpu.max."""
    tmp_path.mkdir(parents=True, exist_ok=True)
    proc = tmp_path / "cgroup"
    proc.write_text(membership)
    root = tmp_path / "fs"
    for rel, text in files.items():
        d = root / rel
        d.mkdir(parents=True, exist_ok=True)
        (d / "cpu.max").write_text(text)
    root.mkdir(exist_ok=True)
    return str(root), str(proc)


def test_a_container_quota_caps_the_worker_count(fft_module, tmp_path):
    # docker run --cpus=1, private cgroup namespace: the container's own cgroup is '/'
    root, proc = _tree(tmp_path, "0::/\n", {".": "100000 100000\n"})
    assert fft_module.usable_cpu_count(root, proc, affinity=16) == 1


def test_a_fractional_quota_rounds_down_and_never_below_one(fft_module, tmp_path):
    root, proc = _tree(tmp_path, "0::/\n", {".": "250000 100000\n"})
    assert fft_module.usable_cpu_count(root, proc, affinity=16) == 2
    root, proc = _tree(tmp_path / "half", "0::/\n", {".": "50000 100000\n"})
    assert fft_module.usable_cpu_count(root, proc, affinity=16) == 1


def test_the_smallest_quota_on_the_path_counts(fft_module, tmp_path):
    # host cgroup namespace: the process sits deeper; a parent slice holds the quota
    root, proc = _tree(tmp_path, "0::/system.slice/docker-abc.scope\n", {
        "system.slice/docker-abc.scope": "max 100000\n",
        "system.slice": "400000 100000\n",
    })
    assert fft_module.usable_cpu_count(root, proc, affinity=28) == 4


def test_no_quota_keeps_the_affinity(fft_module, tmp_path):
    root, proc = _tree(tmp_path, "0::/user.slice\n", {"user.slice": "max 100000\n"})
    assert fft_module.usable_cpu_count(root, proc, affinity=16) == 16
    root, proc = _tree(tmp_path / "none", "0::/\n", {})          # root cgroup: no cpu.max at all
    assert fft_module.usable_cpu_count(root, proc, affinity=16) == 16


def test_an_affinity_below_the_quota_wins(fft_module, tmp_path):
    root, proc = _tree(tmp_path, "0::/\n", {".": "800000 100000\n"})
    assert fft_module.usable_cpu_count(root, proc, affinity=2) == 2


def test_cgroup_v1_or_unreadable_membership_keeps_the_affinity(fft_module, tmp_path):
    root, proc = _tree(tmp_path, "4:cpu,cpuacct:/docker/abc\n", {".": "100000 100000\n"})
    assert fft_module.usable_cpu_count(root, proc, affinity=8) == 8
    assert fft_module.usable_cpu_count(root, str(tmp_path / "missing"), affinity=8) == 8
    root, proc = _tree(tmp_path / "bad", "0::/\n", {".": "100000 0\n"})      # malformed: skipped, no crash
    assert fft_module.usable_cpu_count(root, proc, affinity=8) == 8


def test_the_default_reads_this_process(fft_module):
    n = fft_module.usable_cpu_count()
    assert 1 <= n <= len(os.sched_getaffinity(0))


def test_every_fft_call_uses_the_derived_worker_count():
    tree = ast.parse((ROOT / "core" / "localization_fft.py").read_text(encoding="utf-8"))
    calls = [n for n in ast.walk(tree)
             if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
             and isinstance(n.func.value, ast.Name) and n.func.value.id == "_sfft"]
    assert len(calls) >= 6                       # fft2 / ifft2 in decomposition, correlation, prep
    for c in calls:
        kw = {k.arg: k.value for k in c.keywords}
        w = kw.get("workers")
        assert isinstance(w, ast.Call) and isinstance(w.func, ast.Name) \
            and w.func.id == "_fft_workers", f"line {c.lineno}: workers={ast.dump(w) if w else None}"


def test_the_worker_count_does_not_change_the_transform():
    """전제 — pocketfft 는 1-D 변환 하나를 한 스레드가 다 한다. 크기는 직교영상 패딩 뒤(1044x1445)."""
    sfft = pytest.importorskip("scipy.fft")
    rng = np.random.default_rng(0)
    img = rng.random((1044, 1445))
    spec = sfft.fft2(img, workers=1)
    assert np.array_equal(spec, sfft.fft2(img, workers=4))
    assert np.array_equal(sfft.ifft2(spec, workers=1), sfft.ifft2(spec, workers=4))
