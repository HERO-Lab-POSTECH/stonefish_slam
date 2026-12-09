# SPDX-FileCopyrightText: 2025 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later

"""FFT 의 스레드 수는 이 프로세스가 실제로 쓸 수 있는 CPU 수여야 한다.

`workers=-1` 은 `os.cpu_count()` — 호스트의 모든 CPU(krit 서버 28)다. 컨테이너가
`--cpus=N` (CFS 할당량)으로 묶이면 그만큼의 스레드가 주기마다 할당량을 먼저 써 버리고,
커널은 다음 주기까지 그룹의 모든 스레드를 세운다 — 항법 출력 스레드와 DDS 스레드까지.
1 CPU 오프라인 재생(Linux x86-64)에서 FFT 시드가 28 스레드로 1 스레드의 두 배 걸렸고 결과는 비트까지
같았다(krit 작업 폴더 tracks/throughput.md).

여기서 고정하는 것:
  1. `usable_cpu_count` 가 cgroup v2 `cpu.max` 할당량(자기와 조상 중 가장 작은 것, 내림)으로
     친화 CPU 수를 줄인다. 할당량이 없거나 읽을 수 없으면 친화 CPU 수 그대로.
  2. 이 모듈의 모든 scipy.fft 호출이 그 수(`_fft_workers()`)를 쓴다 — 상수 -1 이 남지 않는다.
  3. 전제: x86-64 · macOS 에서 스레드 수가 변환 결과를 바꾸지 않는다(비트 같음 — 잰 것은 1 대 4,
     x86-64 재생 28 대 1). 이것이 깨지면 이 고침은 결과를 바꾸는 고침이 된다. linux/arm64 의 manylinux
     scipy 휠에서는 이 전제가 성립하지 않았다(독립 검토가 잼; Jetson 의 apt scipy 는 재지 않음 — 아래
     전제 시험의 건너뜀 까닭).
"""
import ast
import os
import platform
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
    # 1.5 rounds to 2 but floors to 1 (2.5 and 0.5 cannot tell them apart: round() gives 2 and 0)
    root, proc = _tree(tmp_path / "one_and_half", "0::/\n", {".": "150000 100000\n"})
    assert fft_module.usable_cpu_count(root, proc, affinity=16) == 1


def test_the_smallest_quota_on_the_path_counts(fft_module, tmp_path):
    # host cgroup namespace: the process sits deeper; a parent slice holds the quota
    root, proc = _tree(tmp_path, "0::/system.slice/docker-abc.scope\n", {
        "system.slice/docker-abc.scope": "max 100000\n",
        "system.slice": "400000 100000\n",
    })
    assert fft_module.usable_cpu_count(root, proc, affinity=28) == 4
    # the first quota met (the child's 8) is not the answer when a parent holds a smaller one
    root, proc = _tree(tmp_path / "nested", "0::/system.slice/docker-abc.scope\n", {
        "system.slice/docker-abc.scope": "800000 100000\n",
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
    getaffinity = getattr(os, "sched_getaffinity", None)
    n = fft_module.usable_cpu_count()
    assert 1 <= n <= (len(getaffinity(0)) if getaffinity is not None else os.cpu_count())


def test_the_affinity_counts_not_the_host_cpu_count(fft_module, tmp_path, monkeypatch):
    # --cpuset-cpus=0-2 on a 28-CPU host: the old workers=-1 meant 28
    monkeypatch.setattr(os, "sched_getaffinity", lambda pid: {0, 1, 2}, raising=False)
    monkeypatch.setattr(os, "cpu_count", lambda: 28)
    root, proc = _tree(tmp_path, "0::/\n", {".": "max 100000\n"})
    assert fft_module.usable_cpu_count(root, proc) == 3


def test_without_an_affinity_call_the_cpu_count_is_used(fft_module, tmp_path, monkeypatch):
    # macOS has no os.sched_getaffinity: this used to raise on every FFT call
    monkeypatch.delattr(os, "sched_getaffinity", raising=False)
    monkeypatch.setattr(os, "cpu_count", lambda: 6)
    root, proc = str(tmp_path / "no_fs"), str(tmp_path / "no_proc_cgroup")
    assert fft_module.usable_cpu_count(root, proc) == 6
    monkeypatch.setattr(os, "cpu_count", lambda: None)               # count unknown
    assert fft_module.usable_cpu_count(root, proc) == 1


def test_the_worker_count_is_read_once_per_process(fft_module, monkeypatch):
    reads = []
    monkeypatch.setattr(fft_module, "usable_cpu_count", lambda: reads.append(1) or 3)
    fft_module._fft_workers.cache_clear()
    try:
        assert [fft_module._fft_workers() for _ in range(3)] == [3, 3, 3]
        assert len(reads) == 1, "read on every FFT call"
    finally:
        fft_module._fft_workers.cache_clear()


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


_LINUX_AARCH64 = platform.system() == "Linux" and platform.machine() in ("aarch64", "arm64")


@pytest.mark.skipif(
    _LINUX_AARCH64,
    reason="Linux aarch64: with the manylinux scipy wheels (1.10 / 1.15, measured by the independent "
           "review) pocketfft differs in the last bits between thread counts; one count against itself is "
           "deterministic. The Jetson's apt scipy was not measured. The bit-equality claim is made for "
           "x86-64 and macOS only; without a quota or a narrowed affinity the count equals the CPU count "
           "as before (ponytail in usable_cpu_count).")
def test_the_worker_count_does_not_change_the_transform():
    """전제 — x86-64 · macOS 에서 스레드 1 대 4 가 변환 결과를 바꾸지 않는다. 크기는 직교영상 패딩 뒤(1044x1445).

    Linux aarch64 에서는 건너뛴다 — manylinux 휠에서 성립하지 않았고(독립 검토), Jetson 의 apt scipy 는 재지
    않았다. 실패로 두지 않는 까닭: 거기서는 이 주장을 하지 않고
    (docstring · CHANGELOG 를 x86-64 · macOS 로 한정), 할당량 · 좁힌 친화가 없으면 스레드 수가 예전과
    같다. 조건을 느슨하게(allclose) 하면 x86-64 에서 전제가 깨지는 것도 못 잡으므로 그렇게 하지 않는다.
    """
    sfft = pytest.importorskip("scipy.fft")
    rng = np.random.default_rng(0)
    img = rng.random((1044, 1445))
    spec = sfft.fft2(img, workers=1)
    assert np.array_equal(spec, sfft.fft2(img, workers=4))
    assert np.array_equal(sfft.ifft2(spec, workers=1), sfft.ifft2(spec, workers=4))
