"""Offline integrity and worked-example checks. Requires only Python 3.10+."""
import csv
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def require(condition, field):
    if not condition:
        raise SystemExit(f"Check failed: {field}")


def verify_files():
    listed = set()
    for line in (ROOT/'SHA256SUMS').read_text().splitlines():
        digest, name = line.split('  ', 1)
        path = ROOT/name
        require(path.resolve().is_relative_to(ROOT) and not path.is_symlink(), name)
        require(name not in listed and path.is_file(), name)
        require(hashlib.sha256(path.read_bytes()).hexdigest() == digest, name)
        listed.add(name)
    require('run.sh' in listed and 'replay/SHA256SUMS' in listed, 'manifest')
    print('Verified files:', len(listed))


def examples():
    folder = ROOT/'example'
    if not folder.is_dir():
        return
    with (folder/'grid.csv').open() as f:
        rows = list(csv.DictReader(f))
    with (folder/'paired.csv').open() as f:
        result, = csv.DictReader(f)
    causal = json.loads((folder/'causal.json').read_text())
    end = 100 * causal['e_end_m'] / causal['L']
    require(math.isclose(end, float(result['m1']), abs_tol=1e-9), 'end error')
    require(len(rows) == int(result['grid']), '1 Hz sample count')
    for i,row in enumerate(rows):
        require(math.isclose(float(row['t']) - float(rows[0]['t']), i, abs_tol=1e-6), 'timeline')
    for prefix, key in [('', 'm4'), ('dr_', 'dr4')]:
        errors = [math.hypot(float(r[prefix+'x'])-float(r['truth_x']),
                             float(r[prefix+'y'])-float(r['truth_y'])) for r in rows]
        require(all(math.isfinite(e) for e in errors), 'coordinates')
        frac = 100 * sum(e <= 1 for e in errors) / len(rows)
        require(math.isclose(frac, float(result[key]), abs_tol=1e-8), key)
        print(prefix or 'estimate', 'within 1 m (%)', round(frac,4), 'mean (m)',round(sum(errors)/len(rows),4))
    print(result['tag'], 'end error (%):',round(end,6),'DR (%):',result['dr1'])
    with (folder/'passes.csv').open() as f:
        passes = list(csv.DictReader(f))
    labels = []
    for r in passes:
        found = int(r['n_matched'])*2 > int(r['n_eligible'])
        label = ('RIGHT' if r['kind_given']==r['kind'] else 'WRONG_KIND') if found else 'MISSED'
        require(label==r['outcome'], 'pass outcome')
        labels.append(label)
    require(len(labels)==64 and labels.count('RIGHT')==57, 'classification counts')
    print('Independent classification:',labels.count('RIGHT'),'/',len(labels))


if __name__ == '__main__':
    verify_files()
    examples()

