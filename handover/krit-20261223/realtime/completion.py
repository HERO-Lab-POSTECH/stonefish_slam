"""Print whether a realtime run kept up, from the counts the run itself wrote. Python 3.10+, no packages.

"Kept up at 1x" is a count, not a threshold: no keyframe left unprocessed when the replay ended, every keyframe's
map update succeeded, every published map was received, and every recorded sensor message arrived.
usage: completion.py OUTPUT/runs/TAG
"""
import json
import re
import sys
from pathlib import Path


def main(run):
    run = Path(run)
    s = json.loads((run / 'map/summary.json').read_text())
    rate = re.search(r'^rate (\S+) ', (run / 'commit.txt').read_text(), re.M).group(1)
    keys = s['dump_keys']
    counts = [
        ('replay rate', rate),
        ('keyframes', keys),
        ('map updates that succeeded', s['update_ok']),
        ('maps published', s['published']),
        ('maps received', s['received']),
        ('keyframes still queued at shutdown', len(s['shutdown']['queued'])),
        ('sensor messages recorded', s['sensor_expected']),
        ('sensor messages received', s['sensor_received']),
    ]
    for name, value in counts:
        print(f'{name}: {value}')
    for name in ('key', 'update', 'queue'):
        t = s['latency_ms'][name]
        if t:
            print(f'{name} ms: median {t["median"]:.0f}, p95 {t["p95"]:.0f}, max {t["max"]:.0f}')
    print('keyframes that took longer than the gap to the next one:', s['over_sensor_interval'])
    kept = (keys == s['update_ok'] == s['published'] == s['received'] and not s['shutdown']['queued']
            and s['sensor_expected'] == s['sensor_received'] and s['exact_sequence'] and s['same_snapshot']
            and not s['warnings'])
    print('warnings:', s['warnings'] or 'none')
    if not kept:
        print('DID NOT KEEP UP OR INCOMPLETE - do not use the values')
    elif float(rate) != 1:
        print(f'COMPLETE AT RATE {rate} - a tool check, not a 1x result')
    else:
        print('KEPT UP')
    return 0 if kept else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
