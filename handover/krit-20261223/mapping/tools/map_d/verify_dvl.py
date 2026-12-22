"""Compare archived replay bytes against make_eval_bag.SensorBias.dvl, independent of map inference."""
import json
import sys
from pathlib import Path
import numpy as np
from prep import replay_velocity

data, bag, factor = sys.argv[1:]
rows = [json.loads(line) for line in (Path(data)/'dvl.jsonl').read_text().splitlines()]
src = np.array([[r['velocity'][a] for a in 'xyz'] for r in rows])
valid = np.isfinite(src).all(axis=1) & np.array([-1.0 not in r['velocity_covariance'] for r in rows])
src[valid] *= float(factor)
t, actual = replay_velocity(bag)
np.testing.assert_array_equal(t, [r['_t'] for r in rows])
np.testing.assert_array_equal(actual, src * [1., -1., -1.])
print(len(t), 'timestamps and biased velocities identical, scale', factor)
