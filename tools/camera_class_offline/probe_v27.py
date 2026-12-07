"""v2.7 bag: camera / FLS frames and extrinsics (tf_static) — for the qualitative check.

usage: python probe_v27.py <kaist db3> <out_dir> [t_start_offset_s]
"""
import os
import sys

import numpy as np

from scene_gt import Db3, quat_to_rot

db_path, out = sys.argv[1:3]
os.makedirs(out, exist_ok=True)
db = Db3(db_path)
for name in sorted(db.topics):
    if any(k in name for k in ('camera', 'fls', 'tf_static', 'info')):
        print('TOPIC', name, db.topics[name][1])
seen = set()
for _, m in db.messages('/tf_static'):
    for tr in m.transforms:
        key = (tr.header.frame_id, tr.child_frame_id)
        if key in seen:
            continue
        seen.add(key)
        q, p = tr.transform.rotation, tr.transform.translation
        R = quat_to_rot((q.x, q.y, q.z, q.w))
        print('TF', key, 'xyz', np.round([p.x, p.y, p.z], 3), 'z-axis', np.round(R[:, 2], 3),
              'x-axis', np.round(R[:, 0], 3))
    if len(seen) > 60:
        break
for topic in ('/vehicle_synced/camera_front/image_color/compressed',
              '/vehicle_synced/camera_downward/image_color/compressed',
              '/vehicle_synced/image/fls2/image/compressed', '/vehicle_synced/image/fls1/image/compressed'):
    if topic not in db.topics:
        continue
    stamps = [t for t, _, _ in db.raw(topic)]
    print('N', topic, len(stamps), 'span_s', (stamps[-1] - stamps[0]) * 1e-9)
    for k, tb in enumerate(np.linspace(stamps[0], stamps[-1], 8).astype(np.int64)):
        for t, m in db.messages(topic, t0=tb, t1=tb + int(5e9)):
            tag = topic.split('/')[2] if 'camera' in topic else topic.split('/')[3]
            open(os.path.join(out, f'{tag}_{k}_{t}.{m.format.split(";")[0].strip() or "jpg"}'), 'wb').write(bytes(m.data))
            if k == 0:
                print('FMT', topic, m.format, m.header.frame_id)
            break
