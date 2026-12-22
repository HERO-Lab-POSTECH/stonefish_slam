"""judge3: topic counts of a made bag against its source (metadata.yaml only; no data analysis).
usage: verify_bag.py SRC_BAG_DIR OUT_BAG_DIR   exit 0 when every topic of the out bag has the source's count, and the
out bag has /bluerov2/imu /bluerov2/dvl /bluerov2/odometry."""
import sys
import yaml

def counts(d):
    m = yaml.safe_load(open(d + '/metadata.yaml'))['rosbag2_bagfile_information']
    return {t['topic_metadata']['name']: t['message_count'] for t in m['topics_with_message_count']}

s, o = counts(sys.argv[1]), counts(sys.argv[2])
bad = [t for t in o if s.get(t) != o[t]]
need = [t for t in ('/bluerov2/imu', '/bluerov2/dvl', '/bluerov2/odometry') if t not in o]
name = sys.argv[2].rstrip('/').split('/')[-1]
print(f"VERIFY {name}: " + ' '.join(f"{t.split('/', 2)[-1]}={o[t]}/{s.get(t)}" for t in sorted(o)))
if bad or need:
    print(f"VERIFY {name} MISMATCH {bad} missing {need}")
    sys.exit(1)
print(f"VERIFY {name} OK ({len(o)} topics equal to source)")
