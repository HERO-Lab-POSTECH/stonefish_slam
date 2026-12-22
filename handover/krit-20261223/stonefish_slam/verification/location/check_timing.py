"""Post-run timing check. Do not read or affect estimator state."""

import csv
import json
from pathlib import Path
from sys import argv

EVENTS = (
    "receive",
    "paired",
    "camera_start",
    "camera_input_done",
    "candidates",
    "published",
)


def aligned(events, records):
    by_stamp = {}
    for line in events:
        row = json.loads(line)
        by_stamp.setdefault(row["ns"], []).append(row)
    count = 0
    for line in records:
        trace = json.loads(line)
        stamp = trace["ns"]
        rows = by_stamp.pop(stamp, [])
        if trace["key"] != count or tuple(r["event"] for r in rows) != EVENTS:
            raise ValueError(f"Missing or duplicate event at key {count}")
        a, b, c, d, e, f = rows
        if f["key"] != count or not (b["previous_ns"] <= stamp <= b["next_ns"]):
            raise ValueError(f"Unmatched key or navigation at key {count}")
        if any(x["steady_ns"] > y["steady_ns"] for x, y in zip(rows, rows[1:])):
            raise ValueError(f"Misordered events at key {count}")

        def ms(x, y):
            return (y["steady_ns"] - x["steady_ns"]) * 1e-6

        yield dict(
            key=count,
            stamp_ns=stamp,
            output_ros_ns=f["ros_ns"],
            output_wall_ns=f["wall_ns"],
            held=b["held"],
            nav_lookahead_ms=(b["next_ns"] - stamp) * 1e-6,
            pairing_ms=ms(a, b),
            camera_input_ms=ms(c, d),
            camera_through_candidates_ms=ms(c, e),
            arrival_to_publish_ms=ms(a, f),
            ros_age_ms=(f["ros_ns"] - stamp) * 1e-6,
        )
        count += 1
    if not count or any(
        r["event"] not in EVENTS[:2] for extra in by_stamp.values() for r in extra
    ):
        raise ValueError("Publication or camera record missing its peer")


if __name__ == "__main__":
    for name in argv[1:]:
        p = Path(name)
        with (
            (p / "loop_dump.timing.jsonl").open() as events,
            (p / "loop_dump.camera.jsonl").open() as records,
        ):
            rows = list(aligned(events, records))
        with (p / "output_timing.csv").open("x") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
        print(p.name, len(rows))
