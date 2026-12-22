"""Offline scorer for a completed online run. Uses the unchanged v2 definitions for both tracks."""

import csv
import sys
from pathlib import Path

import numpy as np
import smr_score_v2 as score

reader = score.load_smr_score()


def evaluate(path):
    t, _, _ = reader.read_dump(str(path / "loop_dump.pkl"))
    db = str(path / "bag/bag_0.db3")
    dr = reader.read_odom(db, "/dead_reck/odom")
    truth = reader.read_odom(db, "/bluerov2/odometry")
    a, b = t[0], t[-1]
    if not dr[0, 0] <= a < b <= dr[-1, 0]:
        raise ValueError(f"{path}: incomplete navigation coverage")
    times = np.r_[a, dr[(dr[:, 0] > a) & (dr[:, 0] < b), 0], b]
    poses = np.column_stack(
        [
            np.interp(times, dr[:, 0], v)
            for v in (dr[:, 1], dr[:, 2], np.unwrap(dr[:, 4]))
        ]
    )
    nav = score.metrics_v2(times, poses, poses, truth)
    actual = score.score_run_v2(str(path), reader)
    if "node_final" not in actual:
        raise ValueError(f"{path}: no complete trajectory")
    assert actual["node_final"]["n_grid"] == nav["node_final"]["n_grid"]
    assert np.isclose(actual["causal"]["L"], nav["causal"]["L"])
    loops = reader.wrong_loops((path / "launch.log").read_text(errors="replace"), truth)
    return dict(
        tag=path.name,
        dr1=nav["causal"]["m1_end_err_pct"],
        dr4=100 * nav["node_final"]["m4_within_1m_frac"],
        m1=actual["causal"]["m1_end_err_pct"],
        m4=100 * actual["node_final"]["m4_within_1m_frac"],
        grid=actual["node_final"]["n_grid"],
        within=actual["node_final"]["n_within"],
        inserted_sonar=loops["inserted_sonar"],
        wrong_sonar=loops["wrong_sonar"],
        inserted_camera=loops["inserted_camera"],
        wrong_camera=loops["wrong_camera"],
    )


if __name__ == "__main__":
    records = [evaluate(Path(s)) for s in sys.argv[1:]]
    writer = csv.DictWriter(sys.stdout, fieldnames=records[0])
    writer.writeheader()
    writer.writerows(records)
