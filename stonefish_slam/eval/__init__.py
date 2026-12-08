"""Offline evaluation of localization and maps against ground truth.

Ground truth enters here and nowhere in the estimation path: these modules
read recorded bags after a run. Pure numpy (+ scipy for nearest neighbours),
so they load without rclpy; only `bag_io` needs rosbag2_py.

    trajectory  N1 · N2 · N3 · R · ATE · heading error (PLAN §2.1)
    mapping     M1 volume accuracy · F-score@tau · Chamfer · volumetric IoU (PLAN §2.2)
    bag_io      trajectories straight from bag topics
    noise_calibration  navigation density q and ICP covariance scale from the
                `[INSTR] kf` log, with or without a reference trajectory
    map_reference  scene mesh -> height field · seabed · object volumes, M1a · M1b (camera-sonar map lane)
    python3 -m stonefish_slam.eval --help    command line
"""
