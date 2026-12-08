"""The camera loop source's images keep arriving while a keyframe is processed (core/camera_loop_input.py).

Live replays 12-09 (lawnmower r3/r4, server load 37-49): with the image subscription in the node's default
callback group, behind the sonar and keyframe callbacks, an image reached only 27-48 of 266-311 keyframes.
Here a callback in the default group blocks like keyframe processing while images are published; they
must reach the input's buffer during the block. A real rclpy executor in a private context, a topic of
this process's own.
"""
import os
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')


def test_images_reach_the_buffer_while_a_keyframe_blocks_the_default_group():
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    from stonefish_slam.core.camera_loop_input import CameraLoopInput

    ctx = Context()
    rclpy.init(context=ctx)
    node = executor = None
    try:
        topic = f'/camloop_starve_{os.getpid()}/image'
        node = rclpy.create_node(f'camloop_starve_{os.getpid()}', context=ctx)
        node.declare_parameter('loop.camera.image_topic', topic)
        node.declare_parameter('loop.camera.camera_info_topic', topic + '_info')
        node.declare_parameter('loop.camera.camera_xyz', [0.30, -0.06, 0.0])
        node.declare_parameter('loop.camera.camera_rpy', [1.0472, 0.0, 1.571])
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=20)  # slam.py
        rec = SimpleNamespace(ground=None, ground_sigma=0.5, gate=1.5, cov_scale=1.0, scale_sigma=0.1, tolerance=1.0,
                              alpha=0.002, null_min=499, null_prior=np.zeros(0), top_k=5)
        cam = CameraLoopInput(node, qos, lambda ns: None, rec)

        blocking, release, seen = threading.Event(), threading.Event(), {}

        def keyframe():   # default group, as the sonar / keyframe processing: holds it until released
            if blocking.is_set():
                return
            n0 = len(cam.images)
            blocking.set()
            release.wait(10.0)
            seen['during'] = len(cam.images) - n0

        node.create_timer(0.01, keyframe)
        executor = MultiThreadedExecutor(num_threads=2, context=ctx)
        executor.add_node(node)
        threading.Thread(target=executor.spin, daemon=True).start()

        pub = node.create_publisher(Image, topic, qos)
        deadline = time.monotonic() + 10.0
        while pub.get_subscription_count() < 1 and time.monotonic() < deadline:
            time.sleep(0.05)
        assert pub.get_subscription_count() >= 1, 'the input never subscribed'
        assert blocking.wait(10.0), 'the default group never ran'
        for i in range(20):
            msg = Image(height=2, width=2, encoding='mono8', step=2, data=bytes(4))
            msg.header.stamp.sec, msg.header.stamp.nanosec = 100, i * 50_000_000
            pub.publish(msg)
            time.sleep(0.03)
        time.sleep(0.5)
        release.set()
        deadline = time.monotonic() + 10.0
        while 'during' not in seen and time.monotonic() < deadline:
            time.sleep(0.05)
        assert seen.get('during', 0) >= 10, f"images buffered while the default group was busy: {seen.get('during')}"
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown(context=ctx)
