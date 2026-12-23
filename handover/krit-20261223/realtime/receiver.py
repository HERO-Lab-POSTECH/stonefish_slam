"""Listen independently to the published Octomap on the launcher's DDS domain."""
from pathlib import Path
from map_io import TOPIC,clock,Store
import sys


def receive(folder):
    import rclpy
    from rclpy.serialization import deserialize_message
    from octomap_msgs.msg import Octomap
    from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
    store=Store(folder)
    rclpy.init()
    node=rclpy.create_node("rt_octomap_verifier")
    def callback(raw):
        t=clock()
        store.save(deserialize_message(raw,Octomap),raw,t)
    qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,history=HistoryPolicy.KEEP_LAST)
    sub=node.create_subscription(Octomap,TOPIC,callback,qos,raw=True)
    try:
        while not (folder/"stop_receiver").exists():
            rclpy.spin_once(node,timeout_sec=0.1)
            if not (folder/"receiver_ready").exists() and node.count_publishers(TOPIC)==1:
                (folder/"receiver_ready").write_text(str(clock()))
        for _ in range(12):
            rclpy.spin_once(node,timeout_sec=0.02)
    finally:
        store.out.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    receive(Path(sys.argv[1]))
