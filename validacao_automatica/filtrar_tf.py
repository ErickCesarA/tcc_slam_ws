#!/usr/bin/env python3
"""Forward robot TF only, never replay an old SLAM estimate."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_msgs.msg import TFMessage
class Relay(Node):
    def __init__(self):
        super().__init__('validation_tf_relay')
        q=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE)
        qs=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.p=self.create_publisher(TFMessage,'/tf',q); self.s=self.create_publisher(TFMessage,'/tf_static',qs)
        self.static={}
        self.create_subscription(TFMessage,'/validation/input_tf',self.dynamic,q)
        self.create_subscription(TFMessage,'/validation/input_tf_static',self.fixed,qs)
    def dynamic(self,m):
        ts=[t for t in m.transforms if (t.header.frame_id,t.child_frame_id)==('odom','base_link')]
        if ts: self.p.publish(TFMessage(transforms=ts))
    def fixed(self,m):
        for t in m.transforms:
            if t.header.frame_id not in ('map','world') and t.child_frame_id not in ('map','world','odom','base_link'): self.static[t.child_frame_id]=t
        if self.static: self.s.publish(TFMessage(transforms=list(self.static.values())))
def main():
    rclpy.init(); n=Relay()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
