#!/usr/bin/env python3
"""Exclusive diagnostic publisher; never launch alongside a SLAM map/TF publisher."""
import sys, math, hashlib
from pathlib import Path
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from ament_index_python.packages import get_package_share_directory

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

def map_odom(gx, gy, ga, ox, oy, oa):
    a = ga-oa
    return gx-math.cos(a)*ox+math.sin(a)*oy, gy-math.sin(a)*ox-math.cos(a)*oy, a

class Reference(Node):
    def __init__(self, mode, mid):
        super().__init__('validation_reference', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.mode=mode; self.pending=deque(maxlen=100); self.last=-1
        if mode in ('a','b'):
            p=Path(get_package_share_directory('tcc_slam_description'))/'worlds'/('tcc_world.sdf' if mid==1 else f'tcc_world_{mid}.sdf')
            with np.load(Path(__file__).parent/f'mapa_ref_{mid}.npz') as f:
                if hashlib.sha256(p.read_bytes()).hexdigest()!=str(f['sha256']): raise RuntimeError('SDF diferente do mapa de referencia; interrompendo')
                self.grid=f['data'].ravel().tolist()
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
            self.pub=self.create_publisher(OccupancyGrid,'/map',qos)
            self.create_timer(.5,self.publish_map)
        if mode in ('a','c'):
            self.buf=Buffer(); self.listener=TransformListener(self.buf,self); self.br=TransformBroadcaster(self)
            self.create_subscription(Odometry,'/ground_truth/odom',self.receive,10)
            self.create_timer(.02,self.process)
    def publish_map(self):
        m=OccupancyGrid(); m.header.frame_id='map'; m.header.stamp=self.get_clock().now().to_msg()
        m.info.resolution=.05; m.info.width=m.info.height=400; m.info.origin.position.x=m.info.origin.position.y=-10.; m.info.origin.orientation.w=1.; m.data=self.grid
        self.pub.publish(m)
    def receive(self,m):
        if m.header.frame_id!='world' or m.child_frame_id!='tcc_robot': return
        t=Time.from_msg(m.header.stamp).nanoseconds
        if t>0 and t>self.last: self.pending.append(m)
    def process(self):
        # Use only timestamp-matched odometry; never inject latest pose with an old stamp.
        while self.pending:
            m=self.pending[0]; t=Time.from_msg(m.header.stamp)
            if t.nanoseconds<=self.last: self.pending.popleft(); continue
            try: o=self.buf.lookup_transform('odom','base_link',t).transform
            except TransformException:
                if self.get_clock().now().nanoseconds-t.nanoseconds>1_000_000_000: self.pending.popleft(); continue
                return
            self.pending.popleft(); g=m.pose.pose
            x,y,a=map_odom(g.position.x,g.position.y,yaw(g.orientation),o.translation.x,o.translation.y,yaw(o.rotation))
            tf=TransformStamped(); tf.header.stamp=m.header.stamp; tf.header.frame_id='map'; tf.child_frame_id='odom'; tf.transform.translation.x=x; tf.transform.translation.y=y; tf.transform.rotation.z=math.sin(a/2); tf.transform.rotation.w=math.cos(a/2)
            self.br.sendTransform(tf); self.last=t.nanoseconds

def main():
    mode,mid=sys.argv[1:3]; rclpy.init(args=[]); n=Reference(mode,int(mid))
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
