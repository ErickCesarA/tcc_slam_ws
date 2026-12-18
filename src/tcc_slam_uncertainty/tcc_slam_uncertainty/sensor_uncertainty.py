"""Unico publisher de scan/imu/odom e do elo odom->base_link no modo adverso.
O ground truth, /clock, TF estaticas e map->odom nao sao modificados.
"""
import array
import hashlib
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory
from .models import make_models, normalize_ranges


def stamp(msg): return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class Uncertainty(Node):
    def __init__(self):
        super().__init__('sensor_uncertainty')
        default=str(Path(get_package_share_directory('tcc_slam_uncertainty'))/'config/adverso.json')
        self.declare_parameter('profile_file',default)
        self.declare_parameter('seed',-1)
        self.declare_parameter('adverso',False)
        self.adverso=bool(self.get_parameter('adverso').value)
        path=Path(self.get_parameter('profile_file').value)
        raw=path.read_bytes(); self.profile=json.loads(raw); self.sha=hashlib.sha256(raw).hexdigest()
        self.seed=int(self.get_parameter('seed').value)
        if not 0<=self.seed<2**32: raise ValueError('Seed explicita obrigatoria (uint32)')
        self.lidar,self.imu,self.odom=make_models(self.profile,self.seed)
        self.count={k:0 for k in ('scan','imu','odom','tf_raw_odom','tf_other','duplicates')}
        self.last={}; self.first={}; self.max_ms={}; self.logged_events=0
        qi=QoSProfile(depth=50,reliability=ReliabilityPolicy.BEST_EFFORT)
        qo=QoSProfile(depth=50,reliability=ReliabilityPolicy.RELIABLE)
        qt=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE)
        qs=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scan_pub=self.create_publisher(LaserScan,'/scan',qo)
        self.imu_pub=self.create_publisher(Imu,'/imu/data',qo)
        self.odom_pub=self.create_publisher(Odometry,'/odom',qo)
        self.tf_pub=self.create_publisher(TFMessage,'/tf',qt)
        self.status_pub=self.create_publisher(String,'/sensor_uncertainty/status',qs)
        self.create_subscription(LaserScan,'/raw/scan',self.on_scan,qi)
        self.create_subscription(Imu,'/raw/imu/data',self.on_imu,qi)
        self.create_subscription(Odometry,'/raw/odom',self.on_odom,qi)
        self.create_subscription(TFMessage,'/raw/tf',self.on_raw_tf,qi)
        self.create_timer(1.0,self.status)
        self.get_logger().info(f'Perfil {self.profile["versao"] if self.adverso else "nominal"}; seed={self.seed}; SHA256={self.sha}; wheel_scale_R_L={self.odom.scale.tolist() if self.adverso else [1.,1.]}')

    def begin(self,name,msg):
        t=stamp(msg)
        if t<=0: return None
        if name in self.last:
            if t<self.last[name]-1e-8: raise RuntimeError(f'Retrocesso de timestamp: {name}')
            if t<=self.last[name]:
                self.count['duplicates']+=1; return None
        self.first.setdefault(name,t); self.last[name]=t
        return t

    def end(self,name,start):
        self.count[name]+=1; self.max_ms[name]=max(self.max_ms.get(name,0.),1000*(time.perf_counter()-start))

    def on_scan(self,msg):
        start=time.perf_counter()
        if self.begin('scan',msg) is None: return
        if self.adverso:
            out,rmax=self.lidar.apply(msg.ranges,msg.range_min,msg.range_max)
        else:
            out,rmax=msg.ranges,msg.range_max
        out=normalize_ranges(out,msg.range_min,rmax)
        msg.ranges=array.array('f',out); msg.range_max=float(rmax)
        self.scan_pub.publish(msg); self.end('scan',start)

    def on_imu(self,msg):
        start=time.perf_counter(); t=self.begin('imu',msg)
        if t is None: return
        if self.adverso:
            a,w=self.imu.apply(t,[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z], [msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z])
            msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z=map(float,a)
            msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z=map(float,w)
        # Orientacao e covariancias originais: nenhum novo estimador/fusao;
        # ruido propositalmente nao modelado pelos consumidores.
        self.imu_pub.publish(msg); self.end('imu',start)

    def on_odom(self,msg):
        start=time.perf_counter(); t=self.begin('odom',msg)
        if t is None: return
        if (msg.header.frame_id,msg.child_frame_id)!=('odom','base_link'):
            raise RuntimeError(f'Frames de odometria inesperados: {msg.header.frame_id}, {msg.child_frame_id}')
        p=msg.pose.pose
        if self.adverso:
            result=self.odom.apply(t,[p.position.x,p.position.y,yaw(p.orientation)])
            if result is None: return
            pose,vel=result
            p.position.x,p.position.y=map(float,pose[:2]); p.orientation.x=p.orientation.y=0.
            p.orientation.z=math.sin(pose[2]/2); p.orientation.w=math.cos(pose[2]/2)
            msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.angular.z=map(float,vel)
        tr=TransformStamped(); tr.header=msg.header; tr.child_frame_id=msg.child_frame_id
        tr.transform.translation.x=p.position.x; tr.transform.translation.y=p.position.y; tr.transform.translation.z=p.position.z
        tr.transform.rotation=p.orientation
        tf=TFMessage(); tf.transforms=[tr]
        # Mesmo stamp e mesma pose; TF antes do topico odom.
        self.tf_pub.publish(tf); self.odom_pub.publish(msg); self.end('odom',start)
        for event in self.odom.events[self.logged_events:]:
            self.get_logger().info('SLIP '+json.dumps(event,sort_keys=True))
        if self.logged_events!=len(self.odom.events):
            self.logged_events=len(self.odom.events)
            self.status()

    def on_raw_tf(self,msg):
        out=[]
        for tr in msg.transforms:
            parent=tr.header.frame_id.lstrip('/'); child=tr.child_frame_id.lstrip('/')
            if parent=='odom' and child=='base_link': self.count['tf_raw_odom']+=1
            elif child in ('odom','base_link'):
                raise RuntimeError(f'TF raw inesperada que conflita com localizacao: {parent}->{child}')
            else: out.append(tr); self.count['tf_other']+=1
        if out:
            result=TFMessage(); result.transforms=out; self.tf_pub.publish(result)

    def status(self):
        result={'relay_version':'common_v2','invalid_ranges':'unknown_nan','mode':'adverso' if self.adverso else 'nominal', 'profile_sha256':self.sha,'profile':self.profile,'seed':self.seed,
                'count':self.count,'first_stamp_s':self.first,'last_stamp_s':self.last,
                'max_callback_ms':self.max_ms,'lidar':self.lidar.stats,
                'imu_phases':self.imu.phases.tolist() if self.adverso else None,'imu_bias_rad_s':self.imu.bias.tolist() if self.adverso else None,
                'imu_origin_s':self.imu.origin,'wheel_scale_R_L':self.odom.scale.tolist() if self.adverso else [1.,1.],
                'slip_events':self.odom.events}
        msg=String(); msg.data=json.dumps(result,allow_nan=False); self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=Uncertainty(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
