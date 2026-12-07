"""Record map area and estimated poses. No ground-truth claims."""
import csv, json, math
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time


class Recorder(Node):
    def __init__(self):
        super().__init__('lab_recorder'); self.declare_parameter('output_dir','results/run');self.declare_parameter('base_frame','base_link');self.declare_parameter('map_topic','/map')
        self.out=Path(self.get_parameter('output_dir').value);self.out.mkdir(parents=True,exist_ok=True)
        self.base=self.get_parameter('base_frame').value;self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.f=(self.out/'poses.csv').open('w',newline='');self.w=csv.writer(self.f);self.w.writerow(['sim_time_s','map_x','map_y','odom_x','odom_y']);self.prev=None;self.first=None;self.last=None;self.travel=0.;self.rows=0;self.last_stamp=None;self.amcl=None
        self.create_subscription(OccupancyGrid,self.get_parameter('map_topic').value,self.map_cb,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',self.amcl_cb,QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(.5,self.sample);self.create_timer(2.,self.save)
        self.map_stats={};self.get_logger().info(f'Recording to {self.out}; Ctrl+C to finish')
    def map_cb(self,msg):
        a=np.asarray(msg.data); res=msg.info.resolution;known=a>=0
        self.map_stats={'known_area_m2':float(known.sum()*res**2),'free_area_m2':float(((a>=0)&(a<=25)).sum()*res**2),'occupied_area_m2':float((a>=65).sum()*res**2),'resolution_m':res}
    def amcl_cb(self,msg):
        cov=msg.pose.covariance; self.amcl={'variance_x_m2':cov[0],'variance_y_m2':cov[7],'variance_yaw_rad2':cov[35]}
    def sample(self):
        try:
            m=self.tf.lookup_transform('map',self.base,Time());o=self.tf.lookup_transform('odom',self.base,Time.from_msg(m.header.stamp))
        except TransformException:return
        stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9
        if self.last_stamp is not None and stamp<=self.last_stamp:return
        self.last_stamp=stamp; p=np.array([m.transform.translation.x,m.transform.translation.y]); raw=[o.transform.translation.x,o.transform.translation.y]
        if self.first is None:self.first=p
        if self.prev is not None:self.travel+=float(np.linalg.norm(p-self.prev))
        self.prev=p;self.last=p;self.rows+=1;self.w.writerow([stamp,*p,*raw]);self.f.flush()
    def save(self):
        d={'pose_samples':self.rows,'estimated_path_length_m':self.travel,'start_end_estimate_distance_m':float(np.linalg.norm(self.first-self.last)) if self.rows else None,**self.map_stats,'amcl_last_covariance':self.amcl,'warning':'No ground truth. Map area and estimated trajectory statistics are not accuracy metrics.'}
        temp=self.out/'summary.tmp';temp.write_text(json.dumps(d,indent=2));temp.replace(self.out/'summary.json')


def main():
    rclpy.init();n=Recorder()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        n.save();n.f.close();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
