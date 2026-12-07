"""Educational odometry mapping and incremental scan-matching SLAM node."""
import csv, math, time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Path as PathMsg
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from .algorithms import Grid, scan_arrays, between, compose, inverse, icp, accept_icp


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def planar(t):
    return np.array([t.translation.x,t.translation.y,yaw(t.rotation)])


def orientation(q,a):
    q.z=math.sin(a/2); q.w=math.cos(a/2)


class Mapper(Node):
    def __init__(self):
        super().__init__('lab_mapper')
        for name,default in [('method','icp'),('scan_topic','/scan'),('odom_frame','odom'),('map_frame','map'),('output_dir','results/icp'),('grid_size',40.),('resolution',.05),('scan_stride',3),('range_cap',8.)]:
            self.declare_parameter(name,default)
        p=lambda n:self.get_parameter(n).value
        self.method=p('method')
        if self.method not in ('odom','icp'): raise ValueError('method must be odom or icp')
        self.odom_frame=p('odom_frame'); self.map_frame=p('map_frame'); self.stride=max(1,p('scan_stride')); self.cap=p('range_cap')
        self.grid=Grid(p('grid_size'),p('resolution'))
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self); self.br=TransformBroadcaster(self)
        self.map_pub=self.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.path_pub=self.create_publisher(PathMsg,'/lab/path',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.path=PathMsg(); self.path.header.frame_id=self.map_frame
        self.previous=None; self.previous_points=None; self.estimate=None; self.correction=None; self.last_stamp=None; self.last_warn=0.
        out=Path(p('output_dir')); out.mkdir(parents=True,exist_ok=True)
        self.file=(out/'scan_metrics.csv').open('w',newline=''); self.writer=csv.writer(self.file)
        self.writer.writerow(['sim_time_s','laser_x','laser_y','laser_yaw','odom_laser_x','odom_laser_y','odom_laser_yaw','icp_accepted','icp_rmse_m','inlier_fraction','processing_ms'])
        self.create_subscription(LaserScan,p('scan_topic'),self.scan,qos_profile_sensor_data)
        self.create_timer(.2,self.publish_tf); self.create_timer(1.,self.publish_map)
        self.get_logger().info(f'Mapping method: {self.method}; waiting for scan and timestamped TF')

    def scan(self,msg):
        start=time.perf_counter(); stamp=Time.from_msg(msg.header.stamp)
        if self.last_stamp is not None and stamp.nanoseconds<=self.last_stamp: return
        try:
            raw=planar(self.tf.lookup_transform(self.odom_frame,msg.header.frame_id,stamp).transform)
        except TransformException:
            if time.monotonic()-self.last_warn>5:
                self.get_logger().warning('Waiting for odom-to-laser TF at scan time; check /clock and /tf'); self.last_warn=time.monotonic()
            return
        pts,hit=scan_arrays(msg.ranges,msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max,self.cap,self.stride)
        if len(pts)==0:return
        hits=pts[hit]; accepted=False; rmse=float('nan'); fraction=0.
        if self.previous is None:
            self.estimate=raw.copy()
        else:
            guess=between(self.previous,raw)
            relative=guess
            if self.method=='icp':
                candidate,rmse,fraction,n=icp(hits,self.previous_points,guess)
                accepted=accept_icp(candidate,guess,rmse,fraction,n)
                if accepted: relative=candidate
            self.estimate=raw.copy() if self.method=='odom' else compose(self.estimate,relative)
        self.grid.update(self.estimate,pts,hit)
        self.correction=compose(self.estimate,inverse(raw))
        self.previous=raw; self.previous_points=hits; self.last_stamp=stamp.nanoseconds
        p=PoseStamped(); p.header.frame_id=self.map_frame; p.header.stamp=msg.header.stamp
        p.pose.position.x=float(self.estimate[0]); p.pose.position.y=float(self.estimate[1]); orientation(p.pose.orientation,self.estimate[2])
        self.path.poses.append(p); self.path.poses=self.path.poses[-6000:]; self.path.header.stamp=msg.header.stamp
        self.writer.writerow([stamp.nanoseconds/1e9,*self.estimate,*raw,int(accepted),rmse,fraction,(time.perf_counter()-start)*1e3]); self.file.flush()

    def publish_tf(self):
        if self.correction is None:return
        t=TransformStamped(); t.header.stamp=self.get_clock().now().to_msg(); t.header.frame_id=self.map_frame; t.child_frame_id=self.odom_frame
        t.transform.translation.x=float(self.correction[0]);t.transform.translation.y=float(self.correction[1]); orientation(t.transform.rotation,self.correction[2]);self.br.sendTransform(t)

    def publish_map(self):
        if self.estimate is None:return
        m=OccupancyGrid(); m.header.frame_id=self.map_frame; m.header.stamp=self.get_clock().now().to_msg()
        m.info.resolution=self.grid.res; m.info.width=m.info.height=self.grid.n
        m.info.origin.position.x=m.info.origin.position.y=self.grid.origin; m.info.origin.orientation.w=1.
        m.data=self.grid.occupancy().ravel().tolist(); self.map_pub.publish(m); self.path_pub.publish(self.path)


def main():
    rclpy.init(); node=Mapper()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.file.close(); node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
