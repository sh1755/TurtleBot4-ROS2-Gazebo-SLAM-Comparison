"""Simulation-only slow reactive exploration; not a complete planner."""
import math,time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


def sectors(msg):
    angles=msg.angle_min+np.arange(len(msg.ranges))*msg.angle_increment
    angles=(angles+np.pi)%(2*np.pi)-np.pi
    ranges=np.array(msg.ranges); valid=(np.isfinite(ranges)&(ranges>=msg.range_min))|np.isposinf(ranges)
    ranges=np.minimum(ranges,msg.range_max)
    def dist(lo,hi):
        vals=ranges[valid&(angles>=lo)&(angles<=hi)]
        return float(np.min(vals)) if len(vals) else 0.
    return dist(-.55,.55),dist(.35,1.6),dist(-1.6,-.35)


class Driver(Node):
    def __init__(self):
        super().__init__('lab_driver'); self.pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        self.declare_parameter('duration',120.); self.declare_parameter('speed',.12)
        self.duration=float(self.get_parameter('duration').value); self.speed=min(.16,max(0.,float(self.get_parameter('speed').value)))
        self.last=None; self.start=None; self.done=False; self.turn=0.; self.clearance=(0.,0.,0.); self.timer=self.create_timer(.1,self.tick)
        self.get_logger().info('Simulation only. Do not run teleop or Nav2 simultaneously. Ctrl+C stops.')
    def scan(self,msg):self.last=time.monotonic(); self.clearance=sectors(msg)
    def tick(self):
        cmd=Twist(); now=time.monotonic()
        if self.done or self.last is None or now-self.last>.75:self.pub.publish(cmd);return
        t=self.get_clock().now().nanoseconds/1e9
        if self.start is None:self.start=t
        if t-self.start>=self.duration:self.done=True;self.pub.publish(cmd);self.get_logger().info('Exploration duration reached; stopped.');return
        front,left,right=self.clearance
        if front<.60 or (self.turn and front<.80):
            if not self.turn:self.turn=.42 if left>=right else -.42
            cmd.angular.z=self.turn
        else:
            self.turn=0.; cmd.linear.x=self.speed
            if left<.40:cmd.angular.z=-.25
            elif right<.40:cmd.angular.z=.25
        self.pub.publish(cmd)
    def stop(self):
        if rclpy.ok():self.pub.publish(Twist())


def main():
    # Disable automatic signal shutdown so finally can send a zero velocity.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO); node=Driver()
    try:
        while rclpy.ok() and not node.done:rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:pass
    finally:
        for _ in range(5):node.stop();time.sleep(.05)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
