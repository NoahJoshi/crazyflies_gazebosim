#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseStamped, Twist
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean
import math
import threading
import time

class DroneWorker:
    def __init__(self, name, init_pose, pub, clock):
        self.name = name
        self.pose = init_pose
        self.last_cmd = None
        self.lock = threading.Lock()
        self.gz_node = GzNode()
        self.pub = pub
        self.clock = clock
        self.dt = 0.05
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def set_cmd(self, msg):
        with self.lock:
            self.last_cmd = msg

    def run(self):
        while True:
            time.sleep(self.dt)
            with self.lock:
                msg = self.last_cmd
            if msg is None:
                continue
            self.pose[0] += msg.linear.x * self.dt * math.cos(self.pose[3])
            self.pose[1] += msg.linear.x * self.dt * math.sin(self.pose[3])
            self.pose[3] -= math.radians(msg.angular.z) * self.dt
            yaw = self.pose[3]
            x, y = self.pose[0], self.pose[1]
            req = Pose()
            req.name = self.name
            req.position.x = x
            req.position.y = y
            req.position.z = 0.0
            req.orientation.z = math.sin(yaw/2)
            req.orientation.w = math.cos(yaw/2)
            self.gz_node.request(
                '/world/cyclic_world/set_pose',
                req, Pose, Boolean, 50)
            ps = PoseStamped()
            ps.header.stamp = self.clock.now().to_msg()
            ps.header.frame_id = 'world'
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.z = math.sin(yaw/2)
            ps.pose.orientation.w = math.cos(yaw/2)
            self.pub.publish(ps)

class GzVelBridge(Node):
    def __init__(self, cf_names):
        super().__init__('gz_vel_bridge')
        init_poses = {
            'crazyflie_0': [-2.2, 1.0, 0.0, 0.0],
            'crazyflie_1': [2.2, 0.0, 0.0, 0.0],
            'crazyflie_2': [-2.2, -1.0, 0.0, 0.0],
        }
        self.workers = {}
        for name in cf_names:
            pub = self.create_publisher(PoseStamped, f'/{name}/pose', 10)
            self.workers[name] = DroneWorker(
                name, init_poses[name], pub, self.get_clock())
        for name in cf_names:
            self.create_subscription(
                Twist, f'/{name}/cmd_vel_hover',
                lambda msg, n=name: self.workers[n].set_cmd(msg), 10)
        self.get_logger().info('GZ Vel Bridge started')

def main(args=None):
    rclpy.init(args=args)
    cf_names = ['crazyflie_0', 'crazyflie_1', 'crazyflie_2']
    vel_bridge = GzVelBridge(cf_names)
    executor = MultiThreadedExecutor()
    executor.add_node(vel_bridge)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()
