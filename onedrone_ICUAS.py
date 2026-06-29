#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from crazyflie_interfaces.msg import Position
import math

class ConstrainedTracker(Node):
    def __init__(self):
        super().__init__('constrained_tracker')
        
        # Target (Rover) coordinates
        self.target_x = 0.0
        self.target_y = 0.0
        self.has_target = False

        # Drone coordinates and virtual target
        self.start_x = 0.0
        self.start_y = 0.0
        self.has_origin = False
        self.has_drone = False
        
        self.virtual_x = 0.0
        self.virtual_y = 0.0
        
        self.cycle_count = 0
        
        # ROS 2 Subscriptions and Publisher
        self.sub_rover = self.create_subscription(Point, '/AGV/pose', self.rover_callback, 10)
        self.sub_drone = self.create_subscription(PoseStamped, '/cf_1/pose', self.drone_callback, 10)
        self.publisher = self.create_publisher(Position, '/cf_1/cmd_position', 10)
        
        # 20 Hz control loop
        self.timer = self.create_timer(0.05, self.control_loop)

    def rover_callback(self, msg):
        self.target_x = float(msg.x)
        self.target_y = float(msg.y)
        self.has_target = True

    def drone_callback(self, msg):
        # Record the initial spawn position once
        if not self.has_origin:
            self.start_x = float(msg.pose.position.x)
            self.start_y = float(msg.pose.position.y)
            self.virtual_x = self.start_x
            self.virtual_y = self.start_y
            self.has_origin = True
        self.has_drone = True

    def control_loop(self):
        if not self.has_target or not self.has_drone:
            return

        self.cycle_count += 1
        cmd = Position()
        cmd.yaw = 0.0
        cmd.header.frame_id = "world"

        # PHASE 1: Vertical Takeoff (First 4 seconds)
        if self.cycle_count < 80: 
            cmd.x = self.start_x
            cmd.y = self.start_y
            cmd.z = 2.5
            self.publisher.publish(cmd)
            return
        
        # PHASE 2: Constrained Pursuit
        dx = self.target_x - self.virtual_x
        dy = self.target_y - self.virtual_y
        distance = math.sqrt(dx**2 + dy**2)
        
        # Strict velocity limit: 0.005m per cycle (0.1 m/s)
        max_step = 0.005 
        
        if distance > max_step:
            self.virtual_x += (dx / distance) * max_step
            self.virtual_y += (dy / distance) * max_step
        else:
            self.virtual_x = self.target_x
            self.virtual_y = self.target_y
            
        cmd.x = self.virtual_x
        cmd.y = self.virtual_y
        cmd.z = 2.5 # Maintain fixed cruising altitude

        self.publisher.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    tracker = ConstrainedTracker()
    rclpy.spin(tracker)
    tracker.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

