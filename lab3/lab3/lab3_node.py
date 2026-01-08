#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import numpy as np
import math

class WaypointFollowerNode(Node): 
    def __init__(self): 
        super().__init__('lab3_node')
        
        # Subscriber to /odom topic
        self.odom_subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            1)
        
        # Publisher to /cmd_vel topic
        self.cmd_vel_publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            1)
        
        self.waypoints = [
            (4.0, 0.0, 0.0),   # Waypoint 0
            (4.0, 0.0, -1.57),   # Waypoint 1
            (4.0, -1.2, -1.57),   # Waypoint 2
            (4.0, -1.2, 0.0),   # Waypoint 3
            (5.0, -1.2, 0.0)   # Waypoint 3

#            (0.0, 0.0, 3.14)   # Waypoint 1

        ]
        self.count=0;
      # Initial pose correction variables
        self.initial_pose_received = False
        self.initial_x = 0.0
        self.initial_y = 0.0
        self.initial_yaw = 0.0
        
        # Current pose variables (corrected to 0,0,0 origin)
        self.current_x_corrected = 0.0
        self.current_y_corrected = 0.0
        self.current_yaw_corrected = 0.0
        
        self.current_waypoint_idx = 0
        self.position_tolerance = 0.2
        self.yaw_tolerance = 0.1
        
        self.get_logger().info('Waypoint follower started - waiting for initial odom pose...')


    def odom_callback(self, msg):
        pose = msg.pose.pose
        self.count = self.count + 1
        if (self.count < 60):
            return

        
        if not self.initial_pose_received:
            # Set FIRST odom pose as (0,0,0) origin
            self.initial_x = pose.position.x
            self.initial_y = pose.position.y
            qz = pose.orientation.z
            qw = pose.orientation.w
            self.initial_yaw = 2 * math.atan2(qz, qw)
            if (self.initial_yaw<-3.14):
                self.initial_yaw = self.initial_yaw + 6.28
            if (self.initial_yaw>3.14):
                self.initial_yaw = self.initial_yaw - 6.28
            
            self.initial_pose_received = True
            self.get_logger().info(f'Initial pose captured as (0,0,0) origin! {self.initial_x:.2f},{self.initial_y:.2f},{self.initial_yaw:.2f} ')
        
        # Calculate corrected pose relative to initial pose (now 0,0,0)
        self.current_x_corrected = (pose.position.x - self.initial_x)* np.cos(self.initial_yaw)+(pose.position.y - self.initial_y)*np.sin(self.initial_yaw)
        self.current_y_corrected = -(pose.position.x - self.initial_x)* np.sin(self.initial_yaw)+(pose.position.y - self.initial_y)*np.cos(self.initial_yaw)
        
        qz = pose.orientation.z
        qw = pose.orientation.w
        current_yaw = 2 * math.atan2(qz, qw)
        self.current_yaw_corrected = current_yaw - self.initial_yaw
        self.current_yaw_corrected = np.arctan2(np.sin(self.current_yaw_corrected), 
                                               np.cos(self.current_yaw_corrected))
        
        # Execute waypoint following using corrected pose
        if (self.count % 5 == 0): 
            self.follow_waypoints()
            self.get_logger().info(f'Correct x {self.current_x_corrected:.2f}: y{self.current_y_corrected:.2f}: yaw{self.current_yaw_corrected:.2f}')
            self.get_logger().info(f'UnCorrect x {pose.position.x:.2f}: y{pose.position.y:.2f}: yaw{current_yaw:.2f}')


    def follow_waypoints(self):
        if self.current_waypoint_idx >= len(self.waypoints):
            self.get_logger().info('All waypoints completed!')
            self.stop_robot()
            return
        
        target_x, target_y, target_yaw = self.waypoints[self.current_waypoint_idx]
        
        # Use corrected pose for waypoint checking
        distance_error = math.sqrt((target_x - self.current_x_corrected)**2 + 
                                 (target_y - self.current_y_corrected)**2)
        yaw_error = target_yaw - self.current_yaw_corrected                                 
        
        if distance_error < self.position_tolerance and abs(yaw_error) < self.yaw_tolerance:
            self.get_logger().info(f'Waypoint {self.current_waypoint_idx} reached!')
            self.current_waypoint_idx += 1
            return
        
        # Navigate to current waypoint using corrected pose
        self.navigate_to_point(target_x, target_y, target_yaw)
        
    def navigate_to_point(self, target_x, target_y, target_yaw):
        twist = Twist()
        
        # Use corrected pose for navigation
        pos_error_init = np.array([target_x - self.current_x_corrected, 
                            target_y - self.current_y_corrected])

    #   Convert to local frame
        posx=pos_error_init[0]*np.cos(self.current_yaw_corrected)+pos_error_init[1]*np.sin(self.current_yaw_corrected)
        posy=-pos_error_init[0]*np.sin(self.current_yaw_corrected)+pos_error_init[1]*np.cos(self.current_yaw_corrected)

        pos_error= np.array([posx,posy])


        distance = np.linalg.norm(pos_error)
        
        # Desired heading to target
        desired_yaw = target_yaw
        yaw_error = desired_yaw - self.current_yaw_corrected
        
        # Normalize yaw error to [-pi, pi]
        yaw_error = np.arctan2(np.sin(yaw_error), np.cos(yaw_error))
        
        # Proportional control gains
        kp_linear = 1
        kp_angular = 3
        
        
        # Velocity commands
        if (abs(pos_error[0] * kp_linear)<0.2 and abs(pos_error[1] * kp_linear)<0.2 and abs(yaw_error * kp_angular)<0.3):
            pos_error[0] = 0.0
            pos_error[1] = 0.0
            yaw_error = 0.0
        twist.linear.x = max(-0.4,min(0.4, pos_error[0] * kp_linear))
        twist.linear.y = max(-0.4,min(0.4, pos_error[1] * kp_linear))
        twist.angular.z = max(-0.8,min(0.8, yaw_error * kp_angular))
        
        self.cmd_vel_publisher.publish(twist)
        
        if distance > self.position_tolerance:
            self.get_logger().info(
                f'To wp{self.current_waypoint_idx}: dist={distance:.2f}m, '
                f'yaw_err={yaw_error:.2f}rad (corrected: {self.current_x_corrected:.2f}, {self.current_y_corrected:.2f})'
            )

    def stop_robot(self):
        twist = Twist()
        self.cmd_vel_publisher.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollowerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
