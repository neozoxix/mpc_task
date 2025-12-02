#!/usr/bin/env python3

import rospy
import numpy as np
import atexit
import tf
import os
from os.path import expanduser
from time import gmtime, strftime
from numpy import linalg as LA
from tf.transformations import euler_from_quaternion
from nav_msgs.msg import Odometry
import matplotlib
matplotlib.use('Agg')  # Use non-interactive backend (no display needed)
import matplotlib.pyplot as plt

class WaypointLogger:
    def __init__(self):
        rospy.init_node('waypoints_logger', anonymous=True)
        
        # Lists to store waypoints for plotting
        self.waypoints_x = []
        self.waypoints_y = []
        
        # Rate limiter for waypoint logging (default: 2 Hz)
        self.logging_rate = rospy.get_param('~logging_rate', 2.0)
        self.last_log_time = rospy.Time.now()
        self.min_log_interval = rospy.Duration(1.0 / self.logging_rate)
        
        # Get workspace path
        workspace_path = os.path.expanduser('~/gem_ws')
        if not os.path.exists(workspace_path):
            workspace_path = '/opt/steerai_ws'
        
        # Create file paths - always use wps_custom.csv
        home = expanduser('~')
        timestamp = strftime('%Y-%m-%d-%H-%M-%S', gmtime())
        home_filename = f'{home}/wp-custom-{timestamp}.csv'
        
        pp_path = f'{workspace_path}/src/POLARIS_GEM_e2/polaris_gem_drivers_sim/gem_pure_pursuit_sim/waypoints/'
        stanley_path = f'{workspace_path}/src/POLARIS_GEM_e2/polaris_gem_drivers_sim/gem_stanley_sim/waypoints/'
        
        pp_filename = f'{pp_path}wps_custom.csv'
        stanley_filename = f'{stanley_path}wps_custom.csv'
        self.plot_filename_pp = f'{pp_path}recorded_wps_custom.png'
        self.plot_filename_stanley = f'{stanley_path}recorded_wps_custom.png'
        
        # Open files
        self.home_file = open(home_filename, 'w')
        self.pp_file = open(pp_filename, 'w')
        self.stanley_file = open(stanley_filename, 'w')
        
        rospy.loginfo("Waypoint Logger Started")
        rospy.loginfo(f"Logging rate: {self.logging_rate} Hz (interval: {1.0/self.logging_rate:.2f} seconds)")
        rospy.loginfo(f"Saving to Pure Pursuit: {pp_filename}")
        rospy.loginfo(f"Saving to Stanley: {stanley_filename}")
        rospy.loginfo(f"Backup file: {home_filename}")
        
        # Register shutdown callback
        rospy.on_shutdown(self.shutdown)
        
        # Subscribe to odometry
        rospy.Subscriber('/gem/base_footprint/odom', Odometry, self.save_waypoint)
        rospy.loginfo("Subscribed to /gem/base_footprint/odom")
    
    def save_waypoint(self, data):
        # Rate limiting - only log at specified frequency
        current_time = rospy.Time.now()
        if (current_time - self.last_log_time) < self.min_log_interval:
            return
        
        self.last_log_time = current_time
        
        quaternion = np.array([data.pose.pose.orientation.x, 
                               data.pose.pose.orientation.y, 
                               data.pose.pose.orientation.z, 
                               data.pose.pose.orientation.w])
        
        euler = tf.transformations.euler_from_quaternion(quaternion)
        
        speed = LA.norm(np.array([data.twist.twist.linear.x, 
                                  data.twist.twist.linear.y, 
                                  data.twist.twist.linear.z]), 2)
        
        x = data.pose.pose.position.x
        y = data.pose.pose.position.y
        self.waypoints_x.append(x)
        self.waypoints_y.append(y)
        
        if data.twist.twist.linear.x > 0.0:
            print(f"Recording waypoint - speed: {data.twist.twist.linear.x:.3f}")
        
        waypoint_line = '%f, %f, %f, %f, %f\n' % (x, y, euler[2],
                                                   data.twist.twist.linear.x, speed)
        
        self.home_file.write(waypoint_line)
        self.pp_file.write(waypoint_line)
        self.stanley_file.write(waypoint_line)
        
        self.home_file.flush()
        self.pp_file.flush()
        self.stanley_file.flush()
        self.stanley_file.write(waypoint_line)
        
        # Flush to ensure data is written
        self.home_file.flush()
        self.pp_file.flush()
        self.stanley_file.flush()
    
    def plot_waypoints(self):
        """Generate visualization plot of recorded waypoints"""
        if len(self.waypoints_x) < 2:
            rospy.logwarn("Not enough waypoints to plot")
            return
        
        rospy.loginfo(f"Generating waypoint plot with {len(self.waypoints_x)} points...")
        
        plt.figure(figsize=(10, 8))
        plt.plot(self.waypoints_x, self.waypoints_y, 'b-', linewidth=2, label='Recorded Path')
        plt.plot(self.waypoints_x[0], self.waypoints_y[0], 'go', markersize=12, label='Start')
        plt.plot(self.waypoints_x[-1], self.waypoints_y[-1], 'ro', markersize=12, label='End')
        
        plt.xlabel('X [m]', fontsize=12)
        plt.ylabel('Y [m]', fontsize=12)
        plt.title(f'Recorded Waypoints ({len(self.waypoints_x)} points)', fontsize=14)
        plt.legend(fontsize=10)
        plt.grid(True, alpha=0.3)
        plt.axis('equal')
        
        # Save plot to both Pure Pursuit and Stanley folders
        plt.savefig(self.plot_filename_pp, dpi=150, bbox_inches='tight')
        plt.savefig(self.plot_filename_stanley, dpi=150, bbox_inches='tight')
        rospy.loginfo(f"Waypoint plot saved to Pure Pursuit: {self.plot_filename_pp}")
        rospy.loginfo(f"Waypoint plot saved to Stanley: {self.plot_filename_stanley}")
        plt.close()
    
    def shutdown(self):
        rospy.loginfo('Closing waypoint files...')
        
        # Generate plot before closing
        self.plot_waypoints()
        
        self.home_file.close()
        self.pp_file.close()
        self.stanley_file.close()
        rospy.loginfo('Waypoint files saved and closed')
        print('Goodbye')
    
    def run(self):
        rospy.spin()

if __name__ == '__main__':
    print('Starting Waypoint Logger...')
    try:
        logger = WaypointLogger()
        logger.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
