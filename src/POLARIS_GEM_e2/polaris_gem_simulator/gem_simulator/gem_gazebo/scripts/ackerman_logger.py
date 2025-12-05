#!/usr/bin/env python3

"""
Ackermann Data Logger
Records actual Ackermann state and command data for GEM vehicle

Logs:
  - Current actual Ackermann (velocity & steering from Gazebo state)
  - Previous actual Ackermann (from previous timestep)
  - Current Ackermann command (from /gem/ackermann_cmd topic)
"""

import rospy
import numpy as np
import atexit
import os
from time import gmtime, strftime
from numpy import linalg as LA
from tf.transformations import euler_from_quaternion
from ackermann_msgs.msg import AckermannDrive
from gazebo_msgs.srv import GetModelState
class AckermanLogger:
    def __init__(self):
        rospy.init_node('ackerman_logger', anonymous=True)
        
        # Rate limiter for logging
        self.logging_rate = rospy.get_param('~logging_rate', 10.0)
        self.last_log_time = rospy.Time.now()
        self.min_log_interval = rospy.Duration(1.0 / self.logging_rate)
        
        # Controller type (for filename)
        self.controller_type = rospy.get_param('~controller_type', 'manual')
        
        # Vehicle parameters
        self.wheelbase = 1.75  # meters
        
        # Previous state storage
        self.prev_actual_velocity = 0.0
        self.prev_actual_steering = 0.0
        
        # Current command storage (from teleop)
        self.current_cmd_velocity = 0.0
        self.current_cmd_steering = 0.0
        
        # Previous command storage
        self.prev_cmd_velocity = 0.0
        self.prev_cmd_steering = 0.0
        
        # Setup file paths
        self.setup_files()
        
        # Subscribe to ackermann command from teleop
        rospy.Subscriber('/gem/ackermann_cmd', AckermannDrive, self.ackermann_cmd_callback)
        rospy.loginfo("Subscribed to /gem/ackermann_cmd")
        
        # Register shutdown callback
        rospy.on_shutdown(self.shutdown)
        
        rospy.loginfo("Ackermann Logger Started")
        rospy.loginfo(f"Controller type: {self.controller_type}")
        rospy.loginfo(f"Logging rate: {self.logging_rate} Hz (interval: {1.0/self.logging_rate:.2f} seconds)")
        rospy.loginfo(f"Saving to: {self.csv_filename}")
        
        # Start main loop
        self.run()
    
    def setup_files(self):
        """Setup CSV file for logging"""
        # Get workspace path
        workspace_path = os.path.expanduser('~/gem_ws')
        if not os.path.exists(workspace_path):
            workspace_path = '/opt/steerai_ws'
        
        # Create file paths
        timestamp = strftime('%Y-%m-%d-%H-%M-%S', gmtime())
        data_path = f'{workspace_path}/src/POLARIS_GEM_e2/polaris_gem_simulator/gem_simulator/gem_gazebo/ackerman_log/'
        
        # Create data directory if it doesn't exist
        os.makedirs(data_path, exist_ok=True)
        
        # Filename includes controller type
        self.csv_filename = f'{data_path}ackerman_data_{self.controller_type}_{timestamp}.csv'
        
        # Open CSV file and write header
        self.csv_file = open(self.csv_filename, 'w')
        header = 'timestamp,actual_velocity,actual_steering,prev_actual_velocity,prev_actual_steering,cmd_velocity,cmd_steering,prev_cmd_velocity,prev_cmd_steering\n'
        self.csv_file.write(header)
        self.csv_file.flush()
    
    def ackermann_cmd_callback(self, msg):
        """Callback for Ackermann command from teleop or controller"""
        # Store command speed and steering angle directly from AckermannDrive message
        self.current_cmd_velocity = msg.speed
        self.current_cmd_steering = msg.steering_angle
    
    def get_gem_state(self):
        """Get actual vehicle state from Gazebo"""
        rospy.wait_for_service('/gazebo/get_model_state')
        
        try:
            service_response = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
            model_state = service_response(model_name='gem')
        except rospy.ServiceException as exc:
            rospy.loginfo("Service did not process request: " + str(exc))
            return None
        
        # Extract position
        x = model_state.pose.position.x
        y = model_state.pose.position.y
        
        # Extract orientation
        orientation_q = model_state.pose.orientation
        orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        (roll, pitch, yaw) = euler_from_quaternion(orientation_list)
        
        # Extract velocities
        x_dot = model_state.twist.linear.x
        y_dot = model_state.twist.linear.y
        yaw_dot = model_state.twist.angular.z
        
        # Calculate actual velocity magnitude
        actual_velocity = np.sqrt(x_dot**2 + y_dot**2)
        
        # Calculate actual steering angle from yaw rate
        # yaw_rate = velocity * tan(steering_angle) / wheelbase
        # steering_angle = atan(yaw_rate * wheelbase / velocity)
        if actual_velocity > 0.01:
            actual_steering = np.arctan2(yaw_dot * self.wheelbase, actual_velocity)
        else:
            actual_steering = 0.0
        
        return {
            'x': x,
            'y': y,
            'yaw': yaw,
            'velocity': actual_velocity,
            'steering': actual_steering,
            'x_dot': x_dot,
            'y_dot': y_dot,
            'yaw_dot': yaw_dot
        }
    
    def log_data(self):
        """Log current data to CSV"""
        # Get current actual state
        state = self.get_gem_state()
        if state is None:
            return
        
        current_time = rospy.Time.now()
        timestamp = current_time.to_sec()
        
        # Get current actual values
        actual_velocity = state['velocity']
        actual_steering = state['steering']
        
        # Write to CSV
        data_line = f'{timestamp},{actual_velocity:.6f},{actual_steering:.6f},'
        data_line += f'{self.prev_actual_velocity:.6f},{self.prev_actual_steering:.6f},'
        data_line += f'{self.current_cmd_velocity:.6f},{self.current_cmd_steering:.6f},'
        data_line += f'{self.prev_cmd_velocity:.6f},{self.prev_cmd_steering:.6f}\n'
        
        self.csv_file.write(data_line)
        self.csv_file.flush()
        
        # Print to console
        print(f"\rActual V:{actual_velocity:.3f} S:{actual_steering:.3f} | "
              f"Prev V:{self.prev_actual_velocity:.3f} S:{self.prev_actual_steering:.3f} | "
              f"Cmd V:{self.current_cmd_velocity:.3f} S:{self.current_cmd_steering:.3f} | "
              f"PrevCmd V:{self.prev_cmd_velocity:.3f} S:{self.prev_cmd_steering:.3f}     ",
              end='')
        
        # Update previous state
        self.prev_actual_velocity = actual_velocity
        self.prev_actual_steering = actual_steering
        
        # Update previous command
        self.prev_cmd_velocity = self.current_cmd_velocity
        self.prev_cmd_steering = self.current_cmd_steering
    
    def run(self):
        """Main loop"""
        rate = rospy.Rate(self.logging_rate)
        
        while not rospy.is_shutdown():
            self.log_data()
            rate.sleep()
    
    def shutdown(self):
        """Called on node shutdown"""
        print("\n\nShutting down Ackermann Logger...")
        
        # Close CSV file
        self.csv_file.close()
        
        rospy.loginfo(f"Data saved to: {self.csv_filename}")
        print("Shutdown complete.")

if __name__ == '__main__':
    try:
        logger = AckermanLogger()
    except rospy.ROSInterruptException:
        pass
