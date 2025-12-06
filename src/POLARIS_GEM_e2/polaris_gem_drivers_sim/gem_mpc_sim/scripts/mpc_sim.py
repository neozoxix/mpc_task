#!/usr/bin/env python3

import os
import sys
import csv
import numpy as np
from scipy.interpolate import CubicSpline
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

script_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, script_dir)

from mpc_ilqr_controller import (
    DataDrivenMPCController, 
    create_reference_trajectory,
    MPCConfig
)

import rospy
from ackermann_msgs.msg import AckermannDrive
from tf.transformations import euler_from_quaternion
from std_msgs.msg import Float64MultiArray
from gazebo_msgs.srv import GetModelState


class GazeboMPCController(object):
    
    def __init__(self):
        self.rate = rospy.Rate(20)
        self.wheelbase = 1.75
        self.reached_end = False
        self.cross_track_errors = []
        self.actual_trajectory_x = []
        self.actual_trajectory_y = []
        
        self.read_waypoints()
        self.create_reference_spline()
        
        rospy.loginfo("Initializing Full MPC iLQR Controller...")
        self.mpc = DataDrivenMPCController(config=MPCConfig)
        
        self.current_velocity = 0.0
        self.current_steering = 0.0
        self.current_steering_rate = 0.0
        self.prev_steering_angle = 0.0
        self.prev_time = None
        self.previous_controls = None
        
        self.ackermann_msg = AckermannDrive()
        self.ackermann_pub = rospy.Publisher('/gem/ackermann_cmd', AckermannDrive, queue_size=1)
        self.debug_pub = rospy.Publisher('/mpc/debug', Float64MultiArray, queue_size=1)
        
        rospy.loginfo("✅ Full MPC iLQR Controller initialized!")
        MPCConfig.print_config()

    def read_waypoints(self):
        dirname = os.path.dirname(__file__)
        waypoint_type = rospy.get_param('~waypoints', 'normal')
        
        if waypoint_type == 'custom':
            filename = os.path.join(dirname, '../waypoints/wps_custom.csv')
        else:
            filename = os.path.join(dirname, '../waypoints/wps.csv')
        
        with open(filename) as f:
            path_points = [tuple(line) for line in csv.reader(f)]
        
        self.path_points_x = [float(point[0]) for point in path_points]
        self.path_points_y = [float(point[1]) for point in path_points]
        self.path_points_yaw = [float(point[2]) for point in path_points]
        rospy.loginfo(f"Loaded {len(self.path_points_x)} waypoints")

    def create_reference_spline(self):
        waypoints = np.column_stack([self.path_points_x, self.path_points_y])
        velocities = 5.6 * np.ones(len(self.path_points_x))
        self.ref_spline, self.vel_spline = create_reference_trajectory(waypoints, velocities)
        rospy.loginfo("Reference spline created with target velocity: 5.6 m/s")

    def get_gem_state(self):
        rospy.wait_for_service('/gazebo/get_model_state')
        try:
            service = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
            state = service(model_name='gem')
        except:
            return 0, 0, 0, 0, 0
        
        x = state.pose.position.x
        y = state.pose.position.y
        q = state.pose.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        
        vx = state.twist.linear.x
        vy = state.twist.linear.y
        yaw_dot = state.twist.angular.z
        velocity = np.sqrt(vx**2 + vy**2)
        
        if velocity > 0.01:
            actual_steering = np.arctan2(yaw_dot * self.wheelbase, velocity)
        else:
            actual_steering = 0.0
        
        return round(x,4), round(y,4), round(yaw,4), velocity, actual_steering

    def find_closest_point(self, position):
        s_samples = np.linspace(0, 1, 100)
        spline_points = self.ref_spline(s_samples)
        distances = np.linalg.norm(spline_points - position, axis=1)
        return s_samples[np.argmin(distances)]

    def normalize_angle(self, angle):
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle

    def compute_error_state(self, x, y, yaw, v):
        pos = np.array([x, y])
        s_current = self.find_closest_point(pos)
        
        ref_pos = self.ref_spline(s_current)
        ref_vel = self.vel_spline(s_current)
        ref_deriv = self.ref_spline.derivative()(s_current)
        ref_yaw = np.arctan2(ref_deriv[1], ref_deriv[0])
        
        dx = x - ref_pos[0]
        dy = y - ref_pos[1]
        d_e = -dx * np.sin(ref_yaw) + dy * np.cos(ref_yaw)
        theta_e = self.normalize_angle(yaw - ref_yaw)
        v_e = v - ref_vel
        
        MAX_CROSS_TRACK = 2.5
        MAX_HEADING_ERROR = np.deg2rad(30)
        d_e = np.clip(d_e, -MAX_CROSS_TRACK, MAX_CROSS_TRACK)
        theta_e = np.clip(theta_e, -MAX_HEADING_ERROR, MAX_HEADING_ERROR)
        
        d_e_dot = v * np.sin(theta_e)
        theta_e_dot = v * np.tan(self.current_steering) / self.wheelbase
        v_e_dot = 0.0
        
        error_state = np.array([
            d_e, theta_e, v_e,
            d_e_dot, theta_e_dot, v_e_dot,
            v, self.current_steering_rate, self.current_steering
        ])
        
        return error_state, s_current

    def print_cte_summary(self):
        if len(self.cross_track_errors) > 0:
            max_cte = max(self.cross_track_errors)
            rmse_cte = np.sqrt(np.mean(np.array(self.cross_track_errors)**2))
            mean_cte = np.mean(self.cross_track_errors)
            
            rospy.loginfo("\n" + "="*60)
            rospy.loginfo("CROSS TRACK ERROR STATISTICS:")
            rospy.loginfo(f"  Maximum CTE:  {max_cte:.4f} m")
            rospy.loginfo(f"  RMSE CTE:     {rmse_cte:.4f} m")
            rospy.loginfo(f"  Mean CTE:     {mean_cte:.4f} m")
            rospy.loginfo(f"  Total samples: {len(self.cross_track_errors)}")
            rospy.loginfo("="*60)
        else:
            rospy.loginfo("No cross track error data collected.")
    
    def plot_trajectory_comparison(self):
        if len(self.actual_trajectory_x) < 2:
            rospy.logwarn("Not enough trajectory points to plot")
            return
        
        rospy.loginfo(f"Generating trajectory comparison plot with {len(self.actual_trajectory_x)} points...")
        
        plt.figure(figsize=(12, 10))
        plt.plot(self.path_points_x, self.path_points_y, 'b--', linewidth=2, 
                 label='Reference Path', alpha=0.7)
        plt.plot(self.actual_trajectory_x, self.actual_trajectory_y, 'r-', 
                 linewidth=2, label='Actual Trajectory')
        
        if len(self.cross_track_errors) > 0:
            rmse_cte = np.sqrt(np.mean(np.array(self.cross_track_errors)**2))
            stats_text = f'RMSE CTE: {rmse_cte:.3f}m'
            plt.text(0.02, 0.98, stats_text, transform=plt.gca().transAxes,
                    fontsize=11, verticalalignment='top',
                    bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
        
        plt.xlabel('X [m]', fontsize=13)
        plt.ylabel('Y [m]', fontsize=13)
        plt.title(f'MPC Trajectory Tracking ({len(self.actual_trajectory_x)} points)', 
                  fontsize=15, fontweight='bold')
        plt.legend(fontsize=11, loc='upper right')
        plt.grid(True, alpha=0.3)
        plt.axis('equal')
        
        plot_dir = os.path.join(script_dir, '../result/')
        os.makedirs(plot_dir, exist_ok=True)
        plot_filename = os.path.join(plot_dir, 'mpc_trajectory_tracking.png')
        
        plt.savefig(plot_filename, dpi=150, bbox_inches='tight')
        rospy.loginfo(f"✅ Trajectory plot saved to: {plot_filename}")
        plt.close()
    
    def start_mpc(self):
        rospy.loginfo("🚀 Starting Full MPC iLQR Controller...")
        
        while not rospy.is_shutdown():
            x, y, yaw, velocity, actual_steering = self.get_gem_state()
            self.current_velocity = velocity
            
            current_time = rospy.Time.now()
            if self.prev_time is not None:
                dt_actual = (current_time - self.prev_time).to_sec()
                if dt_actual > 0.001:
                    actual_steering_rate = (actual_steering - self.prev_steering_angle) / dt_actual
                else:
                    actual_steering_rate = 0.0
            else:
                actual_steering_rate = 0.0
            
            self.current_steering = actual_steering
            self.current_steering_rate = actual_steering_rate
            self.prev_steering_angle = actual_steering
            self.prev_time = current_time
            
            dist_to_end = np.sqrt(
                (self.path_points_x[-1] - x)**2 + 
                (self.path_points_y[-1] - y)**2
            )
            
            if dist_to_end < 3.5 and not self.reached_end:
                self.reached_end = True
                rospy.loginfo("\n" + "="*60)
                rospy.loginfo("REACHED FINAL WAYPOINT - STOPPING")
                rospy.loginfo("="*60)
                self.print_cte_summary()
                self.plot_trajectory_comparison()
                
                self.ackermann_msg.speed = 0.0
                self.ackermann_msg.steering_angle = 0.0
                self.ackermann_pub.publish(self.ackermann_msg)
                break
            
            error_state, s_progress = self.compute_error_state(x, y, yaw, self.current_velocity)
            self.cross_track_errors.append(abs(error_state[0]))
            self.actual_trajectory_x.append(x)
            self.actual_trajectory_y.append(y)
            
            if abs(error_state[0]) > 1.5 or abs(error_state[1]) > np.deg2rad(22):
                rospy.logwarn_throttle(1.0, f"Large error detected! d_e={error_state[0]:.2f}m, θ_e={np.rad2deg(error_state[1]):.1f}°")
            
            try:
                optimal_states, optimal_controls = self.mpc.solve(
                    initial_state=error_state,
                    reference_spline=self.ref_spline,
                    reference_velocity_spline=self.vel_spline,
                    initial_controls=self.previous_controls
                )
                
                u_opt = optimal_controls[0]
                accel = u_opt[0]
                steer_rate = u_opt[1]
                self.previous_controls = optimal_controls[1:] + [optimal_controls[-1]]
                
            except Exception as e:
                rospy.logwarn(f"MPC failed: {e}, using fallback controller")
                accel = 0.5
                steer_rate = np.deg2rad(-25.0) * error_state[0] + np.deg2rad(-12.0) * error_state[1]
                steer_rate = np.clip(steer_rate, np.deg2rad(-45), np.deg2rad(45))
                self.previous_controls = None
            
            ref_vel = self.vel_spline(s_progress)
            error_magnitude = abs(error_state[0]) + abs(np.rad2deg(error_state[1])) / 15.0
            velocity_scale = max(0.75, 1.0 - error_magnitude * 0.12)
            target_speed = ref_vel * velocity_scale
            target_speed = max(3.0, target_speed)
            
            dt = 0.05
            delta_steering = steer_rate * dt
            max_delta_steering = np.deg2rad(8.0)
            delta_steering = np.clip(delta_steering, -max_delta_steering, max_delta_steering)
            
            target_steering = self.current_steering + delta_steering
            target_steering = np.clip(target_steering, -np.deg2rad(35), np.deg2rad(35))
            
            self.ackermann_msg.speed = target_speed
            self.ackermann_msg.steering_angle = target_steering
            self.ackermann_pub.publish(self.ackermann_msg)
            
            debug_msg = Float64MultiArray()
            debug_msg.data = [
                error_state[0], np.rad2deg(error_state[1]), error_state[2],
                accel, np.rad2deg(steer_rate)
            ]
            self.debug_pub.publish(debug_msg)
            
            rospy.loginfo_throttle(
                1.0,
                f"MPC: d_e={error_state[0]:.3f}m, θ_e={np.rad2deg(error_state[1]):.2f}°, "
                f"v={self.current_velocity:.2f}→{target_speed:.2f}m/s, "
                f"δ_actual={np.rad2deg(self.current_steering):.2f}°, "
                f"δ̇={np.rad2deg(self.current_steering_rate):.2f}°/s, "
                f"δ_cmd={np.rad2deg(target_steering):.2f}°"
            )
            
            self.rate.sleep()


def mpc_main():
    rospy.init_node('gem_mpc_sim_node', anonymous=True)
    controller = GazeboMPCController()
    
    try:
        controller.start_mpc()
    except rospy.ROSInterruptException:
        rospy.loginfo("\n" + "="*60)
        rospy.loginfo("ROS INTERRUPT - STOPPING")
        rospy.loginfo("="*60)
        controller.print_cte_summary()
        controller.plot_trajectory_comparison()
    except KeyboardInterrupt:
        rospy.loginfo("\n" + "="*60)
        rospy.loginfo("KEYBOARD INTERRUPT - STOPPING")
        rospy.loginfo("="*60)
        controller.print_cte_summary()
        controller.plot_trajectory_comparison()


if __name__ == '__main__':
    mpc_main()