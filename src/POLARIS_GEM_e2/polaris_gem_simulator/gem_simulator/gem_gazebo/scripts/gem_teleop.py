#!/usr/bin/env python3

"""
Custom teleop for GEM vehicle - Manual increment/decrement with continuous broadcast
Uses Ackermann steering control
"""

import rospy
from ackermann_msgs.msg import AckermannDrive
import sys
import termios
import tty
import select

class GEMTeleop:
    def __init__(self):
        self.pub = rospy.Publisher('/gem/ackermann_cmd', AckermannDrive, queue_size=1)
        
        # STATE VARIABLES - terus di-broadcast
        self.speed = 0.0  # Current speed (m/s)
        self.steering_angle = 0.0  # Current steering angle (radians)
        
        # Increments per key press
        self.speed_increment = 0.1  # m/s per press
        self.steering_increment = 0.005  # radians per press (~1.15 degrees)
        
        # Max values
        self.max_speed = 5.0  # m/s
        self.max_steering = 0.61  # radians (~35 degrees, typical for cars)
        
        self.settings = termios.tcgetattr(sys.stdin)
        
        print("""
====================================
GEM Teleop - Ackermann Control
====================================

Speed Control:
  i - Increase speed (+)
  , - Decrease speed (-)
  
Steering Control:
  j - Steer left (+)
  l - Steer right (-)
  
Combined:
  u - Inc Speed + Steer Left
  o - Inc Speed + Steer Right
  m - Dec Speed + Steer Left
  . - Dec Speed + Steer Right
  
  k/SPACE - Reset to zero
  
Velocity & Steering akan TETAP sampai diubah lagi!
CTRL-C to quit
====================================
        """)
    
    def getKey(self, timeout=0.05):
        """Get key with timeout using select"""
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key
    
    
    def run(self):
        """Main loop - read key, update speed/steering, broadcast continuously"""
        rate = rospy.Rate(20)  # 20 Hz continuous broadcast
        
        try:
            while not rospy.is_shutdown():
                # Read key (non-blocking)
                key = self.getKey(timeout=0.05)
                
                # Process key - INCREMENT atau DECREMENT speed/steering
                if key == 'i':  # Increase speed
                    self.speed = min(self.speed + self.speed_increment, self.max_speed)
                elif key == ',':  # Decrease speed (reverse)
                    self.speed = max(self.speed - self.speed_increment, -self.max_speed)
                
                elif key == 'j':  # Steer left
                    self.steering_angle = min(self.steering_angle + self.steering_increment, self.max_steering)
                elif key == 'l':  # Steer right
                    self.steering_angle = max(self.steering_angle - self.steering_increment, -self.max_steering)
                
                # KOMBINASI - adjust both speed and steering
                elif key == 'u':  # Inc Speed + Steer Left
                    self.speed = min(self.speed + self.speed_increment, self.max_speed)
                    self.steering_angle = min(self.steering_angle + self.steering_increment, self.max_steering)
                elif key == 'o':  # Inc Speed + Steer Right
                    self.speed = min(self.speed + self.speed_increment, self.max_speed)
                    self.steering_angle = max(self.steering_angle - self.steering_increment, -self.max_steering)
                elif key == 'm':  # Dec Speed + Steer Left
                    self.speed = max(self.speed - self.speed_increment, -self.max_speed)
                    self.steering_angle = min(self.steering_angle + self.steering_increment, self.max_steering)
                elif key == '.':  # Dec Speed + Steer Right
                    self.speed = max(self.speed - self.speed_increment, -self.max_speed)
                    self.steering_angle = max(self.steering_angle - self.steering_increment, -self.max_steering)
                
                # Reset to zero
                elif key == 'k' or key == ' ':
                    self.speed = 0.0
                    self.steering_angle = 0.0
                
                # Quit
                elif key == '\x03':
                    break
                
                # TIDAK ADA DECAY! Values tetap sampai diubah manual
                
                # ALWAYS BROADCAST - setiap cycle, terus menerus
                ackermann_msg = AckermannDrive()
                ackermann_msg.speed = self.speed
                ackermann_msg.steering_angle = self.steering_angle
                ackermann_msg.steering_angle_velocity = 0.0
                ackermann_msg.acceleration = 0.0
                ackermann_msg.jerk = 0.0
                self.pub.publish(ackermann_msg)
                
                # Display current values
                print(f"\rSpeed:{self.speed:.2f} m/s  Steering:{self.steering_angle:.3f} rad ({self.steering_angle*57.3:.1f}°)     ", end='')
                sys.stdout.flush()
                
                rate.sleep()
                
        except KeyboardInterrupt:
            pass
        except Exception as e:
            print(f"\nError: {e}")
        finally:
            # Final stop
            ackermann_msg = AckermannDrive()
            ackermann_msg.speed = 0.0
            ackermann_msg.steering_angle = 0.0
            ackermann_msg.steering_angle_velocity = 0.0
            ackermann_msg.acceleration = 0.0
            ackermann_msg.jerk = 0.0
            self.pub.publish(ackermann_msg)
            
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            print("\n\nStopped.")

if __name__ == '__main__':
    rospy.init_node('gem_teleop')
    teleop = GEMTeleop()
    teleop.run()