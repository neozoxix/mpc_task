#!/usr/bin/env python3

"""
Custom teleop for GEM vehicle - Manual increment/decrement with continuous broadcast
"""

import rospy
from geometry_msgs.msg import Twist
import sys
import termios
import tty
import select

class GEMTeleop:
    def __init__(self):
        self.pub = rospy.Publisher('/gem/cmd_vel', Twist, queue_size=1)
        
        # STATE VARIABLES - terus di-broadcast
        self.linear_vel = 0.0  # Current linear velocity
        self.angular_vel = 0.0  # Current angular velocity
        
        # Increments per key press
        self.linear_increment = 0.1
        self.angular_increment = 0.01
        
        # Max values
        self.max_linear = 5.0
        self.max_angular = 1.0
        
        self.settings = termios.tcgetattr(sys.stdin)
        
        print("""
====================================
GEM Teleop - Manual Control
====================================

Linear Control:
  i - Increase forward speed (+)
  , - Decrease forward speed (-)
  
Angular Control:
  j - Increase left turn (+)
  l - Increase right turn (-)
  
Combined:
  u - Inc Forward + Inc Left
  o - Inc Forward + Inc Right
  m - Dec Forward + Inc Left
  . - Dec Forward + Inc Right
  
  k/SPACE - Reset to zero
  
Velocity akan TETAP sampai diubah lagi!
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
        """Main loop - read key, update velocity, broadcast continuously"""
        rate = rospy.Rate(20)  # 20 Hz continuous broadcast
        
        try:
            while not rospy.is_shutdown():
                # Read key (non-blocking)
                key = self.getKey(timeout=0.05)
                
                # Process key - INCREMENT atau DECREMENT velocity
                if key == 'i':  # Increase forward
                    self.linear_vel = min(self.linear_vel + self.linear_increment, self.max_linear)
                elif key == ',':  # Decrease forward (mundur)
                    self.linear_vel = max(self.linear_vel - self.linear_increment, -self.max_linear)
                
                elif key == 'j':  # Increase left turn
                    self.angular_vel = min(self.angular_vel + self.angular_increment, self.max_angular)
                elif key == 'l':  # Increase right turn (decrease angular)
                    self.angular_vel = max(self.angular_vel - self.angular_increment, -self.max_angular)
                
                # KOMBINASI - adjust both velocities
                elif key == 'u':  # Inc Forward + Inc Left
                    self.linear_vel = min(self.linear_vel + self.linear_increment, self.max_linear)
                    self.angular_vel = min(self.angular_vel + self.angular_increment, self.max_angular)
                elif key == 'o':  # Inc Forward + Inc Right
                    self.linear_vel = min(self.linear_vel + self.linear_increment, self.max_linear)
                    self.angular_vel = max(self.angular_vel - self.angular_increment, -self.max_angular)
                elif key == 'm':  # Dec Forward + Inc Left
                    self.linear_vel = max(self.linear_vel - self.linear_increment, -self.max_linear)
                    self.angular_vel = min(self.angular_vel + self.angular_increment, self.max_angular)
                elif key == '.':  # Dec Forward + Inc Right
                    self.linear_vel = max(self.linear_vel - self.linear_increment, -self.max_linear)
                    self.angular_vel = max(self.angular_vel - self.angular_increment, -self.max_angular)
                
                # Reset to zero
                elif key == 'k' or key == ' ':
                    self.linear_vel = 0.0
                    self.angular_vel = 0.0
                
                # Quit
                elif key == '\x03':
                    break
                
                # TIDAK ADA DECAY! Velocity tetap sampai diubah manual
                
                # ALWAYS BROADCAST - setiap cycle, terus menerus
                twist = Twist()
                twist.linear.x = self.linear_vel
                twist.angular.z = self.angular_vel
                self.pub.publish(twist)
                
                # Display current velocities
                print(f"\rLin:{self.linear_vel:.3f} Ang:{self.angular_vel:.3f}     ", end='')
                sys.stdout.flush()
                
                rate.sleep()
                
        except KeyboardInterrupt:
            pass
        except Exception as e:
            print(f"\nError: {e}")
        finally:
            # Final stop
            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.pub.publish(twist)
            
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            print("\n\nStopped.")

if __name__ == '__main__':
    rospy.init_node('gem_teleop')
    teleop = GEMTeleop()
    teleop.run()