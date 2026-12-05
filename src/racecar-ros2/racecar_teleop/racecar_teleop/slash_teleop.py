#!/usr/bin/env python
import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist


#########################################
class Teleop(Node):
    """
    teleoperation
    """

    def __init__(self):

        super().__init__("Teleop")

        self.max_vel = self.declare_parameter("max_vel", 4.0).value
        self.max_volt = self.declare_parameter("max_volt", 8.0).value
        self.maxStAng = self.declare_parameter("max_angle", 40).value
        self.ps4 = self.declare_parameter("ps4", False).value

        self.cmd2rad = self.maxStAng * 2 * 3.1416 / 360
        self.joystickCompatibilityWarned = False

        self.pub_cmd = self.create_publisher(Twist, "ctl_ref", 1)

        # Always create subscribers last
        self.sub_joy = self.create_subscription(Joy, "joy", self.joy_callback, 1)


    def joy_callback(self, joy_msg):
        """ """
        min_axes = 5 if self.ps4 else 4
        if len(joy_msg.axes) < min_axes or len(joy_msg.buttons) < 7:
            if not self.joystickCompatibilityWarned:
                self.get_logger().info(
                    "slash_teleop: Received topic doesn't have enough axes and/or buttons. If a Logitech gamepad is used, make sure also it is in X mode. Will not warn again."
                )
                self.joystickCompatibilityWarned = True
            return

        self.joystickCompatibilityWarned = (
            False
        )

        propulsion_user_input = joy_msg.axes[3]
        steering_user_input = joy_msg.axes[0]

        self.cmd_msg = Twist()

        # Software deadman switch
        if joy_msg.buttons[4]:

            # Closed-loop velocity, Open-loop steering, control mode = 0

            if joy_msg.buttons[5]:
                # Fully Open-Loop
                self.cmd_msg.linear.x = propulsion_user_input * self.max_volt
                self.cmd_msg.angular.z = steering_user_input * self.cmd2rad
                self.cmd_msg.linear.z = 1.0

            elif joy_msg.buttons[3]:
                """
                GRO501-1: closed-loop velocity fixed @ X m/s, open-loop
                steering, where X is determined "on-site".
                """
                self.cmd_msg.linear.x = 1.5
                self.cmd_msg.angular.z = steering_user_input * self.cmd2rad
                self.cmd_msg.linear.z = 0.0

            elif joy_msg.buttons[7]:
                """
                Mode lent (cartographie) : vitesse fixe de 0.4 m/s,
                joystick droit vers le haut = avance, vers le bas = recule,
                joystick gauche = braquage.
                """
                if propulsion_user_input > 0.2:
                    self.cmd_msg.linear.x = 0.4
                elif propulsion_user_input < -0.2:
                    self.cmd_msg.linear.x = -0.4
                else:
                    self.cmd_msg.linear.x = 0.0
                self.cmd_msg.angular.z = steering_user_input * self.cmd2rad
                self.cmd_msg.linear.z = 0.0

            elif joy_msg.buttons[1]:
                self.cmd_msg.linear.x = propulsion_user_input * self.max_vel
                self.cmd_msg.angular.z = steering_user_input
                self.cmd_msg.linear.z = 3.0

            elif joy_msg.buttons[0]:
                self.cmd_msg.linear.x = 2.0
                self.cmd_msg.angular.z = 0.0
                self.cmd_msg.linear.z = 3.0

            elif joy_msg.buttons[2]:
                self.cmd_msg.linear.x = 4.0
                self.cmd_msg.angular.z = 0.0
                self.cmd_msg.linear.z = 4.0

            elif joy_msg.buttons[6]:
                return

            elif(joy_msg.buttons[10]):
                self.cmd_msg.linear.x  = 4.8
                self.cmd_msg.angular.z = 0.0
                self.cmd_msg.linear.z  = 1.0
            
            elif(joy_msg.buttons[11]):
                self.cmd_msg.linear.x  = 5.4
                self.cmd_msg.angular.z = 0.0
                self.cmd_msg.linear.z  = 1.0


            elif(joy_msg.axes[4]):
                self.cmd_msg.linear.x  = 0.0
                self.cmd_msg.angular.z = 0.0
                self.cmd_msg.linear.z  = 0.0

            elif(joy_msg.axes[5]):
                # Reset Encoder
                self.cmd_msg.linear.x  = 0.0
                self.cmd_msg.angular.z = 0.0
                self.cmd_msg.linear.z  = 6.0  # Control mode



            # Defaults operation
            # No active button
            else:
                # Closed-loop velocity, Open-loop steering
                self.cmd_msg.linear.x = propulsion_user_input * self.max_vel
                self.cmd_msg.angular.z = steering_user_input * self.cmd2rad
                self.cmd_msg.linear.z = 0.0

        # Deadman is un-pressed
        else:
            # All-stop
            self.cmd_msg.linear.x = 0.0
            self.cmd_msg.linear.y = 0.0
            self.cmd_msg.linear.z = -1.0
            self.cmd_msg.angular.x = 0.0
            self.cmd_msg.angular.y = 0.0
            self.cmd_msg.angular.z = 0.0

        # Publish cmd msg
        self.pub_cmd.publish(self.cmd_msg)


def main(args=None):
    rclpy.init(args=args)
    node = Teleop()
    rclpy.spin(node)
    rclpy.shutdown()


##############
if __name__ == "__main__":
    main()
