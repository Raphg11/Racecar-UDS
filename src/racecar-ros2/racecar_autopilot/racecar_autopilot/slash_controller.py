#!/usr/bin/env python
import rclpy
import math
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray


class SlashController(Node):

    def __init__(self):
        super().__init__("controller")

        # Init subscribers
        self.sub_ref = self.create_subscription(Twist, "ctl_ref", self.read_ref, 1)
        self.sub_prop = self.create_subscription(
            Float32MultiArray, "prop_sensors", self.read_arduino, 1
        )
        self.sub_laser = self.create_subscription(
            Twist, "car_position", self.read_laser, 1
        )

        # Init publishers
        self.pub_cmd = self.create_publisher(Twist, "prop_cmd", 1)

        # Timer
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.timed_controller)

        # Parameters

        # Controller
        self.steering_offset = 0.0  # To adjust according to the vehicle
        self.y_sign = 1.0
        self.theta_sign = -1.0
        self.max_steering = 0.52
        self.use_integral = False

        # TODO: test on real racecar to validate
        # Design offline, paste here. Shapes must match the x you assemble below.
        self.params_autopilot = {
            "K": np.array([0.316, 0.538]),
            "ubar": 0.0
        }

        self.params_autopilot_I = {
            "K": np.array([0.490, 0.628, 0.224]),
            "z_max": 0.5, 
            "v_min": 0.3, 
        }

        self.params_parking = {
            "K": np.array([[0.44, 0.0,   0.0],
                           [0.0, 1.20, 1.20]]),
            "v_min": 0.15,   
            "tol_x": 0.02,
        }

        # Memory

        # References Inputs
        self.propulsion_ref = 0
        self.steering_ref = 0
        self.high_level_mode = 0  # Control mode of this controller node

        # Ouput commands
        self.propulsion_cmd = 0  # Command sent to propulsion
        self.arduino_mode = 0  # Control mode
        self.steering_cmd = 0  # Command sent to the steering servo

        # Sensings inputs
        self.laser_y = 0
        self.laser_theta = 0
        self.velocity = 0
        self.position = 0

        # Filters
        self.laser_y_old = 0
        self.laser_dy_fill = 0

        self.z_y = 0.0

        self.parking_arrive = False

    #######################################
    def timed_controller(self):

        if self.high_level_mode != 3:
            self.z_y = 0.0
        if self.high_level_mode != 4:
            self.parking_arrive = False

        # Computation of dy / dt with filtering
        self.laser_dy_fill = (
            0.9 * self.laser_dy_fill + 0.1 * (self.laser_y - self.laser_y_old) / self.dt
        )
        self.laser_y_old = self.laser_y

        if self.high_level_mode < 0:
            # Full stop mode
            self.propulsion_cmd = 0  # Command sent to propulsion
            self.arduino_mode = 0  # Control mode
            self.steering_cmd = 0  # Command sent to the steering servo

        else:

            # APP2 (open-loop steering) Controllers Bellow
            if self.high_level_mode == 1:
                # Open-Loop propulsion and steering
                self.propulsion_cmd = self.propulsion_ref
                self.arduino_mode = 1
                self.steering_cmd = self.steering_ref + self.steering_offset

            # For compatibility mode 0 needs to be closed-loop velocity
            elif self.high_level_mode == 0:
                # Closed-loop velocity on arduino, open-loop steering
                self.propulsion_cmd = self.propulsion_ref
                self.arduino_mode = 2
                self.steering_cmd = self.steering_ref + self.steering_offset

            elif self.high_level_mode == 2:
                # Closed-loop position on arduino, open-loop steering
                self.propulsion_cmd = self.propulsion_ref
                self.arduino_mode = 3
                self.steering_cmd = self.steering_ref + self.steering_offset

            # ----------------------------------------------------------
            # TODO: test on real racecar to validate
            # APP4 — catalog of signals available
            #
            # 1. Measurements (last value received)
            #    self.position       encoder, longitudinal position [m]
            #    self.velocity       encoder, longitudinal speed [m/s]
            #    self.laser_y        lidar, lateral position [m]
            #    self.laser_theta    lidar, heading [rad]
            #    self.laser_dy_fill  filtered dy/dt [m/s]
            #
            # 2. References (from ctl_ref)
            #    self.propulsion_ref  longitudinal ref (speed or position,
            #                         depends on the high-level joystick mode)
            #    self.steering_ref    steering / lateral ref
            #
            # 3. Controllable actions — two channels; meaning depends on
            #    arduino_mode
            #    u[0]  propulsion
            #          arduino_mode == 1 → open-loop voltage V [V]
            #          arduino_mode == 2 → closed-loop velocity setpoint
            #          arduino_mode == 3 → closed-loop position setpoint
            #    u[1]  steering δ  (steering_offset is added after the policy)
            #    self.arduino_mode  is a choice you must set below (1 / 2 / 3)
            # ----------------------------------------------------------

            elif self.high_level_mode == 3:
                # Autopilot (high-level mode 3)

                #########################################################
                # TODO: complètez — assemblage de x, r et arduino_mode

                x1 = np.array([
                    self.y_sign * self.laser_y,
                    self.theta_sign * self.laser_theta
                ])
                r1 = np.array([
                    self.steering_ref,
                    0.0
                ])

                if self.use_integral:
                    delta_desire = self.ctl_autopilot_I(x1, r1)
                else:
                    delta_desire = float(np.clip(self.ctl_autopilot(x1, r1),
                                                 -self.max_steering, self.max_steering))

                self.propulsion_cmd = self.propulsion_ref
                self.steering_cmd = delta_desire + self.steering_offset

                self.arduino_mode = 5

                #########################################################

            elif self.high_level_mode == 4:
                # Parking (high-level mode 4)

                #########################################################
                # TODO: complètez — assemblage de x, r et arduino_mode

                x = np.array([[self.position],
                              [self.y_sign * self.laser_y],
                              [self.theta_sign * self.laser_theta]])

                r = np.array([[self.propulsion_ref],
                              [self.steering_ref],
                              [0.0]])

                u = self.ctl_parking(x, r)

                v_des = float(np.clip(u[0, 0], -1.0, 1.0))
                e_x = self.position - self.propulsion_ref
                p = self.params_parking

                if self.parking_arrive or abs(e_x) < p["tol_x"]:
                    self.parking_arrive = True
                    v_des = 0.0
                elif abs(v_des) < p["v_min"]:
                    v_des = p["v_min"] * float(np.sign(v_des))

                self.propulsion_cmd = v_des
                self.steering_cmd = float(np.clip(u[1, 0], -self.max_steering,
                                                  self.max_steering)) + self.steering_offset
                self.arduino_mode = 2

                #########################################################

            elif self.high_level_mode == 5:
                # Template for custom controllers
                self.steering_cmd = 0 + self.steering_offset
                self.propulsion_cmd = 0
                self.arduino_mode = 0  # Mode ??? on arduino

            elif self.high_level_mode == 6:
                # Reset encoders
                self.propulsion_cmd = 0
                self.arduino_mode = 4
                self.steering_cmd = 0

            elif self.high_level_mode == 7:
                # Closed-loop velocity open-loop steering
                self.propulsion_cmd = self.propulsion_ref
                self.arduino_mode = 2
                self.steering_cmd = self.steering_ref + self.steering_offset

            elif self.high_level_mode == 8:
                # Template for custom controllers

                self.steering_cmd = 0 + self.steering_offset
                self.propulsion_cmd = 0
                self.arduino_mode = 1

            elif self.high_level_mode == 9:

                self.steering_cmd = 0 + self.steering_offset
                self.propulsion_cmd = 0
                self.arduino_mode = 1

        self.send_arduino()

    #######################################
    def ctl_autopilot(self, x, r, t=0, params=None):

        params = self.params_autopilot if params is None else params

        K = params["K"]
        ubar = params["ubar"]
        u = ubar - np.dot(K, (x - r))

        return u

    def ctl_autopilot_I(self, x, r, params=None):

        params = self.params_autopilot_I if params is None else params

        K = params["K"]
        e = x - r
        x_a = np.array([e[0], e[1], self.z_y])
        delta_brut = float(-np.dot(K, x_a))
        delta = float(np.clip(delta_brut, -self.max_steering, self.max_steering))

        if delta == delta_brut and abs(self.velocity) > params["v_min"]:
            self.z_y = float(np.clip(self.z_y + e[0] * self.dt,
                                     -params["z_max"], params["z_max"]))

        return delta

    #######################################
    def ctl_parking(self, x, r, t=0, params=None):

        params = self.params_parking if params is None else params

        K = params["K"]
        u = - K @ (x - r)

        return u

    #######################################
    def read_ref(self, ref_msg):

        # Read received references
        self.propulsion_ref = ref_msg.linear.x
        self.high_level_mode = ref_msg.linear.z
        self.steering_ref = ref_msg.angular.z

    #######################################
    def read_laser(self, msg):

        self.laser_y = msg.linear.y
        self.laser_theta = msg.angular.z

    #######################################
    def read_arduino(self, msg):

        # Read feedback from arduino
        self.velocity = msg.data[1]
        self.position = msg.data[0]

    ##########################################################################################
    def send_arduino(self):

        # Init encd_info msg
        cmd_prop = Twist()

        # Msg
        cmd_prop.linear.x = float(self.propulsion_cmd)  # Command sent to propulsion
        cmd_prop.linear.z = float(self.arduino_mode)  # Control mode

        cmd_prop.angular.z = float(
            self.steering_cmd
        )  # Command sent to the steering servo

        # Publish cmd msg
        self.pub_cmd.publish(cmd_prop)


def main(args=None):
    rclpy.init(args=args)
    node = SlashController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


#########################################

if __name__ == "__main__":
    main()
