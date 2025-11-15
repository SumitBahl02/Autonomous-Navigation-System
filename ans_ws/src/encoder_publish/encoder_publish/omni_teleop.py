#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import sys, termios, tty, select
import math
import time

def inverse_kinematics(Vx, Vy, omega, r, L):
    # Common terms
    sqrt3 = math.sqrt(3)

    # Inverse kinematics equations
    w1 = (1 / r) * (L * omega + Vy)
    w2 = (1 / r) * (L * omega - 0.5 * Vy - (sqrt3 / 2) * Vx)
    w3 = (1 / r) * (L * omega - 0.5 * Vy + (sqrt3 / 2) * Vx)

    return w1, w2, w3



# Distance from robot center to wheel (cm)
# Speed scaling
SCALE = 1.275  # base motor command speed
SPEED = 1.5

def get_key(timeout=0.05):
    """Non-blocking key read."""
    dr, _, _ = select.select([sys.stdin], [], [], timeout)
    if dr:
        return sys.stdin.read(1)
    return None

class OmniTeleopNode(Node):
    def __init__(self):
        super().__init__('omni_teleop_continuous')

        self.last_motor_commands = (0,0,0)
        self.r = 0.052  # Wheel radius = 5.2 cm
        self.L = 0.136   # Distance from center to wheel = 13.6 cm

        self.pubA = self.create_publisher(String, '/motor_command_A', 10)
        self.pubB = self.create_publisher(String, '/motor_command_B', 10)
        self.pubC = self.create_publisher(String, '/motor_command_C', 10)

        # self.stopped = True

        # Save terminal settings
        self.settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

        self.get_logger().info(
            "Omni teleop started:\n"
            "W/S forward/back, A/D strafe left/right, Q/E rotate left/right\n"
            "Hold keys to move, release to stop.\n"
            "Press Ctrl+C to exit."
        )

        vx = vy = omega = 0.0

        try:
            while rclpy.ok():
                key = get_key()

                if key:
                    # Reset velocities
                    vx, vy, omega = 0.0, 0.0, 0.0

                    if key == 'w':
                        vx = SPEED
                    elif key == 's':
                        vx = -SPEED
                    elif key == 'a':
                        vy = SPEED
                    elif key == 'd':
                        vy = -SPEED
                    elif key == 'q':
                        omega = 10.0
                    elif key == 'e':
                        omega = -10.0
                    elif key == '\x03':  # Ctrl+C
                        break

                    (wA,wB,wC) = inverse_kinematics(vx,vy,omega,self.r,self.L)

                    mA = int(wA * SCALE)
                    mB = int(wB * SCALE)
                    mC = int(wC * SCALE)

                    # self.get_logger().info(f"mA : {mA}. mB : {mB}, mC : {mC}")


                    if(self.last_motor_commands != (mA,mB,mC)):
                        self.send_motor_cmds(mA, mB, mC)
                        self.last_motor_commands = (mA,mB,mC)

                else:
                    # No key pressed → stop motors
                    # if(not self.stopped):
                    if(self.last_motor_commands != (0,0,0)):
                        self.send_motor_cmds(0, 0, 0)
                        self.last_motor_commands = (0,0,0)
                        # self.stopped = True

                time.sleep(0.001)

        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            self.send_motor_cmds(0, 0, 0)

    def send_motor_cmds(self, mA, mB, mC):
        def cmd_str(val):
            if val > 0:
                return f"F{abs(val)}"
            elif val < 0:
                return f"B{abs(val)}"
            else:
                return "S"

        msgA = String(); msgA.data = cmd_str(mA)
        msgB = String(); msgB.data = cmd_str(mB)
        msgC = String(); msgC.data = cmd_str(mC)

        self.pubA.publish(msgA)
        self.pubB.publish(msgB)
        self.pubC.publish(msgC)

def main(args=None):
    rclpy.init(args=args)
    OmniTeleopNode()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
