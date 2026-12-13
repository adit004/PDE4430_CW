import time
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from bot_teleop.keyboard import KeyReader

HELP = """
-------------------- bot keyboard teleop --------------------
  Drive (HOLD the key to move, let go to stop):
            w                 w     : forward
        a       d         s     : backward
            s             a     : turn left on the spot
                          d     : turn right on the spot
                          q / e : forward while turning left / right
  space or x : STOP   (arrow keys are ignored)

  Claw:   1 = FOLDED
          2 = OPEN SMALL    3 = HOLD SMALL   (small sphere, cylinder)
          4 = OPEN LARGE    5 = HOLD LARGE   (large sphere)

  f : fine mode on/off (30% speed, for lining up)
  + / - : faster / slower (10% steps)
  Ctrl+C : quit (the bot stops)
-------------------------------------------------------------
"""

# key -> (forward direction, turn direction); +turn = left (counter-clockwise)
MOVE_KEYS = {
    'w': (1, 0),
    's': (-1, 0),
    'a': (0, 1),
    'd': (0, -1),
    'q': (1, 1),
    'e': (1, -1),
}
STOP_KEYS = (' ', 'x')
ARM_KEYS = {'1': 'FOLDED', '2': 'OPEN_SMALL', '3': 'HOLD_SMALL',
            '4': 'OPEN_LARGE', '5': 'HOLD_LARGE'}

# Order of /arm_controller/commands (must match bot_controllers.yaml)
ARM_JOINTS = ('left_arm_joint', 'right_arm_joint', 'left_hook_joint', 'right_hook_joint')
STOP_BURST = 10  # zero commands sent after stopping (0.5 s at 20 Hz)


class TeleopKeyboard(Node):
    """Turns key presses into drive and arm commands for the bot."""

    def __init__(self):
        super().__init__('teleop_keyboard')

        # ---- Parameters (change with --ros-args -p name:=value) ----
        self.linear_speed = self.declare_parameter('linear_speed', 0.25).value    # m/s
        self.angular_speed = self.declare_parameter('angular_speed', 0.8).value   # rad/s
        self.max_linear = self.declare_parameter('max_linear_speed', 0.5).value   # controller limit
        self.max_angular = self.declare_parameter('max_angular_speed', 1.5).value
        self.fine_factor = self.declare_parameter('fine_factor', 0.3).value
        self.rate_hz = self.declare_parameter('rate', 20.0).value
        # Hold-to-move: when a key is first pressed the terminal waits ~0.5 s before it
        # starts repeating it, so the first press keeps the bot moving a little longer
        # (first_hold_timeout); once repeats arrive, a short gap means "key released".
        self.hold_to_move = self.declare_parameter('hold_to_move', True).value
        self.first_hold_timeout = self.declare_parameter('first_hold_timeout', 0.6).value  # s
        self.repeat_hold_timeout = self.declare_parameter('repeat_hold_timeout', 0.15).value
        # Claw modes as [arm angle, hook angle] in radians; both sides mirror each other.
        # Arm: 0 = folded back, pi = straight forward. Hook: 0 = folded, pi/2 = straight,
        # pi = bent inward (closed in front of the object).
        default_modes = {
            'FOLDED': [0.0, 0.0],
            'OPEN_SMALL': [3.14, 1.57],
            'HOLD_SMALL': [3.14, 3.14],
            'OPEN_LARGE': [2.76, 2.2],
            'HOLD_LARGE': [2.76, 3.14],
        }
        self.claw_modes = {
            mode: list(self.declare_parameter(mode.lower(), angles).value)
            for mode, angles in default_modes.items()
        }

        # ---- Publishers and subscribers ----
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.arm_pub = self.create_publisher(Float64MultiArray, '/arm_controller/commands', 10)
        # Transient local: a monitor that starts later still gets the latest mode
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mode_pub = self.create_publisher(String, '/bot/arm_mode', latched)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)

        # ---- State ----
        self.forward_dir = 0       # -1, 0 or +1
        self.turn_dir = 0          # -1, 0 or +1
        self.fine_mode = False
        self.stop_burst_left = 0   # zero commands still to send after a stop
        self.last_move_key = ''    # last drive key pressed (for hold-to-move)
        self.last_move_time = 0.0  # when it was pressed (monotonic seconds)
        self.move_deadline = 0.0   # stop driving after this time unless the key repeats
        self.arm_mode = '-'        # unknown until the operator picks one
        self.measured_arms = None  # (left arm, right arm, left hook, right hook) from /joint_states

        if not self.get_parameter('use_sim_time').value:
            self.get_logger().warn(
                'use_sim_time is false. In simulation run with: --ros-args -p use_sim_time:=true')

    # ------------------------------------------------------------------ callbacks
    def on_joint_states(self, msg):
        """Remember the measured arm angles so the status line can show them."""
        positions = dict(zip(msg.name, msg.position))
        if all(joint in positions for joint in ARM_JOINTS):
            self.measured_arms = tuple(positions[joint] for joint in ARM_JOINTS)

    # ------------------------------------------------------------------ key handling
    def handle_key(self, key):
        """Update the state for one key press. Unknown keys are ignored."""
        key = key.lower()
        if key in MOVE_KEYS:
            self.forward_dir, self.turn_dir = MOVE_KEYS[key]
            self.extend_hold(key)
        elif key in STOP_KEYS:
            self.stop()
        elif key in ARM_KEYS:
            self.set_arm_mode(ARM_KEYS[key])
        elif key == 'f':
            self.fine_mode = not self.fine_mode
        elif key in ('+', '='):
            self.scale_speeds(1.1)
        elif key in ('-', '_'):
            self.scale_speeds(0.9)

    def extend_hold(self, key):
        """Keep driving a little longer because the drive key is still being pressed."""
        now = time.monotonic()
        repeating = key == self.last_move_key and now - self.last_move_time < self.first_hold_timeout
        timeout = self.repeat_hold_timeout if repeating else self.first_hold_timeout
        self.move_deadline = now + timeout
        self.last_move_key = key
        self.last_move_time = now

    def check_key_released(self):
        """In hold-to-move mode, stop once the drive key has not repeated for a while."""
        if self.hold_to_move and self.is_driving() and time.monotonic() > self.move_deadline:
            self.stop()

    def scale_speeds(self, factor):
        """Make both speeds faster or slower, never above the controller limits."""
        self.linear_speed = min(self.linear_speed * factor, self.max_linear)
        self.angular_speed = min(self.angular_speed * factor, self.max_angular)

    def stop(self):
        """Stop driving; a short burst of zero commands makes sure the bot halts."""
        self.forward_dir = 0
        self.turn_dir = 0
        self.last_move_key = ''
        self.stop_burst_left = STOP_BURST

    def set_arm_mode(self, mode):
        """Send both arms and both hooks to this mode (the two sides mirror each other)."""
        arm, hook = (float(a) for a in self.claw_modes[mode])
        self.arm_pub.publish(Float64MultiArray(data=[arm, arm, hook, hook]))
        self.mode_pub.publish(String(data=mode))
        self.arm_mode = mode

    # ------------------------------------------------------------------ output
    def is_driving(self):
        """True while a drive key is being held."""
        return self.forward_dir != 0 or self.turn_dir != 0

    def publish_drive(self):
        """Publish the current drive command (or the post-stop zeros); otherwise stay quiet."""
        if not self.is_driving():
            if self.stop_burst_left == 0:
                return
            self.stop_burst_left -= 1

        scale = self.fine_factor if self.fine_mode else 1.0
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = self.forward_dir * self.linear_speed * scale
        msg.twist.angular.z = self.turn_dir * self.angular_speed * scale
        self.cmd_pub.publish(msg)

    def status_line(self):
        """Short one-line summary (fits an 80-column terminal, so it redraws in place)."""
        scale = self.fine_factor if self.fine_mode else 1.0
        v = self.forward_dir * self.linear_speed * scale
        w = self.turn_dir * self.angular_speed * scale
        # Left side only (the right side mirrors it): arm angle / hook angle
        arms = '--' if self.measured_arms is None else \
            f'{self.measured_arms[0]:.2f}/{self.measured_arms[2]:.2f}'
        fine = 'FINE ' if self.fine_mode else ''
        # \r = back to the start of the line, \033[K = clear the rest of the line
        return (f'\r{fine}v={v:+.2f} w={w:+.2f} | max {self.linear_speed:.2f}/'
                f'{self.angular_speed:.2f} | claw {self.arm_mode} {arms}\033[K')

    def send_stop_now(self):
        """Publish zero velocity a few times (used when quitting)."""
        self.stop()
        for _ in range(3):
            self.publish_drive()


def main(args=None):
    # Handle Ctrl+C ourselves (KeyboardInterrupt) so ROS is still running when we
    # send the final stop command; rclpy's own handler would shut ROS down first.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = TeleopKeyboard()
    period = 1.0 / node.rate_hz
    print(HELP)
    try:
        with KeyReader() as keys:
            while rclpy.ok():
                key = keys.read_key(timeout=period)  # waits at most one period
                if key:
                    node.handle_key(key)
                node.check_key_released()
                node.publish_drive()
                rclpy.spin_once(node, timeout_sec=0.0)  # process /clock and /joint_states
                print(node.status_line(), end='', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        print('\nStopping the bot.')
        node.send_stop_now()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
