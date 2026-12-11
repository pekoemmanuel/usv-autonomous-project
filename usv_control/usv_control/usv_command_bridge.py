#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from mavros_msgs.msg import State, PositionTarget

class UsvCommandBridge(Node):
    def __init__(self):
        super().__init__('usv_command_bridge')

        # --- Paramètres YAML (usv_params.yaml) ---
        self.declare_parameter('max_linear_speed', 1.5)
        self.declare_parameter('max_angular_speed', 0.8)
        self.declare_parameter('linear_accel_limit', 0.4)
        self.declare_parameter('linear_decel_limit', 0.5)
        self.declare_parameter('angular_accel_limit', 0.6)
        self.declare_parameter('angular_decel_limit', 0.8)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('guided_mode', 'GUIDED')
        self.declare_parameter('require_armed', True)

        self.max_lin = self.get_parameter('max_linear_speed').value
        self.max_ang = self.get_parameter('max_angular_speed').value
        self.lin_accel = self.get_parameter('linear_accel_limit').value
        self.lin_decel = self.get_parameter('linear_decel_limit').value
        self.ang_accel = self.get_parameter('angular_accel_limit').value
        self.ang_decel = self.get_parameter('angular_decel_limit').value
        self.timeout = self.get_parameter('cmd_vel_timeout').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.guided_mode = self.get_parameter('guided_mode').value
        self.require_armed = self.get_parameter('require_armed').value

        self.target_lin = 0.0
        self.target_ang = 0.0
        self.current_lin = 0.0
        self.current_ang = 0.0
        self.last_cmd_time = self.get_clock().now()
        self.current_state = State()
        self.active_logged = False

        self.dt = 1.0 / self.publish_rate

        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=10
        )

        self.sub_state = self.create_subscription(State, '/mavros/state', self.state_cb, state_qos)
        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.pub_raw = self.create_publisher(PositionTarget, '/mavros/setpoint_raw/local', 10)

        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info('USV Command Bridge (setpoint_raw BODY_NED) initialisé.')

    def state_cb(self, msg):
        self.current_state = msg

    def cmd_cb(self, msg):
        self.target_lin = max(-self.max_lin, min(self.max_lin, msg.linear.x))
        self.target_ang = max(-self.max_ang, min(self.max_ang, msg.angular.z))
        self.last_cmd_time = self.get_clock().now()

    def ramp_toward(self, current, target, max_rate):
        step = max_rate * self.dt
        if target > current:
            return min(target, current + step)
        elif target < current:
            return max(target, current - step)
        return target

    def control_loop(self):
        now = self.get_clock().now()
        elapsed = (now - self.last_cmd_time).nanoseconds * 1e-9

        if elapsed > self.timeout:
            self.target_lin = 0.0
            self.target_ang = 0.0

        if not self.current_state.connected or self.current_state.mode != self.guided_mode:
            self.current_lin = 0.0
            self.current_ang = 0.0
            self.active_logged = False
            return

        if self.require_armed and not self.current_state.armed:
            self.current_lin = 0.0
            self.current_ang = 0.0
            self.active_logged = False
            return

        if not self.active_logged:
            self.get_logger().info('Conditions réunies : envoi des consignes BODY_NED activé !')
            self.active_logged = True

        # Rampe : accélération si la cible augmente, décélération si elle diminue
        if self.target_lin > self.current_lin:
            self.current_lin = self.ramp_toward(self.current_lin, self.target_lin, self.lin_accel)
        else:
            self.current_lin = self.ramp_toward(self.current_lin, self.target_lin, self.lin_decel)

        if self.target_ang > self.current_ang:
            self.current_ang = self.ramp_toward(self.current_ang, self.target_ang, self.ang_accel)
        else:
            self.current_ang = self.ramp_toward(self.current_ang, self.target_ang, self.ang_decel)

        msg = PositionTarget()
        msg.header.stamp = now.to_msg()
        msg.coordinate_frame = PositionTarget.FRAME_BODY_NED
        # Masque officiel ArduRover : utilise uniquement velocity (vx, vy, vz) et yaw_rate
        msg.type_mask = (
            PositionTarget.IGNORE_PX |
            PositionTarget.IGNORE_PY |
            PositionTarget.IGNORE_PZ |
            PositionTarget.IGNORE_AFX |
            PositionTarget.IGNORE_AFY |
            PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW
        )
        msg.velocity.x = float(self.current_lin)
        msg.velocity.y = 0.0
        msg.velocity.z = 0.0
        # En repère NED (Z vers le bas), un virage à gauche en ROS (+Z) correspond à un yaw_rate négatif
        msg.yaw_rate = float(-self.current_ang)

        self.pub_raw.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = UsvCommandBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
