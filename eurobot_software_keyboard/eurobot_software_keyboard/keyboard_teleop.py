import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from builtin_interfaces.msg import Duration, Time
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Header, Bool
from pynput import keyboard


SHIFT_DIGIT_MAP = {
    '!': '1',
    '"': '2',
    '@': '2',
    '·': '3',
    '#': '3',
    '$': '4',
}


class KeyboardTeleopNode(Node):
    """Nodo de teleoperación por teclado para Eurobot 2027.

    Lee los mensajes del topic /joy (producido por el nodo joy de ROS 2)
    y publica:
    - /cmd_vel (geometry_msgs/Twist) para el controlador diferencial diff_cont.
    - /actuator_cont/joint_trajectory (trajectory_msgs/JointTrajectory) para
        subir/bajar el elevator_joint del actuador.

    """

    def __init__(self):
        super().__init__('keyboard_teleop_node')

        # ############################################
        # ################ Parámetros ################
        # ############################################

        # Movimiento del robot
        self.declare_parameter('require_enable_button', False)
        self.declare_parameter('key_enable', 'shift')
        self.declare_parameter('key_forward', 'w')
        self.declare_parameter('key_backward', 's')
        self.declare_parameter('key_left', 'a')
        self.declare_parameter('key_right', 'd')

        self.declare_parameter('scale_linear_x', 0.5)
        self.declare_parameter('scale_angular_yaw', 1.0)

        # Actuador (elevator_joint)
        self.declare_parameter('key_actuator_up', 'r')
        self.declare_parameter('key_actuator_down', 'f')
        self.declare_parameter('actuator_velocity', 0.1)
        self.declare_parameter('actuator_min', 0.0)
        self.declare_parameter('actuator_max', 0.25)
        self.declare_parameter('actuator_rate', 20.0)

        # Posiciones predefinidas del actuador
        self.declare_parameter('key_pos_1', '1')
        self.declare_parameter('height_pos_1', 0.00)
        self.declare_parameter('key_pos_2', '2')
        self.declare_parameter('height_pos_2', 0.06)
        self.declare_parameter('key_pos_3', '3')
        self.declare_parameter('height_pos_3', 0.15)
        self.declare_parameter('key_pos_4', '4')
        self.declare_parameter('height_pos_4', 0.25)

        # Motor giratorio (motor_head_joint)
        self.declare_parameter('key_rot_left', 'q')
        self.declare_parameter('key_rot_right', 'e')
        self.declare_parameter('rot_velocity', 1.0)
        self.declare_parameter('rot_rate', 20.0)

        # Posiciones fijas del servo (horizontal / vertical)
        self.declare_parameter('key_servo_toggle', 'g')
        self.declare_parameter('servo_angle_horizontal', 0.0)
        self.declare_parameter('servo_angle_vertical', -1.5708)

        # Ventosa
        self.declare_parameter('key_suction', 'v')

        # Movimiento del robot
        self.require_enable_button = self.get_parameter(
            'require_enable_button').value
        self.key_enable = self.get_parameter(
            'key_enable').value
        self.key_forward = self.get_parameter(
            'key_forward').value
        self.key_backward = self.get_parameter(
            'key_backward').value
        self.key_left = self.get_parameter(
            'key_left').value
        self.key_right = self.get_parameter(
            'key_right').value

        self.scale_linear_x = self.get_parameter(
            'scale_linear_x').value
        self.scale_angular_yaw = self.get_parameter(
            'scale_angular_yaw').value

        # Actuador
        self.key_actuator_up = self.get_parameter(
            'key_actuator_up').value
        self.key_actuator_down = self.get_parameter(
            'key_actuator_down').value
        self.actuator_velocity = self.get_parameter(
            'actuator_velocity').value
        self.actuator_min = self.get_parameter(
            'actuator_min').value
        self.actuator_max = self.get_parameter(
            'actuator_max').value
        self.actuator_rate = self.get_parameter(
            'actuator_rate').value

        self.preset_heights = {
            self.get_parameter('key_pos_1').value: self.get_parameter('height_pos_1').value,
            self.get_parameter('key_pos_2').value: self.get_parameter('height_pos_2').value,
            self.get_parameter('key_pos_3').value: self.get_parameter('height_pos_3').value,
            self.get_parameter('key_pos_4').value: self.get_parameter('height_pos_4').value,
        }

        # Motor giratorio
        self.key_rot_left = self.get_parameter(
            'key_rot_left').value
        self.key_rot_right = self.get_parameter(
            'key_rot_right').value
        self.rot_velocity = self.get_parameter(
            'rot_velocity').value
        self.rot_rate = self.get_parameter(
            'rot_rate').value

        self.key_servo_toggle = self.get_parameter(
            'key_servo_toggle').value
        self.servo_angle_horizontal = self.get_parameter(
            'servo_angle_horizontal').value
        self.servo_angle_vertical = self.get_parameter(
            'servo_angle_vertical').value

        # Ventosa
        self.key_suction = self.get_parameter(
            'key_suction').value

        # conjunto vacío (set) donde se almacenan las teclas pulsadas
        self.pressed_keys = set()

        self.listener = keyboard.Listener(
            on_press=self.on_press,
            on_release=self.on_release
        )
        self.listener.start()

        # #############################################################
        # ################ Publicadores / suscriptores ################
        # #############################################################

        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Actuador: trayectoria de posición para actuator_cont
        self.actuator_pub = self.create_publisher(
            JointTrajectory,
            '/actuator_cont/joint_trajectory',
            10
        )

        self.trajectory_msg = JointTrajectory()
        self.trajectory_msg.joint_names = ['elevator_joint']
        point = JointTrajectoryPoint()
        point.time_from_start = Duration(sec=0, nanosec=100_000_000)
        point.positions = [0.0]
        self.trajectory_msg.points = [point]

        # Motor giratorio: trayectoria de posición para motor_rot_cont
        self.rot_pub = self.create_publisher(
            JointTrajectory,
            '/motor_rot_cont/joint_trajectory',
            10
        )

        self.rot_trajectory_msg = JointTrajectory()
        self.rot_trajectory_msg.joint_names = ['motor_head_joint']
        rot_point = JointTrajectoryPoint()
        rot_point.time_from_start = Duration(sec=0, nanosec=100_000_000)
        rot_point.positions = [0.0]
        self.rot_trajectory_msg.points = [rot_point]

        # Ventosa: comando de activación para suction_controller
        self.suction_pub = self.create_publisher(
            Bool,
            '/suction_cmd',
            10
        )
        self.suction_state = False
        self.suction_state_pub = self.create_publisher(
            Bool,
            '/suction_state',
            10
        )

        # Estado del actuador
        self.actuator_input = 0.0
        self.elevator_target = 0.0
        self.elevator_initialized = False
        self.last_published_target = None

        # Estado del motor giratorio
        self.rot_input = 0.0
        self.rot_target = 0.0
        self.rot_initialized = False
        self.last_published_rot_target = None
        self.servo_is_vertical = False
        self.servo_prev = False

        # Estado de la ventosa
        self.suction_prev = False

        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )
        self.keyboard_timer = self.create_timer(
            0.05,
            self.keyboard_callback
        )
        self.actuator_timer = self.create_timer(
            1.0 / self.actuator_rate,
            self.actuator_timer_callback
        )
        self.rot_timer = self.create_timer(
            1.0 / self.rot_rate,
            self.rot_timer_callback
        )
        self.suction_timer = self.create_timer(
            1.0 / self.rot_rate,
            self.suction_timer_callback
        )

        enable_info = (
            f"Tecla habilitadora: {self.key_enable}\n"
            if self.require_enable_button else "Tecla habilitadora: desactivada\n"
        )
        self.get_logger().info(
            "Nodo de control por teclado iniciado.\n"
            f"{enable_info}"
            f"Movimiento: {self.key_forward}/{self.key_backward}/"
            f"{self.key_left}/{self.key_right}\n"
            f"Subir/Bajar ventosa: {self.key_actuator_up}/{self.key_actuator_down} | "
            f"Posiciones fijas: {list(self.preset_heights.keys())}\n"
            f"Girar ventosa: {self.key_rot_left}/{self.key_rot_right} | "
            f"Horizontal/Vertical: {self.key_servo_toggle}\n"
            f"Activar/Desactivar ventosa: {self.key_suction}"
        )

    def on_press(self, key):
        try:
            ch = key.char.lower()
            self.pressed_keys.add(SHIFT_DIGIT_MAP.get(ch, ch))
        except AttributeError:
            self.pressed_keys.add(str(key).replace('Key.', ''))

    def on_release(self, key):
        try:
            ch = key.char.lower()
            self.pressed_keys.discard(SHIFT_DIGIT_MAP.get(ch, ch))
        except AttributeError:
            self.pressed_keys.discard(str(key).replace('Key.', ''))

    def keyboard_callback(self):
        twist = Twist()

        # Comprobar tecla de habilitación
        if self.require_enable_button and self.key_enable not in self.pressed_keys:
            self.publisher.publish(twist)
            return

        # Movimiento lineal
        if self.key_forward in self.pressed_keys:
            twist.linear.x = self.scale_linear_x
        elif self.key_backward in self.pressed_keys:
            twist.linear.x = -self.scale_linear_x

        # Movimiento angular
        if self.key_left in self.pressed_keys:
            twist.angular.z = self.scale_angular_yaw
        elif self.key_right in self.pressed_keys:
            twist.angular.z = -self.scale_angular_yaw

        self.publisher.publish(twist)

    def joint_state_callback(self, msg: JointState):
        """Inicializa el objetivo del actuador en la posición actual."""
        if self.elevator_initialized:
            return
        if 'elevator_joint' in msg.name:
            idx = msg.name.index('elevator_joint')
            self.elevator_target = msg.position[idx]
            self.last_published_target = self.elevator_target
            self.elevator_initialized = True
            self.get_logger().info(
                f"Actuador inicializado en {self.elevator_target:.3f} m"
            )

    def actuator_timer_callback(self):
        """Publica el objetivo del actuador."""
        if not self.elevator_initialized:
            return

        # Comprobar tecla de habilitación
        if self.require_enable_button and self.key_enable not in self.pressed_keys:
            return

        dt = 1.0 / self.actuator_rate

        # Posiciones fijas del actuador (1, 2, 3, 4)
        preset_selected = False
        for key, target_h in self.preset_heights.items():
            if key in self.pressed_keys:
                self.elevator_target = max(
                    self.actuator_min,
                    min(self.actuator_max, float(target_h))
                )
                preset_selected = True
                break

        # Control manual continuo (R / F)
        if not preset_selected:
            self.actuator_input = 0.0

            if self.key_actuator_up in self.pressed_keys:
                self.actuator_input = 1.0
            elif self.key_actuator_down in self.pressed_keys:
                self.actuator_input = -1.0

            if self.actuator_input != 0.0:
                self.elevator_target += (
                    self.actuator_input * self.actuator_velocity * dt
                )
                self.elevator_target = max(
                    self.actuator_min,
                    min(self.actuator_max, self.elevator_target)
                )

        if (self.last_published_target is None or
                abs(self.elevator_target - self.last_published_target) > 1e-6):
            # Sello en cero: el JointTrajectoryController lo interpreta como
            # "empieza ahora". Así no depende de que el reloj del nodo (pared)
            # coincida con el del controlador (simulación / /clock).
            self.trajectory_msg.header.stamp = Time(sec=0, nanosec=0)
            self.trajectory_msg.points[0].positions = [self.elevator_target]
            self.actuator_pub.publish(self.trajectory_msg)
            self.last_published_target = self.elevator_target

    def rot_timer_callback(self):
        """Integra las teclas de giro y publica el objetivo del motor giratorio."""
        if not self.rot_initialized:
            self.rot_target = self.servo_angle_horizontal
            self.rot_initialized = True

        # Comprobar tecla de habilitación
        if self.require_enable_button and self.key_enable not in self.pressed_keys:
            return

        dt = 1.0 / self.rot_rate

        # Alternar servo entre horizontal y vertical al pulsar 'g'
        servo_pressed = self.key_servo_toggle in self.pressed_keys
        if servo_pressed and not self.servo_prev:
            self.servo_is_vertical = not self.servo_is_vertical
            self.rot_target = (
                self.servo_angle_vertical if self.servo_is_vertical
                else self.servo_angle_horizontal
            )
        self.servo_prev = servo_pressed

        # Control manual continuo (Q / E)
        self.rot_input = 0.0

        if self.key_rot_left in self.pressed_keys:
            self.rot_input = 1.0
        elif self.key_rot_right in self.pressed_keys:
            self.rot_input = -1.0

        if self.rot_input != 0.0:
            self.rot_target += self.rot_input * self.rot_velocity * dt

        if (self.last_published_rot_target is None or
                abs(self.rot_target - self.last_published_rot_target) > 1e-6):
            self.rot_trajectory_msg.header.stamp = Time(sec=0, nanosec=0)
            self.rot_trajectory_msg.points[0].positions = [self.rot_target]
            self.rot_pub.publish(self.rot_trajectory_msg)
            self.last_published_rot_target = self.rot_target

    def suction_timer_callback(self):
        """Alterna el estado de la ventosa al pulsar "v"."""

        # Comprobar tecla de habilitación
        if self.require_enable_button and self.key_enable not in self.pressed_keys:
            return

        suction_pressed = self.key_suction in self.pressed_keys

        # Detectar nueva pulsación
        if suction_pressed and not self.suction_prev:
            self.suction_state = not self.suction_state

            if self.suction_state:
                self.get_logger().info("Ventosa ACTIVADA")
            else:
                self.get_logger().info("Ventosa DESACTIVADA")

        # Publicar comando y estado
        cmd_msg = Bool()
        cmd_msg.data = self.suction_state
        self.suction_pub.publish(cmd_msg)

        state_msg = Bool()
        state_msg.data = self.suction_state
        self.suction_state_pub.publish(state_msg)

        self.suction_prev = suction_pressed


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.listener.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()