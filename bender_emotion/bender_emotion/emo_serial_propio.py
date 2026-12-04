import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
import serial
from std_msgs.msg import Bool, String


class EmotionSender(Node):
    def __init__(self):
        super().__init__('emotion_sender')

        # Permite elegir el puerto del Nano y el tópico Bool del e-stop al lanzar el nodo.
        self.declare_parameter('serial_port', '/dev/head_ino')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('estop_topic', '/bender/estop_broadcaster/pressed')
        self.serial_port = self.get_parameter('serial_port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.estop_topic = self.get_parameter('estop_topic').value
        self.estop_active = False
        self.get_logger().info(
            f'Parada de emergencia escuchando en {self.estop_topic}'
        )

        try:
            self.ser = serial.Serial(
                self.serial_port,
                self.baudrate,
                timeout=1
            )
        except serial.SerialException as exc:
            self.get_logger().fatal(
                f'No se pudo abrir el puerto serial {self.serial_port}: {exc}'
            )
            raise

        # El e-stop publica con TRANSIENT_LOCAL; así se recibe su último estado al iniciar tarde.
        estop_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        self.subscription = self.create_subscription(
            String,
            'emotion',
            self.send_emotion_callback,
            10
        )
        self.estop_subscription = self.create_subscription(
            Bool,
            self.estop_topic,
            self.estop_callback,
            estop_qos
        )
        self.get_logger().info(
            f'Conectado a {self.serial_port} a {self.baudrate} baudios; '
            f'escuchando /emotion y {self.estop_topic}'
        )

    def send_emotion_callback(self, msg):
        # La parada tiene prioridad y evita que una emoción sobrescriba el modo de emergencia.
        if self.estop_active:
            self.get_logger().debug(
                f'Emoción "{msg.data}" ignorada: parada de emergencia activa'
            )
            return

        command = msg.data.strip().lower()
        if not command:
            self.get_logger().warning('Se ignoró un comando de emoción vacío')
            return

        # Adapta estos nombres al parser del firmware: "tranqui" y "brillo <valor>".
        if command == 'tranquilo':
            command = 'tranqui'
        elif command == 'brillo':
            command = 'brillo 60'

        self.send_serial_command(command)

    def estop_callback(self, msg):
        # Al liberar el e-stop se eligió dejar la cabeza en off hasta la próxima emoción.
        if msg.data == self.estop_active:
            return

        self.estop_active = msg.data
        if self.estop_active:
            self.get_logger().warning(
                'Parada de emergencia activa; mostrando expresión de parada'
            )
            self.send_serial_command('parada')
        else:
            self.get_logger().info(
                'Parada de emergencia liberada; volviendo a expresión off'
            )
            self.send_serial_command('off')

    def send_serial_command(self, command):
        # El sketch procesa un comando por línea y espera el salto de línea final.
        try:
            self.ser.write((command + '\n').encode('utf-8'))
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(
                f'Error enviando "{command}" por {self.serial_port}: {exc}'
            )
            return

        self.get_logger().info(f'Enviado al Arduino: {command}')

    def destroy_node(self):
        # Libera el puerto para que otros procesos puedan usar el Nano.
        if self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = EmotionSender()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().info('Nodo de emociones detenido por el usuario.')
    finally:
        # Apaga ROS y, si el nodo llegó a crearse, cierra también su puerto serial.
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
