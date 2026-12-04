import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
import serial
# Bool permite leer el estado del e-stop; QoS recibe su último estado publicado.
from std_msgs.msg import Bool, String

class EmotionSender(Node):
    def __init__(self):
        super().__init__('emotion_sender')

        # Abrir puerto serial (ajusta el puerto a tu caso: COM3 en Windows, /dev/ttyUSB0 en Linux)
        self.ser = serial.Serial('/dev/head_ino', 115200, timeout=1)
        # Este estado evita sobrescribir la expresión mientras el e-stop está activo.
        self.estop_active = False

        # Suscripción al tópico con los ángulos como string
        self.subscription = self.create_subscription(
            String,
            'emotion',  # Tópico esperado
            self.send_emotion_callback,
            10
        )

        # TRANSIENT_LOCAL entrega el último estado si el nodo inicia después del broadcaster.
        estop_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        # Escucha el Bool publicado por el estop_broadcaster.
        self.estop_subscription = self.create_subscription(
            Bool,
            '/bender/estop_broadcaster/pressed',
            self.estop_callback,
            estop_qos
        )

    def send_emotion_callback(self, msg):
        # Mientras el e-stop esté presionado, conserva la expresión de parada.
        if self.estop_active:
            self.get_logger().info(
                'Emoción ignorada mientras la parada de emergencia está activa'
            )
            return

        try:
            # Agregar salto de línea al final para que Arduino/u otro dispositivo lo reciba bien
            data_str = msg.data.strip() + "\n"
            self.ser.write(data_str.encode('utf-8'))
            self.get_logger().info(f'📤 Enviando por Serial: {data_str.strip()}')
        except Exception as e:
            self.get_logger().error(f'❌ Error enviando por Serial: {e}')

    def estop_callback(self, msg):
        # Guarda el estado y envía la expresión especial al presionar el e-stop.
        was_active = self.estop_active
        self.estop_active = msg.data
        if not msg.data:
            # Al liberar una parada previamente activa, devuelve la cara al estado tranqui.
            if was_active:
                try:
                    self.ser.write("tranqui\n".encode('utf-8'))
                    self.get_logger().info('📤 Enviando por Serial: tranqui')
                except Exception as e:
                    self.get_logger().error(
                        f'❌ Error enviando tranqui por Serial: {e}')
            return

        try:
            self.ser.write("parada\n".encode('utf-8'))
            self.get_logger().info('📤 Enviando por Serial: parada')
        except Exception as e:
            self.get_logger().error(f'❌ Error enviando parada por Serial: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = EmotionSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
