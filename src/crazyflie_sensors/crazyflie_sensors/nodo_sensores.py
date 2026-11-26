import sys
import select
import termios
import tty
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import UInt16MultiArray, Float32MultiArray, Int8, String, Bool
from std_srvs.srv import Trigger


SERVICIO_TAKEOFF = "/flight_control_node/takeoff"
SERVICIO_LAND = "/flight_control_node/land"

class NodoMaestro(Node):

    def __init__(self):
        super().__init__("nodo_maestro")

        self.create_subscription(
            UInt16MultiArray, "/crazyflie/sensores_raw",
            self.sensores_callback, 10)

        self.pub_sensores = self.create_publisher(
            Float32MultiArray, "/crazyflie/sensores", 10)
        self.pub_estado = self.create_publisher(
            Int8, "/crazyflie/estado_mision", 10)
        self.pub_orden = self.create_publisher(
            String, "/crazyflie/orden_nodos", 10)

        self.create_subscription(
            Bool, "/crazyflie/mapa_listo", self.mapa_callback, 10)
        self.create_subscription(
            Bool, "/crazyflie/mision_completada", self.mision_callback, 10)

        self.takeoff_client = self.create_client(Trigger, SERVICIO_TAKEOFF)
        self.land_client = self.create_client(Trigger, SERVICIO_LAND)

        self.volando = False
        self.aterrizando = False
        self.despegue_pendiente = False

        self.exploracion_activa = False
        self.mapa_generado = False
        self.planificacion_activa = False

        self.ultimo_log_sensores = 0.0
        self.num_mensajes_sensores = 0

        self.get_logger().info("Nodo maestro iniciado")

    def sensores_callback(self, msg):

        if len(msg.data) < 5:
            self.get_logger().warning(
                f"Mensaje de sensores incompleto: {len(msg.data)} valores"
            )
            return

        salida = Float32MultiArray()

        # Orden: frente, atras, izquierda, derecha, arriba.
        # Las lecturas cero se consideran ausencia de medida valida.
        salida.data = [
            float(v) if v > 0 else 9900.0
            for v in msg.data[:5]
        ]

        self.pub_sensores.publish(salida)

        self.num_mensajes_sensores += 1

        # Evitamos saturar la terminal: mostramos una lectura por segundo.
        ahora = time.monotonic()

        if ahora - self.ultimo_log_sensores >= 1.0:
            self.ultimo_log_sensores = ahora

            self.get_logger().info(
                f"RX sensores_raw: {list(msg.data[:5])} mm | "
                f"TX sensores: {salida.data} mm | "
                f"Mensajes recibidos: {self.num_mensajes_sensores}"
            )

    def despegar(self):
        if self.volando or self.despegue_pendiente:
            self.get_logger().warning("El dron ya esta volando o despegando")
            return

        if not self.takeoff_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("Servicio de despegue no disponible")
            return

        self.despegue_pendiente = True
        future = self.takeoff_client.call_async(Trigger.Request())
        future.add_done_callback(self.takeoff_resultado)

        self.get_logger().info("Solicitando despegue...")

    def takeoff_resultado(self, future):
        self.despegue_pendiente = False

        try:
            respuesta = future.result()

        except Exception as e:
            self.get_logger().error(f"Error en despegue: {e}")
            return

        if not respuesta.success:
            self.get_logger().error(
                f"Despegue rechazado por P1: {respuesta.message}"
            )
            return

        self.volando = True
        self.exploracion_activa = False
        self.mapa_generado = False
        self.planificacion_activa = False

        self.get_logger().info(
            f"P1 ha aceptado la solicitud de despegue: {respuesta.message}"
        )

        self.get_logger().info(
            "Pulsa E cuando quieras iniciar la exploracion."
        )

    def iniciar_exploracion(self):

        if not self.volando:
            self.get_logger().warning(
                "No se puede explorar: el dron no esta en vuelo."
            )
            return

        if self.exploracion_activa:
            self.get_logger().warning(
                "La exploracion ya esta activa."
            )
            return

        self.mapa_generado = False
        self.planificacion_activa = False

        self.mandar_orden("INICIAR_SLAM")
        self.cambiar_estado_exploracion(1)

        self.exploracion_activa = True

        self.get_logger().info(
            "EXPLORACION ACTIVADA: P2 ha enviado las ordenes a P3 y SLAM."
        )


    def detener_exploracion(self):

        self.cambiar_estado_exploracion(0)
        self.mandar_orden("DETENER_SLAM")

        self.exploracion_activa = False

        self.get_logger().warning(
            "EXPLORACION DETENIDA. El dron permanece en vuelo."
        )

    def detener_todos(self):

        self.detener_exploracion()
        self.mandar_orden("DETENER_PLANIFICACION")

        self.planificacion_activa = False

    def aterrizar(self):

        if self.aterrizando:
            self.get_logger().warning(
                "El aterrizaje ya esta en curso."
            )
            return

        self.detener_todos()

        if not self.volando:
            self.get_logger().warning(
                "No se solicita aterrizaje: el dron no figura en vuelo."
            )
            return

        if not self.land_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(
                f"Servicio de aterrizaje no disponible: {SERVICIO_LAND}"
            )
            return

        self.aterrizando = True

        future = self.land_client.call_async(Trigger.Request())
        future.add_done_callback(self.land_resultado)

        self.get_logger().info(
            "Solicitud de aterrizaje enviada a P1."
        )

    def land_resultado(self, future):
        try:
            respuesta = future.result()
        except Exception as e:
            self.get_logger().error(f"Error en aterrizaje: {e}")
            self.aterrizando = False
            return

        if respuesta.success:
            self.get_logger().info("Aterrizaje ordenado por P1")
            self.volando = False
            self.exploracion_activa = False
        else:
            self.get_logger().error(
                f"Aterrizaje rechazado: {respuesta.message}")

        self.aterrizando = False

    def mapa_callback(self, msg):
        if not msg.data or not self.volando or self.mapa_generado:
            return

        self.mapa_generado = True
        self.get_logger().info("Mapa recibido: iniciando planificacion")

        self.cambiar_estado_exploracion(0)
        self.mandar_orden("DETENER_SLAM")
        self.mandar_orden("INICIAR_PLANIFICACION")
        self.planificacion_activa = True

    def mision_callback(self, msg):
        if msg.data and self.planificacion_activa:
            self.get_logger().info("Mision completada")
            self.aterrizar()

    def parada_por_teclado(self):
        self.detener_exploracion()


    def emergencia(self):
        self.get_logger().warning(
            "PARADA SOLICITADA: detener exploracion y aterrizar."
        )
        self.aterrizar()
    def mandar_orden(self, orden):

        msg = String()
        msg.data = orden
        self.pub_orden.publish(msg)

        self.get_logger().info(
            f"TX /crazyflie/orden_nodos: {orden}"
        )


    def cambiar_estado_exploracion(self, estado):

        msg = Int8()
        msg.data = estado
        self.pub_estado.publish(msg)

        self.get_logger().info(
            f"TX /crazyflie/estado_mision: {estado}"
        )

def leer_tecla(timeout=0.05):

    disponibles, _, _ = select.select(
        [sys.stdin], [], [], timeout
    )

    if disponibles:
        return sys.stdin.read(1)

    return ""


def main(args=None):

    rclpy.init(args=args)
    nodo = NodoMaestro()

    settings = None
    fd = None

    menu = """
========== NODO MAESTRO ==========

ESPACIO : Despegar
E       : Iniciar exploracion
0       : Detener exploracion
L       : Aterrizar
Q       : Parada y aterrizaje controlado
CTRL+C  : Cierre controlado

==================================
"""

    try:

        # Comprobamos que el proceso tiene un terminal real.
        es_terminal = sys.stdin.isatty()

        nodo.get_logger().info(
            f"DIAGNOSTICO TECLADO: stdin.isatty() = {es_terminal}"
        )

        if not es_terminal:

            nodo.get_logger().error(
                "ERROR: P2 no tiene entrada de teclado interactiva."
            )

            nodo.get_logger().error(
                "Ejecuta P2 directamente con ros2 run en una terminal."
            )

            return

        fd = sys.stdin.fileno()

        # Guardamos la configuracion original del terminal.
        settings = termios.tcgetattr(fd)

        # Activamos cbreak una sola vez.
        tty.setcbreak(fd)

        print(menu, flush=True)

        nodo.get_logger().info(
            "TECLADO ACTIVO. Esperando pulsaciones..."
        )

        while rclpy.ok():

            tecla = leer_tecla(0.05)

            if tecla:

                # Registramos todas las teclas recibidas.
                nodo.get_logger().info(
                    f"TECLA RECIBIDA: {repr(tecla)}"
                )

                tecla = tecla.lower()

                if tecla == " ":

                    nodo.get_logger().info(
                        "ACCION: DESPEGAR"
                    )

                    nodo.despegar()

                elif tecla == "e":

                    nodo.get_logger().info(
                        "ACCION: INICIAR EXPLORACION"
                    )

                    nodo.iniciar_exploracion()

                elif tecla == "0":

                    nodo.get_logger().info(
                        "ACCION: DETENER EXPLORACION"
                    )

                    nodo.parada_por_teclado()

                elif tecla == "l":

                    nodo.get_logger().info(
                        "ACCION: ATERRIZAR"
                    )

                    nodo.aterrizar()

                elif tecla == "q":

                    nodo.get_logger().warning(
                        "ACCION: PARADA CONTROLADA"
                    )

                    nodo.emergencia()

                else:

                    nodo.get_logger().warning(
                        f"Tecla sin asignar: {repr(tecla)}"
                    )

            # Procesamos callbacks y respuestas de servicios.
            rclpy.spin_once(
                nodo,
                timeout_sec=0.01
            )

    except KeyboardInterrupt:

        nodo.get_logger().warning(
            "CTRL+C: solicitando parada y aterrizaje controlado."
        )

        nodo.emergencia()

        # Esperamos a que P1 responda, con un limite de tiempo.
        limite = time.monotonic() + 4.0

        while (
            rclpy.ok()
            and nodo.aterrizando
            and time.monotonic() < limite
        ):
            rclpy.spin_once(
                nodo,
                timeout_sec=0.05
            )

        if nodo.aterrizando:
            nodo.get_logger().error(
                "No se ha recibido respuesta de aterrizaje antes del limite."
            )

    finally:

        # Restauramos el terminal aunque haya ocurrido un error.
        if settings is not None and fd is not None:

            termios.tcsetattr(
                fd,
                termios.TCSADRAIN,
                settings
            )

        nodo.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()