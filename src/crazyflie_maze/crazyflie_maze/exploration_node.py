import math
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import Int8, Float32MultiArray
from geometry_msgs.msg import PoseStamped, Twist


class ExplorationNode(Node):

    def __init__(self):
        super().__init__("exploration_node")

        # Parametros en milimetros y metros
        self.DISTANCIA_PARED_FRONTAL = 480.0     # Detecta pared frontal a 48 cm
        self.DISTANCIA_EMERGENCIA_ESQUINA = 280.0  # Freno de seguridad al rebasar esquina
        self.DISTANCIA_OBJETIVO_DERECHA = 340.0  # 34 cm al centro (~28 cm libres desde helices)
        self.RANGO_PARED_DERECHA = 650.0         # > 65 cm se considera abertura a la derecha

        self.DISTANCIA_AVANCE_ESQUINA = 0.30     # 30 cm de avance antes de girar a la derecha
        self.TIEMPO_CIEGO_TRAS_GIRO_DER = 1.5    # s ignorando sensor derecho tras girar a la derecha

        self.VELOCIDAD_AVANCE = 0.18             # m/s
        self.VELOCIDAD_LATERAL_MAX = 0.10        # m/s
        self.KP_LATERAL = 0.55                   # Ganancia proporcional lateral
        self.KD_LATERAL = 0.35                   # Amortiguamiento lateral
        self.VELOCIDAD_GIRO = 0.45               # rad/s (~26 deg/s)
        self.TOLERANCIA_GIRO = 3.0               # grados
        self.TIEMPO_FRENADO = 0.8                # s para matar inercia antes de girar

        self.activo = False
        # Estados: BUSCANDO_PARED, SIGUIENDO_PARED, AVANZANDO_ESQUINA, FRENANDO, GIRANDO
        self.estado = "BUSCANDO_PARED"
        self.tipo_giro = "IZQUIERDA"

        self.dist_frente = None
        self.dist_derecha = None
        self.dist_izquierda = None

        self.pos_x = None
        self.pos_y = None
        self.yaw_actual = None
        self.yaw_objetivo = None

        # Control de esquina derecha y periodo ciego
        self.esquina_x = 0.0
        self.esquina_y = 0.0
        self.tiempo_inicio_esquina = 0.0
        self.tiempo_inicio_frenado = 0.0
        self.fin_tiempo_ciego = 0.0

        self.lecturas_pared_derecha = 0
        self.lecturas_apertura_derecha = 0

        # Memoria para derivada lateral
        self.prev_error_lateral_m = None
        self.prev_tiempo_lateral = None

        self.ultimo_sensor = 0.0
        self.ultima_pose = 0.0

        self.create_subscription(
            Int8, "/crazyflie/estado_mision",
            self.mision_callback, 10)

        self.create_subscription(
            Float32MultiArray, "/crazyflie/sensores",
            self.sensores_callback, 10)

        self.create_subscription(
            PoseStamped, "/crazyflie/pose",
            self.pose_callback, 10)

        self.pub_velocidad = self.create_publisher(
            Twist, "/crazyflie/cmd_vel", 10)

        self.timer = self.create_timer(0.1, self.logica_exploracion)

        self.get_logger().info("Nodo de exploracion de laberinto (mano derecha) iniciado")

    def mision_callback(self, msg):
        if msg.data == 1:
            if not self.activo:
                self.activo = True
                self.estado = "BUSCANDO_PARED"
                self.lecturas_pared_derecha = 0
                self.lecturas_apertura_derecha = 0
                self.fin_tiempo_ciego = 0.0
                self.prev_error_lateral_m = None
                self.prev_tiempo_lateral = None
                self.yaw_objetivo = self.yaw_actual
                self.get_logger().info("Exploracion activada -> BUSCANDO_PARED")

        elif msg.data == 0:
            self.activo = False
            self.estado = "BUSCANDO_PARED"
            self.prev_error_lateral_m = None
            self.publicar_velocidad(0.0, 0.0, 0.0)
            self.get_logger().info("Exploracion detenida")

    def sensores_callback(self, msg):
        if len(msg.data) < 5:
            return

        # Orden: frente, atras, izquierda, derecha, arriba (en mm).
        valores = [
            float(v) if math.isfinite(v) and v > 0 else 9900.0
            for v in msg.data[:5]
        ]

        self.dist_frente = valores[0]
        self.dist_izquierda = valores[2]
        self.dist_derecha = valores[3]
        self.ultimo_sensor = time.monotonic()

    def pose_callback(self, msg):
        self.pos_x = msg.pose.position.x
        self.pos_y = msg.pose.position.y

        q = msg.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

        self.yaw_actual = math.degrees(
            math.atan2(siny_cosp, cosy_cosp))

        self.ultima_pose = time.monotonic()

    def publicar_velocidad(self, vx, vy, velocidad_angular):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(velocidad_angular)
        self.pub_velocidad.publish(msg)

    def normalizar_angulo(self, angulo):
        return (angulo + 180.0) % 360.0 - 180.0

    def diferencia_angulos(self, objetivo, actual):
        return self.normalizar_angulo(objetivo - actual)

    def preparar_giro(self, grados, tipo_giro):
        """Frena primero para eliminar la inercia y programa el giro."""
        self.tipo_giro = tipo_giro
        self.yaw_objetivo = self.normalizar_angulo(
            self.yaw_actual + grados)
        self.tiempo_inicio_frenado = time.monotonic()
        self.prev_error_lateral_m = None
        self.prev_tiempo_lateral = None
        self.estado = "FRENANDO"
        self.publicar_velocidad(0.0, 0.0, 0.0)
        self.get_logger().info(
            f"FRENANDO ({tipo_giro}) | yaw={self.yaw_actual:.1f}° -> objetivo={self.yaw_objetivo:.1f}°"
        )

    def calcular_correccion_rumbo(self):
        """Mantiene el dron paralelo a la direccion actual corrigiendo desviaciones de yaw."""
        if self.yaw_objetivo is None or self.yaw_actual is None:
            return 0.0
        error_yaw = self.diferencia_angulos(self.yaw_objetivo, self.yaw_actual)
        return max(-0.25, min(0.25, math.radians(error_yaw) * 0.8))

    def logica_exploracion(self):
        if not self.activo:
            return

        ahora = time.monotonic()

        if (self.dist_frente is None or
                self.dist_derecha is None or
                self.dist_izquierda is None or
                self.yaw_actual is None or
                self.pos_x is None or
                ahora - self.ultimo_sensor > 0.5 or
                ahora - self.ultima_pose > 0.5):

            self.publicar_velocidad(0.0, 0.0, 0.0)
            return

        if self.yaw_objetivo is None:
            self.yaw_objetivo = self.yaw_actual

        # ------------------------------------------------------------
        # 1. BUSCANDO_PARED: Avanza recto sin girar a la derecha hasta
        #    encontrar una pared fisica a la derecha o una frontal.
        # ------------------------------------------------------------
        if self.estado == "BUSCANDO_PARED":
            vel_ang_rumbo = self.calcular_correccion_rumbo()

            if self.dist_frente <= self.DISTANCIA_PARED_FRONTAL:
                self.get_logger().info(
                    f"Pared frontal a {self.dist_frente:.0f} mm -> giro 90° izquierda"
                )
                self.preparar_giro(90.0, "IZQUIERDA")
                return

            # Ignorar sensor derecho durante el periodo ciego tras girar a la derecha
            if ahora >= self.fin_tiempo_ciego:
                if self.dist_derecha < self.RANGO_PARED_DERECHA:
                    self.lecturas_pared_derecha += 1
                    if self.lecturas_pared_derecha >= 2:
                        self.lecturas_pared_derecha = 0
                        self.lecturas_apertura_derecha = 0
                        self.prev_error_lateral_m = None
                        self.estado = "SIGUIENDO_PARED"
                        self.get_logger().info(
                            f"Pared derecha detectada ({self.dist_derecha:.0f} mm) -> SIGUIENDO_PARED"
                        )
                else:
                    self.lecturas_pared_derecha = 0

            self.publicar_velocidad(self.VELOCIDAD_AVANCE, 0.0, vel_ang_rumbo)

        # ------------------------------------------------------------
        # 2. SIGUIENDO_PARED: Mantiene 34 cm a la derecha; si desaparece
        #    la pared derecha, inicia avance de 30 cm para girar a derecha.
        # ------------------------------------------------------------
        elif self.estado == "SIGUIENDO_PARED":
            vel_ang_rumbo = self.calcular_correccion_rumbo()

            if self.dist_frente <= self.DISTANCIA_PARED_FRONTAL:
                self.get_logger().info(
                    f"Pared frontal a {self.dist_frente:.0f} mm -> giro 90° izquierda"
                )
                self.preparar_giro(90.0, "IZQUIERDA")
                return

            # Comprobar si hubo un incremento brusco en la distancia derecha
            if self.dist_derecha >= self.RANGO_PARED_DERECHA:
                self.lecturas_apertura_derecha += 1
                self.prev_error_lateral_m = None

                # 3 lecturas seguidas (0.3 s) confirman abertura real y filtran picos
                if self.lecturas_apertura_derecha >= 3:
                    self.lecturas_apertura_derecha = 0
                    self.esquina_x = self.pos_x
                    self.esquina_y = self.pos_y
                    self.tiempo_inicio_esquina = ahora
                    self.estado = "AVANZANDO_ESQUINA"
                    self.get_logger().info(
                        "Abertura derecha confirmada -> avanzando 30 cm para rebasar esquina"
                    )
                    self.publicar_velocidad(self.VELOCIDAD_AVANCE, 0.0, vel_ang_rumbo)
                    return

                self.publicar_velocidad(self.VELOCIDAD_AVANCE, 0.0, vel_ang_rumbo)
            else:
                self.lecturas_apertura_derecha = 0

                # Control PD lateral para mantener 340 mm
                error_m = (self.dist_derecha - self.DISTANCIA_OBJETIVO_DERECHA) / 1000.0
                d_error_dt = 0.0
                if (self.prev_error_lateral_m is not None and
                        self.prev_tiempo_lateral is not None):
                    dt = ahora - self.prev_tiempo_lateral
                    if 0.02 <= dt <= 0.5:
                        d_error_dt = (error_m - self.prev_error_lateral_m) / dt

                self.prev_error_lateral_m = error_m
                self.prev_tiempo_lateral = ahora

                vy = -(self.KP_LATERAL * error_m + self.KD_LATERAL * d_error_dt)
                vy = max(-self.VELOCIDAD_LATERAL_MAX, min(self.VELOCIDAD_LATERAL_MAX, vy))

                self.publicar_velocidad(self.VELOCIDAD_AVANCE, vy, vel_ang_rumbo)

        # ------------------------------------------------------------
        # 3. AVANZANDO_ESQUINA: Recorre 30 cm recto tras perder la pared
        #    derecha antes de frenar y girar 90 grados a la derecha.
        # ------------------------------------------------------------
        elif self.estado == "AVANZANDO_ESQUINA":
            vel_ang_rumbo = self.calcular_correccion_rumbo()

            # Proteccion anticolision si aparece un obstaculo muy cerca delante
            if self.dist_frente <= self.DISTANCIA_EMERGENCIA_ESQUINA:
                self.get_logger().warning(
                    f"Obstaculo cercano ({self.dist_frente:.0f} mm) al rebasar esquina -> giro izquierda"
                )
                self.preparar_giro(90.0, "IZQUIERDA")
                return

            distancia_recorrida = math.hypot(
                self.pos_x - self.esquina_x,
                self.pos_y - self.esquina_y
            )
            tiempo_en_esquina = ahora - self.tiempo_inicio_esquina

            if (distancia_recorrida >= self.DISTANCIA_AVANCE_ESQUINA or
                    tiempo_en_esquina >= 2.2):
                self.get_logger().info(
                    f"Esquina rebasada ({distancia_recorrida * 100:.0f} cm) -> giro 90° derecha"
                )
                self.preparar_giro(-90.0, "DERECHA")
            else:
                self.publicar_velocidad(self.VELOCIDAD_AVANCE, 0.0, vel_ang_rumbo)

        # ------------------------------------------------------------
        # 4. FRENANDO: Clava posicion antes de girar.
        # ------------------------------------------------------------
        elif self.estado == "FRENANDO":
            self.publicar_velocidad(0.0, 0.0, 0.0)
            if ahora - self.tiempo_inicio_frenado >= self.TIEMPO_FRENADO:
                self.estado = "GIRANDO"
                self.get_logger().info(f"Iniciando giro ({self.tipo_giro})...")

        # ------------------------------------------------------------
        # 5. GIRANDO: Rota 90 grados en el sitio.
        # ------------------------------------------------------------
        elif self.estado == "GIRANDO":
            error = self.diferencia_angulos(
                self.yaw_objetivo, self.yaw_actual)

            if abs(error) <= self.TOLERANCIA_GIRO:
                self.publicar_velocidad(0.0, 0.0, 0.0)
                self.lecturas_pared_derecha = 0
                self.lecturas_apertura_derecha = 0

                if self.tipo_giro == "DERECHA":
                    self.fin_tiempo_ciego = ahora + self.TIEMPO_CIEGO_TRAS_GIRO_DER
                    self.estado = "BUSCANDO_PARED"
                    self.get_logger().info(
                        f"Giro derecha completado -> avanzando a ciegas {self.TIEMPO_CIEGO_TRAS_GIRO_DER}s hasta detectar nueva pared"
                    )
                else:
                    self.fin_tiempo_ciego = ahora
                    self.estado = "BUSCANDO_PARED"
                    self.get_logger().info(
                        "Giro izquierda completado -> BUSCANDO_PARED"
                    )
            else:
                vel_ang = max(0.20, min(self.VELOCIDAD_GIRO, abs(math.radians(error)) * 1.2))
                if error < 0:
                    vel_ang = -vel_ang

                self.publicar_velocidad(0.0, 0.0, vel_ang)

    def destroy_node(self):
        self.publicar_velocidad(0.0, 0.0, 0.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    nodo = ExplorationNode()

    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.publicar_velocidad(0.0, 0.0, 0.0)
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()