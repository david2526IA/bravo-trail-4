"""Ejecuta un levantamiento guiado y evalúa objetivos enviados a Nav2."""

import argparse
import json
import math
import time
from collections.abc import Callable
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Quaternion, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import UInt32
from tf2_ros import Buffer, TransformException, TransformListener

from rover.config import cargar
from rover.escenarios import cargar_escenario
from rover.mapa import MapaOcupacion, comparar
from rover.modelo import normalizar
from rover.perfil import MOTOR_PREDETERMINADO, MOTORES, ROBOT
from rover.ros_sim import cuaternion

TOLERANCIA_GUIADA = 0.075
ANGULO_AVANCE = 0.4
VELOCIDAD_GUIADA = 0.28
GIRO_GUIADO = 1.0
PLAZO_ARRANQUE_S = 20.0
PLAZO_GUIADO_S = 45.0
PLAZO_OBJETIVO_S = 100.0
MUESTRA_NS = 200_000_000
PUBLICACION_WEB_S = 0.45
TOLERANCIA_YAW_REAL = 0.30


def yaw(q: Quaternion) -> float:
    """Extrae el ángulo de un cuaternión de giro plano."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def alinear_mapa(mapa: OccupancyGrid, verdad: np.ndarray, celda: float) -> np.ndarray:
    """Muestrea el mapa estimado en centros de celdas del escenario conocido."""
    origen = mapa.info.origin
    filas, columnas = np.indices(verdad.shape)
    x = (columnas + 0.5) * celda - origen.position.x
    y = (filas + 0.5) * celda - origen.position.y
    angulo = yaw(origen.orientation)
    coseno, seno = math.cos(angulo), math.sin(angulo)
    c = np.floor((x * coseno + y * seno) / mapa.info.resolution).astype(int)
    f = np.floor((-x * seno + y * coseno) / mapa.info.resolution).astype(int)
    dentro = (f >= 0) & (f < mapa.info.height) & (c >= 0) & (c < mapa.info.width)
    valores = np.asarray(mapa.data).reshape(mapa.info.height, mapa.info.width)
    alineado = np.full(verdad.shape, -1, dtype=np.int8)
    alineado[dentro] = valores[f[dentro], c[dentro]]
    return alineado


class Mision(Node):
    """Registra estado y usa la pose de SLAM para el levantamiento guiado."""

    def __init__(self, estado: Path | None, rejilla: np.ndarray, celda: float) -> None:
        """Conecta interfaces y prepara un registro cronológico."""
        super().__init__("mision", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.estado = estado
        self.rejilla = rejilla
        self.celda = celda
        self.proxima_publicacion = 0.0
        self.mapa: OccupancyGrid | None = None
        self.real: PoseStamped | None = None
        self.odom: Odometry | None = None
        self.contactos = 0
        self.tf = Buffer(cache_time=Duration(seconds=10), node=self)
        self.tf_listener = TransformListener(self.tf, self)
        mapa_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.recibir_mapa, mapa_qos)
        self.create_subscription(PoseStamped, "/sim/pose_real", self.recibir_real, 10)
        self.create_subscription(Odometry, "/odom", self.recibir_odom, 10)
        self.create_subscription(UInt32, "/sim/contactos", self.recibir_contactos, 10)
        self.cmd = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.traza: list[dict] = []
        self.resultados: list[dict] = []
        self.ultimo_registro = 0
        self.fase = "levantamiento"

    def recibir_mapa(self, mapa: OccupancyGrid) -> None:
        """Conserva el mapa SLAM más reciente."""
        self.mapa = mapa

    def recibir_real(self, real: PoseStamped) -> None:
        """Conserva la verdad de simulación para las métricas."""
        self.real = real

    def recibir_odom(self, odom: Odometry) -> None:
        """Conserva odometría para cuantificar la deriva."""
        self.odom = odom

    def recibir_contactos(self, contactos: UInt32) -> None:
        """Actualiza el contador independiente de contactos."""
        self.contactos = contactos.data

    def localizada(self) -> tuple[float, float, float] | None:
        """Lee la pose en el mapa usando exclusivamente la cadena TF de ROS."""
        try:
            tf = self.tf.lookup_transform("map", "base_link", Time()).transform
        except TransformException:
            return None
        return tf.translation.x, tf.translation.y, yaw(tf.rotation)

    def paso(self) -> None:
        """Procesa ROS y registra poses a 5 Hz de simulación."""
        rclpy.spin_once(self, timeout_sec=0.02)
        ahora = self.get_clock().now().nanoseconds
        if ahora - self.ultimo_registro < MUESTRA_NS or self.real is None or self.odom is None:
            return
        pose = self.localizada()
        if pose is None:
            return
        self.ultimo_registro = ahora
        real, odom = self.real.pose, self.odom.pose.pose
        self.traza.append(
            {
                "t_s": ahora / 1e9,
                "fase": self.fase,
                "real": [real.position.x, real.position.y, yaw(real.orientation)],
                "slam": list(pose),
                "odom": [odom.position.x, odom.position.y, yaw(odom.orientation)],
                "contactos": self.contactos,
            }
        )
        if self.estado is not None and time.monotonic() >= self.proxima_publicacion:
            self.escribir_estado()
            self.proxima_publicacion = time.monotonic() + PUBLICACION_WEB_S

    def escribir_estado(self) -> None:
        """Publica una captura atómica para el proceso que sirve la interfaz."""
        assert self.estado is not None
        salida = {"traza": self.traza, "fase": self.fase, "contactos": self.contactos, "resultados": self.resultados}
        if self.mapa is not None:
            salida["mapa"] = alinear_mapa(self.mapa, self.rejilla, self.celda).tolist()
        temporal = self.estado.with_suffix(".tmp")
        temporal.write_text(json.dumps(salida, separators=(",", ":"), allow_nan=False))
        temporal.replace(self.estado)

    def esperar(self, listo: Callable[[], bool], plazo: float, limite_sim: float | None = None) -> bool:
        """Espera una condición con cotas de reloj monotónico y de simulación."""
        inicio = self.get_clock().now().nanoseconds
        pared = time.monotonic() + plazo
        while rclpy.ok() and time.monotonic() < pared:
            if listo():
                return True
            if limite_sim is not None and (self.get_clock().now().nanoseconds - inicio) / 1e9 >= limite_sim:
                break
            self.paso()
        return listo()

    def ordenar(self, avance: float = 0.0, giro: float = 0.0) -> None:
        """Envía un mando fechado en tiempo ROS durante el levantamiento."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x, msg.twist.angular.z = avance, giro
        self.cmd.publish(msg)

    def levantar(self, puntos: list[list[float]]) -> None:
        """Recorre puntos de inspección prefijados usando la pose estimada."""
        for x, y in puntos:

            def llegado(x: float = x, y: float = y) -> bool:
                pose = self.localizada()
                if pose is None:
                    return False
                dx, dy = x - pose[0], y - pose[1]
                distancia = math.hypot(dx, dy)
                if distancia <= TOLERANCIA_GUIADA or self.contactos:
                    return True
                error = normalizar(math.atan2(dy, dx) - pose[2])
                avance = min(VELOCIDAD_GUIADA, distancia * 1.3) if abs(error) < ANGULO_AVANCE else 0.0
                giro = max(-GIRO_GUIADO, min(GIRO_GUIADO, 2.4 * error))
                self.ordenar(avance, giro)
                return False

            termino = self.esperar(llegado, PLAZO_GUIADO_S, PLAZO_GUIADO_S)
            self.ordenar()
            if not termino or self.contactos:
                raise RuntimeError(f"Levantamiento interrumpido en ({x}, {y}), contactos: {self.contactos}")
            self.get_logger().info(f"Levantamiento: ({x:.2f}, {y:.2f})")

    def navegar(self, objetivo: list[float], tolerancia: float) -> dict:
        """Evalúa un objetivo con el resultado de Nav2 y la verdad geométrica."""
        x, y, angulo = objetivo
        inicio = self.get_clock().now().nanoseconds
        contactos = self.contactos
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation = cuaternion(angulo)
        enviado = self.nav.send_goal_async(goal)
        if not self.esperar(enviado.done, 10.0):
            raise TimeoutError("Nav2 no confirmó la recepción del objetivo")
        manejador = enviado.result()
        if not manejador.accepted:
            raise RuntimeError("Nav2 rechazó el objetivo")
        pendiente = manejador.get_result_async()
        if not self.esperar(pendiente.done, PLAZO_OBJETIVO_S, PLAZO_OBJETIVO_S):
            cancelar = manejador.cancel_goal_async()
            self.esperar(cancelar.done, 5.0)
            self.esperar(pendiente.done, 5.0)
        estado = pendiente.result().status if pendiente.done() else GoalStatus.STATUS_UNKNOWN
        avance = self.real.pose
        error = math.hypot(avance.position.x - x, avance.position.y - y)
        error_yaw = abs(normalizar(yaw(avance.orientation) - angulo))
        contacto = self.contactos - contactos
        resultado = {
            "objetivo": objetivo,
            "estado_nav2": estado,
            "exito": estado == GoalStatus.STATUS_SUCCEEDED
            and error <= tolerancia
            and error_yaw <= TOLERANCIA_YAW_REAL
            and contacto == 0,
            "error_final_m": error,
            "error_yaw_rad": error_yaw,
            "contactos": contacto,
            "tiempo_sim_s": (self.get_clock().now().nanoseconds - inicio) / 1e9,
        }
        self.get_logger().info(json.dumps(resultado))
        return resultado


def apagar_pila(nodo: Node) -> None:
    """Finaliza los nodos gestionados antes de cerrar su contexto ROS."""
    cliente = nodo.create_client(ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
    try:
        if not cliente.wait_for_service(timeout_sec=2.0):
            nodo.get_logger().warning("El gestor de ciclo de vida no respondió durante el cierre")
            return
        solicitud = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
        futuro = cliente.call_async(solicitud)
        rclpy.spin_until_future_complete(nodo, futuro, timeout_sec=6.0)
        if not futuro.done() or not futuro.result().success:
            nodo.get_logger().warning("Quedaron nodos pendientes del cierre por señal")
    finally:
        nodo.destroy_client(cliente)


def main() -> None:
    """Ejecuta una misión y conserva mapa, trayectoria y métricas en JSON."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--escenario", choices=("taller", "pasillos"), default="taller")
    parser.add_argument("--robot", choices=(ROBOT,), default=ROBOT)
    parser.add_argument("--motor", choices=MOTORES, default=MOTOR_PREDETERMINADO)
    parser.add_argument("--salida", type=Path, required=True)
    parser.add_argument("--estado", type=Path, help="Fichero de estado actualizado durante la misión")
    parser.add_argument("--semilla", type=int, default=2, help="Semilla de la instancia del simulador")
    parser.add_argument("--apagar-pila", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    config = cargar()
    escena = cargar_escenario(args.escenario, config["mundo"])
    rclpy.init(args=[])
    if args.estado is not None:
        args.estado.parent.mkdir(parents=True, exist_ok=True)
    nodo = Mision(args.estado, escena.rejilla, config["mundo"]["celda"])
    error = None
    try:
        listo = nodo.esperar(
            lambda: nodo.mapa is not None
            and nodo.real is not None
            and nodo.localizada() is not None
            and nodo.nav.server_is_ready(),
            PLAZO_ARRANQUE_S,
        )
        if not listo:
            raise RuntimeError("Faltan mapa SLAM, TF o acción NavigateToPose")
        nodo.levantar(escena.levantamiento)
        for i, objetivo in enumerate(escena.objetivos, 1):
            nodo.fase = f"objetivo_{i}"
            nodo.resultados.append(nodo.navegar(objetivo, config["control"]["radio_exito"]))
    except (RuntimeError, TimeoutError) as fallo:
        error = str(fallo)
    finally:
        nodo.ordenar()
        salida = {
            "escenario": args.escenario,
            "semilla": args.semilla,
            "robot": args.robot,
            "motor": args.motor,
            "resultados": nodo.resultados,
            "contactos": nodo.contactos,
            "error": error,
            "traza": nodo.traza,
        }
        if nodo.mapa is not None:
            mapa = alinear_mapa(nodo.mapa, escena.rejilla, config["mundo"]["celda"])
            adaptado = MapaOcupacion(mapa.shape, config["mundo"]["celda"], config["mapa"])
            adaptado.logodds[mapa >= 65] = 1
            adaptado.logodds[mapa == 0] = -1
            salida["metricas_mapa"] = comparar(adaptado, escena.rejilla, config["mapa"]["tolerancia"])
            salida["mapa"] = mapa.tolist()
        args.salida.parent.mkdir(parents=True, exist_ok=True)
        args.salida.write_text(json.dumps(salida, separators=(",", ":"), allow_nan=False) + "\n")
        if args.apagar_pila and rclpy.ok():
            apagar_pila(nodo)
        nodo.destroy_node()
        rclpy.try_shutdown()
    if error or not all(r["exito"] for r in nodo.resultados):
        raise SystemExit(error or "Algún objetivo quedó fuera del criterio de aceptación")


if __name__ == "__main__":
    main()
