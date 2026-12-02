"""Simula un rover diferencial como fuente de sensores ROS 2 Jazzy."""

import math

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, Quaternion, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import UInt32
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from rover.config import cargar
from rover.fisica import Planta
from rover.modelo import Odometria, avanzar
from rover.perfil import MOTOR_PREDETERMINADO, MOTORES, RGBD, ROBOT

BASE = "base_link"
LASER = "laser"
INICIO = (1.0, 1.0, 0.0)
PASO_NS = 50_000_000
HZ_LIDAR = 10
MIN_LIDAR = 0.05
CADUCIDAD_NS = 500_000_000
COV_XY = 0.0025
COV_YAW = 0.01
RGBD_HZ = 4
OPTICO = "rgbd_optical_frame"
IMU = "imu_link"
SEGUNDOS_PASO = PASO_NS / 1e9


def cuaternion(yaw: float) -> Quaternion:
    """Devuelve la orientación ROS para un giro plano."""
    return Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))


class RoverROS(Node):
    """Traduce consignas a movimiento y publica reloj, encoders integrados y LiDAR."""

    def __init__(self) -> None:
        """Inicializa el mundo con una semilla y arranca el reloj de simulación."""
        super().__init__("rover_sim")
        escenario = self.declare_parameter("escenario", "taller").value
        semilla = self.declare_parameter("semilla", 2).value
        factor = self.declare_parameter("factor_tiempo", 1.0).value
        robot = self.declare_parameter("robot", ROBOT).value
        motor = self.declare_parameter("motor", MOTOR_PREDETERMINADO).value
        rgbd = self.declare_parameter("rgbd", False).value
        if robot != ROBOT or motor not in MOTORES:
            raise ValueError("Modelo o motor de simulación incompatible con este repositorio")
        if rgbd and not RGBD:
            raise ValueError("Este rover carece de cámara RGB-D en simulación")
        if not math.isfinite(factor) or not 0.25 <= factor <= 5.0:
            raise ValueError("factor_tiempo debe estar entre 0,25 y 5")
        config = cargar()
        self.lidar = config["lidar"]
        pose = np.asarray(INICIO, dtype=float)
        self.planta = Planta(robot, escenario, semilla)
        c = self.planta.cotas
        self.cotas = {"radio_rueda": c["radio"], "via": c["via"], "pasos_encoder": c["cuentas_encoder"]}
        self.cuentas_previas = (0, 0)
        self.odom = Odometria(self.cotas["radio_rueda"], self.cotas["via"], self.cotas["pasos_encoder"], pose)
        self.reloj = self.create_publisher(Clock, "/clock", qos_profile_sensor_data)
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.verdad = self.create_publisher(PoseStamped, "/sim/pose_real", 10)
        self.choques = self.create_publisher(UInt32, "/sim/contactos", 10)
        self.create_subscription(TwistStamped, "/cmd_vel", self.recibir, 10)
        self.tf = TransformBroadcaster(self)
        self.tf_fija = StaticTransformBroadcaster(self)
        sensor = TransformStamped()
        sensor.header.frame_id, sensor.child_frame_id = BASE, LASER
        sensor.transform.translation.z = self.planta.cotas["altura_lidar"]
        sensor.transform.rotation.w = 1.0
        referencias = [sensor]
        self.pub_rgb = None
        self.pub_imu = self.create_publisher(Imu, "/imu/data_raw", qos_profile_sensor_data)
        imu = TransformStamped()
        imu.header.frame_id, imu.child_frame_id = BASE, IMU
        imu.transform.translation.z = self.planta.cotas["tapa"] - 0.025
        imu.transform.rotation.w = 1.0
        referencias.append(imu)
        if rgbd:
            self.pub_rgb = self.create_publisher(Image, "/camera/color/image_raw", qos_profile_sensor_data)
            self.pub_profundidad = self.create_publisher(Image, "/camera/depth/image_raw", qos_profile_sensor_data)
            self.pub_camara = self.create_publisher(CameraInfo, "/camera/depth/camera_info", qos_profile_sensor_data)
            c = self.planta.cotas
            eje = TransformStamped()
            eje.header.frame_id, eje.child_frame_id = BASE, OPTICO
            eje.transform.translation.x = c["avance_camara"]
            eje.transform.translation.z = c["altura_camara"]
            mitad = math.radians(c["inclinacion_camara_grados"]) / 2
            cp, sp = math.cos(mitad), math.sin(mitad)
            eje.transform.rotation = Quaternion(
                x=-0.5 * (cp + sp), y=0.5 * (cp + sp), z=0.5 * (sp - cp), w=0.5 * (cp - sp)
            )
            referencias.append(eje)
        self.tf_fija.sendTransform(referencias)
        self.ns = 1_000_000_000  # Evita la marca cero, reservada por TF para «último».
        self.ultimo_cmd = -CADUCIDAD_NS
        self.velocidad = (0.0, 0.0)
        self.contactos = 0
        self.en_contacto = False
        self.ticks = 0
        self.create_timer(PASO_NS / 1e9 / factor, self.actualizar)

    def recibir(self, msg: TwistStamped) -> None:
        """Acepta solo velocidades finitas dentro de la base diferencial."""
        avance, giro = msg.twist.linear.x, msg.twist.angular.z
        if math.isfinite(avance) and math.isfinite(giro):
            self.velocidad = (avance, giro)
            self.ultimo_cmd = self.ns

    def actualizar(self) -> None:
        """Integra un paso fijo y detiene el chasis al detectar contacto."""
        self.ns += PASO_NS
        self.ticks += 1
        sec, nanosec = divmod(self.ns, 1_000_000_000)
        stamp = Time(sec=sec, nanosec=nanosec)
        self.reloj.publish(Clock(clock=stamp))
        avance, giro = self.velocidad if self.ns - self.ultimo_cmd <= CADUCIDAD_NS else (0.0, 0.0)
        previa_odom = self.odom.pose.copy()
        real = PoseStamped()
        real.header.stamp, real.header.frame_id = stamp, "mundo_sim"
        self.planta.avanzar(avance, giro, SEGUNDOS_PASO)
        cuentas = self.planta.encoders()
        contacto = self.planta.muro_tocado
        posicion, cuat = self.planta.pose()
        orientacion = Quaternion(x=float(cuat[1]), y=float(cuat[2]), z=float(cuat[3]), w=float(cuat[0]))
        giro_imu, aceleracion = self.planta.imu()
        estimada = self.fusion(cuentas, giro_imu[2])
        self.publicar_imu(stamp, giro_imu, aceleracion)
        self.contactos += int(contacto and not self.en_contacto)
        self.en_contacto = contacto
        self.publicar_odom(stamp, estimada, previa_odom)
        real.pose.position.x, real.pose.position.y, real.pose.position.z = map(float, posicion)
        real.pose.orientation = orientacion
        self.verdad.publish(real)
        self.choques.publish(UInt32(data=self.contactos))
        if self.ticks % round(1e9 / PASO_NS / HZ_LIDAR) == 0:
            self.publicar_scan(stamp)
        if self.pub_rgb is not None and self.ticks % round(1 / SEGUNDOS_PASO / RGBD_HZ) == 0:
            self.publicar_rgbd(stamp)

    def fusion(self, cuentas: tuple[int, int], giro: float) -> np.ndarray:
        """Integra distancia del encoder y yaw de la IMU en el chasis con derrape lateral."""
        delta = np.subtract(cuentas, self.cuentas_previas)
        self.cuentas_previas = cuentas
        distancia = float(delta.mean()) * math.tau * self.odom.radio / self.odom.pasos
        diferencial = float(giro) * SEGUNDOS_PASO * self.odom.via / 2
        self.odom.pose = avanzar(self.odom.pose, distancia - diferencial, distancia + diferencial, self.odom.via)
        return self.odom.pose

    def publicar_imu(self, stamp: Time, giro: np.ndarray, aceleracion: np.ndarray) -> None:
        """Entrega medida inercial cruda, sin orientación estimada."""
        dato = Imu()
        dato.header.stamp, dato.header.frame_id = stamp, IMU
        dato.orientation_covariance[0] = -1.0
        dato.angular_velocity.x, dato.angular_velocity.y, dato.angular_velocity.z = map(float, giro)
        dato.linear_acceleration.x, dato.linear_acceleration.y, dato.linear_acceleration.z = map(float, aceleracion)
        self.pub_imu.publish(dato)

    def publicar_rgbd(self, stamp: Time) -> None:
        """Publica color RGB8 y profundidad óptica en metros, con intrínsecos pinhole."""
        rgb, profundidad = self.planta.rgbd()
        profundidad[(profundidad < 0.12) | (profundidad > 6.0)] = np.nan
        alto, ancho = profundidad.shape
        for publicador, matriz, formato, bpp in (
            (self.pub_rgb, rgb, "rgb8", 3),
            (self.pub_profundidad, profundidad.astype("<f4"), "32FC1", 4),
        ):
            imagen = Image()
            imagen.header.stamp, imagen.header.frame_id = stamp, OPTICO
            imagen.width, imagen.height, imagen.encoding = ancho, alto, formato
            imagen.step, imagen.data = ancho * bpp, matriz.tobytes()
            publicador.publish(imagen)
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = stamp, OPTICO
        info.width, info.height = ancho, alto
        f = alto / (2 * math.tan(math.radians(self.planta.cotas["campo_vertical_grados"]) / 2))
        cx, cy = (ancho - 1) / 2, (alto - 1) / 2
        info.distortion_model, info.d = "plumb_bob", [0.0] * 5
        info.k = [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.pub_camara.publish(info)

    def publicar_odom(self, stamp: Time, estimada: np.ndarray, anterior: np.ndarray) -> None:
        """Publica la misma odometría en el tópico y en la arista odom → base."""
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, "odom", BASE
        x, y, yaw = map(float, estimada)
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation = cuaternion(yaw)
        dx, dy, da = estimada - anterior
        odom.twist.twist.linear.x = float(dx * math.cos(yaw) + dy * math.sin(yaw)) / (PASO_NS / 1e9)
        odom.twist.twist.angular.z = math.atan2(math.sin(da), math.cos(da)) / (PASO_NS / 1e9)
        for covariance in (odom.pose.covariance, odom.twist.covariance):
            covariance[0], covariance[7], covariance[35] = COV_XY, COV_XY, COV_YAW
        self.pub_odom.publish(odom)
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = BASE
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)

    def publicar_scan(self, stamp: Time) -> None:
        """Publica una captura instantánea de 360°, con infinito para haces sin eco."""
        angulos = np.linspace(-np.pi, np.pi, self.lidar["haces"], endpoint=False)
        rangos = self.planta.scan(angulos, self.lidar["alcance"], self.lidar["ruido"])
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, LASER
        scan.angle_min, scan.angle_max = float(angulos[0]), float(angulos[-1])
        scan.angle_increment = float(angulos[1] - angulos[0])
        scan.scan_time = 1 / HZ_LIDAR
        scan.range_min, scan.range_max = MIN_LIDAR, self.lidar["alcance"]
        scan.ranges = np.where(rangos < scan.range_max, np.maximum(rangos, MIN_LIDAR), np.inf).tolist()
        self.scan.publish(scan)


def main() -> None:
    """Ejecuta el nodo hasta que ROS solicite la parada."""
    rclpy.init()
    nodo = RoverROS()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        nodo.planta.cerrar()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
