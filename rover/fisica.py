"""Construye y ejecuta el rover 3D con contacto, actuadores y sensores."""

import math
import os
import tomllib
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from rover.escenarios import RUTA as ESCENARIOS
from rover.modelo import ruedas

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402

RAIZ = Path(__file__).resolve().parents[1]
PERFILES = tomllib.loads((RAIZ / "config" / "robots3d.toml").read_text(encoding="utf-8"))
PISTAS = ("plano", "rampa", "resalto", "adherencia")
PASO = 0.002
INICIO = (1.0, 1.0, 0.0)
ANCHO_RGBD, ALTO_RGBD = 320, 192
GRUPO_ENTORNO = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)


def valor(valor_xml: object) -> str:
    """Convierte una propiedad escalar o vectorial a texto MJCF."""
    if isinstance(valor_xml, (tuple, list, np.ndarray)):
        return " ".join(valor(v) for v in valor_xml)
    if isinstance(valor_xml, (float, np.floating)):
        return f"{valor_xml:.9g}"
    return str(valor_xml)


def nodo(padre: ET.Element, tipo: str, **atributos: object) -> ET.Element:
    """Añade un elemento MJCF con unidades SI."""
    return ET.SubElement(padre, tipo, {clave: valor(v) for clave, v in atributos.items()})


def caja(padre: ET.Element, nombre: str, centro: tuple, mitad: tuple, color: tuple, **atributos: object) -> ET.Element:
    """Inserta una caja en coordenadas del cuerpo padre."""
    return nodo(padre, "geom", name=nombre, type="box", pos=centro, size=mitad, rgba=color, **atributos)


def mundo_xml(mundo: ET.Element, terreno: str, altura_resalto: float) -> None:
    """Genera una pista calibrada o replica las cajas de un escenario ROS."""
    interior = terreno not in PISTAS
    fondo = (0.32, 0.37, 0.38, 1)
    nodo(mundo, "light", pos=(1.8, -1.5, 3.2), dir=(-0.1, 0.4, -1), diffuse=(0.8, 0.8, 0.8))
    nodo(mundo, "light", pos=(4.5, 4, 3.4), dir=(-0.4, -0.5, -1), diffuse=(0.45, 0.46, 0.48))
    pista = 0.65 if terreno == "adherencia" else 0
    if pista:
        caja(mundo, "ground_entrada", (0.625, 1, -0.06), (0.625, 2, 0.06), fondo)
        caja(
            mundo,
            "ground_deslizante",
            (1.575, 1, -0.06),
            (pista / 2, 2, 0.06),
            (0.22, 0.28, 0.31, 1),
            friction=(0.10, 0.004, 0.00015),
            priority=1,
        )
        caja(mundo, "ground_salida", (3.15, 1, -0.06), (1.25, 2, 0.06), fondo)
    else:
        caja(
            mundo,
            "ground",
            (4 if interior else 2.2, 3 if interior else 1, -0.06),
            (4 if interior else 2.3, 3 if interior else 2, 0.06),
            fondo,
        )
    if interior:
        escenas = tomllib.loads(ESCENARIOS.read_text(encoding="utf-8"))
        muros = [(0, 0, 8, 0.05), (0, 5.95, 8, 0.05), (0, 0.05, 0.05, 5.9), (7.95, 0.05, 0.05, 5.9)]
        for i, (x, y, largo, ancho) in enumerate(muros + escenas[terreno]["obstaculos"]):
            alto = 1.2 if i < len(muros) else 0.76
            caja(
                mundo,
                f"obstaculo_{i}",
                (x + largo / 2, y + ancho / 2, alto / 2),
                (largo / 2, ancho / 2, alto / 2),
                (0.47, 0.46, 0.40, 1) if i < 4 else (0.24, 0.31, 0.32, 1),
            )
    elif terreno == "rampa":
        largo, pendiente, espesor = 0.70, math.radians(12), 0.045
        alto = largo * math.sin(pendiente)
        comienzo = 1.35
        cima = comienzo + largo * math.cos(pendiente)
        caja(
            mundo,
            "rampa",
            (
                comienzo + (cima - comienzo) / 2 + espesor * math.sin(pendiente),
                1,
                alto / 2 - espesor * math.cos(pendiente),
            ),
            (largo / 2, 0.59, espesor),
            (0.44, 0.43, 0.32, 1),
            euler=(0, -pendiente, 0),
        )
        caja(mundo, "meseta", (cima + 0.40, 1, alto / 2), (0.40, 0.59, alto / 2), (0.48, 0.45, 0.33, 1))
    elif terreno == "resalto" and altura_resalto:
        mitad = altura_resalto / 2
        caja(mundo, "resalto", (1.55, 1, mitad), (0.065, 0.57, mitad), (0.81, 0.55, 0.13, 1))


def base_xml(mundo: ET.Element, nombre: str, cotas: dict, xy: tuple) -> ET.Element:
    """Crea el casco, los puntos de medida y las referencias de cámara."""
    base = nodo(mundo, "body", name="base", pos=(xy[0], xy[1], 0.012), euler=(0, 0, xy[2]))
    nodo(base, "freejoint", name="libre")
    largo, ancho, abajo, tapa = (cotas[k] for k in ("chasis_largo", "chasis_ancho", "bajos", "tapa"))
    m = cotas["masa_chasis"]
    h = tapa - abajo
    nodo(
        base,
        "inertial",
        pos=(0, 0, abajo + h * 0.42),
        mass=m,
        diaginertia=(m * (ancho**2 + h**2) / 12, m * (largo**2 + h**2) / 12, m * (largo**2 + ancho**2) / 12),
    )
    color = (0.055, 0.42, 0.4, 1)
    caja(base, "casco", (0, 0, (abajo + tapa) / 2), (largo / 2, ancho / 2, h / 2), color, group=2)
    nodo(
        base,
        "geom",
        name="torreta",
        type="cylinder",
        pos=(0, 0, cotas["altura_lidar"]),
        size=(0.035, 0.008),
        rgba=(0.11, 0.12, 0.14, 1),
        contype=0,
        conaffinity=0,
        group=2,
    )
    nodo(base, "site", name="laser", pos=(0, 0, cotas["altura_lidar"]), rgba=(0, 0, 0, 0), size=0.005)
    nodo(base, "site", name="imu", pos=(0, 0, tapa - 0.025), rgba=(0, 0, 0, 0), size=0.005)
    avance, altura = cotas["avance_camara"], cotas["altura_camara"]
    caja(
        base,
        "modulo_rgbd",
        (avance - 0.013, 0, altura),
        (0.0125, 0.045, 0.0125),
        (0.085, 0.10, 0.12, 1),
        group=2,
        contype=0,
        conaffinity=0,
    )
    inclinacion = math.radians(cotas["inclinacion_camara_grados"])
    nodo(
        base,
        "camera",
        name="rgbd",
        pos=(avance, 0, altura),
        fovy=cotas["campo_vertical_grados"],
        xyaxes=(0, -1, 0, math.sin(inclinacion), 0, math.cos(inclinacion)),
    )
    return base


def tren_xml(
    base: ET.Element,
    motor: ET.Element,
    nombre: str,
    cotas: dict,
) -> None:
    """Añade ruedas con inercia, motor y suspensión de recorrido limitado."""
    radio, via = cotas["radio"], cotas["via"]
    ejes = (("delante", cotas["distancia_ejes"] / 2), ("detras", -cotas["distancia_ejes"] / 2))
    for eje, x in ejes:
        for lado, y in (("izq", via / 2), ("der", -via / 2)):
            clave = f"{eje}_{lado}"
            contenedor = base
            pos = (x, y, radio)
            signo = math.copysign(1, x)
            cuerda = signo * cotas["brazo"]
            a = cotas["recorrido_angular"]
            contenedor = nodo(base, "body", name=f"brazo_{clave}", pos=(x - cuerda, y, radio))
            nodo(
                contenedor,
                "joint",
                name=f"susp_{clave}",
                type="hinge",
                axis=(0, 1, 0),
                range=(-a, a),
                stiffness=cotas["rigidez"],
                damping=cotas["amortiguacion"],
                armature=0.00025,
                springref=0,
                limited="true",
            )
            sesgo = -math.copysign(0.026, y)
            caja(
                contenedor,
                f"soporte_{clave}",
                (cuerda / 2, sesgo, 0.008),
                (abs(cuerda) / 2 + 0.008, 0.01, 0.011),
                (0.58, 0.60, 0.61, 1),
                mass=0.06,
                group=2,
                contype=0,
                conaffinity=0,
            )
            nodo(
                contenedor,
                "geom",
                name=f"motor_{clave}",
                type="cylinder",
                pos=(cuerda, sesgo, 0),
                size=(0.0184, 0.0338),
                zaxis=(0, 1, 0),
                mass=0.18,
                group=2,
                contype=0,
                conaffinity=0,
                rgba=(0.28, 0.30, 0.32, 1),
            )
            pos = (cuerda, 0, 0)
            rueda = nodo(contenedor, "body", name=f"rueda_{clave}", pos=pos)
            nodo(rueda, "joint", name=f"giro_{clave}", type="hinge", axis=(0, 1, 0), damping=0.0015, armature=0.00020)
            nodo(
                rueda,
                "geom",
                name=f"banda_{clave}",
                type="cylinder",
                zaxis=(0, 1, 0),
                size=(radio, cotas["rueda_ancho"] / 2),
                mass=cotas["masa_rueda"],
                friction=(0.78, 0.006, 0.00015),
                group=2,
                rgba=(0.055, 0.065, 0.068, 1),
            )
            maximo, par = cotas["velocidad_rueda"], cotas["par_rueda"]
            nodo(
                motor,
                "velocity",
                name=clave,
                joint=f"giro_{clave}",
                kv=0.24,
                ctrlrange=(-maximo, maximo),
                forcerange=(-par, par),
            )


def construir(nombre: str, terreno: str, xy: tuple = INICIO, *, altura_resalto: float = 0.022) -> str:
    """Devuelve el MJCF autocontenido para el rover y escenario elegidos."""
    if not math.isfinite(altura_resalto) or not 0 <= altura_resalto <= 0.100:
        raise ValueError("La altura del resalto debe estar entre 0 y 100 mm")
    cotas = PERFILES[nombre]
    raiz = ET.Element("mujoco", model=f"{nombre}_{terreno}")
    nodo(raiz, "compiler", angle="radian", autolimits="true")
    nodo(raiz, "option", timestep=PASO, integrator="implicitfast", cone="elliptic", iterations=40)
    visual = nodo(raiz, "visual")
    nodo(visual, "global", offwidth=960, offheight=640)
    nodo(visual, "map", znear=0.002, zfar=9.0)
    mundo = nodo(raiz, "worldbody")
    mundo_xml(mundo, terreno, altura_resalto)
    tren_xml(base_xml(mundo, nombre, cotas, xy), nodo(raiz, "actuator"), nombre, cotas)
    sensores = nodo(raiz, "sensor")
    nodo(sensores, "gyro", name="giroscopio", site="imu")
    nodo(sensores, "accelerometer", name="acelerometro", site="imu")
    return ET.tostring(raiz, encoding="unicode")


class Planta:
    """Expone mandos de twist, contacto, encoder, IMU, LiDAR y cámara ideal."""

    def __init__(
        self, robot: str, escenario: str, semilla: int = 2, inicio: tuple = INICIO, *, altura_resalto: float = 0.022
    ) -> None:
        """Compila y deja asentar el rover con las ruedas frenadas."""
        self.robot = robot
        self.cotas = PERFILES[robot]
        self.xml = construir(robot, escenario, inicio, altura_resalto=altura_resalto)
        self.m = mujoco.MjModel.from_xml_string(self.xml)
        self.d = mujoco.MjData(self.m)
        self.rng = np.random.default_rng(semilla)
        self.direcciones = np.array([self.m.jnt_qposadr[j] for j in self.m.actuator_trnid[:, 0]], dtype=int)
        self.indice_suspension = [
            self.m.jnt_qposadr[j] for j in range(self.m.njnt) if self.m.joint(j).name.startswith("susp_")
        ]
        self.puertos_izq = np.array([self.m.actuator(i).name.endswith("izq") for i in range(self.m.nu)])
        self.base = self.m.body("base").id
        self.laser = self.m.site("laser").id
        self.casco = self.m.geom("casco").id
        self.obstaculos = {i for i in range(self.m.ngeom) if self.m.geom(i).name.startswith("obstaculo_")}
        self.neumaticos = {
            i: self.m.geom(i).name.removeprefix("banda_")
            for i in range(self.m.ngeom)
            if self.m.geom(i).name.startswith("banda_")
        }
        self.camara = None
        self.suelo_tocado = False
        self.muro_tocado = False
        self.solucion_giro = 0.0
        mujoco.mj_forward(self.m, self.d)
        self.avanzar(0, 0, 0.36)
        self.encoders_cero = self.d.qpos[self.direcciones].copy()

    def pose(self) -> tuple[np.ndarray, np.ndarray]:
        """Devuelve posición y cuaternión en orden WXYZ del cuerpo flotante."""
        return self.d.xpos[self.base].copy(), self.d.xquat[self.base].copy()

    def orientacion(self) -> tuple[float, float, float]:
        """Devuelve roll, pitch y yaw a partir del marco del casco."""
        m = self.d.xmat[self.base].reshape(3, 3)
        return (math.atan2(m[2, 1], m[2, 2]), math.asin(float(np.clip(-m[2, 0], -1, 1))), math.atan2(m[1, 0], m[0, 0]))

    def imu(self) -> tuple[np.ndarray, np.ndarray]:
        """Entrega giroscopio en rad/s y acelerómetro en m/s²."""
        return self.d.sensor("giroscopio").data.copy(), self.d.sensor("acelerometro").data.copy()

    def avanzar(self, avance: float, giro: float, dt: float) -> None:
        """Integra subpasos y acumula contactos de casco y paredes."""
        self.suelo_tocado = self.muro_tocado = False
        for _ in range(round(dt / PASO)):
            # El 4×4 compensa la resistencia al giro medida por el giroscopio.
            medido = self.d.sensor("giroscopio").data[2]
            error = giro - medido
            self.solucion_giro = float(np.clip(self.solucion_giro + error * PASO, -0.60, 0.60)) if giro else 0.0
            giro_motor = float(np.clip(giro + error * 0.75 + self.solucion_giro * 1.7, -2.7, 2.7))
            c = self.cotas
            izq, der = ruedas(avance, giro_motor, c["radio"], c["via"], c["velocidad_rueda"])
            self.d.ctrl[:] = np.where(self.puertos_izq, izq, der)
            mujoco.mj_step(self.m, self.d)
            for contacto in self.d.contact:
                a, b = contacto.geom
                if a in self.obstaculos or b in self.obstaculos:
                    self.muro_tocado = True
                if self.casco in (a, b):
                    self.suelo_tocado = True

    def encoders(self) -> tuple[int, int]:
        """Cuantiza el giro medio por lado a cuentas absolutas."""
        angulos = self.d.qpos[self.direcciones] - self.encoders_cero
        cuentas = angulos * self.cotas["cuentas_encoder"] / math.tau
        return round(float(cuentas[self.puertos_izq].mean())), round(float(cuentas[~self.puertos_izq].mean()))

    def scan(self, angulos: np.ndarray, alcance: float, ruido: float) -> np.ndarray:
        """Lanza rayos en el plano horizontal del LiDAR y excluye la carrocería."""
        yaw = self.orientacion()[2]
        origen = self.d.site_xpos[self.laser]
        impacto = np.empty(1, dtype=np.int32)
        distancias = np.full(len(angulos), np.inf)
        for i, angulo in enumerate(angulos + yaw):
            rayo = np.array([math.cos(angulo), math.sin(angulo), 0.0])
            distancia = mujoco.mj_ray(self.m, self.d, origen, rayo, GRUPO_ENTORNO, True, -1, impacto)
            if 0 < distancia < alcance:
                distancias[i] = distancia + self.rng.normal(0.0, ruido)
        return distancias

    def rgbd(self) -> tuple[np.ndarray, np.ndarray]:
        """Devuelve RGB y profundidad en metros del sensor ideal de Trail 4."""
        if self.camara is None:
            self.camara = mujoco.Renderer(self.m, height=ALTO_RGBD, width=ANCHO_RGBD)
        self.camara.update_scene(self.d, camera="rgbd")
        rgb = self.camara.render().copy()
        self.camara.enable_depth_rendering()
        try:
            profundidad = self.camara.render().astype(np.float32, copy=True)
        finally:
            self.camara.disable_depth_rendering()
        return rgb, profundidad

    def cerrar(self) -> None:
        """Libera el contexto OpenGL si se utilizó la cámara."""
        if self.camara is not None:
            self.camara.close()
            self.camara = None
