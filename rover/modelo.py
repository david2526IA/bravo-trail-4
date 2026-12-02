"""Cinemática diferencial y odometría por encoders.

Convenio de ROS (REP 103): X hacia delante, Y a la izquierda, ángulos positivos en
sentido antihorario. Una pose es ``(x, y, theta)`` en metros y radianes.
"""

from dataclasses import dataclass

import numpy as np

ANGULO_NULO = 1e-9  # rad; por debajo se integra como recta


def normalizar(angulo: float) -> float:
    """Lleva un ángulo al intervalo [-pi, pi)."""
    return float((angulo + np.pi) % (2 * np.pi) - np.pi)


def avanzar(pose: np.ndarray, izquierda: float, derecha: float, via: float) -> np.ndarray:
    """Integra un desplazamiento de las ruedas suponiendo un arco de circunferencia.

    Args:
        pose: pose inicial.
        izquierda: metros recorridos por la rueda izquierda.
        derecha: metros recorridos por la rueda derecha.
        via: separación entre ruedas, m.

    Returns:
        La pose final (nueva).
    """
    distancia = (izquierda + derecha) / 2
    giro = (derecha - izquierda) / via
    x, y, theta = pose
    if abs(giro) < ANGULO_NULO:
        x += distancia * np.cos(theta)
        y += distancia * np.sin(theta)
    else:
        radio = distancia / giro
        x += radio * (np.sin(theta + giro) - np.sin(theta))
        y -= radio * (np.cos(theta + giro) - np.cos(theta))
    return np.array([x, y, normalizar(theta + giro)])


def ruedas(v: float, w: float, radio: float, via: float, maxima: float) -> tuple[float, float]:
    """Velocidades angulares de las ruedas para un avance ``v`` y un giro ``w``.

    Si alguna supera el máximo se reducen las dos en la misma proporción, de modo que
    se conserva la curvatura.

    Returns:
        (izquierda, derecha) en rad/s.
    """
    izquierda = (v - w * via / 2) / radio
    derecha = (v + w * via / 2) / radio
    exceso = max(abs(izquierda), abs(derecha)) / maxima
    if exceso > 1:
        izquierda, derecha = izquierda / exceso, derecha / exceso
    return izquierda, derecha


@dataclass
class Odometria:
    """Estima la pose a partir de cuentas acumuladas, con las medidas nominales."""

    radio: float
    via: float
    pasos: int
    pose: np.ndarray

    def __post_init__(self) -> None:
        """Parte de cuentas a cero."""
        self.pose = np.asarray(self.pose, float).copy()
        self._cuentas = (0, 0)

    def actualizar(self, izquierda: int, derecha: int) -> np.ndarray:
        """Incorpora las cuentas absolutas de los dos encoders y devuelve la pose."""
        metros = 2 * np.pi * self.radio / self.pasos
        delta_izquierda = (izquierda - self._cuentas[0]) * metros
        delta_derecha = (derecha - self._cuentas[1]) * metros
        self._cuentas = (izquierda, derecha)
        self.pose = avanzar(self.pose, delta_izquierda, delta_derecha, self.via)
        return self.pose


class RobotSimulado:
    """El robot verdadero: medidas algo distintas de las nominales y ruedas que deslizan."""

    def __init__(self, robot: dict, errores: dict, pose: np.ndarray, rng: np.random.Generator) -> None:
        """Sortea las medidas reales de este episodio.

        Args:
            robot: sección ``robot`` de la configuración.
            errores: sección ``errores``.
            pose: pose inicial verdadera.
            rng: generador propio de la secuencia de errores.
        """
        self.pose = np.asarray(pose, float).copy()
        self.recorrido = 0.0
        self._robot = robot
        self._deslizamiento = errores["deslizamiento"]
        self._rng = rng
        self._radios = robot["radio_rueda"] * (1 + errores["radio"] * rng.standard_normal(2))
        self._via = robot["via"] * (1 + errores["via"] * rng.standard_normal())
        self._angulos = np.zeros(2)

    def mover(self, velocidades: tuple[float, float], dt: float) -> tuple[int, int]:
        """Aplica velocidades de rueda durante ``dt`` y devuelve las cuentas absolutas.

        El encoder mide el giro de la rueda; el deslizamiento solo afecta a lo que el
        robot avanza, y por eso la odometría no puede verlo.
        """
        maxima = self._robot["velocidad_rueda_maxima"]
        giro = np.clip(velocidades, -maxima, maxima) * dt
        self._angulos += giro
        metros = giro * self._radios * (1 + self._deslizamiento * self._rng.standard_normal(2))
        self.pose = avanzar(self.pose, metros[0], metros[1], self._via)
        self.recorrido += abs(metros.sum()) / 2
        cuentas = np.floor(self._angulos / (2 * np.pi) * self._robot["pasos_encoder"]).astype(int)
        return int(cuentas[0]), int(cuentas[1])
