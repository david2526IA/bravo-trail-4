"""Mundo plano en rejilla: habitación con obstáculos, colisiones y LiDAR simulado.

Las rejillas se indexan ``[fila, columna]`` con la fila creciendo en Y y la columna en
X. El origen (0, 0) es la esquina inferior izquierda de la habitación.
"""

import numpy as np


def disco(radio_celdas: int) -> list[tuple[int, int]]:
    """Desplazamientos (fila, columna) de un disco discreto."""
    alcance = range(-radio_celdas, radio_celdas + 1)
    return [(i, j) for i in alcance for j in alcance if i * i + j * j <= radio_celdas * radio_celdas]


def inflar(ocupacion: np.ndarray, radio_celdas: int) -> np.ndarray:
    """Dilata las celdas ocupadas con un disco; lo que queda fuera de la rejilla cuenta como libre."""
    alto, ancho = ocupacion.shape
    ampliada = np.pad(ocupacion, radio_celdas)
    salida = np.zeros_like(ocupacion)
    for fila, columna in disco(radio_celdas):
        f0, c0 = radio_celdas + fila, radio_celdas + columna
        salida |= ampliada[f0 : f0 + alto, c0 : c0 + ancho]
    return salida


def celda_de(punto: np.ndarray, celda: float) -> tuple[int, int]:
    """Celda (fila, columna) que contiene un punto (x, y)."""
    return int(punto[1] // celda), int(punto[0] // celda)


def centro_de(indice: tuple[int, int], celda: float) -> np.ndarray:
    """Centro (x, y) de una celda."""
    return np.array([(indice[1] + 0.5) * celda, (indice[0] + 0.5) * celda])


def generar(semilla: int, mundo: dict) -> np.ndarray:
    """Habitación con paredes y obstáculos rectangulares aleatorios.

    Args:
        semilla: determina los obstáculos.
        mundo: sección ``mundo`` de la configuración.

    Returns:
        Rejilla booleana; ``True`` es ocupado.
    """
    celda = mundo["celda"]
    filas, columnas = round(mundo["alto"] / celda), round(mundo["ancho"] / celda)
    rejilla = np.zeros((filas, columnas), bool)
    rejilla[[0, -1], :] = True
    rejilla[:, [0, -1]] = True
    rng = np.random.default_rng([semilla, 1])
    for _ in range(mundo["obstaculos"]):
        lados = rng.uniform(mundo["lado_minimo"], mundo["lado_maximo"], 2)
        origen = rng.uniform(0, [mundo["ancho"] - lados[0], mundo["alto"] - lados[1]])
        c0, f0 = (origen // celda).astype(int)
        c1, f1 = ((origen + lados) // celda).astype(int)
        rejilla[f0 : f1 + 1, c0 : c1 + 1] = True
    return rejilla


def colisiona(rejilla: np.ndarray, punto: np.ndarray, radio: float, celda: float) -> bool:
    """Indica si un círculo toca alguna celda ocupada o sale de la habitación."""
    x, y = punto[0], punto[1]
    filas, columnas = rejilla.shape
    if x - radio < 0 or y - radio < 0 or x + radio > columnas * celda or y + radio > filas * celda:
        return True
    f0, c0 = celda_de(np.array([x - radio, y - radio]), celda)
    f1, c1 = celda_de(np.array([x + radio, y + radio]), celda)
    ventana = rejilla[max(f0, 0) : f1 + 1, max(c0, 0) : c1 + 1]
    if not ventana.any():
        return False
    f, c = np.nonzero(ventana)
    # Distancia del centro al punto más próximo de cada celda ocupada.
    cercano_x = np.clip(x, (c + max(c0, 0)) * celda, (c + max(c0, 0) + 1) * celda)
    cercano_y = np.clip(y, (f + max(f0, 0)) * celda, (f + max(f0, 0) + 1) * celda)
    return bool((((cercano_x - x) ** 2 + (cercano_y - y) ** 2) < radio**2).any())


def barrido(
    rejilla: np.ndarray, pose: np.ndarray, lidar: dict, celda: float, rng: np.random.Generator | None = None
) -> tuple[np.ndarray, np.ndarray]:
    """Mide distancias avanzando cada haz en pasos de media celda.

    Args:
        rejilla: ocupación verdadera.
        pose: pose del sensor.
        lidar: sección ``lidar``.
        celda: tamaño de celda, m.
        rng: si se da, añade ruido gaussiano a los haces que impactan.

    Returns:
        (ángulos relativos al robot, distancias). Un haz sin impacto vale ``alcance``.
    """
    angulos = np.linspace(-np.pi, np.pi, lidar["haces"], endpoint=False)
    pasos = np.arange(celda / 2, lidar["alcance"], celda / 2)
    direcciones = pose[2] + angulos
    x = pose[0] + np.cos(direcciones)[:, None] * pasos
    y = pose[1] + np.sin(direcciones)[:, None] * pasos
    columnas = np.clip((x // celda).astype(int), 0, rejilla.shape[1] - 1)
    filas = np.clip((y // celda).astype(int), 0, rejilla.shape[0] - 1)
    impactos = rejilla[filas, columnas]
    hay = impactos.any(axis=1)
    distancias = np.where(hay, pasos[np.argmax(impactos, axis=1)], lidar["alcance"])
    if rng is not None:
        ruido = lidar["ruido"] * rng.standard_normal(distancias.size)
        distancias = np.where(hay, np.clip(distancias + ruido, 0, lidar["alcance"]), distancias)
    return angulos, distancias
