"""Escenarios fijos para comparar rutas y reconstrucciones del mapa."""

import tomllib
from pathlib import Path
from typing import NamedTuple

import numpy as np

RUTA = Path(__file__).resolve().parents[1] / "config" / "escenarios.toml"


class Escenario(NamedTuple):
    """Geometría del simulador y puntos de la misión."""

    rejilla: np.ndarray
    levantamiento: list[list[float]]
    objetivos: list[list[float]]


def cargar_escenario(nombre: str, configuracion: dict) -> Escenario:
    """Construye la rejilla y recupera las rutas de un escenario."""
    with RUTA.open("rb") as archivo:
        escena = tomllib.load(archivo)[nombre]
    celda = configuracion["celda"]
    rejilla = np.zeros((round(configuracion["alto"] / celda), round(configuracion["ancho"] / celda)), dtype=bool)
    rejilla[[0, -1], :] = True
    rejilla[:, [0, -1]] = True
    for x, y, ancho, alto in escena["obstaculos"]:
        columna, fila = round(x / celda), round(y / celda)
        rejilla[fila : round((y + alto) / celda), columna : round((x + ancho) / celda)] = True
    return Escenario(rejilla, escena["levantamiento"], escena["objetivos"])
