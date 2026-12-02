"""Carga y valida ``config/rover.toml``."""

import tomllib
from pathlib import Path

RUTA_PREDETERMINADA = Path(__file__).resolve().parent.parent / "config" / "rover.toml"
SECCIONES = ("robot", "errores", "lidar", "mundo", "control", "mapa", "semillas", "diseno", "estadistica")


def cargar(ruta: Path | None = None) -> dict:
    """Lee la configuración.

    Raises:
        ValueError: si falta una sección, los bloques de semillas se solapan o los
            radios de llegada son incoherentes.
    """
    ruta = ruta or RUTA_PREDETERMINADA
    with ruta.open("rb") as fichero:
        datos = tomllib.load(fichero)
    ausentes = [s for s in SECCIONES if s not in datos]
    if ausentes:
        raise ValueError(f"Faltan secciones en {ruta}: {', '.join(ausentes)}")
    if set(semillas(datos)) & set(semillas(datos, confirmatorio=True)):
        raise ValueError("Las semillas de desarrollo y confirmatorias se solapan")
    if datos["control"]["tolerancia_llegada"] > datos["control"]["radio_exito"]:
        raise ValueError("La tolerancia de llegada no puede superar el radio de éxito")
    return datos


def semillas(config: dict, confirmatorio: bool = False) -> range:
    """Semillas de un bloque; las confirmatorias quedan reservadas para el estudio."""
    bloque = "confirmatorio" if confirmatorio else "desarrollo"
    inicio = config["semillas"][bloque]
    return range(inicio, inicio + config["diseno"][f"episodios_{bloque}"])
