"""Mapa de ocupación por log-odds y su comparación con la verdad.

La pose con la que se integra cada barrido se recibe desde fuera: con la verdadera se
obtiene la cota superior, y con la de odometría, lo que cuesta no localizarse.
"""

import numpy as np

from .mundo import inflar


class MapaOcupacion:
    """Rejilla de log-odds; 0 significa desconocido."""

    def __init__(self, forma: tuple[int, int], celda: float, ajustes: dict) -> None:
        """Crea un mapa vacío.

        Args:
            forma: (filas, columnas).
            celda: tamaño de celda, m.
            ajustes: sección ``mapa``.
        """
        self.logodds = np.zeros(forma)
        self._celda = celda
        self._ajustes = ajustes

    def _indices(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Índices planos únicos de los puntos que caen dentro del mapa."""
        filas, columnas = self.logodds.shape
        c = np.floor(x / self._celda).astype(int)
        f = np.floor(y / self._celda).astype(int)
        dentro = (f >= 0) & (f < filas) & (c >= 0) & (c < columnas)
        return np.unique(f[dentro] * columnas + c[dentro])

    def integrar(self, pose: np.ndarray, angulos: np.ndarray, distancias: np.ndarray, alcance: float) -> None:
        """Suma un barrido: libre a lo largo de cada haz y ocupado en su impacto.

        Cada celda cambia como mucho una vez por barrido y, si un haz la atraviesa y
        otro impacta en ella, gana el impacto.
        """
        direcciones = pose[2] + angulos
        coseno, seno = np.cos(direcciones), np.sin(direcciones)
        pasos = np.arange(self._celda / 2, alcance, self._celda / 2)
        antes = pasos[None, :] < (distancias - self._celda / 2)[:, None]
        libres = self._indices((pose[0] + coseno[:, None] * pasos)[antes], (pose[1] + seno[:, None] * pasos)[antes])
        choca = distancias < alcance
        # Un cuarto de celda hacia dentro: el impacto cae en el borde y debe contar en el obstáculo.
        hasta = distancias[choca] + self._celda / 4
        ocupadas = self._indices(pose[0] + coseno[choca] * hasta, pose[1] + seno[choca] * hasta)
        plano = self.logodds.ravel()
        plano[np.setdiff1d(libres, ocupadas, assume_unique=True)] += self._ajustes["logodds_libre"]
        plano[ocupadas] += self._ajustes["logodds_ocupado"]
        np.clip(plano, -self._ajustes["logodds_limite"], self._ajustes["logodds_limite"], out=plano)

    @property
    def ocupadas(self) -> np.ndarray:
        """Celdas con más indicios de ocupación que de lo contrario."""
        return self.logodds > 0

    @property
    def libres(self) -> np.ndarray:
        """Celdas con más indicios de estar libres."""
        return self.logodds < 0


def comparar(mapa: MapaOcupacion, verdad: np.ndarray, tolerancia: int) -> dict:
    """Fidelidad de las paredes y cobertura del espacio libre.

    Args:
        mapa: mapa construido.
        verdad: ocupación real.
        tolerancia: holgura en celdas al emparejar paredes.

    Returns:
        ``precision`` (paredes del mapa cerca de una real), ``exhaustividad`` (paredes
        reales observables cerca de una del mapa), ``f1`` y ``cobertura`` (celdas libres
        reales marcadas como libres).
    """
    # Solo las paredes que lindan con espacio libre pueden verse con un LiDAR.
    visibles = verdad & inflar(~verdad, 1)
    estimadas = mapa.ocupadas
    precision = float((estimadas & inflar(verdad, tolerancia)).sum() / estimadas.sum()) if estimadas.any() else 0.0
    exhaustividad = float((visibles & inflar(estimadas, tolerancia)).sum() / visibles.sum())
    suma = precision + exhaustividad
    return {
        "precision": precision,
        "exhaustividad": exhaustividad,
        "f1": 2 * precision * exhaustividad / suma if suma else 0.0,
        "cobertura": float((mapa.libres & ~verdad).sum() / (~verdad).sum()),
    }
