"""Primitivas de geometria del diseño del Trail 4."""

import FreeCAD as App
import Part

V = App.Vector


Z = V(0, 0, 1)


COLORES = {
    "grafito": (0.18, 0.21, 0.24),
    "naranja": (0.89, 0.30, 0.08),
    "aluminio": (0.66, 0.70, 0.73),
    "acero": (0.38, 0.42, 0.45),
    "goma": (0.095, 0.10, 0.11),
    "verde": (0.10, 0.38, 0.26),
    "morado": (0.22, 0.15, 0.39),
    "azul": (0.12, 0.21, 0.38),
    "negro": (0.08, 0.09, 0.10),
    "lente": (0.11, 0.24, 0.25),
    "laton": (0.69, 0.54, 0.24),
    "rojo": (0.60, 0.055, 0.025),
    "blanco": (0.82, 0.84, 0.80),
}


def caja(largo: float, ancho: float, alto: float, x: float, y: float, z: float) -> Part.Shape:
    """Caja centrada en XY y apoyada en Z, en milímetros."""
    return Part.makeBox(largo, ancho, alto, V(x - largo / 2, y - ancho / 2, z))


def redondeada(largo: float, ancho: float, alto: float, radio: float, x: float, y: float, z: float) -> Part.Shape:
    """Redondea solo los cantos verticales de una caja."""
    forma = caja(largo, ancho, alto, x, y, z)
    verticales = [e for e in forma.Edges if abs(e.Vertexes[0].Point.z - e.Vertexes[-1].Point.z) > alto * 0.99]
    return forma.makeFillet(radio, verticales)


def cilindro(radio: float, alto: float, x: float, y: float, z: float, eje: App.Vector = Z) -> Part.Shape:
    """Cilindro definido por el centro de su cara inicial y su eje."""
    return Part.makeCylinder(radio, alto, V(x, y, z), eje)


def agujeros(puntos: list[tuple[float, float]], radio: float, z: float, altura: float) -> list[Part.Shape]:
    """Herramientas de taladrado verticales."""
    return [cilindro(radio, altura, x, y, z) for x, y in puntos]


def cortar(base: Part.Shape, herramientas: list[Part.Shape]) -> Part.Shape:
    """Aplica todos los cortes en una sola operación de OpenCascade."""
    return base.cut(herramientas).removeSplitter()


def intervalo(forma: Part.Shape) -> list[float]:
    """Devuelve los límites cartesianos en milímetros."""
    b = forma.BoundBox
    return [b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax]
