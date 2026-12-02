"""Primitivas de proyeccion del diseño del Trail 4."""

import re

import FreeCAD as App
import Part
import TechDraw


def proyeccion(forma: Part.Shape, direccion: App.Vector, origen: tuple, giro: int, escala: float) -> str:
    """Proyecta la silueta y elimina identificadores que se repiten entre vistas."""
    lineas = TechDraw.projectToSVG(forma, direccion)
    lineas = re.sub(r' id=\s*"[^"]+"', "", lineas)
    lineas = lineas.replace('stroke-width="1.0"', 'stroke-width="0.32"')
    x, y = origen
    return f'<g transform="translate({x} {y}) rotate({giro}) scale({escala})">{lineas}</g>'


def cota(x1: float, y1: float, x2: float, y2: float, texto: str, tx: float, ty: float) -> str:
    """Dibuja una cota lineal y su texto en coordenadas de la lámina."""
    return (
        f'<path class="cota" d="M{x1} {y1}L{x2} {y2}"/>'
        f'<text class="medida" x="{tx}" y="{ty}" text-anchor="middle">{texto}</text>'
    )
