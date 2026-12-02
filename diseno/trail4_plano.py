"""Proyecta el ensamblaje Trail 4 y acota el tren de rodaje y el LiDAR."""

import sys
from pathlib import Path

import FreeCAD as App
import Part
from proyeccion import cota, proyeccion

V = App.Vector


def main() -> None:
    """Compone una lámina A3 con las tres vistas geométricas del ensamblaje."""
    entrada, salida = map(Path, sys.argv[-2:])
    doc = App.openDocument(str(entrada.resolve()))
    grupos = ("chasis", "carcasa", "ruedas", "electronica", "sensor")
    forma = Part.makeCompound([o.Shape for nombre in grupos for o in doc.getObject(nombre).Group])
    vistas = (
        proyeccion(forma, V(0, 0, 1), (112, 114), 0, 0.42),
        proyeccion(forma, V(1, 0, 0), (319, 178), -90, 0.49),
        proyeccion(forma, V(0, -1, 0), (112, 269), 90, 0.30),
    )
    cotas = (
        cota(56.56, 188, 167.44, 188, "264", 112, 185),
        cota(244.52, 189, 393.48, 189, "304", 319, 186),
        cota(235.7, 205, 402.3, 205, "340", 319, 202),
        cota(219, 61.87, 219, 178, "237", 219, 57.8),
        cota(134.2, 279, 169, 279, "Ø116", 151.6, 276.2),
    )
    estilos = """
      text { font-family: "DejaVu Sans", sans-serif; fill: #153035 }
      .cota { fill: none; stroke: #04776f; stroke-width: .28; marker-start:url(#a); marker-end:url(#a) }
      .medida { font-size: 4.1px; font-weight: bold; fill: #04776f }
      .guia { fill: none; stroke: #819fa0; stroke-width:.22; stroke-dasharray:1.75 1 }
      .seccion { font-size:4px; font-weight:bold; letter-spacing:.48px }
      .nota { font-size:4px }
    """
    documento = f"""<svg xmlns="http://www.w3.org/2000/svg" width="420mm" height="297mm" viewBox="0 0 420 297">
      <title>Bravo Trail 4. Plano de montaje Rev A.</title>
      <defs>
        <style>{estilos}</style>
        <marker id="a" viewBox="0 0 6 6" refX="5" refY="3" markerWidth="7" markerHeight="7"
          orient="auto-start-reverse"><path d="M0 0L6 3L0 6Z" fill="#04776f"/></marker>
      </defs>
      <rect width="420" height="297" fill="white"/>
      <rect x="8" y="8" width="404" height="281" fill="none" stroke="#bfd0d0" stroke-width=".28"/>
      <rect x="18" y="17" width="2.8" height="16" fill="#068878"/>
      <text x="27" y="25" font-size="8" font-weight="bold">Bravo Trail 4</text>
      <text class="nota" x="27" y="32">Conjunto mecánico · revisión A · cotas en mm</text>
      <text class="seccion" x="19" y="40">PLANTA</text>
      <text class="seccion" x="238" y="50">FRONTAL</text>
      <text class="seccion" x="19" y="212">LATERAL DERECHO</text>
      {"".join(vistas)}
      <path class="guia" d="M56.56 170V188M167.44 170V188M244.52 177V189M393.48 177V189
        M235.7 177V205M402.3 177V205M219 61.87H405M219 178H405M134.2 252V279M169 252V279"/>
      {"".join(cotas)}
      <path d="M229 222H402" stroke="#bfd0d0" stroke-width=".3"/>
      <text class="seccion" x="230" y="233">REFERENCIAS</text>
      <text class="nota" x="230" y="244">Cuatro brazos independientes, recorrido ±17,19°</text>
      <text class="nota" x="230" y="253">Ruedas Ø116 × 36 · placa inferior 334 × 218</text>
      <text class="nota" x="230" y="262">La línea discontinua superior marca el plano del LiDAR.</text>
      <text class="nota" x="230" y="271">Lámina de referencia · vistas escaladas por separado.</text>
    </svg>"""
    salida.write_text(documento, encoding="utf-8")
    App.closeDocument(doc.Name)


if __name__ == "__main__":
    main()
