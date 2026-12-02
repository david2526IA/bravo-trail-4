"""Ensamblaje nativo y exportación mecánica del rover Bravo Trail 4."""

import json
import math
import sys
import tomllib
from pathlib import Path

import FreeCAD as App
import MeshPart
import Part
from geometria import COLORES, V, agujeros, caja, cilindro, cortar, intervalo, redondeada

RAIZ = Path(__file__).resolve().parents[1]
COTAS = tomllib.loads((RAIZ / "config" / "robots3d.toml").read_text(encoding="utf-8"))["trail4"]
Y = V(0, 1, 0)
X = V(1, 0, 0)
GRUPOS = {
    "chasis": "Chasis y protecciones",
    "carcasa": "Envolvente y tapa",
    "ruedas": "Ruedas y suspensión independiente",
    "electronica": "Bandeja de servicio",
    "sensor": "LiDAR y cámara de profundidad",
}
COLORES.update({"petroleo": (0.08, 0.53, 0.48), "gris": (0.45, 0.50, 0.52), "ámbar": (0.93, 0.61, 0.12)})
PILARES = [(x, y) for x in (-137, 137) for y in (-40, 40)]


class Trail:
    """Agrupa los sólidos por subsistema dentro de FreeCAD."""

    def __init__(self) -> None:
        """Crea un ensamblaje con referencias mecánicas visibles."""
        self.doc = App.newDocument("Bravo_Trail_4")
        self.doc.Label = "Bravo Trail 4 · ensamblaje Rev A"
        self.grupos = {}
        for grupo, etiqueta in GRUPOS.items():
            obj = self.doc.addObject("App::DocumentObjectGroup", grupo)
            obj.Label = etiqueta
            self.grupos[grupo] = obj
        self.piezas = []
        self.conjuntos = []

    def add(
        self,
        name: str,
        titulo: str,
        grupo: str,
        color: str,
        forma: Part.Shape,
        *,
        exportar: bool = False,
        pivote: tuple | None = None,
    ) -> None:
        """Registra una forma BREP y, si procede, el pivote de su brazo."""
        if forma.isNull() or not forma.isValid() or not forma.Solids:
            raise ValueError(f"Sólido no válido: {name}")
        obj = self.doc.addObject("Part::Feature", name)
        obj.Label, obj.Shape = titulo, forma
        if obj.ViewObject is not None:
            obj.ViewObject.ShapeColor = COLORES[color]
            obj.ViewObject.DisplayMode = "Flat Lines"
        self.grupos[grupo].addObject(obj)
        self.piezas.append((obj, grupo, color, exportar, pivote))

    def exportar(self, destino: Path) -> None:
        """Comprueba volumen, interferencias dinámicas y round-trip de exportaciones."""
        self.doc.recompute()
        formas = {p[0].Name: p[0].Shape for p in self.piezas}
        chasis = Part.makeCompound([formas[n] for n in ("BandejaEstructural", "Carcasa", "TapaSuperior")])
        recorrido = COTAS["recorrido_angular"]
        conflictos = []
        holgura = math.inf
        for pivote, nombres in self.conjuntos:
            for i in range(-6, 7):
                angulo = math.degrees(recorrido * i / 6)
                for nombre in nombres:
                    movil = formas[nombre].copy()
                    movil.rotate(V(*pivote), Y, angulo)
                    volumen = movil.common(chasis).Volume
                    if volumen > 0.05:
                        conflictos.append([nombre, angulo, volumen])
                    holgura = min(holgura, movil.distToShape(chasis)[0])
        if conflictos:
            raise ValueError(f"Colisiones de suspensión: {conflictos}")
        tapa = formas["TapaSuperior"].BoundBox.ZMax
        assert abs(COTAS["altura_lidar"] * 1000 - 237) < 0.001 and tapa < 202
        self.doc.recompute()
        if App.GuiUp:
            import FreeCADGui as Gui

            vista = Gui.activeDocument().activeView()
            vista.viewAxonometric()
            vista.fitAll()
            Gui.updateGui()
        self.doc.saveAs(str(destino / "Bravo_Trail_4.FCStd"))
        Part.export([p[0] for p in self.piezas], str(destino / "Bravo_Trail_4.step"))
        step = Part.read(str(destino / "Bravo_Trail_4.step"))
        assert step.isValid() and len(step.Solids) == sum(len(f.Solids) for f in formas.values())
        mallas = []
        stl = destino / "STL"
        stl.mkdir(exist_ok=True)
        for obj, grupo, color, imprimir, pivote in self.piezas:
            puntos, caras = obj.Shape.tessellate(0.20)
            mallas.append(
                {
                    "id": obj.Name,
                    "nombre": obj.Label,
                    "grupo": grupo,
                    "color": color,
                    "pivote": pivote,
                    "vertices": [[round(v, 5) for v in p] for p in puntos],
                    "caras": caras,
                }
            )
            if imprimir:
                copia = obj.Shape.copy()
                if obj.Name.startswith(("Cubierta", "Llanta", "Brazo")):
                    copia.rotate(V(0, 0, 0), X, 90)
                b = copia.BoundBox
                copia.translate(V(-b.Center.x, -b.Center.y, -b.ZMin))
                malla = MeshPart.meshFromShape(
                    Shape=copia, LinearDeflection=0.12, AngularDeflection=0.17, Relative=False
                )
                assert malla.isSolid(), obj.Name
                malla.write(str(stl / f"{obj.Name}.stl"))
        (destino / "mallas.json").write_text(
            json.dumps(mallas, separators=(",", ":"), ensure_ascii=False), encoding="utf-8"
        )
        medidas = {
            "piezas": len(self.piezas),
            "solidos": len(step.Solids),
            "archivos_stl": len(list(stl.glob("*.stl"))),
            "via_mm": COTAS["via"] * 1000,
            "batalla_mm": COTAS["distancia_ejes"] * 1000,
            "radio_rueda_mm": COTAS["radio"] * 1000,
            "altura_lidar_mm": COTAS["altura_lidar"] * 1000,
            "angulo_por_brazo_deg": math.degrees(recorrido),
            "posiciones_por_brazo": 13,
            "holgura_minima_brazo_chasis_mm": round(holgura, 3),
            "interferencias": conflictos,
            "limites_piezas_mm": {n: intervalo(f) for n, f in formas.items()},
        }
        (destino / "inspeccion.json").write_text(json.dumps(medidas, indent=2) + "\n", encoding="utf-8")
        print(json.dumps({k: v for k, v in medidas.items() if k != "limites_piezas_mm"}))


def carroceria(modelo: Trail) -> None:
    """Construye la plataforma con bolsillos de recorrido y accesos de servicio."""
    largo, ancho = COTAS["chasis_largo"] * 1000, COTAS["chasis_ancho"] * 1000
    z = COTAS["bajos"] * 1000
    huecos = [caja(84, 55, 33, x, y, z - 1) for x in (-131, 131) for y in (-87, 87)]
    base = cortar(redondeada(largo, ancho, 5, 18, 0, 0, z), huecos + agujeros(PILARES, 2.2, z - 1, 8))
    modelo.add(
        "BandejaEstructural", "Bandeja inferior · bolsillos de suspensión", "chasis", "grafito", base, exportar=True
    )
    for i, x in enumerate((-173, 173), 1):
        apoyo = redondeada(24, 178, 19, 8, x, 0, 87)
        hueco = caja(26, 113, 9, x, 0, 93)
        modelo.add(
            f"Defensa{i}", "Defensa con ranura de servicio", "chasis", "grafito", apoyo.cut(hueco), exportar=True
        )
    for i, (x, y) in enumerate(PILARES, 1):
        forma = cilindro(4.5, 92, x, y, 84).cut(cilindro(2.0, 92, x, y, 84))
        modelo.add(f"Pilar{i}", "Pilar de aluminio para tapa", "chasis", "aluminio", forma)
    carcasa = redondeada(328, 212, 92, 22, 0, 0, 84)
    herramientas = [redondeada(320, 204, 94, 19, 0, 0, 83), *huecos]
    herramientas += [redondeada(10, 102, 30, 2, 163, 0, 152)]
    herramientas += [redondeada(11, 64, 18, 2, -162, 0, 121)]
    herramientas += [caja(11, 11, 17, -162, y, 121) for y in (-46, 46)]
    herramientas += [redondeada(4.2, 13, 26, 1.5, x, y, 122) for x in range(-68, 69, 10) for y in (-105, 105)]
    modelo.add(
        "Carcasa", "Carcasa ventilada de servicio", "carcasa", "petroleo", cortar(carcasa, herramientas), exportar=True
    )
    ventanas = [redondeada(20, 3.8, 8, 1.5, x, y, 175) for x in (61, 86, 111) for y in range(-41, 50, 9)]
    tapa = cortar(redondeada(330, 214, 6, 22, 0, 0, 176), ventanas + agujeros(PILARES, 2.2, 175, 9))
    modelo.add("TapaSuperior", "Cubierta superior con ventilación", "carcasa", "grafito", tapa, exportar=True)
    for i, (x, y) in enumerate(PILARES, 1):
        modelo.add(f"Tornillo{i}", "Cabeza superior M4", "carcasa", "acero", cilindro(3.1, 1.1, x, y, 182))
    for i, lado in enumerate((-1, 1), 1):
        pieza = redondeada(26, 3, 5, 1.3, 104, lado * 106, 158)
        modelo.add(f"Indicador{i}", "Indicador lateral", "carcasa", "ámbar", pieza)


def traccion(modelo: Trail) -> None:
    """Añade cuatro módulos independientes con brazo y rueda Ø116."""
    radio, y0 = COTAS["radio"] * 1000, COTAS["via"] * 500
    x0 = COTAS["distancia_ejes"] * 500
    for eje, x in (("Del", x0), ("Tras", -x0)):
        for lado, signo in (("Izq", 1), ("Der", -1)):
            clave = eje + lado
            y = y0 * signo
            pivote = (x - math.copysign(COTAS["brazo"] * 1000, x), y, radio)
            xm = (x + pivote[0]) / 2
            soporte = redondeada(38, 17, 26, 3, pivote[0], signo * 101, 57)
            soporte = soporte.cut(cilindro(6.1, 22, pivote[0], signo * 91, radio, Y * signo))
            modelo.add(f"Anclaje{clave}", f"Anclaje de torsión {clave}", "chasis", "aluminio", soporte)
            brazo = caja(abs(x - pivote[0]) + 13, 10, 14, xm, 118 * signo, radio - 7)
            brazo = brazo.fuse(cilindro(13, 10, pivote[0], 113 * signo, radio, Y * signo))
            brazo = brazo.cut(cilindro(6.05, 12, pivote[0], 112 * signo, radio, Y * signo))
            modelo.add(
                f"Brazo{clave}",
                f"Brazo independiente {clave}",
                "ruedas",
                "aluminio",
                brazo,
                exportar=True,
                pivote=pivote,
            )
            perno = cilindro(6, 38, pivote[0], signo * 89, radio, Y * signo)
            modelo.add(f"Pivote{clave}", f"Perno de suspensión {clave}", "chasis", "acero", perno)
            eje_y = Y * signo
            forma_motor = cilindro(18.4, 21.5, x, 109.5 * signo, radio, eje_y)
            forma_motor = forma_motor.fuse(cilindro(17, 30.7, x, 78.8 * signo, radio, eje_y))
            forma_motor = forma_motor.fuse(cilindro(17.2, 15.4, x, 63.4 * signo, radio, eje_y))
            modelo.add(f"Motor{clave}", f"Motor y encoder 37D {clave}", "ruedas", "acero", forma_motor, pivote=pivote)
            eje_rueda = cilindro(3, 22, x, signo * 131, radio, eje_y)
            modelo.add(f"Eje{clave}", f"Eje y acoplamiento Ø6 {clave}", "ruedas", "acero", eje_rueda, pivote=pivote)
            interior = y0 - 18
            inicio = signo * interior
            llanta = cilindro(43.6, 36, x, inicio, radio, eje_y).cut(cilindro(37, 36, x, inicio, radio, eje_y))
            disco = cilindro(38, 8, x, 148 * signo, radio, eje_y)
            brocas = [cilindro(3.1, 8, x, 148 * signo, radio, eje_y)]
            for i in range(8):
                a = math.tau * i / 8
                brocas.append(cilindro(6.7, 8, x + 26 * math.cos(a), 148 * signo, radio + 26 * math.sin(a), eje_y))
            modelo.add(
                f"Llanta{clave}",
                f"Llanta aligerada {clave}",
                "ruedas",
                "grafito",
                cortar(llanta.fuse(disco), brocas),
                exportar=True,
                pivote=pivote,
            )
            goma = cilindro(radio, 36, x, inicio, radio, eje_y).cut(cilindro(43.8, 36, x, inicio, radio, eje_y))
            cortes = []
            for i in range(24):
                for mitad in (-1, 1):
                    corte = caja(4.5, 17, 4.8, x, y + mitad * 9.5, 2 * radio - 4.1)
                    corte.rotate(V(x, y, 2 * radio), V(0, 0, 1), mitad * 28)
                    corte.rotate(V(x, 0, radio), Y, (i + mitad * 0.11) * 15)
                    cortes.append(corte)
            modelo.add(
                f"Cubierta{clave}",
                f"Neumático con banda direccional {clave}",
                "ruedas",
                "goma",
                cortar(goma, cortes),
                exportar=True,
                pivote=pivote,
            )
            tapacubo = cilindro(13, 2, x, 156 * signo, radio, eje_y)
            modelo.add(
                f"Cubo{clave}",
                f"Tapa de cubo anodizado {clave}",
                "ruedas",
                "aluminio",
                tapacubo.cut(cilindro(3.05, 2, x, 156 * signo, radio, eje_y)),
                pivote=pivote,
            )
            modelo.conjuntos.append((pivote, [f"{n}{clave}" for n in ("Brazo", "Motor", "Eje", "Llanta", "Cubierta")]))


def equipos(modelo: Trail) -> None:
    """Dimensiona bandeja interna y cámaras de referencia."""
    modelo.add("Bateria", "Reserva de batería extraíble", "electronica", "azul", redondeada(79, 65, 38, 4, -89, 0, 85))
    modelo.add("Correa", "Correa de retención", "electronica", "negro", caja(14, 67, 1.6, -89, 0, 123))
    modelo.add("Computador", "Bandeja de cómputo 100 × 80", "electronica", "verde", caja(100, 80, 2, 65, 0, 95))
    disipador = caja(55, 57, 8, 60, 0, 98)
    for x in range(35, 91, 4):
        disipador = disipador.fuse(caja(1.7, 55, 13, x, 0, 106))
    modelo.add("Disipador", "Disipador de cómputo", "electronica", "aluminio", disipador)
    for i, y in enumerate((-42, 42), 1):
        modelo.add(
            f"Potencia{i}", "Módulo de potencia de tracción", "electronica", "morado", caja(52, 23, 7, -13, y, 91)
        )
    altura = COTAS["altura_lidar"] * 1000
    pedestal = cortar(
        redondeada(94, 78, 20, 7, 0, 0, 182), agujeros([(x, y) for x in (-39, 39) for y in (-29, 29)], 2.05, 181, 24)
    )
    modelo.add("Pedestal", "Pedestal LiDAR desmontable", "sensor", "grafito", pedestal, exportar=True)
    modelo.add("BaseLaser", "Base del sensor de barrido", "sensor", "acero", cilindro(36, 16, 0, 0, 202))
    modelo.add("AnilloLaser", "Anillo de giro", "sensor", "gris", cilindro(35.0, 14, 0, 0, 218))
    plano = cilindro(34.85, 10, 0, 0, altura - 5)
    plano = cortar(plano, [cilindro(3.3, 7, 29, y, altura, X) for y in (-7, 7)])
    modelo.add("CabezalLaser", "Banda de escaneo", "sensor", "negro", plano)
    modelo.add("TapaLaser", "Tapa del escáner", "sensor", "grafito", cilindro(35, 4, 0, 0, altura + 5))
    for i, y in enumerate((-7, 7), 1):
        modelo.add(f"LenteLaser{i}", "Ventana del escáner", "sensor", "lente", cilindro(3.12, 4.5, 29, y, altura, X))
    z = COTAS["altura_camara"] * 1000
    x = COTAS["avance_camara"] * 1000
    camara = redondeada(25, 90, 25, 4.5, x - 12.5, 0, z - 12.5)
    lentes = [(-29, 4.7), (-5, 4.2), (25, 4.7)]
    camara = cortar(camara, [cilindro(r, 5, x - 4.5, y, z, X) for y, r in lentes])
    modelo.add("CamaraRGBD", "Cámara RGB-D · envolvente D435i", "sensor", "aluminio", camara)
    for i, (y, r) in enumerate(lentes, 1):
        modelo.add(f"LenteRGBD{i}", "Óptica frontal RGB-D", "sensor", "lente", cilindro(r - 0.15, 3, x - 4.3, y, z, X))
    # La envolvente de la cámara se instala sobre un puente atornillado al frontal.
    modelo.add(
        "SoporteCamara",
        "Puente frontal para cámara",
        "sensor",
        "grafito",
        cortar(caja(24, 104, 7, x - 22, 0, z - 19.5), agujeros([(x - 14, y) for y in (-22.5, 22.5)], 1.65, z - 20, 9)),
        exportar=True,
    )


def main() -> None:
    """Genera FreeCAD, STEP, STL y mallas a partir de las cotas compartidas."""
    destino = Path(sys.argv[-1]).resolve()
    destino.mkdir(parents=True, exist_ok=True)
    if "--gui" in sys.argv:
        import FreeCADGui as Gui

        Gui.showMainWindow()
    modelo = Trail()
    for construir in (carroceria, traccion, equipos):
        construir(modelo)
    modelo.exportar(destino)
    if not App.GuiUp:
        App.closeDocument(modelo.doc.Name)


if __name__ == "__main__":
    main()
