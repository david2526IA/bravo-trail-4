"""Renderiza la versión Trail 4 y anima su suspensión desde el banco MuJoCo."""

import json
import math
import sys
import tomllib
from pathlib import Path

import bpy
from escena import COLORES, area, caja, camara, coleccion, escena, malla_cad, material, texto, usar_gpu, vacio
from mathutils import Vector

RAIZ = Path(__file__).resolve().parents[1]
COTAS = tomllib.loads((RAIZ / "config" / "robots3d.toml").read_text(encoding="utf-8"))["trail4"]
CAPAS = {
    "chasis": (0, 0, 0),
    "ruedas": (0, 0, 0),
    "electronica": (0, 0, 0.079),
    "carcasa": (0, 0, 0.150),
    "sensor": (0, 0, 0.195),
}
COLORES.update(
    {
        "petroleo": ((0.039, 0.265, 0.223), 0.12, 0.32),
        "gris": ((0.36, 0.40, 0.42), 0.58, 0.36),
        "ámbar": ((0.85, 0.345, 0.030), 0.16, 0.29),
    }
)


def modelo(actual: bpy.types.Scene, piezas: list[dict], mallas: dict, mats: dict, abierto: bool = False) -> tuple:
    """Instancia piezas CAD y crea pivotes de suspensión y giro de rueda."""
    grupos = {clave: coleccion(actual, clave.capitalize()) for clave in CAPAS}
    base = vacio(grupos["chasis"], "Base cinemática")
    brazos = {}
    ruedas = {}
    for clave, (x, y) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        eje = x * COTAS["distancia_ejes"] / 2
        y_pos = y * COTAS["via"] / 2
        cuerda = x * COTAS["brazo"]
        giro = vacio(grupos["ruedas"], f"Suspensión {clave + 1}", (eje - cuerda, y_pos, COTAS["radio"]))
        giro.parent = base
        rueda = vacio(grupos["ruedas"], f"Rueda {clave + 1}", (cuerda, 0, 0))
        rueda.parent = giro
        if abierto:
            giro.location.y += 0.047 * y
        brazos[(x, y)], ruedas[(x, y)] = giro, rueda
    for pieza in piezas:
        nombre, grupo = pieza["id"], pieza["grupo"]
        malla, centro = mallas[nombre]
        objeto = bpy.data.objects.new(pieza["nombre"], malla)
        grupos[grupo].objects.link(objeto)
        objeto["FreeCAD"] = nombre
        punto = pieza["pivote"]
        if punto:
            clave = (1 if punto[0] > 0 else -1, 1 if punto[1] > 0 else -1)
            padre = ruedas[clave] if nombre.startswith(("Llanta", "Cubierta", "Cubo", "Eje")) else brazos[clave]
            origen = Vector(punto) * 0.001
            if padre == ruedas[clave]:
                origen.x += clave[0] * COTAS["brazo"]
            objeto.parent, objeto.location = padre, centro - origen
        else:
            objeto.parent = base
            objeto.location = centro + Vector(CAPAS[grupo] if abierto else (0, 0, 0))
    offset = CAPAS["carcasa"][2] if abierto else 0
    texto(
        grupos["carcasa"],
        "BRAVO / TRAIL 4",
        (0.117, 0.057, 0.18215 + offset),
        0.015,
        mats["blanco"],
        (0, 0, math.pi / 2),
        base,
    )
    for lado in (-1, 1):
        texto(
            grupos["carcasa"],
            "TRAIL 4",
            (0.02, 0.1062 * lado, 0.165 + offset),
            0.0105,
            mats["blanco"],
            (math.pi / 2, 0, math.pi if lado > 0 else 0),
            base,
        )
    return base, list(brazos.values()), list(ruedas.values())


def set_estudio(actual: bpy.types.Scene, despiece: bool) -> None:
    """Coloca fondo neutro y luces grandes con reflejos sobre el aluminio."""
    grupo = coleccion(actual, "Cámaras e iluminación")
    suelo = material("Suelo continuo", (0.042, 0.058, 0.071), 0.06, 0.58)
    caja(grupo, "Ciclorama", (0, 0, -0.013), (8, 8, 0.026), suelo, 0)
    objetivo = (0, 0, 0.195 if despiece else 0.110)
    actual.camera = camara(
        grupo,
        "Montaje seccionado" if despiece else "Tres cuartos",
        (0.67, -0.78, 0.50),
        objetivo,
        57,
        1.04 if despiece else 0.71,
    )
    camara(grupo, "Acceso posterior", (-0.65, -0.38, 0.31), (0, 0, 0.115), 51, 0.61)
    area(grupo, "Principal", (0.33, -0.57, 0.77), objetivo, 34, 0.58, (0.98, 0.92, 0.83))
    area(grupo, "Relleno", (0.23, 0.61, 0.42), objetivo, 18, 0.45, (0.77, 0.91, 1.0))
    area(grupo, "Contra", (-0.56, 0.28, 0.58), objetivo, 42, 0.47, (0.62, 0.84, 1.0))
    actual.view_settings.exposure = -1.05


def pista(
    actual: bpy.types.Scene,
    base: bpy.types.Object,
    brazos: list,
    ruedas: list,
    datos: dict,
) -> int:
    """Reproduce la trayectoria, las ruedas y los cuatro resortes del ensayo real."""
    banco = coleccion(actual, "Pista de ensayo · resalto de 22 mm")
    suelo = material("Epoxi de taller", (0.15, 0.17, 0.17), 0.08, 0.53)
    pista_amarilla = material("Amarillo de seguridad", (0.64, 0.32, 0.046), 0, 0.62)
    resalto = material("Goma de canaleta", (0.027, 0.030, 0.031), 0, 0.53)
    pared = material("Hormigón sellado", (0.34, 0.39, 0.37), 0, 0.76)
    mat_banco = material("Banco de ensayo", (0.08, 0.115, 0.122), 0.19, 0.49)
    caja(banco, "Solera", (2.2, 1, -0.060), (4.6, 4, 0.12), suelo, 0)
    caja(banco, "Resalto", (1.55, 1, 0.011), (0.13, 1.14, 0.022), resalto, 0.0007)
    for y in (0.60, 1.40):
        caja(banco, "Demarcación longitudinal", (1.76, y, 0.0007), (2.4, 0.022, 0.0014), pista_amarilla, 0)
    for x in (0.85, 2.40):
        caja(banco, "Línea de medición", (x, 1, 0.0008), (0.019, 0.81, 0.0016), pista_amarilla, 0)
    for i in range(7):
        caja(
            banco, "Inserto antideslizante", (1.55, 0.58 + i * 0.14, 0.0221), (0.061, 0.055, 0.0002), pista_amarilla, 0
        )
    caja(banco, "Pared de fondo", (2.2, 2.02, 1.25), (5, 0.06, 2.5), pared)
    caja(banco, "Banco de instrumentos", (2.58, 1.88, 0.42), (1.2, 0.34, 0.84), mat_banco)
    caja(banco, "Tablero de instrumentos", (2.58, 1.86, 0.859), (1.23, 0.39, 0.035), pared)
    foto = coleccion(actual, "Iluminación y cámaras de pista")
    for x in (0.85, 1.68, 2.55, 3.40):
        # La distribución aumenta la exposición en la zona de medida y deja el fondo más oscuro.
        area(foto, "Luminaria", (x, 0.58, 1.86), (x, 1, 0), 105, 0.80, (0.92, 0.96, 1))
    actual.camera = camara(foto, "Cámara a ras de pista", (2.12, -0.14, 0.36), (1.63, 1.0, 0.112), 53)
    camara(foto, "Vista lateral", (1.55, -0.8, 0.39), (1.55, 1.0, 0.132), 53, 1.5)
    actual.render.fps = 30
    base.rotation_mode = "QUATERNION"
    indice = 1
    for muestra in datos["traza"]:
        frame = max(1, round(muestra["t_s"] * actual.render.fps))
        base.location, base.rotation_quaternion = muestra["xyz"], muestra["wxyz"]
        base.keyframe_insert("location", frame=frame)
        base.keyframe_insert("rotation_quaternion", frame=frame)
        for objeto, inclinacion in zip(brazos, muestra["suspension_rad"], strict=True):
            objeto.rotation_euler.y = inclinacion
            objeto.keyframe_insert("rotation_euler", frame=frame)
        for objeto, vueltas in zip(ruedas, muestra["vueltas_ruedas"], strict=True):
            objeto.rotation_euler.y = vueltas * math.tau
            objeto.keyframe_insert("rotation_euler", frame=frame)
        if abs(muestra["xyz"][0] - 1.61) < 0.012:
            indice = frame
    for obj in (base, *brazos, *ruedas):
        for curva in obj.animation_data.action.fcurves:
            for clave in curva.keyframe_points:
                clave.interpolation = "LINEAR"
    actual.frame_end = frame
    return indice


def main() -> None:
    """Entrega un archivo editable con tres escenas y sus renders Cycles."""
    origen, traza, destino = map(Path, sys.argv[sys.argv.index("--") + 1 :])
    piezas = json.loads(origen.read_text(encoding="utf-8"))
    datos = json.loads(traza.read_text(encoding="utf-8"))
    inicial = bpy.context.scene
    mats = {n: material(n, *p) for n, p in COLORES.items()}
    mallas = {p["id"]: malla_cad(p, mats[p["color"]]) for p in piezas}
    portada = escena("01 · Trail 4 montado", (0.36, 0.43, 0.49), 112)
    modelo(portada, piezas, mallas, mats)
    set_estudio(portada, False)
    corte = escena("02 · Despiece y suspensión", (0.42, 0.48, 0.53), 96)
    modelo(corte, piezas, mallas, mats, abierto=True)
    set_estudio(corte, True)
    circuito = escena("03 · Pista 3D y registro MuJoCo", (0.39, 0.43, 0.48), 96)
    base, brazos, ruedas = modelo(circuito, piezas, mallas, mats)
    circuito.frame_set(pista(circuito, base, brazos, ruedas, datos))
    circuito.view_settings.exposure = -0.55
    bpy.data.scenes.remove(inicial)
    usar_gpu([portada, corte, circuito])
    bpy.context.window.scene = portada
    for vista in bpy.context.screen.areas:
        if vista.type == "VIEW_3D":
            vista.spaces.active.region_3d.view_perspective = "CAMERA"
    bpy.ops.wm.save_as_mainfile(filepath=str((destino / "Bravo_Trail_4.blend").resolve()), compress=True)
    for actual, nombre in ((portada, "Trail4_Portada"), (corte, "Trail4_Despiece"), (circuito, "Trail4_Pista")):
        bpy.context.window.scene = actual
        actual.render.filepath = str((destino / f"{nombre}.png").resolve())
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
