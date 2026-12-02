"""Verifica los sólidos, la animación y el vídeo de un rover Bravo."""

import argparse
import json
import math
import subprocess
import sys
import tomllib
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]
PERFIL = next(iter(tomllib.loads((RAIZ / "config/robots3d.toml").read_text(encoding="utf-8"))))
TRAIL = PERFIL == "trail4"
MODELO = "Bravo_Trail_4" if TRAIL else "Bravo_Rover_G11"
PREFIJO = "Trail4" if TRAIL else "G11"
DIMENSIONES = (65, 65, 19) if TRAIL else (84, 127, 12)


def exigir(condicion: bool, mensaje: str) -> None:
    """Detiene la verificación con el nombre de la prueba fallida."""
    if not condicion:
        raise ValueError(mensaje)


def leer(archivo: Path) -> dict:
    """Lee metadatos estructurados de la entrega."""
    return json.loads(archivo.read_text(encoding="utf-8"))


def cad(d: Path) -> dict:
    """Comprueba sólidos BREP, volumen de intercambio y mallas cerradas."""
    import FreeCAD as App
    import Mesh
    import Part

    doc = App.openDocument(str(d / f"{MODELO}.FCStd"))
    try:
        ids = {p["id"] for p in json.loads((d / "mallas.json").read_text(encoding="utf-8"))}
        piezas = [o for o in doc.Objects if o.Name in ids]
        exigir(len(piezas) == len(ids) == DIMENSIONES[0], f"Componentes esperados: {len(piezas)}")
        for p in piezas:
            exigir(p.Shape.isValid() and bool(p.Shape.Solids), f"Sólido inválido: {p.Name}")
        step = Part.read(str(d / f"{MODELO}.step"))
        exigir(step.isValid() and len(step.Solids) == DIMENSIONES[1], "STEP inválido o incompleto")
        volumen = sum(p.Shape.Volume for p in piezas)
        exigir(math.isclose(step.Volume, volumen, rel_tol=1e-6), "El volumen del STEP difiere del CAD")
        stl = sorted((d / "STL").glob("*.stl"))
        exigir(len(stl) == DIMENSIONES[2], "Cantidad de STL incorrecta")
        for p in stl:
            malla = Mesh.Mesh(str(p))
            exigir(malla.isSolid() and malla.CountFacets > 0 and abs(malla.BoundBox.ZMin) < 0.02, f"STL: {p.name}")
        return {
            "freecad": ".".join(App.Version()[:3]),
            "piezas": len(piezas),
            "solidos_step": len(step.Solids),
            "stl_cerrados": len(stl),
        }
    finally:
        App.closeDocument(doc.Name)


def blender(d: Path) -> dict:
    """Comprueba las tres escenas y las poses clave contra la traza."""
    import bpy
    from mathutils import Vector

    bpy.ops.wm.open_mainfile(filepath=str(d / f"{MODELO}.blend"))
    referencias = json.loads((d / "mallas.json").read_text(encoding="utf-8"))
    ids = {p["id"] for p in referencias}
    exigir(len(bpy.data.scenes) == 3 and len(ids) == DIMENSIONES[0], "Faltan escenas o piezas")
    for s in bpy.data.scenes:
        exigir(s.camera is not None, f"Falta cámara en {s.name}")
        exigir({o["FreeCAD"] for o in s.objects if "FreeCAD" in o} == ids, f"Geometría incorrecta en {s.name}")
    s = next(s for s in bpy.data.scenes if s.name.startswith("03"))
    bpy.context.window.scene = s
    objeto = next(
        o
        for o in s.objects
        if o.type == "EMPTY"
        and o.animation_data
        and any(c.data_path == "location" for c in o.animation_data.action.fcurves)
    )
    traza = leer(d / "ensayos" / ("resalto-2.json" if TRAIL else "taller-2d.json"))["traza"]
    inicio = traza[0]["t_s"]
    maximo = 0.0
    for muestra in traza:
        f = max(1, round(muestra["t_s"] * 30)) if TRAIL else round((muestra["t_s"] - inicio) * 30) + 1
        posicion = muestra["xyz"] if TRAIL else (*muestra["real"][:2], 0)
        s.frame_set(f)
        depsgraph = s.view_layers[0].depsgraph
        maximo = max(maximo, (objeto.evaluated_get(depsgraph).location - Vector(posicion)).length)
    exigir(maximo < 0.000002, f"La base difiere de su traza: {maximo} m")
    if TRAIL:
        pivotes = [o for o in s.objects if o.name.startswith("Suspensión") and o.animation_data]
        exigir(len(pivotes) == 4, "Faltan pivotes de suspensión")
        for muestra in traza:
            s.frame_set(max(1, round(muestra["t_s"] * 30)))
            depsgraph = s.view_layers[0].depsgraph
            for esperado, o in zip(muestra["suspension_rad"], sorted(pivotes, key=lambda o: o.name), strict=True):
                exigir(
                    abs(o.evaluated_get(depsgraph).rotation_euler.y - esperado) < 2e-6,
                    "Una articulación difiere de la traza",
                )
    return {
        "blender": bpy.app.version_string,
        "escenas": len(bpy.data.scenes),
        "muestras": len(traza),
        "error_posicion_max_mm": maximo * 1000,
    }


def medios(d: Path) -> dict:
    """Comprueba la lectura del vídeo, las imágenes y el modelo autocontenido."""
    import mujoco
    from PIL import Image

    videos = list(d.glob("Ensayo_*.mp4"))
    exigir(len(videos) == 1, "Se esperaba un vídeo de este rover")
    video = videos[0]
    subprocess.run(["ffmpeg", "-v", "error", "-xerror", "-i", str(video), "-f", "null", "-"], check=True)
    datos = subprocess.check_output(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=codec_name,width,height,nb_frames,duration",
            "-of",
            "json",
            str(video),
        ],
        text=True,
    )
    pista = json.loads(datos)["streams"][0]
    exigir(pista["codec_name"] == "h264" and int(pista["nb_frames"]) > 0, "Vídeo H.264 inválido")
    imagenes = sorted(d.glob(f"{PREFIJO}_*.png"))
    exigir(len(imagenes) == (5 if TRAIL else 4), "Faltan imágenes de entrega")
    for p in imagenes:
        with Image.open(p) as im:
            im.verify()
    m = mujoco.MjModel.from_xml_path(str(d / f"{MODELO}.xml"))
    exigir(m.nu == (4 if TRAIL else 2), "Número de actuadores incorrecto")
    exigir(m.ncam == int(TRAIL), "Número de sensores de cámara incorrecto")
    return {"imagenes": len(imagenes), "mujoco": mujoco.__version__, "actuadores": m.nu, "video": pista}


def main() -> None:
    """Ejecuta solo las pruebas del entorno indicado."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("entrega", type=Path)
    parser.add_argument("--parte", choices=("cad", "blender", "medios"), required=True)
    parser.add_argument("--informe", type=Path)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else None)
    prueba = {"cad": cad, "blender": blender, "medios": medios}[args.parte]
    resultado = json.dumps(prueba(args.entrega.resolve()), indent=2, ensure_ascii=False) + "\n"
    if args.informe:
        args.informe.write_text(resultado, encoding="utf-8")
    print(resultado, end="")


if __name__ == "__main__":
    main()
