"""Renderiza sólo el ensayo del Trail 4 y monta su vídeo en FFmpeg."""

import argparse
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import bpy
from escena import usar_gpu

FPS = 24
INICIO = 2.3
FINAL = 6.5
FUENTE = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def secuencia(salida: Path) -> None:
    """Muestrea la animación existente en la escena de pista."""
    s = bpy.data.scenes["03 · Pista 3D y registro MuJoCo"]
    bpy.context.window.scene = s
    usar_gpu([s])
    s.cycles.denoising_use_gpu = s.cycles.device == "GPU"
    s.cycles.samples = 10
    s.cycles.adaptive_threshold = 0.095
    s.render.use_persistent_data = True
    s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = 1280, 720, 100
    for i in range(math.ceil((FINAL - INICIO) * FPS)):
        frame = (INICIO + i / FPS) * s.render.fps
        s.frame_set(int(frame), subframe=frame % 1)
        s.render.filepath = str(salida / f"trail_{i:04d}.png")
        bpy.ops.render.render(write_still=True)


def codificar(salida: Path, fotogramas: Path, ensayo: dict) -> None:
    """Añade al vídeo del resalto una carátula y las métricas de esa ejecución."""
    if not ensayo["exito"] or ensayo["robot"] != "trail4" or ensayo["pista"] != "resalto":
        raise ValueError("Se necesita un cruce completado del Trail 4 en la pista de resalto")
    portada = salida / "Trail4_Portada.png"
    filtro = (
        "[0:v]scale=1280:720,setsar=1,drawbox=x=0:y=540:w=iw:h=180:color=0x172320@0.80:t=fill,"
        f"drawtext=fontfile={FUENTE}:text='BRAVO TRAIL 4':x=53:y=570:fontsize=48:fontcolor=white,"
        f"drawtext=fontfile={FUENTE}:text='Ensayo de tracción · resalto de 22 mm':x=55:y=640:"
        "fontsize=24:fontcolor=0xa7eac8[a];"
        f"[1:v]setsar=1,drawbox=x=35:y=644:w=420:h=47:color=0x172320@0.89:t=fill,"
        f"drawtext=fontfile={FUENTE}:text='Trayectoria de MuJoCo · tiempo real':x=53:y=655:"
        "fontsize=19:fontcolor=white[b];"
        "[2:v]scale=1280:720,setsar=1,drawbox=x=0:y=532:w=iw:h=188:color=0x172320@0.88:t=fill,"
        f"drawtext=fontfile={FUENTE}:text='Cruce completado':x=52:y=562:fontsize=42:fontcolor=white,"
        f"drawtext=fontfile={FUENTE}:text='Semilla {ensayo['semilla']} · "
        f"{ensayo['ventanas_contacto_casco']} contactos del casco':x=55:y=638:"
        "fontsize=24:fontcolor=0xa7eac8[c];[a][b][c]concat=n=3:v=1:a=0[v]"
    )
    subprocess.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-y",
            "-loop",
            "1",
            "-framerate",
            str(FPS),
            "-t",
            "2.3",
            "-i",
            str(portada),
            "-framerate",
            str(FPS),
            "-i",
            str(fotogramas / "trail_%04d.png"),
            "-loop",
            "1",
            "-framerate",
            str(FPS),
            "-t",
            "2.7",
            "-i",
            str(salida / "Trail4_Pista.png"),
            "-filter_complex_threads",
            "1",
            "-filter_complex",
            filtro,
            "-map",
            "[v]",
            "-c:v",
            "libx264",
            "-crf",
            "18",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(salida / "Ensayo_Trail4.mp4"),
        ],
        check=True,
    )


def main() -> None:
    """Produce el MP4 a partir de la escena de Blender abierta y de su ensayo."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("entrega", type=Path)
    parser.add_argument("ensayo", type=Path)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1 :])
    ensayo = json.loads(args.ensayo.read_text(encoding="utf-8"))
    with tempfile.TemporaryDirectory(prefix="trail4-video-") as carpeta:
        fotogramas = Path(carpeta)
        secuencia(fotogramas)
        codificar(args.entrega, fotogramas, ensayo)


if __name__ == "__main__":
    main()
