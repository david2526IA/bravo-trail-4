"""Sirve el panel local de control, telemetría y reproducción del rover."""

import argparse
import json
import shutil
import signal
import subprocess
import sys
import threading
import uuid
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from datetime import datetime
from importlib.util import find_spec
from pathlib import Path
from typing import Literal

import uvicorn
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field
from starlette.middleware.trustedhost import TrustedHostMiddleware
from starlette.staticfiles import StaticFiles

from rover.config import cargar
from rover.escenarios import cargar_escenario
from rover.evaluar_ros import ESCENARIOS, RAIZ
from rover.perfil import MOTOR_PREDETERMINADO, NOMBRE, ROBOT

STATIC = Path(__file__).with_name("static")
MUNDO = cargar()["mundo"]
CATALOGO = {nombre: cargar_escenario(nombre, MUNDO).objetivos for nombre in ESCENARIOS}
ETIQUETAS = {"taller": "Taller", "pasillos": "Pasillos"}
ARCHIVO_TRABAJO = "solicitud.json"
RESULTADO = "resultado.json"
ACTIVO = "estado.json"
LIMITE_HISTORIAL = 40
BANCO = RAIZ / "docs" / "evidencia" / "3d" / "banco.json"


class Solicitud(BaseModel):
    """Parámetros que el usuario puede seleccionar desde el panel."""

    escenario: Literal["taller", "pasillos"] = "taller"
    semilla: int = Field(default=2, ge=0, le=2**31 - 1)
    robot: Literal["trail4"] = ROBOT
    motor: Literal["mujoco"] = MOTOR_PREDETERMINADO


def leer(ruta: Path) -> dict | None:
    """Lee un resultado si ya se escribió por completo."""
    try:
        return json.loads(ruta.read_text(encoding="utf-8"))
    except (FileNotFoundError, json.JSONDecodeError):
        return None


class Ejecuciones:
    """Gestiona una misión del panel a la vez y conserva las ejecuciones anteriores."""

    def __init__(self, directorio: Path) -> None:
        """Prepara el índice local de ejecuciones."""
        self.directorio = directorio.resolve()
        self.directorio.mkdir(parents=True, exist_ok=True)
        self.mutex = threading.Lock()
        self.activo: tuple[Path, subprocess.Popen] | None = None

    def actualizar(self) -> None:
        """Persiste el código de salida cuando el supervisor termina."""
        if self.activo is None:
            return
        ruta, proceso = self.activo
        codigo = proceso.poll()
        if codigo is not None:
            (ruta / "salida.json").write_text(json.dumps({"codigo": codigo}), encoding="utf-8")
            self.activo = None

    def iniciar(self, solicitud: Solicitud) -> str:
        """Lanza la misión en una carpeta nueva con argumentos explícitos."""
        with self.mutex:
            self.actualizar()
            if self.activo is not None:
                raise HTTPException(409, "Ya hay una misión en marcha")
            if solicitud.motor == "mujoco" and find_spec("mujoco") is None:
                raise HTTPException(503, "Instala requirements-3d.txt para el modo MuJoCo")
            if shutil.which("ros2") is None:
                raise HTTPException(503, "Carga el entorno ROS 2 Jazzy para iniciar una misión")
            uid = f"mision-{uuid.uuid4().hex[:12]}"
            ruta = self.directorio / uid
            almacen = ruta / "datos"
            ruta.mkdir()
            (ruta / ARCHIVO_TRABAJO).write_text(solicitud.model_dump_json(), encoding="utf-8")
            with (ruta / "supervisor.log").open("w", encoding="utf-8") as log:
                proceso = subprocess.Popen(
                    [
                        sys.executable,
                        "-m",
                        "rover.evaluar_ros",
                        "--escenario",
                        solicitud.escenario,
                        "--semilla",
                        str(solicitud.semilla),
                        "--salida",
                        str(almacen),
                        "--robot",
                        solicitud.robot,
                        "--motor",
                        solicitud.motor,
                    ],
                    cwd=RAIZ,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                )
            self.activo = ruta, proceso
            return uid

    def parar(self, esperar: bool = False) -> None:
        """Pide al supervisor que cierre sus nodos y guarde la sesión."""
        with self.mutex:
            self.actualizar()
            if self.activo is None:
                return
            ruta, proceso = self.activo
            if not (ruta / "cancelada.json").exists():
                (ruta / "cancelada.json").write_text("{}", encoding="utf-8")
                proceso.send_signal(signal.SIGINT)
            if esperar:
                proceso.wait(timeout=20)
                self.actualizar()

    def estado(self, seleccion: str | None) -> dict:
        """Devuelve el historial y un solo conjunto de telemetría."""
        with self.mutex:
            self.actualizar()
            identificador_activo = self.activo[0].name if self.activo else None
            rutas = sorted(
                (p for p in self.directorio.iterdir() if p.is_dir() and not p.is_symlink()),
                key=lambda p: p.stat().st_mtime,
                reverse=True,
            )
            historial = []
            datos = None
            for ruta in rutas:
                almacen = ruta / "datos"
                solicitud = leer(ruta / ARCHIVO_TRABAJO)
                resultado = leer((almacen if solicitud else ruta) / RESULTADO)
                if solicitud is None and (resultado is None or ruta.name == "diseno"):
                    continue
                ficha = solicitud or resultado
                escenario, semilla = ficha.get("escenario"), ficha.get("semilla")
                robot, motor = ficha.get("robot", ROBOT), ficha.get("motor", MOTOR_PREDETERMINADO)
                if robot != ROBOT or escenario not in CATALOGO or not isinstance(semilla, int):
                    continue
                cancelada = (ruta / "cancelada.json").exists()
                if ruta.name == identificador_activo:
                    estado = "deteniendo" if cancelada else "en curso"
                elif cancelada:
                    estado = "detenida"
                elif resultado and not resultado.get("error") and resultado.get("resultados"):
                    estado = "completa" if all(r["exito"] for r in resultado["resultados"]) else "parcial"
                else:
                    estado = "fallida"
                momento = datetime.fromtimestamp(ruta.stat().st_mtime).astimezone().isoformat()
                historial.append(
                    {
                        "id": ruta.name,
                        "estado": estado,
                        "escenario": escenario,
                        "semilla": semilla,
                        "momento": momento,
                        "robot": robot,
                        "motor": motor,
                    }
                )
                if ruta.name == seleccion or seleccion is None and datos is None:
                    datos = resultado or leer(almacen / ACTIVO) or {}
                    datos.update(
                        {
                            "id": ruta.name,
                            "escenario": escenario,
                            "semilla": semilla,
                            "estado": estado,
                            "objetivos": CATALOGO[escenario],
                            "robot": robot,
                            "motor": motor,
                        }
                    )
                    if estado == "fallida" and not datos.get("error"):
                        datos["error"] = (
                            "La misión terminó antes de publicar un resultado. Revisa sus registros locales."
                        )
                if len(historial) >= LIMITE_HISTORIAL:
                    break
            return {
                "activo": identificador_activo,
                "historial": historial,
                "datos": datos,
                "mundo": {"ancho": MUNDO["ancho"], "alto": MUNDO["alto"]},
            }


def crear_app(directorio: Path) -> FastAPI:
    """Crea un panel local con su propia carpeta de historial."""
    ejecuciones = Ejecuciones(directorio)

    @asynccontextmanager
    async def ciclo(_app: FastAPI) -> AsyncIterator[None]:
        """Cierra las misiones del panel cuando se detiene el servidor."""
        yield
        ejecuciones.parar(esperar=True)

    app = FastAPI(title=NOMBRE, lifespan=ciclo)
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=["localhost", "127.0.0.1"])
    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    @app.get("/")
    def portada() -> FileResponse:
        """Entrega la interfaz única del panel."""
        return FileResponse(STATIC / "index.html")

    @app.get("/api/estado")
    def estado(id: str | None = None) -> dict:
        """Consulta junto al historial la sesión activa o una sesión elegida."""
        return ejecuciones.estado(id)

    @app.get("/api/banco3d")
    def banco() -> FileResponse:
        """Sirve las pruebas físicas registradas para este modelo."""
        if not BANCO.is_file():
            raise HTTPException(404, "El informe del banco 3D no está disponible")
        return FileResponse(BANCO, media_type="application/json")

    @app.post("/api/mision", status_code=201)
    def iniciar(solicitud: Solicitud) -> dict:
        """Inicia una misión local y devuelve su identificador de historial."""
        return {"id": ejecuciones.iniciar(solicitud)}

    @app.delete("/api/mision")
    def parar() -> dict:
        """Detiene la misión controlada por el panel."""
        ejecuciones.parar()
        return {"ok": True}

    return app


def main() -> None:
    """Arranca Uvicorn en la interfaz de bucle local."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--puerto", type=int, default=8766)
    parser.add_argument("--salidas", type=Path, default=RAIZ / "salidas")
    args = parser.parse_args()
    uvicorn.run(crear_app(args.salidas), host="127.0.0.1", port=args.puerto, access_log=False)


if __name__ == "__main__":
    main()
