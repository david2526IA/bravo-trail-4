"""Lanza y limpia una evaluación independiente de ROS 2 Jazzy."""

import argparse
import os
import shutil
import signal
import subprocess
import sys
from contextlib import suppress
from pathlib import Path

from rover.perfil import MOTOR_PREDETERMINADO, MOTORES, RGBD, ROBOT

RAIZ = Path(__file__).resolve().parents[1]
ESCENARIOS = ("taller", "pasillos")
ESPERA_CIERRE_S = 7


def detener(proceso: subprocess.Popen) -> None:
    """Solicita el cierre del árbol y escala si algún nodo no responde."""
    if proceso.poll() is not None:
        return
    proceso.send_signal(signal.SIGINT)
    try:
        proceso.wait(timeout=ESPERA_CIERRE_S)
    except subprocess.TimeoutExpired:
        with suppress(ProcessLookupError):
            os.killpg(proceso.pid, signal.SIGKILL)
        proceso.wait()


def ejecutar(
    escenario: str,
    semilla: int,
    factor: float,
    directorio: Path,
    slam: Path | None = None,
    *,
    robot: str = ROBOT,
    motor: str = MOTOR_PREDETERMINADO,
    rgbd: bool = False,
) -> int:
    """Ejecuta la pila y guarda dos registros de texto además del resultado en JSON."""
    directorio = directorio.resolve()
    directorio.mkdir(parents=True, exist_ok=True)
    ros2 = shutil.which("ros2")
    if ros2 is None:
        raise SystemExit("Carga el entorno ROS 2 Jazzy antes de ejecutar la misión")
    entorno = os.environ.copy()
    entorno.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    entorno["PYTHONUNBUFFERED"] = "1"
    entorno["PYTHONPATH"] = os.pathsep.join(filter(None, (str(RAIZ), entorno.get("PYTHONPATH"))))
    copia_slam = directorio / "slam.yaml"
    shutil.copyfile(slam or RAIZ / "config" / "slam.yaml", copia_slam)
    with (directorio / "ros.log").open("w") as log_ros, (directorio / "mision.log").open("w") as log_mision:
        pila = subprocess.Popen(
            [
                sys.executable,
                ros2,
                "launch",
                "./launch/rover.launch.py",
                f"escenario:={escenario}",
                f"semilla:={semilla}",
                f"factor_tiempo:={factor}",
                f"robot:={robot}",
                f"motor:={motor}",
                f"rgbd:={str(rgbd).lower()}",
                f"slam_params_file:={copia_slam}",
            ],
            cwd=RAIZ,
            env=entorno,
            stdout=log_ros,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        mision = None
        try:
            mision = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    "rover.mision_ros",
                    "--apagar-pila",
                    "--escenario",
                    escenario,
                    "--semilla",
                    str(semilla),
                    "--robot",
                    robot,
                    "--motor",
                    motor,
                    "--salida",
                    str(directorio / "resultado.json"),
                    "--estado",
                    str(directorio / "estado.json"),
                ],
                cwd=RAIZ,
                env=entorno,
                stdout=log_mision,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            return mision.wait()
        finally:
            if mision is not None:
                detener(mision)
            detener(pila)


def main() -> None:
    """Lee la configuración de una ejecución y devuelve su código de resultado."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--escenario", choices=ESCENARIOS, default="taller")
    parser.add_argument("--semilla", type=int, default=2)
    parser.add_argument("--robot", choices=(ROBOT,), default=ROBOT)
    parser.add_argument("--motor", choices=MOTORES, default=MOTOR_PREDETERMINADO)
    parser.add_argument(
        "--rgbd", action="store_true", help="Publica color y profundidad óptica" if RGBD else argparse.SUPPRESS
    )
    parser.add_argument("--factor", type=float, default=3.0)
    parser.add_argument("--salida", type=Path, required=True)
    parser.add_argument("--slam", type=Path, help="YAML alternativo de SLAM Toolbox")
    args = parser.parse_args()
    if args.rgbd and not RGBD:
        parser.error("Este rover carece de cámara RGB-D en simulación")
    if args.semilla < 0 or not 0.25 <= args.factor <= 5.0:
        parser.error("Se requiere semilla no negativa y factor entre 0,25 y 5")
    if args.slam is not None and not args.slam.is_file():
        parser.error("El YAML de SLAM indicado no existe")
    if args.salida.exists() and any(args.salida.iterdir()):
        parser.error("Usa una carpeta de salida vacía para conservar las ejecuciones anteriores")
    try:
        raise SystemExit(
            ejecutar(
                args.escenario,
                args.semilla,
                args.factor,
                args.salida,
                args.slam,
                robot=args.robot,
                motor=args.motor,
                rgbd=args.rgbd,
            )
        )
    except KeyboardInterrupt:
        raise SystemExit(130) from None


if __name__ == "__main__":
    main()
