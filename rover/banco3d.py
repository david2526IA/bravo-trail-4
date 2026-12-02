"""Evalúa el rover en cuatro pistas y guarda la telemetría reproducible."""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from rover.fisica import PERFILES, PISTAS, Planta
from rover.modelo import normalizar

DT = 0.05
DURACION = 9.0
ACELERACION_S = 0.75
VELOCIDAD = 0.22
ORIGEN = (0.85, 1.0)
META_X = 2.40
MAX_ERROR_LATERAL = 0.14
SEMILLAS = (2, 11, 23)


def ensayo(robot: str, pista: str, semilla: int, *, altura_resalto: float = 0.022) -> dict:
    """Ejecuta el mismo mando de avance, con corrección de rumbo por giroscopio."""
    rng = np.random.default_rng(semilla)
    inicial = (*[p + rng.uniform(-0.004, 0.004) for p in ORIGEN], rng.uniform(-0.017, 0.017))
    planta = Planta(robot, pista, semilla, inicial, altura_resalto=altura_resalto)
    rumbo_relativo = 0.0
    traza = []
    for paso in range(round(DURACION / DT)):
        t = paso * DT
        perfil = min(1.0, t / ACELERACION_S)
        planta.avanzar(VELOCIDAD * perfil, float(np.clip(-2.2 * rumbo_relativo, -0.5, 0.5)), DT)
        giro, _ = planta.imu()
        rumbo_relativo = normalizar(rumbo_relativo + giro[2] * DT)
        pos, cuat = planta.pose()
        roll, pitch, yaw = planta.orientacion()
        traza.append(
            {
                "t_s": round(t + DT, 3),
                "xyz": pos.tolist(),
                "wxyz": cuat.tolist(),
                "roll_deg": math.degrees(roll),
                "pitch_deg": math.degrees(pitch),
                "yaw_deg": math.degrees(yaw),
                "suspension_rad": planta.d.qpos[planta.indice_suspension].tolist(),
                "vueltas_ruedas": ((planta.d.qpos[planta.direcciones] - planta.encoders_cero) / math.tau).tolist(),
                "contacto_casco": planta.suelo_tocado,
            }
        )
    final = traza[-1]["xyz"]
    avance = final[0] - inicial[0]
    deriva = max(abs(m["xyz"][1] - inicial[1]) for m in traza)
    contacto = sum(m["contacto_casco"] for m in traza)
    max_inclinacion = max(abs(m["pitch_deg"]) for m in traza)
    max_balanceo = max(abs(m["roll_deg"]) for m in traza)
    rango_suspension = [
        max(m["suspension_rad"][i] for m in traza) - min(m["suspension_rad"][i] for m in traza)
        for i in range(len(planta.indice_suspension))
    ]
    planta.cerrar()
    return {
        "robot": robot,
        "pista": pista,
        "semilla": semilla,
        "exito": bool(final[0] >= META_X and deriva <= MAX_ERROR_LATERAL and not contacto and max_balanceo < 25),
        "avance_m": avance,
        "altura_final_m": final[2],
        "deriva_max_m": deriva,
        "max_pitch_grados": max_inclinacion,
        "max_roll_grados": max_balanceo,
        "ventanas_contacto_casco": contacto,
        "excursion_suspension_rad": rango_suspension,
        "traza": traza,
    }


def main() -> None:
    """Escribe resultados y trazas para todas las combinaciones solicitadas."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--salida", type=Path, required=True)
    parser.add_argument("--semillas", type=int, nargs="+", default=SEMILLAS)
    parser.add_argument("--pistas", choices=PISTAS, nargs="+", default=PISTAS)
    parser.add_argument("--robots", choices=tuple(PERFILES), nargs="+", default=tuple(PERFILES))
    args = parser.parse_args()
    args.salida.mkdir(parents=True, exist_ok=True)
    filas = []
    for robot in args.robots:
        for pista in args.pistas:
            for semilla in args.semillas:
                datos = ensayo(robot, pista, semilla)
                archivo = args.salida / f"{robot}_{pista}_{semilla}.json"
                archivo.write_text(json.dumps(datos, allow_nan=False, separators=(",", ":")) + "\n")
                ficha = {k: v for k, v in datos.items() if k != "traza"}
                filas.append(ficha)
                print(json.dumps(ficha, allow_nan=False, ensure_ascii=False))
    (args.salida / "resumen.json").write_text(json.dumps(filas, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
