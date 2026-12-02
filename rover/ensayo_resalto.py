"""Mide la sensibilidad del rover a la altura de un resalto rígido."""

import argparse
import csv
import json
from pathlib import Path

from rover.perfil import ROBOT

ALTURAS = (0, 5, 10, 15, 22, 30, 40, 50)
SEMILLAS = (17, 29, 41)


def medir(alturas: list[int] | tuple[int, ...], semillas: list[int] | tuple[int, ...]) -> dict:
    """Evalúa la misma orden de velocidad con alturas y perturbaciones explícitas."""
    from rover.banco3d import ensayo

    ensayos = []
    for altura in alturas:
        for semilla in semillas:
            r = ensayo(ROBOT, "resalto", semilla, altura_resalto=altura / 1000)
            ensayos.append(
                {
                    "altura_mm": altura,
                    "semilla": semilla,
                    "cruce_valido": r["exito"],
                    "x_final_m": r["traza"][-1]["xyz"][0],
                    "avance_m": r["avance_m"],
                    "deriva_max_m": r["deriva_max_m"],
                    "balanceo_max_deg": r["max_roll_grados"],
                    "ventanas_contacto_casco": r["ventanas_contacto_casco"],
                }
            )
    resumen = []
    for altura in alturas:
        fila = [x for x in ensayos if x["altura_mm"] == altura]
        resumen.append(
            {
                "altura_mm": altura,
                "validos": sum(x["cruce_valido"] for x in fila),
                "total": len(fila),
                "avance_min_m": min(x["avance_m"] for x in fila),
                "deriva_max_m": max(x["deriva_max_m"] for x in fila),
                "ventanas_contacto_casco": sum(x["ventanas_contacto_casco"] for x in fila),
            }
        )
    return {"robot": ROBOT, "semillas": list(semillas), "resultados_por_altura": resumen, "ensayos": ensayos}


def main() -> None:
    """Guarda resultados por intento, agregados por altura y una tabla CSV."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--salida", required=True, type=Path)
    parser.add_argument("--alturas-mm", nargs="+", type=int, default=ALTURAS)
    parser.add_argument("--semillas", nargs="+", type=int, default=SEMILLAS)
    args = parser.parse_args()
    if any(not 0 <= a <= 100 for a in args.alturas_mm) or any(s < 0 for s in args.semillas):
        parser.error("Se esperan alturas entre 0 y 100 mm y semillas no negativas")
    if len(set(args.alturas_mm)) != len(args.alturas_mm) or len(set(args.semillas)) != len(args.semillas):
        parser.error("Las alturas y las semillas deben ser únicas")
    resultado = medir(args.alturas_mm, args.semillas)
    args.salida.mkdir(parents=True, exist_ok=True)
    (args.salida / "resalto.json").write_text(json.dumps(resultado, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    filas = resultado["resultados_por_altura"]
    with (args.salida / "resalto.csv").open("w", newline="", encoding="utf-8") as fichero:
        tabla = csv.DictWriter(fichero, fieldnames=list(filas[0]))
        tabla.writeheader()
        tabla.writerows(filas)
    for fila in filas:
        print(f"{fila['altura_mm']:3d} mm  {fila['validos']}/{fila['total']} cruces válidos")


if __name__ == "__main__":
    main()
