# Bravo Trail 4

Rover 4×4 con suspensión independiente para estudiar el paso sobre obstáculos. ROS 2 Jazzy publica LiDAR, IMU, encoders y RGB-D en simulación.

![Trail 4 cruza el resalto de 22 mm con la suspensión animada desde MuJoCo](media/Demo.gif)

[Ver el vídeo y descargar CAD y Blender](https://github.com/david2526IA/bravo-trail-4/releases/latest) · [Ver las misiones ROS 2 en 3D](docs/evidencia/3d/nav2.json)

## Resultado

El Trail 4 completó tres objetivos de taller y dos de pasillos sin contactos. En el barrido de altura completó las tres repeticiones hasta **30 mm**. A **40 mm** completó una de tres y a 50 mm ninguna.

<details>
<summary>Resultados completos de las 24 pasadas</summary>

| Altura del borde | Cruces válidos |
| --- | ---: |
| 0 mm | 3/3 |
| 5 mm | 3/3 |
| 10 mm | 3/3 |
| 15 mm | 3/3 |
| 22 mm | 3/3 |
| 30 mm | 3/3 |
| 40 mm | 1/3 |
| 50 mm | 0/3 |

</details>

El ensayo usa un borde rígido y cuadrado, un mando de avance de hasta 0,22 m/s y tres semillas nuevas distintas de las del banco anterior. Para contar como cruce debe superar la marca de 2,40 m, mantener la deriva lateral en 0,14 m o menos y evitar contacto del chasis y balanceo excesivo. El resultado depende del perfil del borde, la adherencia y las inercias del modelo. Queda pendiente medir esos parámetros en el prototipo.

## Reproducir

Desde el repositorio, con Python 3.12. El barrido funciona por CPU y sin ROS 2.

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt -r requirements-3d.txt
MUJOCO_GL=disable .venv/bin/python -m rover.ensayo_resalto --salida salidas/resalto
```

El comando guarda resultados por intento e incluye avance, deriva, balanceo y contactos. [JSON con los 24 intentos](docs/evidencia/3d/resalto.json) · [Tabla CSV](docs/evidencia/3d/resalto.csv)

El [manual](docs/manual.md) explica la navegación con ROS 2 Jazzy y cómo reproducir las entregas. La [guía de diseño](diseno/README.md) documenta las piezas editables y cómo regenerar el CAD y Blender.

[MIT para el código](LICENSE)

**Autor** [David (@david2526IA)](https://github.com/david2526IA)
