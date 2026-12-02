# Bravo Trail 4

Rover 4×4 para ensayos de movilidad. Cuatro brazos de suspensión independientes mantienen las ruedas en contacto con el suelo. La simulación incluye encoders, una IMU, LiDAR y cámara de profundidad. ROS 2 Jazzy conecta los sensores, SLAM Toolbox y Nav2.

## Resultados digitales

| Ensayo | Resultado |
| --- | --- |
| Tracción en cuatro superficies | 12/12 pasadas en tres semillas por escenario |
| Resalto rígido de 22 mm | 3/3; sin contacto del casco |
| Navegación ROS 2 en MuJoCo | Tres objetivos de taller y dos de pasillos; cero contactos |
| Recorrido de suspensión en CAD | 13 posiciones por brazo y 3,9 mm de holgura mínima en las posiciones verificadas |

El vehículo pasa el ensayo de tracción cuando cruza la marca de 2,40 m, con deriva lateral de hasta 0,14 m, balanceo inferior a 25° y sin contacto del casco. El mando sube hasta 0,22 m/s. En navegación, el radio de 0,26 m conserva margen alrededor del chasis. El giro usa encoder e IMU, y el controlador reconoce avance lineal o angular. La cámara RGB-D se usa para inspección, mientras la navegación depende de LiDAR, mapa y odometría.

[Telemetría del banco](evidencia/3d/banco.json) · [Misiones ROS 2](evidencia/3d/nav2.json) · [Diseño mecánico y Blender](../diseno/README.md)

## Reproducir el banco y la navegación

Python 3.12 con MuJoCo 3.5.0. Para la navegación, Ubuntu 24.04 con ROS 2 Jazzy y los paquetes Nav2 y SLAM Toolbox disponibles en el entorno. En el lugar de trabajo de ROS se usan los paquetes de su instalación para `rclpy`, mensajes y TF.

```bash
python3.12 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements-dev.txt -r requirements-3d.txt -r requirements-web.txt
.venv/bin/python -m unittest discover -s tests -v
.venv/bin/python -m rover.banco3d --salida salidas/banco3d
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=72 .venv/bin/python -m rover.evaluar_ros --escenario taller --semilla 2 --rgbd --salida salidas/taller-2
ROS_DOMAIN_ID=72 .venv/bin/python -m rover.evaluar_ros --escenario pasillos --semilla 11 --salida salidas/pasillos-11
.venv/bin/python -m rover.web
```

El panel local se abre en [127.0.0.1:8766](http://127.0.0.1:8766/). Permite iniciar, detener y reproducir misiones del Trail 4. Los resultados incluyen mapa SLAM, poses por instante, objetivo, error final, contactos y el YAML empleado. Usa una carpeta nueva por ejecución.

## Entrega editable

El paquete incluye FreeCAD, STEP, STL, plano acotado, Blender con suspensión animada, vídeo del resalto, capturas RGB-D y las trazas de referencia. Los cinco apartados del CAD separan bastidor, suspensión, electrónica, carrocería y sensores. Las poses de Blender se obtienen del ensayo registrado en MuJoCo.

Pendiente del prototipo físico: contrastar el muelle y la amortiguación bajo carga, cerrar batería y controladores, montar, calibrar y validar sobre terreno real.

[Licencia del código MIT](../LICENSE)

## Verificar los archivos

Desde el código fuente del ZIP, usa la carpeta `fuentes/` y sustituye `salidas/entrega` por `..` en estos comandos. La comprobación de CAD requiere Python con los módulos de FreeCAD. La de vídeo requiere FFmpeg y ffprobe.

```bash
.venv/bin/python -m pip install -r requirements-media.txt
python diseno/verificar_entrega.py salidas/entrega --parte cad
blender -b --python-exit-code 1 -P diseno/verificar_entrega.py -- salidas/entrega --parte blender
.venv/bin/python diseno/verificar_entrega.py salidas/entrega --parte medios
```

El ZIP incluye el informe de las pruebas digitales y un archivo `SHA256SUMS` para comprobar los ficheros extraídos.

## Demostración de portada

La animación de portada usa el intervalo de 2,30 a 6,40 s del MP4 del resalto de 22 mm. El vídeo se genera desde la escena animada con la traza de MuJoCo. El clip es una visualización de la simulación.
