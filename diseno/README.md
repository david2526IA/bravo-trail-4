# Bravo Trail 4 · revisión mecánica A

El Trail 4 usa cuatro ruedas motrices Ø116 × 36 mm, vía de 304 mm, batalla de 264 mm y cuatro brazos independientes de 62 mm. Cada brazo tiene un recorrido nominal de ±17,19°. El diseño incorpora bolsillos de recorrido en la bandeja inferior, defensas, compartimento de servicio, cámara frontal y LiDAR centrado a 237 mm del plano nominal del suelo.

## Archivos

| Archivo | Contenido |
| --- | --- |
| `Bravo_Trail_4.FCStd` | Ensamblaje nativo en milímetros, con 65 sólidos organizados por subsistema |
| `Bravo_Trail_4.step` | Los mismos sólidos para intercambio CAD |
| `STL/` | 19 sólidos cerrados orientados para revisión y laminado |
| `Trail4_Plano.svg` | Planta, frontal y lateral con cotas de ruedas, vía, batalla y barrido |
| `Bravo_Trail_4.blend` | Tres escenas editables: montaje, despiece y ensayo sobre resalto, con pose y suspensión animadas |
| `Trail4_Portada.png`, `Trail4_Despiece.png`, `Trail4_Pista.png` | Renders Cycles de 1920 × 1080 |
| `Trail4_RGB.png` y `Trail4_Profundidad.png` | Capturas de mensajes ROS del sensor simulado |
| `modelos/` | MJCF autocontenido del Trail 4 |
| `inspeccion.json` | Geometría y comprobación de recorrido del conjunto móvil respecto al chasis |

Se comprueban 13 posiciones por brazo, incluidos ambos extremos. El cálculo BREP midió **3,9 mm de holgura mínima** frente a bandeja, carcasa y tapa para neumáticos, llantas, motores, ejes y brazos. Las formas de los componentes comerciales son envolventes modeladas a partir de sus fichas. Para construir un prototipo, quedan el dimensionado del elemento elástico y la amortiguación, tornillería y cableado definitivos, elección de batería y controladores, y tolerancias bajo carga. Los STL corresponden a esta revisión de diseño.

## Referencias

- Motorreductor Pololu 37D 30:1, eje Ø6 mm, encoder de 1.920 cuentas por vuelta de salida, como referencia de montaje de los cuatro motores. [Producto y plano](https://www.pololu.com/product/4752)
- Envolvente RealSense D435i, 90 × 25 × 25 mm, como referencia de la cámara frontal. El sensor en MuJoCo usa proyección ideal. [Ficha de la cámara](https://www.realsenseai.com/products/depth-camera-d435i/)
- El giro del casco se estima integrando la IMU en el modelo 4×4. Nav2 comprueba avance lineal o angular y emplea un radio conservador de 0,26 m. [PoseProgressChecker de Nav2](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/controller_server_plugins/pose_progress_checker/)

## Regenerar

Desde el repositorio, instala `requirements-3d.txt`. Ejecuta el banco para obtener la trayectoria del resalto. Después usa FreeCAD 1.1.4 y Blender 4.5 en los comandos de diseño.

```bash
python -m rover.banco3d --salida salidas/banco3d
python diseno/trail4_cad.py salidas/trail4
python diseno/trail4_plano.py salidas/trail4/Bravo_Trail_4.FCStd salidas/trail4/Trail4_Plano.svg
blender -b --python-expr "import sys; sys.path.insert(0,'diseno')" \
  --python-exit-code 1 -P diseno/trail4_blender.py -- \
  salidas/trail4/mallas.json salidas/banco3d/trail4_resalto_2.json salidas/trail4
blender -b salidas/trail4/Bravo_Trail_4.blend --python-expr "import sys; sys.path.insert(0,'diseno')" \
  --python-exit-code 1 -P diseno/video_trail4.py -- salidas/trail4 salidas/banco3d/trail4_resalto_2.json
```

Para los colores y la vista isométrica al abrir el CAD, pasa `--gui` a `trail4_cad.py` en un entorno con GUI de FreeCAD. El vídeo usa DejaVu Sans y FFmpeg. La escena de pista reproduce datos de contacto 3D, con iluminación y entorno de presentación.
