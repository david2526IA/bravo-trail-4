"""Primitivas de escena del diseño del Trail 4."""

import math

import bmesh
import bpy
from mathutils import Vector

MM = 0.001


COLORES = {
    "grafito": ((0.048, 0.059, 0.071), 0.0, 0.42),
    "naranja": ((0.65, 0.106, 0.020), 0.0, 0.37),
    "aluminio": ((0.54, 0.58, 0.61), 0.78, 0.30),
    "acero": ((0.26, 0.30, 0.33), 0.88, 0.28),
    "goma": ((0.023, 0.026, 0.029), 0.0, 0.61),
    "verde": ((0.027, 0.135, 0.087), 0.12, 0.38),
    "morado": ((0.126, 0.068, 0.194), 0.15, 0.44),
    "azul": ((0.038, 0.076, 0.20), 0.1, 0.37),
    "negro": ((0.024, 0.029, 0.034), 0.0, 0.36),
    "lente": ((0.023, 0.10, 0.12), 0.45, 0.17),
    "laton": ((0.55, 0.36, 0.135), 0.72, 0.29),
    "rojo": ((0.54, 0.021, 0.011), 0.03, 0.40),
    "blanco": ((0.83, 0.84, 0.79), 0.04, 0.47),
}


def coleccion(escena: bpy.types.Scene, name: str) -> bpy.types.Collection:
    """Crea un grupo visible en el árbol de la escena."""
    grupo = bpy.data.collections.new(name)
    escena.collection.children.link(grupo)
    return grupo


def material(nombre: str, color: tuple, metal: float, rugosidad: float) -> bpy.types.Material:
    """Genera PBR con microtextura procedural a escala física."""
    mat = bpy.data.materials.new(nombre)
    mat.diffuse_color = (*color, 1)
    mat.use_nodes = True
    nodos, enlaces = mat.node_tree.nodes, mat.node_tree.links
    bsdf = nodos.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1)
    bsdf.inputs["Metallic"].default_value = metal
    bsdf.inputs["Roughness"].default_value = rugosidad
    if nombre in ("grafito", "naranja", "goma", "aluminio", "Hormigón sellado", "Epoxi de taller", "Contrachapado"):
        coordenadas = nodos.new("ShaderNodeTexCoord")
        ruido = nodos.new("ShaderNodeTexNoise")
        ruido.inputs["Scale"].default_value = 3800 if nombre in COLORES else 320
        ruido.inputs["Detail"].default_value = 2.4
        enlaces.new(coordenadas.outputs["Object"], ruido.inputs["Vector"])
        relieve = nodos.new("ShaderNodeBump")
        relieve.inputs["Strength"].default_value = 0.17 if nombre in COLORES else 0.23
        relieve.inputs["Distance"].default_value = 0.00006 if nombre in COLORES else 0.0010
        if nombre in ("grafito", "naranja"):
            capas = nodos.new("ShaderNodeTexWave")
            capas.bands_direction = "Z"
            capas.inputs["Scale"].default_value = 3300
            mezcla = nodos.new("ShaderNodeMixRGB")
            mezcla.inputs[0].default_value = 0.24
            enlaces.new(coordenadas.outputs["Object"], capas.inputs["Vector"])
            enlaces.new(ruido.outputs["Fac"], mezcla.inputs[1])
            enlaces.new(capas.outputs["Fac"], mezcla.inputs[2])
            enlaces.new(mezcla.outputs[0], relieve.inputs["Height"])
        else:
            enlaces.new(ruido.outputs["Fac"], relieve.inputs["Height"])
        enlaces.new(relieve.outputs["Normal"], bsdf.inputs["Normal"])
    if nombre == "lente":
        bsdf.inputs["Coat Weight"].default_value = 0.4
    return mat


def mover_coleccion(obj: bpy.types.Object, grupo: bpy.types.Collection) -> None:
    """Pasa un objeto creado por un operador a su colección funcional."""
    for previa in list(obj.users_collection):
        previa.objects.unlink(obj)
    grupo.objects.link(obj)


def caja(
    grupo: bpy.types.Collection,
    nombre: str,
    xyz: tuple,
    escala: tuple,
    mat: bpy.types.Material,
    arista: float = 0.005,
) -> bpy.types.Object:
    """Añade una caja real a escala, con cantos para capturar reflejos."""
    bpy.ops.mesh.primitive_cube_add(size=1, location=xyz)
    obj = bpy.context.object
    obj.name = nombre
    obj.dimensions = escala
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    obj.data.materials.append(mat)
    if arista:
        bisel = obj.modifiers.new("Aristas", "BEVEL")
        bisel.width = arista
        bisel.segments = 3
        obj.modifiers.new("Normales ponderadas", "WEIGHTED_NORMAL")
    mover_coleccion(obj, grupo)
    return obj


def texto(
    grupo: bpy.types.Collection,
    mensaje: str,
    posicion: tuple,
    medida: float,
    mat: bpy.types.Material,
    rotacion: tuple = (0, 0, 0),
    padre: bpy.types.Object | None = None,
) -> bpy.types.Object:
    """Coloca una serigrafía editable o una marca de suelo."""
    letra = bpy.data.curves.new(mensaje, "FONT")
    letra.body, letra.align_x, letra.align_y, letra.size = mensaje, "CENTER", "CENTER", medida
    objeto = bpy.data.objects.new(mensaje, letra)
    grupo.objects.link(objeto)
    objeto.parent, objeto.location, objeto.rotation_euler = padre, posicion, rotacion
    letra.materials.append(mat)
    return objeto


def vacio(grupo: bpy.types.Collection, nombre: str, xyz: tuple = (0, 0, 0)) -> bpy.types.Object:
    """Crea un pivote de montaje y animación."""
    pivote = bpy.data.objects.new(nombre, None)
    grupo.objects.link(pivote)
    pivote.location = xyz
    pivote.empty_display_type, pivote.empty_display_size = "PLAIN_AXES", 0.02
    return pivote


def malla_cad(pieza: dict, mat: bpy.types.Material) -> tuple[bpy.types.Mesh, Vector]:
    """Convierte una sola malla BREP, conserva escala y suelda costuras de teselado."""
    puntos = [Vector(v) * MM for v in pieza["vertices"]]
    centro = sum(puntos, start=Vector()) / len(puntos)
    mesh = bpy.data.meshes.new(pieza["id"])
    mesh.from_pydata([v - centro for v in puntos], [], pieza["caras"])
    mesh.validate()
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=0.0000005)
    bmesh.ops.dissolve_limit(bm, angle_limit=math.radians(0.35), verts=list(bm.verts), edges=list(bm.edges))
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    mesh.materials.append(mat)
    for cara in mesh.polygons:
        # Las caras coplanares se renderizan con sus normales geométricas, sin interpolar a través de ranuras.
        cara.use_smooth = abs(cara.normal.z) < 0.995
    mesh.set_sharp_from_angle(angle=math.radians(36))
    return mesh, centro


def mirar(obj: bpy.types.Object, punto: tuple) -> None:
    """Orienta luz o cámara hacia un punto de la escena."""
    obj.rotation_euler = (Vector(punto) - obj.location).to_track_quat("-Z", "Y").to_euler()


def camara(
    grupo: bpy.types.Collection,
    nombre: str,
    xyz: tuple,
    objetivo: tuple,
    focal: float,
    ortografica: float | None = None,
) -> bpy.types.Object:
    """Añade una cámara de producto, detalle o plano de planta."""
    datos = bpy.data.cameras.new(nombre)
    datos.lens, datos.clip_start, datos.clip_end = focal, 0.006, 70
    if ortografica:
        datos.type, datos.ortho_scale = "ORTHO", ortografica
    obj = bpy.data.objects.new(nombre, datos)
    grupo.objects.link(obj)
    obj.location = xyz
    mirar(obj, objetivo)
    return obj


def area(
    grupo: bpy.types.Collection,
    nombre: str,
    xyz: tuple,
    objetivo: tuple,
    potencia: float,
    size: float,
    color: tuple,
) -> None:
    """Añade una luz de área con una temperatura de color relativa."""
    datos = bpy.data.lights.new(nombre, "AREA")
    datos.energy, datos.size, datos.color = potencia, size, color
    obj = bpy.data.objects.new(nombre, datos)
    grupo.objects.link(obj)
    obj.location = xyz
    mirar(obj, objetivo)


def escena(nombre: str, fondo: tuple, muestras: int) -> bpy.types.Scene:
    """Crea una escena Cycles en metros y prepara la gestión de color."""
    actual = bpy.data.scenes.new(nombre)
    bpy.context.window.scene = actual
    actual.unit_settings.system = "METRIC"
    actual.render.engine, actual.cycles.samples = "CYCLES", muestras
    actual.cycles.use_denoising = True
    actual.cycles.adaptive_threshold = 0.014
    actual.render.resolution_x, actual.render.resolution_y, actual.render.resolution_percentage = 1920, 1080, 100
    actual.render.image_settings.file_format = "PNG"
    actual.view_settings.view_transform = "AgX"
    actual.view_settings.look = "AgX - Medium High Contrast"
    actual.world = bpy.data.worlds.new(nombre + " ambiente")
    actual.world.use_nodes = True
    bg = actual.world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (*fondo, 1)
    bg.inputs["Strength"].default_value = 0.32
    return actual


def usar_gpu(escenas: list[bpy.types.Scene]) -> None:
    """Usa OptiX o CUDA si está disponible y conserva CPU como alternativa."""
    ajustes = bpy.context.preferences.addons["cycles"].preferences
    for tipo in ("OPTIX", "CUDA"):
        try:
            ajustes.compute_device_type = tipo
            ajustes.refresh_devices()
        except (RuntimeError, TypeError):
            continue
        if not any(d.type == tipo for d in ajustes.devices):
            continue
        for dispositivo in ajustes.devices:
            dispositivo.use = dispositivo.type == tipo
        for actual in escenas:
            actual.cycles.device = "GPU"
        return
