"""Regresiones de la geometría móvil y del contacto 3D con MuJoCo opcional."""

import importlib.util
import unittest

import numpy as np


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "Requiere requirements-3d.txt")
class PruebasFisicas(unittest.TestCase):
    """Verifica la geometría y los límites del rover de este repositorio."""

    def test_articulaciones_y_lidar(self) -> None:
        """Las ruedas y la suspensión se mantienen independientes y el LiDAR excluye el rover."""
        from rover.fisica import Planta

        planta = Planta("trail4", "taller")
        try:
            self.assertEqual(len(planta.direcciones), 4)
            self.assertEqual(len(planta.indice_suspension), 4)
            distancias = planta.scan(np.array([0.0, np.pi]), 4.0, 0.0)
            self.assertTrue(np.isinf(distancias[0]))
            self.assertAlmostEqual(distancias[1], 0.95, delta=0.025)
        finally:
            planta.cerrar()

    def test_resalto_reproducible(self) -> None:
        """Comprueba el cruce del resalto de 22 mm con la suspensión activa."""
        from rover.banco3d import ensayo

        prueba = ensayo("trail4", "resalto", 2)
        self.assertTrue(prueba["exito"])
        self.assertEqual(prueba["ventanas_contacto_casco"], 0)
        self.assertGreater(min(prueba["excursion_suspension_rad"]), 0.08)

    def test_geometria_resalto_variable(self) -> None:
        """La superficie queda enrasada y el borde corresponde a la altura solicitada."""
        import mujoco

        from rover.fisica import construir
        from rover.perfil import ROBOT

        plano = mujoco.MjModel.from_xml_string(construir(ROBOT, "resalto", altura_resalto=0))
        self.assertEqual(mujoco.mj_name2id(plano, mujoco.mjtObj.mjOBJ_GEOM, "resalto"), -1)
        modelo = mujoco.MjModel.from_xml_string(construir(ROBOT, "resalto", altura_resalto=0.030))
        borde = modelo.geom("resalto")
        self.assertAlmostEqual(borde.pos[2] - borde.size[2], 0)
        self.assertAlmostEqual(borde.pos[2] + borde.size[2], 0.030)
        with self.assertRaises(ValueError):
            construir(ROBOT, "resalto", altura_resalto=-0.001)
