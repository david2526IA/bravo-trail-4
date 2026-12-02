"""Pruebas del modelo, el mundo, el mapa, la navegación y el bucle cerrado."""

import unittest

import numpy as np

from rover import mundo
from rover.config import cargar
from rover.mapa import MapaOcupacion, comparar
from rover.modelo import Odometria, RobotSimulado, avanzar, ruedas

CONFIG = cargar()
SIN_ERRORES = {"radio": 0.0, "via": 0.0, "deslizamiento": 0.0}


class ModeloPruebas(unittest.TestCase):
    """Cinemática y odometría."""

    def test_recta_arco_y_giro_sobre_si_mismo(self) -> None:
        """Casos con solución analítica."""
        origen = np.zeros(3)
        np.testing.assert_allclose(avanzar(origen, 1.0, 1.0, 0.2), [1, 0, 0], atol=1e-12)
        via, radio = 0.2, 1.0
        cuarto = avanzar(origen, (radio - via / 2) * np.pi / 2, (radio + via / 2) * np.pi / 2, via)
        np.testing.assert_allclose(cuarto, [1, 1, np.pi / 2], atol=1e-12)
        giro = avanzar(origen, -0.1, 0.1, via)
        np.testing.assert_allclose(giro, [0, 0, 1.0], atol=1e-12)

    def test_saturacion_conserva_la_curvatura(self) -> None:
        """Al limitar, la proporción entre ruedas no cambia."""
        libre = ruedas(0.5, 2.0, 0.033, 0.16, 1e9)
        limitada = ruedas(0.5, 2.0, 0.033, 0.16, 5.0)
        self.assertAlmostEqual(max(map(abs, limitada)), 5.0)
        self.assertAlmostEqual(limitada[0] / limitada[1], libre[0] / libre[1])

    def test_odometria_sin_errores_coincide_y_con_errores_deriva(self) -> None:
        """Sin errores solo queda la cuantización del encoder; con ellos aparece deriva."""
        robot = CONFIG["robot"]
        desviaciones = []
        for errores in (SIN_ERRORES, CONFIG["errores"]):
            real = RobotSimulado(robot, errores, np.zeros(3), np.random.default_rng(1))
            estimada = Odometria(robot["radio_rueda"], robot["via"], robot["pasos_encoder"], np.zeros(3))
            for i in range(300):
                estimada.actualizar(*real.mover((6.0, 7.0 if i < 150 else 5.0), 0.1))
            desviaciones.append(np.linalg.norm(real.pose[:2] - estimada.pose[:2]))
        self.assertLess(desviaciones[0], 0.01)
        self.assertGreater(desviaciones[1], 5 * desviaciones[0])


class MundoPruebas(unittest.TestCase):
    """Rejilla, colisiones, LiDAR y mapa."""

    def setUp(self) -> None:
        """Habitación vacía de 4 × 4 m con celdas de 5 cm."""
        self.rejilla = np.zeros((80, 80), bool)
        self.rejilla[[0, -1], :] = True
        self.rejilla[:, [0, -1]] = True
        self.celda = 0.05

    def test_inflar(self) -> None:
        """Un punto se convierte en un disco y no se envuelve por los bordes."""
        punto = np.zeros((7, 7), bool)
        punto[0, 0] = True
        salida = mundo.inflar(punto, 2)
        self.assertEqual(int(salida.sum()), 6)
        self.assertFalse(salida[-1, -1])

    def test_colision(self) -> None:
        """Libre en el centro y choque al tocar la pared."""
        self.assertFalse(mundo.colisiona(self.rejilla, np.array([2.0, 2.0]), 0.12, self.celda))
        self.assertTrue(mundo.colisiona(self.rejilla, np.array([0.16, 2.0]), 0.12, self.celda))
        self.assertFalse(mundo.colisiona(self.rejilla, np.array([0.18, 2.0]), 0.12, self.celda))

    def test_lidar_mide_las_paredes(self) -> None:
        """Desde el centro, el haz frontal llega a la cara interior de la pared."""
        lidar = {"haces": 4, "alcance": 5.0, "ruido": 0.0}
        angulos, distancias = mundo.barrido(self.rejilla, np.array([2.0, 2.0, 0.0]), lidar, self.celda)
        frontal = distancias[np.argmin(np.abs(angulos))]
        self.assertAlmostEqual(frontal, 1.95, delta=self.celda / 2 + 1e-9)

    def test_mapa_con_pose_real_es_fiel_y_con_pose_falsa_no(self) -> None:
        """Integrar desde la pose correcta reconstruye las paredes; desplazada, no."""
        lidar = {"haces": 360, "alcance": 5.0, "ruido": 0.0}
        poses = [np.array([x, y, 0.3]) for x in (1.0, 2.0, 3.0) for y in (1.0, 3.0)]
        resultados = []
        for desplazamiento in (0.0, 0.3):
            mapa = MapaOcupacion(self.rejilla.shape, self.celda, CONFIG["mapa"])
            for pose in poses:
                angulos, distancias = mundo.barrido(self.rejilla, pose, lidar, self.celda)
                falsa = pose + np.array([desplazamiento, 0.0, 0.0])
                mapa.integrar(falsa, angulos, distancias, lidar["alcance"])
            resultados.append(comparar(mapa, self.rejilla, 1))
        self.assertGreater(resultados[0]["f1"], 0.9)
        self.assertGreater(resultados[0]["cobertura"], 0.9)
        self.assertLess(resultados[1]["f1"], resultados[0]["f1"] - 0.3)
