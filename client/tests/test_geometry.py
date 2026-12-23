"""Precision of the shared helpers, and the two heading functions against each other."""

import unittest

import numpy as np

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from geometry import (  # noqa: E402
    IDENTITY,
    compose,
    euler_xyz_to_wxyz,
    inverse,
    matrix_heading,
    quaternion_heading,
    quaternion_multiply,
    wxyz_to_matrix,
)


class PrecisionTest(unittest.TestCase):
    def test_a_product_has_the_precision_of_its_operands(self) -> None:
        single = euler_xyz_to_wxyz(0.1, 0.2, 0.3)
        self.assertEqual(single.dtype, np.float32)  # what viser takes
        self.assertEqual(quaternion_multiply(IDENTITY[0], IDENTITY[0]).dtype, np.float64)

    def test_transforms_stay_in_double_far_from_the_origin(self) -> None:
        far = (single_to_unit(euler_xyz_to_wxyz(0.1, 0.2, 0.3)), np.array([1e5, -2e5, 3e4]))
        wxyz, position = compose(far, inverse(far))
        self.assertEqual((wxyz.dtype, position.dtype), (np.float64, np.float64))
        np.testing.assert_allclose(wxyz, IDENTITY[0], atol=1e-12)
        np.testing.assert_allclose(position, 0.0, atol=1e-9)


class HeadingTest(unittest.TestCase):
    def test_the_quaternion_and_the_matrix_heading_agree(self) -> None:
        for angles in ((0.0, 0.0, 0.4), (0.3, -0.5, 2.9), (-0.2, 1.0, -1.7)):
            q = single_to_unit(euler_xyz_to_wxyz(*angles))
            self.assertAlmostEqual(quaternion_heading(q), matrix_heading(wxyz_to_matrix(q)), places=12)
        vertical = single_to_unit(euler_xyz_to_wxyz(0.0, -np.pi / 2, 0.0))
        self.assertIsNone(quaternion_heading(vertical))
        self.assertIsNone(matrix_heading(wxyz_to_matrix(vertical)))


def single_to_unit(wxyz: np.ndarray) -> np.ndarray:
    q = wxyz.astype(np.float64)
    return q / np.linalg.norm(q)


if __name__ == "__main__":
    unittest.main()
