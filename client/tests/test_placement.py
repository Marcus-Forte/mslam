"""The set-pose tool's geometry: heading, the candidate pose and the scan moved from the prior to it."""

import math
import unittest

import numpy as np

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from geometry import euler_xyz_to_wxyz  # noqa: E402
from placement import (  # noqa: E402
    candidate_transform,
    click_to_map_point,
    degrees_to_radians,
    heading_of,
    matrix_to_wxyz,
    move_scan,
    ray_plane_point,
    rotation_about_z,
    wrap_angle,
    wxyz_to_matrix,
)


def pose(x: float, y: float, z: float, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0):
    return euler_xyz_to_wxyz(roll, pitch, yaw).astype(float), np.array([x, y, z])


class HeadingTest(unittest.TestCase):
    def test_degrees_go_on_the_wire_in_radians(self) -> None:
        self.assertAlmostEqual(degrees_to_radians(90.0), math.pi / 2)
        self.assertAlmostEqual(degrees_to_radians(-180.0), -math.pi)
        self.assertEqual(degrees_to_radians(0.0), 0.0)
        self.assertAlmostEqual(degrees_to_radians(14.9), 0.26, places=3)

    def test_heading_is_the_horizontal_direction_of_the_x_axis(self) -> None:
        for yaw in (0.0, 0.7, -2.0, 3.0):
            self.assertAlmostEqual(heading_of(rotation_about_z(yaw)), yaw)
        # A tilted sensor: the x axis pitched up 30 degrees keeps its horizontal direction.
        r = rotation_about_z(1.0) @ wxyz_to_matrix(euler_xyz_to_wxyz(0.0, -0.5, 0.0))
        self.assertAlmostEqual(heading_of(r), 1.0, places=6)

    def test_a_vertical_x_axis_has_no_heading(self) -> None:
        self.assertIsNone(heading_of(wxyz_to_matrix(euler_xyz_to_wxyz(0.0, -math.pi / 2, 0.0))))

    def test_wrap(self) -> None:
        self.assertAlmostEqual(wrap_angle(3 * math.pi / 2), -math.pi / 2)
        self.assertAlmostEqual(wrap_angle(-3 * math.pi / 2), math.pi / 2)
        self.assertAlmostEqual(wrap_angle(math.pi), math.pi)
        self.assertAlmostEqual(wrap_angle(0.3), 0.3)

    def test_quaternion_and_matrix_agree(self) -> None:
        for angles in ((0.1, -0.2, 0.3), (3.0, 0.4, -2.5), (0.0, 0.0, math.pi)):
            q = euler_xyz_to_wxyz(*angles).astype(float)
            r = wxyz_to_matrix(q)
            np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-6)
            np.testing.assert_allclose(wxyz_to_matrix(matrix_to_wxyz(r)), r, atol=1e-9)


class CandidateTest(unittest.TestCase):
    def test_the_candidate_has_the_asked_position_and_heading_and_keeps_tilt_and_z(self) -> None:
        prior = pose(1.0, 2.0, 0.4, roll=0.05, pitch=-0.03, yaw=0.5)
        wxyz, position = candidate_transform(prior, x=-3.0, y=4.0, heading=2.0)
        np.testing.assert_allclose(position, [-3.0, 4.0, 0.4])
        r = wxyz_to_matrix(wxyz)
        self.assertAlmostEqual(heading_of(r), 2.0, places=9)
        # Tilt: the world z axis seen from the sensor is unchanged by a rotation about world z.
        np.testing.assert_allclose(r.T @ [0, 0, 1], wxyz_to_matrix(prior[0]).T @ [0, 0, 1], atol=1e-9)

    def test_a_level_prior_gives_a_pure_yaw(self) -> None:
        wxyz, _ = candidate_transform(pose(0, 0, 0), 0.0, 0.0, 1.2)
        np.testing.assert_allclose(wxyz_to_matrix(wxyz), rotation_about_z(1.2), atol=1e-12)

    def test_a_vertical_prior_falls_back_to_level(self) -> None:
        prior = pose(0, 0, 0, pitch=-math.pi / 2)
        r = wxyz_to_matrix(candidate_transform(prior, 0.0, 0.0, 0.8)[0])
        np.testing.assert_allclose(r, rotation_about_z(0.8), atol=1e-12)


class MoveScanTest(unittest.TestCase):
    def test_the_candidate_equal_to_the_prior_changes_nothing(self) -> None:
        prior = pose(1.0, 2.0, 0.3, roll=0.1, pitch=0.05, yaw=0.9)
        points = np.array([[1.0, 2.0, 0.3], [3.0, -1.0, 2.0], [-4.0, 5.0, 0.0]])
        candidate = candidate_transform(prior, 1.0, 2.0, heading_of(wxyz_to_matrix(prior[0])))
        np.testing.assert_allclose(move_scan(points, prior, candidate), points, atol=1e-9)

    def test_a_translation_moves_every_point_by_it(self) -> None:
        prior = pose(1.0, 2.0, 0.3, yaw=0.9)
        points = np.array([[2.0, 2.0, 0.3], [0.0, -3.0, 1.0]])
        candidate = candidate_transform(prior, 4.0, -1.0, 0.9)
        np.testing.assert_allclose(move_scan(points, prior, candidate), points + [3.0, -3.0, 0.0], atol=1e-9)

    def test_a_heading_change_turns_the_scan_about_the_sensor(self) -> None:
        prior = pose(1.0, 2.0, 0.0, yaw=0.0)
        # A point 2 m ahead of the sensor; the candidate at the same place turned by 90 degrees puts it 2 m to the left.
        points = np.array([[3.0, 2.0, 0.0]])
        candidate = candidate_transform(prior, 1.0, 2.0, math.pi / 2)
        np.testing.assert_allclose(move_scan(points, prior, candidate), [[1.0, 4.0, 0.0]], atol=1e-9)

    def test_the_points_keep_their_place_in_the_sensor_frame(self) -> None:
        prior = pose(0.5, -1.0, 0.2, roll=0.03, pitch=-0.02, yaw=-1.1)
        candidate = candidate_transform(prior, 5.0, 3.0, 0.4)
        sensor = np.array([[1.0, 0.5, -0.1], [4.0, -2.0, 0.7]])
        at_prior = sensor @ wxyz_to_matrix(prior[0]).T + prior[1]
        at_candidate = sensor @ wxyz_to_matrix(candidate[0]).T + candidate[1]
        np.testing.assert_allclose(move_scan(at_prior, prior, candidate), at_candidate, atol=1e-9)

    def test_an_empty_scan(self) -> None:
        prior = pose(0, 0, 0)
        self.assertEqual(move_scan(np.empty((0, 3)), prior, candidate_transform(prior, 1, 1, 0)).shape, (0, 3))


class RayTest(unittest.TestCase):
    def test_a_ray_hits_the_plane(self) -> None:
        hit = ray_plane_point(np.array([0.0, 0.0, 5.0]), np.array([1.0, 0.0, -1.0]), 1.0)
        np.testing.assert_allclose(hit, [4.0, 0.0, 1.0])

    def test_parallel_and_upward_rays_miss(self) -> None:
        self.assertIsNone(ray_plane_point(np.array([0.0, 0.0, 5.0]), np.array([1.0, 0.0, 0.0]), 1.0))
        self.assertIsNone(ray_plane_point(np.array([0.0, 0.0, 5.0]), np.array([1.0, 0.0, 1.0]), 1.0))


class ClickTest(unittest.TestCase):
    def test_a_click_with_the_world_unmoved_hits_the_plane_directly(self) -> None:
        identity = (np.array([1.0, 0, 0, 0]), np.zeros(3))
        hit = click_to_map_point(np.array([0.0, 0.0, 5.0]), np.array([1.0, 2.0, -5.0]), identity, 0.5)
        np.testing.assert_allclose(hit, [0.9, 1.8, 0.5])

    def test_a_followed_world_is_undone(self) -> None:
        # The world frame is moved by the follow view: scene = root * map. A map point clicked on screen must come
        # back as that map point.
        root = pose(3.0, -2.0, 0.0, yaw=0.8)
        target = np.array([1.5, 0.7, 0.3])
        scene_target = root[1] + wxyz_to_matrix(root[0]) @ target
        origin = np.array([2.0, 1.0, 6.0])
        hit = click_to_map_point(origin, scene_target - origin, root, 0.3)
        np.testing.assert_allclose(hit, target, atol=1e-9)


if __name__ == "__main__":
    unittest.main()
