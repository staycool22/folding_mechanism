import math
import unittest

from algorithm.planar_3r_kinematics import (
    ArmLengths,
    DEFAULT_MOTOR_LIMITS_DEG,
    JointLimits,
    forward_kinematics,
    inverse_kinematics,
    motor_angles_within_limits_deg,
    motor_limits_deg_to_joint_limits,
    solve_all_inverse_kinematics,
    wrist_from_end_effector,
)


class TestPlanar3RKinematics(unittest.TestCase):
    def setUp(self) -> None:
        self.lengths = ArmLengths(0.4, 0.3, 0.2)
        self.limits = JointLimits(
            theta1=(-math.radians(170), math.radians(170)),
            theta2=(-math.radians(150), math.radians(150)),
            theta3=(-math.radians(170), math.radians(170)),
        )

    def test_fk_matches_formula(self) -> None:
        t1 = math.radians(20)
        t2 = math.radians(-30)
        t3 = math.radians(10)
        pose = forward_kinematics(t1, t2, t3, self.lengths)
        self.assertAlmostEqual(pose.phi, t1 + t2 + t3 - math.pi / 2, places=9)

    def test_inverse_returns_valid_solution(self) -> None:
        target = forward_kinematics(math.radians(10), math.radians(35), math.radians(-20), self.lengths)
        result = inverse_kinematics(
            xe=target.xe,
            ze=target.ze,
            phi=target.phi,
            lengths=self.lengths,
            limits=self.limits,
            current_angles=(0.0, 0.0, 0.0),
            preference="closest",
        )
        self.assertIsNotNone(result)
        pose = forward_kinematics(result.theta1, result.theta2, result.theta3, self.lengths)
        self.assertAlmostEqual(pose.xe, target.xe, places=6)
        self.assertAlmostEqual(pose.ze, target.ze, places=6)
        self.assertAlmostEqual(pose.phi, target.phi, places=6)

    def test_unreachable_too_far(self) -> None:
        solutions = solve_all_inverse_kinematics(
            xe=2.0,
            ze=0.0,
            phi=0.0,
            lengths=self.lengths,
            limits=self.limits,
        )
        self.assertEqual(len(solutions), 1)
        self.assertFalse(solutions[0].reachable)
        self.assertIn("最大臂展", solutions[0].reason)

    def test_vertical_singular(self) -> None:
        lengths = ArmLengths(0.4, 0.3, 0.2)
        phi = 0.0
        xe = 0.0
        ze = 0.9
        xw, zw = wrist_from_end_effector(xe, ze, phi, lengths)
        self.assertAlmostEqual(xw, 0.0, places=6)
        self.assertAlmostEqual(zw, lengths.l1 + lengths.l2, places=6)
        solutions = solve_all_inverse_kinematics(xe, ze, phi, lengths, limits=None)
        self.assertEqual(solutions[0].branch, "vertical_singular")

    def test_folded_singular(self) -> None:
        lengths = ArmLengths(0.3, 0.3, 0.2)
        phi = 0.0
        xe = 0.0
        ze = 0.2
        solutions = solve_all_inverse_kinematics(xe, ze, phi, lengths, limits=None)
        self.assertEqual(solutions[0].branch, "folded_singular")

    def test_limit_filter(self) -> None:
        strict_limits = JointLimits(
            theta1=(-0.2, 0.2),
            theta2=(-0.2, 0.2),
            theta3=(-0.2, 0.2),
        )
        target = forward_kinematics(0.8, 0.2, -0.2, self.lengths)
        result = inverse_kinematics(
            xe=target.xe,
            ze=target.ze,
            phi=target.phi,
            lengths=self.lengths,
            limits=strict_limits,
            current_angles=(0.0, 0.0, 0.0),
            preference="closest",
        )
        self.assertIsNone(result)

    def test_min_y_constraint(self) -> None:
        result = inverse_kinematics(
            xe=0.65,
            ze=-0.25,
            phi=0.0,
            lengths=ArmLengths(0.35, 0.28, 0.18),
            limits=self.limits,
            min_y=0.0,
            current_angles=(0.0, 0.0, 0.0),
            preference="closest",
        )
        self.assertIsNone(result)

    def test_motor_limits_helpers(self) -> None:
        limits = motor_limits_deg_to_joint_limits(DEFAULT_MOTOR_LIMITS_DEG)
        self.assertAlmostEqual(limits.theta1[0], math.radians(60.0), places=9)
        self.assertAlmostEqual(limits.theta1[1], math.radians(150.0), places=9)
        self.assertAlmostEqual(limits.theta2[0], math.radians(-120.0), places=9)
        self.assertAlmostEqual(limits.theta3[1], math.radians(85.0), places=9)
        self.assertTrue(motor_angles_within_limits_deg(90.0, 0.0, 0.0))
        self.assertFalse(motor_angles_within_limits_deg(45.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
