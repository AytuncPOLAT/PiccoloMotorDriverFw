import math
import os
import tempfile
import unittest

import numpy as np

from leg_config import RigConfig
from leg_kinematics import (LegGeometry, actuator_to_joint_angles, angle_to_counts, counts_to_angle,
                            forward_kinematics, inverse_kinematics, jacobian, joint_to_actuator_angles,
                            joint_to_actuator_torques, static_joint_torques)


class InverseKinematicsTest(unittest.TestCase):
    def test_round_trip_for_reachable_targets(self):
        for geometry in (LegGeometry(), LegGeometry(hip_offset=60.0, thigh=120.0, shank=180.0),
                         LegGeometry(hip_offset=-40.0, knee_backward=False)):
            # Poses keep the foot below the hip in the leg plane (the branch IK selects).
            for q in ((0.0, 0.3, -1.0), (0.4, -0.6, -1.2), (-0.3, 0.9, -0.5)):
                if not geometry.knee_backward:
                    q = (q[0], q[1], -q[2])
                foot = forward_kinematics(q, geometry)["foot"]
                result = inverse_kinematics(foot, geometry)
                self.assertTrue(result.reachable)
                np.testing.assert_allclose(result.foot, foot, atol=1e-6)
                np.testing.assert_allclose(result.q, q, atol=1e-6)

    def test_unreachable_target_is_clamped_to_the_workspace(self):
        geometry = LegGeometry()
        result = inverse_kinematics((0.0, 0.0, -500.0), geometry)
        self.assertFalse(result.reachable)
        self.assertAlmostEqual(np.linalg.norm(result.foot), geometry.max_reach, delta=1e-3)

    def test_target_inside_hip_offset_cylinder_is_flagged(self):
        result = inverse_kinematics((0.0, 10.0, -5.0), LegGeometry(hip_offset=60.0))
        self.assertFalse(result.reachable)


class JacobianAndStaticsTest(unittest.TestCase):
    def test_jacobian_predicts_small_motion(self):
        geometry = LegGeometry(hip_offset=50.0)
        q = np.array([0.2, 0.4, -1.1])
        dq = np.array([1e-4, -2e-4, 1.5e-4])
        predicted = jacobian(q, geometry) @ dq
        actual = forward_kinematics(q + dq, geometry)["foot"] - forward_kinematics(q, geometry)["foot"]
        np.testing.assert_allclose(predicted, actual, atol=1e-5)

    def test_knee_torque_for_vertical_load(self):
        # Straight-down thigh, horizontal shank pointing back: knee torque = load * shank (in m).
        geometry = LegGeometry(thigh=150.0, shank=150.0)
        tau = static_joint_torques((0.0, 0.0, -math.pi / 2), geometry, (0.0, 0.0, -20.0))
        self.assertAlmostEqual(abs(tau[2]), 20.0 * 0.150, places=6)

    def test_actuator_torques_conserve_power(self):
        tau_q = np.array([0.3, 1.2, -2.0])
        qdot = np.array([0.5, -1.0, 2.0])
        adot = np.array(joint_to_actuator_angles(qdot, knee_coupled=True))
        tau_a = joint_to_actuator_torques(tau_q, knee_coupled=True)
        self.assertAlmostEqual(float(tau_q @ qdot), float(tau_a @ adot), places=9)


class ActuatorMappingTest(unittest.TestCase):
    def test_coupled_knee_round_trip(self):
        q = (0.1, 0.5, -1.2)
        a = joint_to_actuator_angles(q, knee_coupled=True)
        self.assertAlmostEqual(a[2], q[1] + q[2])
        np.testing.assert_allclose(actuator_to_joint_angles(a, knee_coupled=True), q)

    def test_counts_round_trip_with_gear_and_direction(self):
        for direction in (1, -1):
            counts = angle_to_counts(0.7, 0.1, 1234, 16.0, direction)
            self.assertAlmostEqual(counts_to_angle(counts, 0.1, 1234, 16.0, direction), 0.7, places=4)
        # One output revolution is 16 motor revolutions.
        self.assertEqual(angle_to_counts(2 * math.pi, 0.0, 0, 16.0, 1), 16 * 16384)


class ConfigTest(unittest.TestCase):
    def test_json_round_trip(self):
        cfg = RigConfig()
        cfg.geometry.thigh = 175.0
        cfg.actuators[2].zero_counts = -4321
        cfg.knee_motor_at_hip = False
        path = os.path.join(tempfile.mkdtemp(), "cfg.json")
        cfg.save(path)
        loaded = RigConfig.load(path)
        self.assertEqual(loaded.to_dict(), cfg.to_dict())


class GamepadJogTest(unittest.TestCase):
    def test_stick_and_trigger_mapping(self):
        from types import SimpleNamespace
        from leg_motion import gamepad_foot_velocity
        state = SimpleNamespace(lx=1.0, ly=0.5, lt=0.0, rt=1.0)
        self.assertEqual(gamepad_foot_velocity(state, 100.0), (50.0, -100.0, -100.0))
        state = SimpleNamespace(lx=0.0, ly=0.0, lt=0.25, rt=0.0)
        self.assertEqual(gamepad_foot_velocity(state, 100.0), (0.0, 0.0, 25.0))

    def test_jog_stops_at_workspace_boundary_and_can_back_out(self):
        import tkinter as tk
        import leg_rig
        root = tk.Tk()
        self.addCleanup(root.destroy)
        app = leg_rig.LegRigApp(root)
        app.gamepad.poll = lambda: None
        app.cfg = RigConfig()
        app.go_home()
        for _ in range(200):
            app.jog_foot((0.0, 0.0, -10.0))
        self.assertTrue(app.reachable)
        z_at_limit = app.target[2]
        self.assertLess(z_at_limit, RigConfig().home_foot[2])
        app.jog_foot((0.0, 0.0, -10.0))
        self.assertAlmostEqual(app.target[2], z_at_limit)
        app.jog_foot((0.0, 0.0, 10.0))
        self.assertAlmostEqual(app.target[2], z_at_limit + 10.0)
        self.assertTrue(app.reachable)


if __name__ == "__main__":
    unittest.main()
