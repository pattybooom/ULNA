import csv
import math
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arm_model import LIMITS, fk, ik, pose, transforms, apply
from mesh_model import MeshModel
from motor_control import MotorCalibration, Controller, SimulationBus, plan, motor_commands, export_motion


class KinematicsTests(unittest.TestCase):
    def test_home_and_single_axis_geometry(self):
        np.testing.assert_allclose(fk(np.zeros(5))[:, 2], [0, 70, 210, 330, 396.5, 427])
        np.testing.assert_allclose(fk([90, 90, 0, 0, 0])[-1], [0, 357, 70], atol=1e-9)
        np.testing.assert_allclose(fk([0, 0, 0, 0, 100])[-1], [0, 0, 427], atol=1e-9)
        t = transforms([0, 0, 0, 0, 90])[-1]
        np.testing.assert_allclose(apply([10, 0, 427], t), [0, 10, 427], atol=1e-9)

    def test_thousand_random_round_trips_and_tool_direction(self):
        rng = np.random.default_rng(42)
        for _ in range(1000):
            q = rng.uniform(LIMITS[:, 0], LIMITS[:, 1])
            p = fk(q)[-1]
            a = math.radians(sum(q[1:4]))
            radial = 140 * math.sin(math.radians(q[1])) + 120 * math.sin(math.radians(q[1]+q[2])) + 97 * math.sin(a)
            pitch = sum(q[1:4]) * (1 if radial >= 0 else -1)
            result = ik(p, pitch, q[4], seed=q)
            self.assertIsNotNone(result.best, (q, pitch, result.reason))
            np.testing.assert_allclose(fk(result.best)[-1], p, atol=1e-6)
            np.testing.assert_allclose(transforms(result.best)[-1][:3, 2], transforms(q)[-1][:3, 2], atol=1e-6)

    def test_axis_singularity_seed_and_extended_arm(self):
        self.assertIsNotNone(ik([0, 0, 427], 0, seed=[80, 0, 0, 0, 0]).best)
        self.assertAlmostEqual(ik([0, 0, 427], 0, seed=[80, 0, 0, 0, 0]).best[0], 80)
        self.assertIsNone(ik([1000, 0, 1000], 90).best)
        self.assertIsNone(ik([0, 0, 70], 0).best)
        self.assertIsNone(ik([220, 80, 220], 90, roll=180).best)

    def test_invalid_inputs(self):
        for q in ([0]*4, [0, 0, 0, 0, float('nan')], [0, 101, 0, 0, 0]):
            with self.assertRaises(ValueError):
                pose(q)
        for target in ([math.nan, 0, 0], [1, 2], [math.inf, 0, 0]):
            with self.assertRaises(ValueError):
                ik(target)


class MeshTests(unittest.TestCase):
    def test_all_triangles_rigged_and_parent_horn_ownership(self):
        mesh = MeshModel()
        self.assertEqual(mesh.triangle_count, 17524)
        self.assertEqual(sum(len(m) for _, _, m in mesh.parts), 17524)
        self.assertEqual(len(mesh.parts), 22)
        parts = {name: (link, m) for name, link, m in mesh.parts}
        for j in range(1, 6):
            self.assertEqual(parts[f'J{j} case'][0], j-1)
            self.assertEqual(parts[f'J{j} horn'][0], j)
        self.assertLess(parts['upper idle plate'][1][:, :, 1].max(), 0)
        self.assertGreater(parts['upper horn plate'][1][:, :, 1].min(), 0)
        before = mesh.posed([0]*5)
        after = mesh.posed([25, 30, -50, 40, 70])
        for (_, link, rest), (_, _, moved) in zip(before, after):
            np.testing.assert_allclose(np.linalg.norm(rest[:, 1]-rest[:, 0], axis=1), np.linalg.norm(moved[:, 1]-moved[:, 0], axis=1), atol=1e-8)
            if link == 0:
                np.testing.assert_array_equal(rest, moved)


class MotorTests(unittest.TestCase):
    def setUp(self):
        self.motors = [MotorCalibration(i) for i in range(1, 6)]

    def test_mapping_and_no_partial_invalid_command(self):
        self.assertEqual(motor_commands([0]*5, self.motors), [(i, 2048) for i in range(1, 6)])
        self.motors[0] = MotorCalibration(1, zero=2000, direction=-1)
        self.assertEqual(motor_commands([90, 0, 0, 0, 0], self.motors)[0], (1, 976))
        with self.assertRaises(ValueError):
            motor_commands([0]*5, self.motors[:4])
        bus = SimulationBus()
        controller = Controller(bus, self.motors)
        with self.assertRaises(ValueError):
            controller.move([0, 101, 0, 0, 0], 0)
        self.assertEqual(bus.last_commands, [])
        class FutureBus:
            def write_positions(self, commands):
                raise AssertionError('Must not reach physical transport')
        with self.assertRaises(ValueError):
            Controller(FutureBus(), self.motors)

    def test_trajectory_limits_endpoints_and_stop(self):
        goal = [120, 70, -50, 40, -120]
        m = plan(np.zeros(5), goal, speed=30, acceleration=60)
        times = np.linspace(0, m.duration, 2001)
        qs = np.array([m.sample(t) for t in times])
        dt = times[1]-times[0]
        velocities = np.gradient(qs, dt, axis=0)
        accelerations = np.gradient(velocities, dt, axis=0)
        self.assertLessEqual(np.abs(velocities).max(), 30.001)
        self.assertLessEqual(np.abs(accelerations).max(), 60.001)
        np.testing.assert_allclose(qs[0], np.zeros(5))
        np.testing.assert_allclose(qs[-1], goal)
        bus = SimulationBus()
        c = Controller(bus, self.motors)
        c.move(goal, 10)
        q = c.tick(11)
        c.stop()
        np.testing.assert_allclose(c.tick(100), q)
        self.assertEqual(bus.last_commands, motor_commands(q, self.motors))

    def test_queued_retarget_finishes_at_rest_and_stop_discards_queue(self):
        c = Controller(SimulationBus(), self.motors)
        first = c.move([30, 0, 0, 0, 0], 0)
        c.tick(first.duration / 2)
        second = c.move([-30, 0, 0, 0, 0], first.duration / 2)
        self.assertIs(c.motion, first)
        self.assertIs(c.pending, second)
        np.testing.assert_allclose(c.tick(first.duration), first.goal)
        self.assertIs(c.motion, second)
        np.testing.assert_allclose(c.tick(first.duration + second.duration), second.goal)
        self.assertIsNone(c.motion)
        c.move([10, 0, 0, 0, 0], 100)
        c.move([20, 0, 0, 0, 0], 100)
        c.stop()
        self.assertIsNone(c.pending)
        self.assertIsNone(c.motion)

    def test_calibrated_range_rejection_keeps_active_plan(self):
        motors = [MotorCalibration(1, maximum=2100), *self.motors[1:]]
        c = Controller(SimulationBus(), motors)
        active = c.move([1, 0, 0, 0, 0], 0)
        with self.assertRaises(ValueError):
            c.move([50, 0, 0, 0, 0], 0)
        self.assertIs(c.motion, active)
        self.assertIsNone(c.pending)
        self.assertEqual(c.bus.last_commands, [])

    def test_csv_has_exact_endpoint_and_invalid_calibration_rejected(self):
        m = plan([0]*5, [10, 20, 30, 40, 50])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'move.csv'
            count = export_motion(path, m, self.motors)
            with path.open() as f:
                rows = list(csv.reader(f))
            self.assertEqual(len(rows)-1, count)
            self.assertAlmostEqual(float(rows[-1][0]), m.duration)
            np.testing.assert_allclose([float(x) for x in rows[-1][1:6]], m.goal)
        for kwargs in ({'direction': 0}, {'zero': 5000}, {'servo_id': True}, {'ticks_per_turn': 0}):
            with self.assertRaises(ValueError):
                MotorCalibration(**({'servo_id':1} | kwargs))


class PositionOnlyTests(unittest.TestCase):
    def test_auto_orientation_reaches_nearby_coordinates(self):
        from arm_model import ik_position
        q=np.array([20.,30.,30.,10.,40.])
        point=fk(q)[-1]
        for delta in ((1,0,0),(0,1,0),(0,0,1),(-1,0,0),(0,-1,0),(0,0,-1)):
            result=ik_position(point+delta,q)
            self.assertIsNotNone(result.best)
            np.testing.assert_allclose(fk(result.best)[-1],point+delta,atol=1e-5)
            self.assertEqual(result.best[4],40)
            self.assertLess(np.linalg.norm(result.best-q),5)

    def test_home_axis_and_invalid_coordinates(self):
        from arm_model import ik_position
        np.testing.assert_array_equal(ik_position([0,0,427]).best,np.zeros(5))
        result=ik_position([0,0,400])
        self.assertIsNotNone(result.best)
        np.testing.assert_allclose(fk(result.best)[-1],[0,0,400],atol=1e-5)
        self.assertIsNone(ik_position([1000,0,0]).best)
        for target in ([1,2], [float('nan'),0,0]):
            with self.assertRaises(ValueError):
                ik_position(target)


if __name__ == '__main__':
    unittest.main()
