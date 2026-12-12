import importlib.util
import json
from pathlib import Path
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('servo_guard', ROOT / 'scripts/servo_guard.py')
guard_mod = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(guard_mod)


def state(temps=None, loads=None, errors=None, moving=False, policy='held'):
    temps = temps or {}
    loads = loads or {}
    errors = errors or {}
    servos, joints, targets = [], [], []
    for i in range(15):
        servos.append(dict(temperature=temps.get(i, 33.0), load_percent=loads.get(i, 0.5),
                           moving=moving, voltage=8.0))
        joints.append(0.2)
        targets.append(0.2 + errors.get(i, 0.0))
    return dict(servo_status=servos, joints=joints, targets=targets, policy=policy)


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.g = guard_mod.Guard(dict(guard_mod.DEFAULTS))

    def run_for(self, frame, seconds, start=0.0, step=0.2):
        t, reason = start, None
        while t <= start + seconds and reason is None:
            reason = self.g.update(frame, t)
            t += step
        return reason

    def test_resting_robot_never_trips(self):
        self.assertIsNone(self.run_for(state(), 600))

    def test_hot_servo_trips_after_hold_time_only(self):
        hot = state(temps={5: 91.0})
        self.assertIsNone(self.g.update(hot, 0.0))
        self.assertIsNone(self.g.update(hot, 9.9))
        reason = self.g.update(hot, 10.0)
        self.assertIn('neck_pitch', reason)

    def test_brief_heat_spike_resets(self):
        self.g.update(state(temps={5: 85.0}), 0.0)
        self.g.update(state(temps={5: 79.0}), 5.0)
        self.assertIsNone(self.g.update(state(temps={5: 85.0}), 12.0))

    def test_incident_stall_trips(self):
        # Measured 2026-12-11: neck_pitch load -7.3 %, 0.135 rad off target, not moving.
        stalled = state(loads={5: -7.3}, errors={5: 0.135})
        reason = self.run_for(stalled, 30)
        self.assertIn('neck_pitch stalled', reason)

    def test_moving_or_small_error_is_not_a_stall(self):
        self.assertIsNone(self.run_for(state(loads={5: -7.3}, errors={5: 0.135}, moving=True), 60))
        self.assertIsNone(self.run_for(state(loads={5: -7.3}, errors={5: 0.03}), 60))
        self.assertIsNone(self.run_for(state(loads={5: 1.0}, errors={5: 0.2}), 60))

    def test_policy_driven_knees_under_load_are_not_a_stall(self):
        # Measured 2026-12-11 while standing: knees 4.4-9.4 % load, 0.18 rad off target.
        for policy in ('stand', 'walk', 'sit', 'rest'):
            with self.subTest(policy=policy):
                g = guard_mod.Guard(dict(guard_mod.DEFAULTS))
                standing = state(loads={3: 9.4, 13: 4.4}, errors={3: 0.18, 13: 0.18}, policy=policy)
                self.assertIsNone(next((r for t in range(300) if (r := g.update(standing, t * 0.2))), None))
        self.assertIsNotNone(self.run_for(state(temps={3: 90.0}, policy='walk'), 15))

    def test_mouth_gripping_is_not_a_stall_but_heat_still_counts(self):
        self.assertIsNone(self.run_for(state(loads={9: 9.0}, errors={9: 0.3}), 60))
        self.assertIn('mouth', self.run_for(state(temps={9: 85.0}), 15))

    def test_refused_cut_does_not_arm_the_rearm_window(self):
        hot = state(temps={5: 91.0})
        self.assertIsNotNone(self.run_for(hot, 15))
        # cut refused: no tripped() call, so the very next frame asks again
        self.assertIsNotNone(self.g.update(hot, 15.2))

    def test_rearm_window_then_trips_again(self):
        hot = state(temps={6: 95.0})
        first = self.run_for(hot, 20)
        self.assertIsNotNone(first)
        self.g.tripped(10.0)
        tripped_at = self.g.last_trip
        self.assertIsNone(self.run_for(hot, 25, start=tripped_at + 0.2))
        self.assertIsNotNone(self.run_for(hot, 20, start=tripped_at + 30))

    def test_cut_rests_upright_robot_and_escalates_on_refusal(self):
        calls = []

        def answer(results):
            def call(method, timeout):
                calls.append(method)
                return results[method]
            return call

        up = dict(safety=dict(gravity=[0.0, 0.05, -0.99]))
        flat = dict(safety=dict(gravity=[-1.0, 0.06, -0.05]))
        ok = {'accepted': True}
        no = {'accepted': False, 'reason': 'maintenance'}

        self.assertEqual(guard_mod.cut_torque('x', up, False, False,
                         answer({'robot.rest': ok})), 'robot.rest')
        self.assertEqual(guard_mod.cut_torque('x', flat, False, False,
                         answer({'robot.emergencyRelax': ok})), 'robot.emergencyRelax')
        upside_down = dict(safety=dict(gravity=[0.0, 0.0, 1.0]))
        self.assertEqual(guard_mod.cut_torque('x', upside_down, False, False,
                         answer({'robot.emergencyRelax': ok})), 'robot.emergencyRelax')
        self.assertEqual(guard_mod.cut_torque('x', up, False, True,
                         answer({'robot.emergencyRelax': ok})), 'robot.emergencyRelax')
        calls.clear()
        self.assertIsNone(guard_mod.cut_torque('x', up, False, False, answer(
            {'robot.rest': no, 'robot.emergencyRelax': no, 'robot.relax': no})))
        self.assertEqual(calls, ['robot.rest', 'robot.emergencyRelax', 'robot.relax'])

    def test_settings_overrides_are_strict(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'g.json'
            self.assertEqual(guard_mod.load_settings(path), guard_mod.DEFAULTS)
            path.write_text(json.dumps({'trip_c': 75, 'stall_s': 15}))
            settings = guard_mod.load_settings(path)
            self.assertEqual((settings['trip_c'], settings['stall_s']), (75.0, 15.0))
            for bad in ({'trip_c': 65}, {'nope': 1}, {'hot_s': -1}, {'hot_s': True}, [1]):
                path.write_text(json.dumps(bad))
                with self.subTest(bad=bad), self.assertRaises(ValueError):
                    guard_mod.load_settings(path)


if __name__ == '__main__':
    unittest.main()
