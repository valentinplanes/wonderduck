import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('servo_guard', ROOT / 'scripts/servo_guard.py')
sg = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(sg)


def frame(policy, vx=0.0):
    return {'policy': policy, 'move': {'requested': [vx, 0.0, 0.0]}}


class IdleRestTest(unittest.TestCase):
    def run_idle(self, frames, settings=None):
        idler = sg.IdleRest(dict(sg.DEFAULTS, **(settings or {})))
        return [(t, out) for t, f in frames if (out := idler.update(f, t))]

    def test_standing_still_warns_then_rests(self):
        events = self.run_idle([(t, frame('stand')) for t in range(0, 200)])
        self.assertEqual(events, [(171, "warn"), (181, "rest")])

    def test_driving_or_a_new_policy_restarts_the_wait(self):
        frames = [(t, frame('stand')) for t in range(0, 100)]
        frames += [(100, frame('walk', 0.2))]
        frames += [(t, frame('sit')) for t in range(101, 300)]
        self.assertEqual(self.run_idle(frames), [(272, "warn"), (282, "rest")])

    def test_resting_robot_and_zero_setting_never_rest(self):
        self.assertEqual(self.run_idle([(t, frame('held')) for t in range(0, 400)]), [])
        self.assertEqual(self.run_idle([(t, frame('stand')) for t in range(0, 400)], {'idle_rest_s': 0}), [])

    def test_zero_allowed_only_for_idle(self):
        import json, tempfile
        with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as f:
            json.dump({'idle_rest_s': 0}, f)
        self.assertEqual(sg.load_settings(f.name)['idle_rest_s'], 0)
        with open(f.name, 'w') as g:
            json.dump({'hot_s': 0}, g)
        with self.assertRaises(ValueError):
            sg.load_settings(f.name)


if __name__ == '__main__':
    unittest.main()
