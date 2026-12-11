# Servo guard

`scripts/servo_guard.py` protects servos that overheat or stall. An upright robot
is first sat down (`robot.rest`); a lying robot, or one a rest did not fix, gets
its torque cut (`robot.emergencyRelax`, then `robot.relax`). A refused call is
retried every second. robotd itself only relies on the servos' own 120 °C cut-out.

| Rule | Default |
| --- | --- |
| Warn in the journal | ≥ 70 °C |
| Hot: protect | ≥ 80 °C for 10 s |
| Stall: protect | only while holding a pose with no policy driving (`held`): \|load\| ≥ 4 %, tracking error ≥ 0.08 rad, not moving, for 20 s. Not the mouth (it grips by design). Standing/walking knees normally run 0.18 rad off target at 4–9 % load |
| Re-arm after a cut | 30 s |

Override any value in `/etc/robot/servo-guard.json`, e.g. `{"trip_c": 75}`.
Tune the stall values with `--dry-run` while the robot walks and stands.

```sh
python3 scripts/servo_guard.py --dry-run          # log only
sudo install -m 644 deploy/servo-guard/wonderduck-servo-guard.service /etc/systemd/system/
sudo systemctl enable --now wonderduck-servo-guard
journalctl -u wonderduck-servo-guard -f
```

After a cut, start the robot again from Studio, the app, or `robotctl robot init`.
