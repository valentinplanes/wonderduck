# Servo guard

`scripts/servo_guard.py` cuts joint torque (`robot.emergencyRelax`) when a servo
overheats or stalls. robotd itself only relies on the servos' own 120 °C cut-out.

| Rule | Default |
| --- | --- |
| Warn in the journal | ≥ 70 °C |
| Hot: cut torque | ≥ 80 °C for 10 s |
| Stall: cut torque | \|load\| ≥ 4 %, tracking error ≥ 0.08 rad, not moving, for 20 s |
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
