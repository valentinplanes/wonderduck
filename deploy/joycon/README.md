# Joy-Con support

The robot's Rockchip 4.19 kernel has no `hid-nintendo` driver, so Joy-Cons pair
over Bluetooth but produce no input. `install.sh` adds:

| What | Source | How |
| --- | --- | --- |
| `hid-nintendo` kernel module | vendored in `hid-nintendo-dkms/` from [nicman23/dkms-hid-nintendo](https://github.com/nicman23/dkms-hid-nintendo) `2712136` | DKMS (`/usr/src/hid-nintendo-<ver>`), so a new kernel rebuilds it, like `deploy/audio/aic3x-dkms` |
| `joycond` daemon, which combines or releases Joy-Cons | [DanielOgorchock/joycond](https://github.com/DanielOgorchock/joycond) `4fe23ee`, pinned in `install.sh` | built and `make install`ed; file list in `/usr/local/share/joycond/install_manifest.txt` |
| build packages | `dkms make gcc python-is-python3 git cmake g++ libevdev-dev libudev-dev` | apt, only the missing ones |
| `FastConnectable = true` | `/etc/bluetooth/main.conf` | a woken Joy-Con pages the robot in short bursts; at the default page-scan rate the robot misses them and the Joy-Con blinks forever |
| `wonderduck-joycon-setup.service` | this directory | at boot, runs `install.sh --check` and repairs if anything is missing |

```sh
sudo sh deploy/joycon/install.sh           # install or repair; safe to re-run after any update
sudo sh deploy/joycon/install.sh --check   # exit 0 when nothing is missing
```

Bumping the vendored driver sources (or `PACKAGE_VERSION`) redeploys the DKMS module; bumping
`JOYCOND_COMMIT` rebuilds joycond. Hiwonder's signed runtime updates don't install packages or
kernel modules, so the boot service is what puts Joy-Con support back after one of them.

## Pairing

```sh
python3 scripts/joycon.py pair            # then hold the sync button on the Joy-Con
python3 scripts/joycon.py status
python3 scripts/joycon.py connect 98:B6:E9:AA:BB:01   # reconnect a sleeping Joy-Con
python3 scripts/joycon.py forget 98:B6:E9:AA:BB:01
```

The robot has to start the pairing. The first connection often drops; `pair`
reconnects for up to 15 s, while the Joy-Con's lights are still blinking.

After that, choose a mode with a gesture:

- **Single Joy-Con, held sideways:** press ZL+L (left Joy-Con) or ZR+R (right Joy-Con).
- **Dual:** press one trigger on each Joy-Con. joycond creates a `Nintendo Switch Combined Joy-Cons` device.

**The gate:** until you do the gesture, joycond grabs the Joy-Con exclusively,
so padd sees nothing. `status` reports this as `"state": "waiting"`.

## Mapping

The `[pad]` config is a=sit_toggle, lb=kick_left, rb=kick_right.

**Dual (Combined Joy-Cons, positional):**

| Button | Action |
| --- | --- |
| B (bottom face) | sit ↔ stand |
| X (top) | ground pick |
| Y (left) | turn left 0.5 rad/s while held |
| A (right) | turn right |
| L | left kick |
| R | right kick |
| ZL | mouth opens while held |
| D-pad arrows | forward / back / strafe at 0.15 m/s while held |
| Left stick | walk and strafe, relative to where the duck looks (default third-person mode) |
| Right stick | the camera: look around and up to the sky; eyes and head lead, the neck follows, the body turns to face the gaze. In classic mode: turn, head first |
| − (Minus) | Select: initialize to HOME, then toggle the policy on later presses |
| + (Plus) | Start: a short press initializes and enables the policy and centres the head; hold 3 s to request rest |
| − and + together | switch between third-person (default) and classic driving; Y/A turn in both |

**Idle life (third-person mode).** Untouched for ~3 s, the duck glances around (a random look
every 2–6 s, sometimes back to centre; the body does not follow). After 1–2 min untouched it
yawns: head and neck tip back, beak opens, a drowsy coo, then it settles; again every
1.5–3.5 min. Any stick or button hands the head straight back.
| ZR, Home, Capture | unused |

**Single Left Joy-Con, held sideways (stick on the left):**

| Button | Action |
| --- | --- |
| Left arrow (now bottom) | sit ↔ stand |
| Right arrow (top) | ground pick |
| Up arrow (left) | turn left |
| Down arrow (right) | turn right |
| SL | left kick |
| SR | right kick |
| − | Start |
| Capture | Select |
| Stick | walk (rotated) |

No mouth, no right stick.

**Single Right Joy-Con, held sideways:** to be confirmed on the robot.

## Uninstall

```sh
sudo systemctl disable --now wonderduck-joycon-setup joycond
sudo rm /etc/systemd/system/wonderduck-joycon-setup.service
sudo xargs -d '\n' rm -f < /usr/local/share/joycond/install_manifest.txt
sudo rm -rf /usr/local/share/joycond
sudo dkms remove hid-nintendo/3.2-2712136 --all
sudo rm -rf /usr/src/hid-nintendo-3.2-2712136
```

## Stall watchdog

`wonderduck-joycon-watchdog.service` (installed by `install.sh`) runs
`scripts/joycon.py watchdog` as root. A Joy-Con streams 60–130 HID reports a second even
untouched, so when one sends none in three 1 s windows (5 s apart) while BlueZ still shows it
connected, the watchdog disconnects and reconnects it and logs a JSON line to the journal.
It handles one Joy-Con at a time and never disconnects one while another is offline: joycond
keeps the dual pad while one half reconnects, but dissolves it once both are gone. A Joy-Con
the host disconnects often sleeps; press any button on it and it rejoins the dual pad. Logs:
`journalctl -u wonderduck-joycon-watchdog`.
