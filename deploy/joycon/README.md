# Joy-Con support

The robot's Rockchip 4.19 kernel has no `hid-nintendo` driver, so Joy-Cons pair
over Bluetooth but produce no input. `install.sh` adds two things, both built
from pinned commits:

| What | Source | Installed to |
| --- | --- | --- |
| `hid-nintendo` kernel module | [nicman23/dkms-hid-nintendo](https://github.com/nicman23/dkms-hid-nintendo) `2712136b19eed75bff01c1a6ffe2a23daf78a7bb` | `/lib/modules/$(uname -r)/extra/hid-nintendo.ko` |
| `joycond` daemon, which combines or releases Joy-Cons | [DanielOgorchock/joycond](https://github.com/DanielOgorchock/joycond) `4fe23eed61965e951402520d872ab497c8c93703` | `make install` (list kept in `/usr/local/share/joycond/install_manifest.txt`) |

```sh
sudo deploy/joycon/install.sh
```

The script is idempotent. It skips the module build when the installed `.ko`
already matches the running kernel, and it skips joycond when joycond is already installed.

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
| Left stick | walk and strafe |
| Right stick | turn |
| − (Minus) | Select: initialize to HOME, then toggle the policy on later presses |
| + (Plus) | Start: a short press initializes and enables the policy and centres the head; hold 3 s to request rest |
| − and + together | toggle drive / drive + head (in head mode the right stick moves the head) |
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
sudo systemctl disable --now joycond
sudo xargs -d '\n' rm -f < /usr/local/share/joycond/install_manifest.txt
sudo rm -rf /usr/local/share/joycond
sudo rm /lib/modules/$(uname -r)/extra/hid-nintendo.ko
sudo depmod -a
```
