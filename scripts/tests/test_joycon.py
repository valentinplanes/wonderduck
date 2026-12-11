import importlib.util
import os
from pathlib import Path
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('joycon', ROOT / 'scripts/joycon.py')
jc = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(jc)

L_MAC = '98:B6:E9:AA:BB:01'
R_MAC = '98:B6:E9:AA:BB:02'

PROC = '''I: Bus=0019 Vendor=0000 Product=0001 Version=0000
N: Name="rk805 pwrkey"
P: Phys=rk805_pwrkey/input0
S: Sysfs=/devices/platform/rk805-pwrkey/input/input0
U: Uniq=
H: Handlers=kbd event0
B: PROP=0

I: Bus=0005 Vendor=057e Product=2006 Version=8001
N: Name="Nintendo Switch Left Joy-Con"
P: Phys=dc:a6:32:00:00:01
S: Sysfs=/devices/platform/bt/hci0/hci0:256/0005:057E:2006.0003/input/input5
U: Uniq=98:b6:e9:aa:bb:01
H: Handlers=event3 js0
B: PROP=0

I: Bus=0005 Vendor=057e Product=2006 Version=8001
N: Name="Nintendo Switch Left Joy-Con IMU"
P: Phys=dc:a6:32:00:00:01
S: Sysfs=/devices/platform/bt/hci0/hci0:256/0005:057E:2006.0003/input/input6
U: Uniq=98:b6:e9:aa:bb:01
H: Handlers=event4 js1
B: PROP=40

I: Bus=0005 Vendor=057e Product=2007 Version=8001
N: Name="Nintendo Switch Right Joy-Con"
P: Phys=dc:a6:32:00:00:01
S: Sysfs=/devices/platform/bt/hci0/hci0:257/0005:057E:2007.0004/input/input7
U: Uniq=98:b6:e9:aa:bb:02
H: Handlers=js2 event5
B: PROP=0

I: Bus=0005 Vendor=057e Product=2007 Version=8001
N: Name="Nintendo Switch Right Joy-Con IMU"
P: Phys=dc:a6:32:00:00:01
S: Sysfs=/devices/platform/bt/hci0/hci0:257/0005:057E:2007.0004/input/input8
U: Uniq=98:b6:e9:aa:bb:02
H: Handlers=event6 js3
B: PROP=40

I: Bus=0006 Vendor=057e Product=2008 Version=0000
N: Name="Nintendo Switch Combined Joy-Cons"
P: Phys=
S: Sysfs=/devices/virtual/input/input9
U: Uniq=
H: Handlers=event7 js4
B: PROP=0
'''


def joycons(l_connected=True, r_connected=True):
    return [{'address': L_MAC, 'side': 'L', 'connected': l_connected},
            {'address': R_MAC, 'side': 'R', 'connected': r_connected}]


class ParseTests(unittest.TestCase):
    def test_parses_names_uniq_and_event_nodes(self):
        devs = jc.parse_input_devices(PROC)
        self.assertEqual([d['name'] for d in devs], [
            'rk805 pwrkey', 'Nintendo Switch Left Joy-Con', 'Nintendo Switch Left Joy-Con IMU',
            'Nintendo Switch Right Joy-Con', 'Nintendo Switch Right Joy-Con IMU',
            'Nintendo Switch Combined Joy-Cons'])
        self.assertEqual(devs[1], {'name': 'Nintendo Switch Left Joy-Con',
                                   'uniq': '98:b6:e9:aa:bb:01', 'event': 'event3'})
        self.assertEqual(devs[3]['event'], 'event5')  # handler order does not matter
        self.assertEqual(devs[5]['uniq'], '')

    def test_empty_text(self):
        self.assertEqual(jc.parse_input_devices(''), [])


class StateTests(unittest.TestCase):
    raw_only = PROC.split('\n\nI: Bus=0006')[0]

    def test_offline(self):
        items = joycons(False, False)
        self.assertEqual(jc.derive_states(items, [], {}), 'none')
        self.assertEqual([j['state'] for j in items], ['offline', 'offline'])

    def test_waiting_while_joycond_holds_the_device(self):
        items = joycons(True, False)
        devs = jc.parse_input_devices(self.raw_only)
        self.assertEqual(jc.derive_states(items, devs, {'event3': 0o600}), 'none')
        self.assertEqual([j['state'] for j in items], ['waiting', 'offline'])

    def test_single_left_and_right(self):
        devs = jc.parse_input_devices(self.raw_only)
        items = joycons()
        self.assertEqual(jc.derive_states(items, devs, {'event3': 0o666, 'event5': 0o600}), 'single_l')
        self.assertEqual([j['state'] for j in items], ['single', 'waiting'])
        items = joycons()
        self.assertEqual(jc.derive_states(items, devs, {'event3': 0o600, 'event5': 0o666}), 'single_r')
        self.assertEqual([j['state'] for j in items], ['waiting', 'single'])

    def test_imu_node_mode_is_ignored(self):
        items = joycons(True, False)
        devs = jc.parse_input_devices(self.raw_only)
        self.assertEqual(jc.derive_states(items, devs, {'event3': 0o600, 'event4': 0o666}), 'none')

    def test_single_matches_by_address(self):
        items = [{'address': '98:B6:E9:00:00:01', 'side': 'L', 'connected': True}]
        devs = jc.parse_input_devices(self.raw_only)
        jc.derive_states(items, devs, {'event3': 0o666})
        self.assertEqual(items[0]['state'], 'waiting')

    def test_dual(self):
        items = joycons()
        devs = jc.parse_input_devices(PROC)
        self.assertEqual(jc.derive_states(items, devs, {'event3': 0o600, 'event5': 0o600}), 'dual')
        self.assertEqual([j['state'] for j in items], ['dual', 'dual'])


class BatteryTests(unittest.TestCase):
    def make(self, root, hid_id, uniq, level, status):
        supply = os.path.join(root, 'class/power_supply/nintendo_switch_controller_battery_' + hid_id)
        hid = os.path.join(root, 'bus/hid/devices', hid_id)
        os.makedirs(supply)
        os.makedirs(hid)
        Path(supply, 'capacity_level').write_text(level + '\n')
        Path(supply, 'status').write_text(status + '\n')
        Path(hid, 'uevent').write_text('DRIVER=nintendo\nHID_ID=0005:0000057E:00002006\n'
                                       'HID_UNIQ=%s\n' % uniq)

    def test_lookup_by_address(self):
        with tempfile.TemporaryDirectory() as root:
            self.make(root, '0005:057E:2006.0003', '98:b6:e9:aa:bb:01', 'Full', 'Discharging')
            self.make(root, '0005:057E:2007.0004', '98:b6:e9:aa:bb:02', 'Low', 'Charging')
            self.assertEqual(jc.battery(L_MAC, root), ('Full', False))
            self.assertEqual(jc.battery(R_MAC, root), ('Low', True))
            self.assertEqual(jc.battery('00:11:22:33:44:55', root), (None, None))

    def test_unknown_level_is_none(self):
        with tempfile.TemporaryDirectory() as root:
            self.make(root, '0005:057E:2006.0003', L_MAC, 'Unknown', 'Discharging')
            self.assertEqual(jc.battery(L_MAC, root), (None, False))

    def test_missing_sysfs(self):
        with tempfile.TemporaryDirectory() as root:
            self.assertEqual(jc.battery(L_MAC, root), (None, None))


class MacTests(unittest.TestCase):
    def test_valid(self):
        for mac in (L_MAC, L_MAC.lower(), '00:00:00:00:00:00'):
            self.assertTrue(jc.valid_mac(mac), mac)

    def test_invalid(self):
        for mac in ('', L_MAC + '\n', L_MAC + ':00', '98:B6:E9:AA:BB', '98-B6-E9-AA-BB-58',
                    '98:B6:E9:AA:BB:5G', '/org/bluez/hci0', '../' + L_MAC, ' ' + L_MAC, None, 42):
            self.assertFalse(jc.valid_mac(mac), repr(mac))

    def test_forget_and_connect_reject_before_touching_dbus(self):
        self.assertEqual(jc.forget('x; rm -rf /'), {'removed': False, 'error': 'invalid address'})
        self.assertEqual(jc.connect('nope'), {'connected': False, 'error': 'invalid address'})


class WatchdogTest(unittest.TestCase):
    def test_strikes_count_silent_windows_and_reset(self):
        s = jc.update_strikes({}, {L_MAC: 0, R_MAC: 120})
        self.assertEqual(s, {L_MAC: 1})
        s = jc.update_strikes(s, {L_MAC: 0, R_MAC: 0})
        self.assertEqual(s, {L_MAC: 2, R_MAC: 1})
        # Reports again, or gone from hidraw: forget it.
        self.assertEqual(jc.update_strikes(s, {L_MAC: 5}), {})

    def test_stall_reported_once_and_recovery_noticed(self):
        self.assertEqual(jc.stall_changes({L_MAC: 3, R_MAC: 1}, 3, set()), ([L_MAC], []))
        self.assertEqual(jc.stall_changes({L_MAC: 4}, 3, {L_MAC}), ([], []))
        self.assertEqual(jc.stall_changes({}, 3, {L_MAC}), ([], [L_MAC]))

    def test_hidraw_joycons_reads_uevents(self):
        with tempfile.TemporaryDirectory() as root:
            for node, name, uniq in (('hidraw0', 'Joy-Con (L)', L_MAC.lower()),
                                     ('hidraw1', 'Some Mouse', 'aa:bb:cc:dd:ee:ff')):
                d = os.path.join(root, 'class/hidraw', node, 'device')
                os.makedirs(d)
                with open(os.path.join(d, 'uevent'), 'w') as f:
                    f.write('HID_NAME=%s\nHID_UNIQ=%s\n' % (name, uniq))
            self.assertEqual(jc.hidraw_joycons(root), {'hidraw0': L_MAC})


if __name__ == '__main__':
    unittest.main()
