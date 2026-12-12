#!/usr/bin/python3
"""Pair, inspect, reconnect and forget Nintendo Joy-Cons through BlueZ.

`watchdog` (root, wonderduck-joycon-watchdog.service) logs and quacks when a
Joy-Con's link stays up but its HID reports stop: seen on this duck after radio
trouble, and neither BlueZ nor hid-nintendo notices it.

Needs the hid-nintendo driver and joycond (deploy/joycon/install.sh).  Runs as
the unprivileged wonderduck user.  dbus/gi are imported lazily so the pure
parsing helpers import anywhere (tests run on macOS).
"""

import argparse
import glob
import json
import os
import re
import sys
import time

BLUEZ = "org.bluez"
DEVICE = "org.bluez.Device1"
ADAPTER = "org.bluez.Adapter1"
PROPERTIES = "org.freedesktop.DBus.Properties"
OBJECT_MANAGER = "org.freedesktop.DBus.ObjectManager"

NAMES = {"Joy-Con (L)": "L", "Joy-Con (R)": "R"}
RAW_NAMES = {"Nintendo Switch Left Joy-Con": "L", "Nintendo Switch Right Joy-Con": "R"}
COMBINED_NAME = "Nintendo Switch Combined Joy-Cons"
BATTERY_LEVELS = ("Full", "High", "Normal", "Low", "Critical")
MAC_RE = re.compile(r"[0-9A-Fa-f]{2}(?::[0-9A-Fa-f]{2}){5}")


# ---------------------------------------------------------------- pure parts

def valid_mac(address):
    return isinstance(address, str) and MAC_RE.fullmatch(address) is not None


def parse_input_devices(text):
    """Parse /proc/bus/input/devices into [{"name", "uniq", "event"}]."""
    devices = []
    for block in text.split("\n\n"):
        dev = {"name": "", "uniq": "", "event": None}
        for line in block.splitlines():
            if line.startswith("N: Name="):
                dev["name"] = line[len("N: Name="):].strip().strip('"')
            elif line.startswith("U: Uniq="):
                dev["uniq"] = line[len("U: Uniq="):].strip()
            elif line.startswith("H: Handlers="):
                events = [h for h in line.split("=", 1)[1].split() if h.startswith("event")]
                dev["event"] = events[0] if events else None
        if dev["name"]:
            devices.append(dev)
    return devices


def derive_states(joycons, devices, modes):
    """Fill joycon["state"] and return the pad mode.

    joycons: [{"address", "side", "connected"}]; devices: parse_input_devices();
    modes: {"event3": 0o666} permission bits of /dev/input nodes.
    """
    combined = any(d["name"] == COMBINED_NAME for d in devices)
    released = set()  # (side, uniq) of raw Joy-Con nodes joycond opened up (single mode)
    for d in devices:
        side = RAW_NAMES.get(d["name"])
        if side and d["event"] and modes.get(d["event"]) == 0o666:
            released.add((side, d["uniq"].lower()))
    for jc in joycons:
        if not jc["connected"]:
            jc["state"] = "offline"
        elif combined:
            jc["state"] = "dual"
        elif (jc["side"], jc["address"].lower()) in released or (jc["side"], "") in released:
            jc["state"] = "single"
        else:
            jc["state"] = "waiting"
    if combined and any(jc["connected"] for jc in joycons):
        return "dual"
    for side in ("L", "R"):
        if any(jc["side"] == side and jc["state"] == "single" for jc in joycons):
            return "single_" + side.lower()
    return "none"


def battery(address, sysfs_root="/sys"):
    """Return (capacity_level or None, charging or None) for a Joy-Con address."""
    pattern = os.path.join(sysfs_root, "class/power_supply/nintendo_switch_controller_battery_*")
    for supply in glob.glob(pattern):
        hid_id = os.path.basename(supply).rsplit("_", 1)[1]
        try:
            with open(os.path.join(sysfs_root, "bus/hid/devices", hid_id, "uevent")) as f:
                uniq = [l.split("=", 1)[1].strip() for l in f if l.startswith("HID_UNIQ=")]
            if not uniq or uniq[0].lower() != address.lower():
                continue
            level = _read(os.path.join(supply, "capacity_level"))
            status = _read(os.path.join(supply, "status"))
        except OSError:
            continue
        charging = None if status is None else status in ("Charging", "Full")
        return (level if level in BATTERY_LEVELS else None), charging
    return None, None


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


# ---------------------------------------------------------------- BlueZ

def _bluez():
    import dbus
    from dbus.mainloop.glib import DBusGMainLoop
    DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    om = dbus.Interface(bus.get_object(BLUEZ, "/"), OBJECT_MANAGER)
    return dbus, bus, om


def _adapter(dbus, bus, om):
    path = next(p for p, i in om.GetManagedObjects().items() if ADAPTER in i)
    return dbus.Interface(bus.get_object(BLUEZ, path), ADAPTER)


def _find(om, address):
    """Path and props of the BlueZ Joy-Con with this address, or (None, None)."""
    for path, ifaces in om.GetManagedObjects().items():
        props = ifaces.get(DEVICE)
        if props and str(props.get("Address", "")).upper() == address.upper() \
                and str(props.get("Name", "")) in NAMES:
            return path, props
    return None, None


def _connect_retry(dbus, bus, path, seconds):
    dev = bus.get_object(BLUEZ, path)
    device = dbus.Interface(dev, DEVICE)
    props = dbus.Interface(dev, PROPERTIES)
    deadline = time.monotonic() + seconds
    error = None
    while True:
        try:
            if bool(props.Get(DEVICE, "Connected")):
                return True, None
            device.Connect(timeout=max(1, min(10, deadline - time.monotonic())))
        except dbus.DBusException as e:
            error = e.get_dbus_message() or e.get_dbus_name()  # "Host is down" when asleep
        if time.monotonic() >= deadline:
            return False, error or "timed out"
        time.sleep(1)


def status():
    dbus, bus, om = _bluez()
    joycons = []
    for path, ifaces in om.GetManagedObjects().items():
        props = ifaces.get(DEVICE)
        if not props or not props.get("Paired") or str(props.get("Name", "")) not in NAMES:
            continue
        name = str(props["Name"])
        address = str(props.get("Address", ""))
        level, charging = battery(address)
        joycons.append({"address": address, "side": NAMES[name], "name": name,
                        "connected": bool(props.get("Connected")),
                        "battery": level, "charging": charging})
    joycons.sort(key=lambda j: (j["side"], j["address"]))
    devices = parse_input_devices(_read("/proc/bus/input/devices") or "")
    modes = {}
    for d in devices:
        if d["event"]:
            try:
                modes[d["event"]] = os.stat("/dev/input/" + d["event"]).st_mode & 0o777
            except OSError:
                pass
    pad = derive_states(joycons, devices, modes)
    return {"joycons": joycons, "pad": pad}


def pair(seconds=60):
    dbus, bus, om = _bluez()
    from gi.repository import GLib
    adapter = _adapter(dbus, bus, om)
    loop = GLib.MainLoop()
    found = {}

    def consider(path, props):
        if not found and str(props.get("Name", "")) in NAMES:
            found.update(path=path, name=str(props["Name"]), address=str(props.get("Address", "")))
            loop.quit()

    def added(path, ifaces):
        if DEVICE in ifaces:
            consider(path, ifaces[DEVICE])

    def changed(iface, changed_props, _invalidated, path=None):
        if iface != DEVICE or ("Name" not in changed_props and "RSSI" not in changed_props):
            return
        props = dbus.Interface(bus.get_object(BLUEZ, path), PROPERTIES).GetAll(DEVICE)
        if "RSSI" in props:  # actually in range, not a cached entry
            consider(path, props)

    def timeout():
        loop.quit()
        return False

    receivers = [
        bus.add_signal_receiver(added, "InterfacesAdded", OBJECT_MANAGER),
        bus.add_signal_receiver(changed, "PropertiesChanged", PROPERTIES, path_keyword="path"),
    ]
    try:
        # Stale unpaired cache entries would never report RSSI again: drop them.
        for path, ifaces in om.GetManagedObjects().items():
            props = ifaces.get(DEVICE)
            if props and str(props.get("Name", "")) in NAMES and not props.get("Paired"):
                adapter.RemoveDevice(path)
        adapter.SetDiscoveryFilter({"Transport": "bredr"})
        adapter.StartDiscovery()
        GLib.timeout_add_seconds(max(1, int(seconds)), timeout)
        loop.run()
    except dbus.DBusException as e:
        return {"paired": None, "side": None, "error": e.get_dbus_message() or e.get_dbus_name()}
    finally:
        for r in receivers:
            r.remove()
        try:
            adapter.StopDiscovery()
        except dbus.DBusException:
            pass
    if not found:
        return {"paired": None, "side": None, "error": "no Joy-Con in pairing mode found"}

    side = NAMES[found["name"]]
    dev = bus.get_object(BLUEZ, found["path"])
    try:
        props = dbus.Interface(dev, PROPERTIES)
        if not props.Get(DEVICE, "Paired"):
            dbus.Interface(dev, DEVICE).Pair(timeout=30)
        props.Set(DEVICE, "Trusted", True)
    except dbus.DBusException as e:
        return {"paired": None, "side": side, "error": e.get_dbus_message() or e.get_dbus_name()}
    # The first connection usually drops; reconnecting while the lights blink works.
    ok, error = _connect_retry(dbus, bus, found["path"], 15)
    return {"paired": found["address"], "side": side, "error": None if ok else error}


def connect(address, seconds=20):
    if not valid_mac(address):
        return {"connected": False, "error": "invalid address"}
    dbus, bus, om = _bluez()
    path, _ = _find(om, address)
    if path is None:
        return {"connected": False, "error": "no such Joy-Con"}
    ok, error = _connect_retry(dbus, bus, path, seconds)
    return {"connected": ok, "error": error if not ok else None}


def forget(address):
    if not valid_mac(address):
        return {"removed": False, "error": "invalid address"}
    dbus, bus, om = _bluez()
    path, props = _find(om, address)
    if path is None:
        return {"removed": False, "error": "no such Joy-Con"}
    try:
        adapter = dbus.Interface(bus.get_object(BLUEZ, str(props["Adapter"])), ADAPTER)
        adapter.RemoveDevice(path)
    except dbus.DBusException as e:
        return {"removed": False, "error": e.get_dbus_message() or e.get_dbus_name()}
    return {"removed": True, "error": None}


# ---------------------------------------------------------------- CLI

# ---------------------------------------------------------------- watchdog

def hidraw_joycons(sysfs_root="/sys"):
    """{hidraw device name: MAC} for every Joy-Con hidraw node."""
    found = {}
    for uevent in glob.glob(os.path.join(sysfs_root, "class/hidraw/*/device/uevent")):
        fields = dict(line.split("=", 1) for line in (_read(uevent) or "").splitlines() if "=" in line)
        if fields.get("HID_NAME") in NAMES and valid_mac(fields.get("HID_UNIQ", "")):
            found[uevent.split("/")[-3]] = fields["HID_UNIQ"].upper()
    return found


def update_strikes(strikes, counts):
    """Silent windows in a row per MAC; a MAC that sent reports or vanished resets."""
    return {mac: strikes.get(mac, 0) + 1 for mac, n in counts.items() if n == 0}


def _count_reports(nodes, seconds):
    import select
    fds = {}
    for node, mac in nodes.items():
        try:
            fds[os.open("/dev/" + node, os.O_RDONLY | os.O_NONBLOCK)] = mac
        except OSError:
            pass
    counts = dict.fromkeys(fds.values(), 0)
    deadline = time.monotonic() + seconds
    try:
        while fds and (left := deadline - time.monotonic()) > 0:
            ready, _, _ = select.select(list(fds), [], [], left)
            for fd in ready:
                try:
                    os.read(fd, 512)
                    counts[fds[fd]] += 1
                except OSError:
                    pass
    finally:
        for fd in fds:
            os.close(fd)
    return counts


def stall_changes(strikes, strikes_needed, alerted):
    """(newly stalled, recovered) MACs, given the current strikes and who was already reported."""
    stalled = {mac for mac, n in strikes.items() if n >= strikes_needed}
    return sorted(stalled - alerted), sorted(alerted - set(strikes))


def _quack(tag="inquire"):
    """Ask robotd to play a duck sound so someone near the robot notices."""
    import socket
    try:
        with socket.socket(socket.AF_UNIX) as sock:
            sock.settimeout(2)
            sock.connect("/run/robotd.sock")
            sock.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": "robot.sound",
                                      "params": {"tag": tag}}) + "\n").encode())
            sock.recv(4096)
    except OSError:
        pass


def disconnect(address):
    """Drop the BlueZ link to this Joy-Con; it reconnects on its next button press."""
    dbus, bus, om = _bluez()
    path, _ = _find(om, address)
    if path is None:
        return "no such Joy-Con"
    try:
        dbus.Interface(bus.get_object(BLUEZ, path), DEVICE).Disconnect(timeout=10)
    except dbus.DBusException as e:
        return e.get_dbus_message() or e.get_dbus_name()
    return None


def watchdog(interval=1.0, window=1.0, strikes_needed=2):
    """Report Joy-Cons whose link is up but whose reports stopped, then drop their link.

    A Joy-Con streams ~60-130 reports/s even untouched, so two silent 1 s windows in a row is a
    stall, caught in ~4 s (joycond's combined pad holds the stalled half's last stick meanwhile).
    2026-12-12 capture: the stalled Joy-Con's own firmware goes silent (no host traffic, no
    sniff, no disconnect) while its baseband link stays up, so it never pages the robot
    again and every button press is lost. Dropping the link lets one press reconnect it (a
    firmware that stays wedged still needs its sync button pressed once).
    """
    strikes, alerted = {}, set()
    while True:
        strikes = update_strikes(strikes, _count_reports(hidraw_joycons(), window))
        stalled, recovered = stall_changes(strikes, strikes_needed, alerted)
        for mac in stalled:
            print(json.dumps({"watchdog": "stalled", "address": mac,
                              "silent_s": strikes[mac] * interval}), flush=True)
            _quack()
            print(json.dumps({"watchdog": "disconnected", "address": mac,
                              "error": disconnect(mac)}), flush=True)
            # joycond is left running: it re-attaches the half that comes back to the same
            # combined pad ("Detected reconnected joy-con"), so no L+R is needed. Restarting it
            # threw the pairing away and forced the gesture after every stall.
            alerted.add(mac)
        for mac in recovered:
            print(json.dumps({"watchdog": "recovered", "address": mac}), flush=True)
            alerted.discard(mac)
        time.sleep(interval)

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    p = sub.add_parser("pair")
    p.add_argument("--seconds", type=int, default=60)
    p = sub.add_parser("connect")
    p.add_argument("address")
    p.add_argument("--seconds", type=int, default=20)
    p = sub.add_parser("forget")
    p.add_argument("address")
    sub.add_parser("watchdog")
    args = parser.parse_args(argv)
    if args.cmd == "watchdog":
        watchdog()
    try:
        if args.cmd == "status":
            result, ok = status(), True
        elif args.cmd == "pair":
            result = pair(args.seconds)
            ok = result["paired"] is not None and result["error"] is None
        elif args.cmd == "connect":
            result = connect(args.address, args.seconds)
            ok = result["connected"]
        else:
            result = forget(args.address)
            ok = result["removed"]
    except Exception as e:  # missing dbus, BlueZ down, no adapter...
        result, ok = {"error": "%s: %s" % (type(e).__name__, e)}, False
    print(json.dumps(result))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
