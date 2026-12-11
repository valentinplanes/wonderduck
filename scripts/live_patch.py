#!/usr/bin/python3
"""Install files on a live robot the way scripts/update.py does: rest first, always.

    sudo python3 scripts/live_patch.py --file /tmp/padd.new:target/release/padd --restart padd

The robot is put to rest (sit, rest movement, torque off) and a maintenance lease is held so no
controller can stand it up again; only once robotd confirms "rested" are the files replaced and
the named service restarted (padd, Studio or robotd itself). If the rest cannot be confirmed,
nothing is installed. Restarting padd also restarts robotd (torque stays off); press + (Start)
afterwards.
"""
import argparse
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOCKET = "/run/robotd.sock"
RESTART = {
    # robotd respawns these; killing padd makes robotd stop and restart with it.
    "padd": ["pkill", "-x", "padd"],
    "studio": ["pkill", "-f", "extensions/wonderduck_studio/console/server.py"],
    "robotd": ["systemctl", "restart", "robotd"],
}


def parse_file(spec):
    source, sep, target = spec.partition(":")
    if not sep or not source or not target:
        raise argparse.ArgumentTypeError("--file wants SOURCE:TARGET")
    target = Path(target)
    return Path(source), target if target.is_absolute() else ROOT / target


def rested_lease():
    sys.path.insert(0, str(ROOT / "extensions/wonderduck_studio/console"))
    try:
        from app.robot.studio import MaintenanceLease
        from app.robot.workspace_rest import ensure_rest, rest_status
    finally:
        sys.path.pop(0)
    print("resting the robot…", flush=True)
    ensure_rest(SOCKET)
    lease = MaintenanceLease(SOCKET)
    lease.request("acquire")
    # A Start may have landed before the lease: check again now nothing else can change it.
    if rest_status(SOCKET) != ("rested", False) or not lease.alive():
        lease.close()
        raise RuntimeError("could not confirm the robot is rested and locked; nothing installed")
    print("rested, control locked", flush=True)
    return lease


def install(source, target):
    tmp = target.with_name(target.name + ".live-patch")
    shutil.copyfile(source, tmp)
    shutil.copymode(target if target.exists() else source, tmp)
    if target.exists():
        st = target.stat()
        os.chown(tmp, st.st_uid, st.st_gid)
    os.replace(tmp, target)
    print("installed", target, flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--file", type=parse_file, action="append", default=[], required=True)
    parser.add_argument("--restart", choices=sorted(RESTART), action="append", default=[])
    args = parser.parse_args(argv)
    for source, _ in args.file:
        if not source.is_file():
            parser.error("no such file: %s" % source)
    lease = rested_lease()
    try:
        for source, target in args.file:
            install(source, target)
        for name in args.restart:
            subprocess.run(RESTART[name], check=False)
            print("restarted", name, flush=True)
        if args.restart:
            time.sleep(5)  # let robotd respawn it while the lease still holds control
    finally:
        try:
            lease.close()
        except Exception:  # robotd may have restarted under the lease; it is gone either way
            pass
    print("done; press + (Start) to stand the robot up again", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
