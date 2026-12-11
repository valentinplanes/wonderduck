#!/bin/sh
# Joy-Con support: the hid-nintendo driver (DKMS) and joycond. Run as root. Idempotent:
# re-run after an update, or let wonderduck-joycon-setup.service do it at boot.
#
#   sudo sh deploy/joycon/install.sh           # install / repair
#   sudo sh deploy/joycon/install.sh --check   # exit 0 if nothing is missing, 1 otherwise
set -eu

HERE=$(cd "$(dirname "$0")" && pwd)
DKMS_DIR="$HERE/hid-nintendo-dkms"
DKMS_VER=$(sed -n 's/^PACKAGE_VERSION="\(.*\)"$/\1/p' "$DKMS_DIR/dkms.conf")
DKMS_SRC="/usr/src/hid-nintendo-$DKMS_VER"
JOYCOND_REPO=https://github.com/DanielOgorchock/joycond
JOYCOND_COMMIT=4fe23eed61965e951402520d872ab497c8c93703
JOYCOND_STAMP=/usr/local/share/joycond/REVISION
# dkms + headers build the driver; python-is-python3 because the 4.19 kernel's build scripts
# call `python`; the rest builds joycond.
PKGS="dkms make gcc python-is-python3 git cmake g++ libevdev-dev libudev-dev"
KVER=$(uname -r)

say()  { printf '==> %s\n' "$*"; }
die()  { printf 'error: %s\n' "$*" >&2; exit 1; }
[ "$(id -u)" = 0 ] || die "run as root"

missing_pkgs() {
    for p in $PKGS; do dpkg -s "$p" >/dev/null 2>&1 || printf '%s ' "$p"; done
}
sources_changed() {
    for f in dkms.conf Makefile hid-nintendo.c hid-ids.h; do
        cmp -s "$DKMS_DIR/$f" "$DKMS_SRC/$f" || return 0
    done
    return 1
}
driver_ok() {
    ! sources_changed && dkms status "hid-nintendo/$DKMS_VER" -k "$KVER" 2>/dev/null | grep -q installed
}
fastconn_ok() {
    grep -Eq '^[[:space:]]*FastConnectable[[:space:]]*=[[:space:]]*true' /etc/bluetooth/main.conf 2>/dev/null
}
joycond_ok() {
    [ -x /usr/bin/joycond ] && [ "$(cat "$JOYCOND_STAMP" 2>/dev/null)" = "$JOYCOND_COMMIT" ] \
        && systemctl is-enabled joycond >/dev/null 2>&1
}

if [ "${1:-}" = --check ]; then
    [ -z "$(missing_pkgs)" ] && driver_ok && joycond_ok && fastconn_ok \
        && systemctl is-enabled wonderduck-joycon-watchdog >/dev/null 2>&1
    exit
fi

missing=$(missing_pkgs)
if [ -n "$missing" ]; then
    say "installing: $missing"
    apt-get update -qq || true
    # shellcheck disable=SC2086  # word-splitting the package list is the point
    DEBIAN_FRONTEND=noninteractive apt-get install -y -qq $missing
fi

if driver_ok; then
    say "hid-nintendo $DKMS_VER already installed for $KVER"
else
    if sources_changed; then
        say "deploying hid-nintendo DKMS sources to $DKMS_SRC"
        dkms remove "hid-nintendo/$DKMS_VER" --all >/dev/null 2>&1 || true
        rm -rf "$DKMS_SRC" && mkdir -p "$DKMS_SRC"
        cp "$DKMS_DIR"/dkms.conf "$DKMS_DIR"/Makefile "$DKMS_DIR"/hid-nintendo.c "$DKMS_DIR"/hid-ids.h "$DKMS_SRC/"
    fi
    # A hand-built copy from before DKMS would shadow the DKMS one.
    rm -f "/lib/modules/$KVER/extra/hid-nintendo.ko"
    say "building hid-nintendo via DKMS for $KVER (takes a minute)"
    dkms install "hid-nintendo/$DKMS_VER" -k "$KVER"
fi

if joycond_ok; then
    say "joycond $JOYCOND_COMMIT already installed"
else
    work=$(mktemp -d)
    trap 'rm -rf "$work"' EXIT
    say "building joycond $JOYCOND_COMMIT"
    git init -q "$work/joycond"
    git -C "$work/joycond" fetch -q --depth 1 "$JOYCOND_REPO" "$JOYCOND_COMMIT"
    git -C "$work/joycond" checkout -q FETCH_HEAD
    mkdir "$work/joycond/build"
    (cd "$work/joycond/build" && cmake .. -DCMAKE_BUILD_TYPE=Release >/dev/null && make -s && make -s install)
    install -D -m 0644 "$work/joycond/build/install_manifest.txt" /usr/local/share/joycond/install_manifest.txt
    echo "$JOYCOND_COMMIT" > "$JOYCOND_STAMP"
    udevadm control --reload
    systemctl daemon-reload
    systemctl enable joycond
    systemctl restart joycond
fi

# A Joy-Con reconnects by paging the robot in short bursts; at BlueZ's default page-scan rate
# the robot misses them and a woken Joy-Con blinks forever. Fast connectable scans often enough.
BT_CONF=/etc/bluetooth/main.conf
if [ -f "$BT_CONF" ] && ! grep -Eq '^[[:space:]]*FastConnectable[[:space:]]*=[[:space:]]*true' "$BT_CONF"; then
    say "setting FastConnectable = true in $BT_CONF"
    if grep -Eq '^[[:space:]]*#?[[:space:]]*FastConnectable[[:space:]]*=' "$BT_CONF"; then
        sed -i -E 's|^[[:space:]]*#?[[:space:]]*FastConnectable[[:space:]]*=.*|FastConnectable = true|' "$BT_CONF"
    elif grep -q '^\[General\]' "$BT_CONF"; then
        sed -i '/^\[General\]/a FastConnectable = true' "$BT_CONF"
    else
        printf '\n[General]\nFastConnectable = true\n' >> "$BT_CONF"
    fi
fi
btmgmt fast-conn on >/dev/null 2>&1 || true  # now, without restarting bluetoothd

install -m 0644 "$HERE/wonderduck-joycon-setup.service" "$HERE/wonderduck-joycon-watchdog.service" /etc/systemd/system/
systemctl daemon-reload
systemctl enable wonderduck-joycon-setup.service >/dev/null 2>&1
systemctl enable --now wonderduck-joycon-watchdog.service >/dev/null 2>&1
say "Joy-Con support ready. Pair with: python3 scripts/joycon.py pair"
