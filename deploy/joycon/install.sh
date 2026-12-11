#!/bin/bash
# Install the hid-nintendo driver and joycond on the robot. Run with sudo. Idempotent.
set -euo pipefail

DRIVER_REPO=https://github.com/nicman23/dkms-hid-nintendo
DRIVER_COMMIT=2712136b19eed75bff01c1a6ffe2a23daf78a7bb
JOYCOND_REPO=https://github.com/DanielOgorchock/joycond
JOYCOND_COMMIT=4fe23eed61965e951402520d872ab497c8c93703

[ "$(id -u)" -eq 0 ] || { echo "Run with sudo." >&2; exit 1; }

kver=$(uname -r)
ko=/lib/modules/$kver/extra/hid-nintendo.ko
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

missing=()
for pkg in libevdev-dev git cmake g++ make; do
    dpkg -s "$pkg" >/dev/null 2>&1 || missing+=("$pkg")
done
if [ ${#missing[@]} -gt 0 ]; then
    apt-get update
    apt-get install -y "${missing[@]}"
fi

fetch() {  # fetch REPO COMMIT DIR
    git init -q "$3"
    git -C "$3" fetch -q --depth 1 "$1" "$2"
    git -C "$3" checkout -q FETCH_HEAD
}

if [ -f "$ko" ] && [ "$(modinfo -F vermagic "$ko" | awk '{print $1}')" = "$kver" ]; then
    echo "hid-nintendo already built for $kver"
else
    fetch "$DRIVER_REPO" "$DRIVER_COMMIT" "$work/driver"
    mkdir "$work/mod" "$work/bin"
    cp "$work/driver/src/hid-nintendo.c" "$work/driver/src/hid-ids.h" "$work/mod/"
    echo 'obj-m := hid-nintendo.o' > "$work/mod/Makefile"
    ln -s /usr/bin/python3 "$work/bin/python"  # kernel build scripts call `python`
    PATH="$work/bin:$PATH" make -C "/lib/modules/$kver/build" M="$work/mod" modules
    install -D -m 0644 "$work/mod/hid-nintendo.ko" "$ko"
    depmod -a
fi

if command -v joycond >/dev/null; then
    echo "joycond already installed"
else
    fetch "$JOYCOND_REPO" "$JOYCOND_COMMIT" "$work/joycond"
    mkdir "$work/joycond/build"
    (cd "$work/joycond/build" && cmake .. -DCMAKE_BUILD_TYPE=Release && make && make install)
    install -D -m 0644 "$work/joycond/build/install_manifest.txt" /usr/local/share/joycond/install_manifest.txt
fi

udevadm control --reload
systemctl enable --now joycond
echo "Done. Pair with: python3 scripts/joycon.py pair"
