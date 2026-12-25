#!/bin/sh
# Fetch CAMotics and LinuxCNC's interpreter into a directory, without sudo.
# Usage: ./setup.sh DIR
# Needs curl, sha256sum, dpkg-deb. Built for Ubuntu 24.04 / Mint 22, x86_64.
# Nothing is installed: packages are only unpacked, no package scripts run.
# The old V8 and OpenSSL libraries are for these test tools only.
set -eu
[ $# -eq 1 ] || { echo "usage: $0 DIR" >&2; exit 2; }
mkdir -p "$1"
DIR=$(cd "$1" && pwd)
mkdir -p "$DIR/debs" "$DIR/camotics" "$DIR/lcnc"

DEB=http://deb.debian.org/debian/pool/main
OLD=http://archive.debian.org/debian/pool/main
UBU=http://archive.ubuntu.com/ubuntu/pool/universe

get() { # where sha256 url
  f="$DIR/debs/${3##*/}"
  if [ ! -f "$f" ]; then
    curl -fL --retry 3 -o "$f.part" "$3"
    mv "$f.part" "$f"
  fi
  echo "$2  $f" | sha256sum -c - >/dev/null || { echo "bad checksum: $f" >&2; exit 1; }
  dpkg-deb -x "$f" "$DIR/$1"
}

get camotics 5dc5ba0c53a8eb8ce6b3bd2c3bd903465fde860742a7764f2511b188a507c2c0 \
  https://camotics.org/builds/release/debian-stable-64bit/camotics_1.2.0_amd64.deb
get camotics 832c9c63c81cdd1b547689ec28c374346355002d42c301da30dffb6a2c7e3db3 \
  $OLD/libv/libv8-3.14/libv8-3.14.5_3.14.5.8-8.1_amd64.deb
get camotics aadf8b4b197335645b230c2839b4517aa444fd2e8f434e5438c48a18857988f7 \
  $DEB/o/openssl/libssl1.1_1.1.1w-0+deb11u1_amd64.deb
get camotics f634b6940ac5070edf5a9c67a2625c8c96c55d8fd5da3fa891dce3c43cb4b81c \
  $UBU/q/qtwebsockets-opensource-src/libqt5websockets5_5.15.13-1_amd64.deb

get lcnc 6163f483df1c626a186bcf722b2e03115c0ad116a3a8411b311071cc3d52176c \
  "$DEB/l/linuxcnc/linuxcnc-uspace_2.9.0~pre1+git20230208.f1270d6ed7-1+deb12u2_amd64.deb"
get lcnc b1210dc31913a657fe7d70eaa68dc9ac58f5de7f279c99a52a99640b3b3d886a \
  $DEB/b/boost1.74/libboost-python1.74.0_1.74.0+ds1-21_amd64.deb
get lcnc 63845d53d5f64d2362cfb6007ec175ad1c6044cebe60a1885eff76d2ce637c35 \
  $DEB/p/python3.11/libpython3.11_3.11.2-6+deb12u8_amd64.deb
get lcnc f3beaa03994ffedacf73c43a0843d53b062d347115d8af65bee2034552a4e6f9 \
  $DEB/p/python3.11/libpython3.11-minimal_3.11.2-6+deb12u8_amd64.deb
get lcnc 890b3540dad8a1ccc0deeca025db735bcc82629a76adacbe3b50fcc06ed528ca \
  $DEB/p/python3.11/libpython3.11-stdlib_3.11.2-6+deb12u8_amd64.deb

V8=$(dirname "$(find "$DIR/camotics" -name 'libv8.so*' | head -n 1)")
CAMLIB="$V8:$DIR/camotics/usr/lib/x86_64-linux-gnu"
LCLIB="$DIR/lcnc/usr/lib:$DIR/lcnc/usr/lib/x86_64-linux-gnu"
for b in "$CAMLIB $DIR/camotics/usr/bin/camsim" "$LCLIB $DIR/lcnc/usr/bin/rs274"; do
  if LD_LIBRARY_PATH=${b% *} ldd "${b#* }" | grep 'not found'; then
    echo "missing system libraries for ${b#* }" >&2
    exit 1
  fi
done

cat <<END

Done. run.py sets these itself. By hand, set them per command, not in your
shell: PYTHONHOME breaks the system python.

  LD_LIBRARY_PATH=$CAMLIB \\
    $DIR/camotics/usr/bin/camsim

  LD_LIBRARY_PATH=$LCLIB PYTHONHOME=$DIR/lcnc/usr \\
    $DIR/lcnc/usr/bin/rs274
END
