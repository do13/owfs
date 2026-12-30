#!/bin/sh
# Build Debian/Ubuntu packages of owfs with the patches of this branch.
#
# Runs INSIDE a container of the target distribution (debian:trixie,
# ubuntu:24.04, ...). Takes the distribution's own owfs source package
# (apt-get source owfs), adds the commits since BASE as quilt patches and
# builds binary packages.
#
#   docker run --rm -v "$PWD":/src:ro -v "$PWD/out":/out ubuntu:26.04 \
#       sh /src/packaging/deb/build-deb.sh
#
# Environment:
#   BASE        upstream commit the patches start from (default: 62cb355d, master before this work)
#   UPSTREAM    fixes from upstream master before BASE that the distributions' 3.2p4 lacks
#   PATCH_PATHS paths included in the patches (default: module)
#   LOCAL_TAG   version suffix (default: usbserial)
#   REVISION    number appended to LOCAL_TAG (default: 1)
#   DEBFULLNAME / DEBEMAIL  changelog entry author
#   HOST_UID / HOST_GID  owner of the output files (default: owner of /out)

set -eu

BASE=${BASE:-62cb355d}
# whitespace (needed by the next one), start arguments in the UUID,
# notify socket path, DS2404 transaction without end
UPSTREAM=${UPSTREAM-"10d7e85ae d1ccbf983 07aa13845 b097c8e7e"}
PATCH_PATHS=${PATCH_PATHS:-module}
LOCAL_TAG=${LOCAL_TAG:-usbserial}
REVISION=${REVISION:-1}
export DEBFULLNAME="${DEBFULLNAME:-owfs package build}"
export DEBEMAIL="${DEBEMAIL:-builder@localhost}"
export DEBIAN_FRONTEND=noninteractive
SRC=/src
OUT=/out

. /etc/os-release
CODENAME=${VERSION_CODENAME:-unknown}
echo "### building for $ID $CODENAME"

# --- enable source repositories
if ls /etc/apt/sources.list.d/*.sources > /dev/null 2>&1; then
    sed -i 's/^Types: deb$/Types: deb deb-src/' /etc/apt/sources.list.d/*.sources
fi
if [ -s /etc/apt/sources.list ] && ! grep -q '^deb-src' /etc/apt/sources.list; then
    sed -n 's/^deb /deb-src /p' /etc/apt/sources.list >> /etc/apt/sources.list
fi

apt-get update -q
apt-get install -y -q --no-install-recommends \
    dpkg-dev devscripts quilt git ca-certificates build-essential fakeroot

# --- distribution source package
WORK=$(mktemp -d)
cd "$WORK"
apt-get source -q owfs
apt-get build-dep -y -q owfs
cd owfs-*/
OLDVER=$(dpkg-parsechangelog -S Version)
echo "### distribution version $OLDVER"

# --- our commits as quilt patches
git config --global --add safe.directory '*'
PATCHDIR=$(mktemp -d)
git -C "$SRC" format-patch -q --no-signature -o "$PATCHDIR" "$BASE..HEAD" -- $PATCH_PATHS
n=0
for c in $UPSTREAM; do      # 0000-*: before our own patches
    n=$((n + 1))
    git -C "$SRC" format-patch -q --no-signature --stdout -1 "$c" -- $PATCH_PATHS > "$PATCHDIR/0000-$n-upstream-$c.patch"
done
[ -n "$(ls "$PATCHDIR")" ] || { echo "no patches between $BASE and HEAD"; exit 1; }
mkdir -p debian/patches
touch debian/patches/series
export QUILT_PATCHES=debian/patches
# the distribution's patches first (apt-get source usually applied them already)
quilt push -a -q > /dev/null 2>&1 || true
# then ours, one by one: a fix the distribution already took over is skipped
for p in "$PATCHDIR"/*.patch; do
    name="$LOCAL_TAG-$(basename "$p")"
    if patch -p1 -R --dry-run -s -f < "$p" > /dev/null 2>&1; then
        echo "### skipped, already in the distribution package: $(basename "$p")"
        continue
    fi
    cp "$p" "debian/patches/$name"
    echo "$name" >> debian/patches/series
    quilt push -q > /dev/null || { echo "### patch does not apply: $(basename "$p")"; exit 1; }
done
quilt pop -a -q

# --- version and changelog
NEWVER="$OLDVER+$LOCAL_TAG$REVISION~$CODENAME"
dch -v "$NEWVER" -D "$CODENAME" --force-distribution \
    "USB serial bus master hotplug monitor (--usbserial=scan), extended PBM protocol and fixes from git $(git -C "$SRC" rev-parse --short HEAD)."

# --- build
dpkg-buildpackage -b -us -uc -j"$(nproc)"

mkdir -p "$OUT/$ID-$CODENAME"
cp ../*.deb "$OUT/$ID-$CODENAME/"
chown -R "${HOST_UID:-$(stat -c %u "$OUT")}:${HOST_GID:-$(stat -c %g "$OUT")}" "$OUT/$ID-$CODENAME"
echo "### packages in $OUT/$ID-$CODENAME:"
ls -1 "$OUT/$ID-$CODENAME"
