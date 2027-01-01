#!/bin/sh
# Build a signed APT repository from the packages of build-deb.sh.
#
#   make-repo.sh <packages> <site> <url> [<extra>]
#
# <packages>  directory with one subdirectory per distribution, named
#             <id>-<codename> as build-deb.sh creates them (debian-trixie, ...)
# <site>      output directory, published as it is (GitHub Pages)
# <url>       URL the site is published at, for the instructions
# <extra>     directory with packages for all distributions (pbm-update,
#             pbm-firmware). A package with the section non-free/... goes into
#             the component non-free.
#
# Signs with the default secret key of gpg (GNUPGHOME). Needs reprepro.

set -eu

IN=$1
SITE=$2
URL=$3
EXTRA=${4:-}
NAME=owfs-do13
KEYRING=$NAME-archive-keyring.gpg

FPR=$(gpg --batch --list-secret-keys --with-colons | awk -F: '/^fpr/ { print $10; exit }')
[ -n "$FPR" ] || { echo "no secret key for signing"; exit 1; }

WORK=$(mktemp -d)
mkdir -p "$WORK/conf" "$SITE"

# --- one suite per distribution codename
for d in "$IN"/*/; do
    d=${d%/}
    codename=${d##*/}; codename=${codename#*-}
    archs=$(ls "$d"/*.deb | sed -n 's/.*_\([a-z0-9]*\)\.deb$/\1/p' | sort -u | grep -v '^all$' | tr '\n' ' ')
    cat >> "$WORK/conf/distributions" <<EOF
Origin: do13 owfs
Label: owfs-usbserial
Codename: $codename
Architectures: $archs
Components: main non-free
Description: owfs with USB serial hotplug and extended PBM protocol
SignWith: $FPR

EOF
done

for d in "$IN"/*/; do
    d=${d%/}
    codename=${d##*/}; codename=${codename#*-}
    # without the -dbgsym packages: large, and rarely wanted from here
    reprepro --basedir "$WORK" --outdir "$SITE" includedeb "$codename" \
        $(ls "$d"/*.deb | grep -v -- '-dbgsym_')
    if [ -n "$EXTRA" ]; then
        reprepro --basedir "$WORK" --outdir "$SITE" includedeb "$codename" \
            $(ls "$EXTRA"/*.deb | grep -v -- '-dbgsym_')
    fi
done
rm -rf "$SITE/db" "$SITE/conf"

# --- key and instructions
gpg --batch --export "$FPR" > "$SITE/$KEYRING"
gpg --batch --armor --export "$FPR" > "$SITE/$NAME-archive-key.asc"
FPR_SPACED=$(echo "$FPR" | sed 's/\(....\)/\1 /g; s/ $//')
SUITES=$(sed -n 's/^Codename: //p' "$WORK/conf/distributions" | tr '\n' ' ')
PACKAGES=$(reprepro --basedir "$WORK" --outdir "$SITE" list "$(echo $SUITES | cut -d' ' -f1)" \
    | sed -n 's/^[^ ]* \([^ ]*\) \(.*\)$/<li><code>\1<\/code> \2<\/li>/p' | sort -u)
touch "$SITE/.nojekyll"

cat > "$SITE/index.html" <<HTML
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>owfs APT repository (do13)</title>
<style>
 body { font-family: system-ui, sans-serif; max-width: 52rem; margin: 2rem auto; padding: 0 1rem; line-height: 1.5; color: #222; }
 pre { background: #f4f4f4; padding: .8rem 1rem; overflow-x: auto; border-radius: 4px; }
 code { font-size: .95em; }
</style>
</head>
<body>
<h1>owfs APT repository</h1>
<p>Packages of <a href="https://github.com/do13/owfs">owfs</a> with the changes of this fork,
built from the distributions' own owfs packages, for amd64 and arm64:</p>
<ul>
<li><b>USB serial hotplug</b> (<code>--usbserial=scan</code>, Linux): known bus masters
(PBM01-USB) are added when plugged in and removed when unplugged, right away on
kernel uevents and by a periodic scan, also in containers.</li>
<li><b>Extended PBM protocol</b> for firmware 0.154 and newer: short accesses 3 to 5
times faster.</li>
<li><b>PBM low latency</b>: 1 ms USB latency instead of 16 ms, short accesses 1.5 to
8 times faster (<code>--pbm_stdlatency</code> keeps the default).</li>
<li><b>DS18B20</b>: powered sensors on the PBM are polled (12 bit about 700 instead of
1065 ms); simultaneous conversion powers parasite sensors correctly (no 85 &deg;C).</li>
<li><b>PBM firmware update</b>: <a href="https://github.com/do13/pbm-update">pbm-update</a>
(GPLv2) writes the firmware of the package <code>pbm-firmware</code> to the PBM, see
<a href="#firmware">below</a>.</li>
</ul>
<p>Details, options and measurements: <a href="https://github.com/do13/owfs#about-this-fork">README</a>.</p>

<h2>Setup</h2>
<p>Suites: <code>$SUITES</code>. Use the codename of your distribution
(<code>. /etc/os-release; echo \$VERSION_CODENAME</code>):</p>
<pre>sudo curl -fsSL -o /usr/share/keyrings/$KEYRING $URL/$KEYRING
. /etc/os-release
sudo tee /etc/apt/sources.list.d/$NAME.sources &lt;&lt;EOF
Types: deb
URIs: $URL
Suites: \$VERSION_CODENAME
Components: main
Signed-By: /usr/share/keyrings/$KEYRING
EOF
sudo apt update
sudo apt install owserver</pre>
<p>The packages carry a higher version than the distribution's own owfs packages
(<code>+usbserial</code> suffix), so <code>apt upgrade</code> keeps them.</p>

<h2>Configuration</h2>
<p>In <code>/etc/owfs.conf</code>, instead of the <code>FAKE</code> line:</p>
<pre>server: usbserial = scan
server: port = localhost:4304</pre>
<p>Then <code>sudo systemctl restart owserver</code> and <code>owdir -s 4304 /</code>.</p>

<h2 id="firmware">PBM firmware update</h2>
<p>The firmware is proprietary, therefore it is in the component <code>non-free</code>.
Add it to <code>/etc/apt/sources.list.d/$NAME.sources</code>:</p>
<pre>Components: main non-free</pre>
<p>Then:</p>
<pre>sudo apt update
sudo apt install pbm-update pbm-firmware
sudo systemctl stop owserver.socket owserver.service
sudo pbm-update --latest /dev/ttyUSB0
sudo systemctl start owserver.socket owserver.service</pre>
<p>Installing the packages does not change the PBM. All steps, and what to do after an
interrupted update: <a href="https://github.com/do13/pbm-update">pbm-update</a>.</p>

<h2>Signing key</h2>
<p><code>do13 owfs APT repository</code>, ed25519, fingerprint<br>
<code>$FPR_SPACED</code><br>
<a href="$KEYRING">$KEYRING</a> (binary) &middot; <a href="$NAME-archive-key.asc">$NAME-archive-key.asc</a> (ASCII)</p>
<p>Check the fingerprint before you trust the key:</p>
<pre>gpg --show-keys /usr/share/keyrings/$KEYRING</pre>

<h2>Packages (${SUITES%% *})</h2>
<ul>
$PACKAGES
</ul>
</body>
</html>
HTML

rm -rf "$WORK"
echo "### repository in $SITE: $SUITES"
