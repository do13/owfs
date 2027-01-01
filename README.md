[![build](https://github.com/do13/owfs/actions/workflows/build.yml/badge.svg)](https://github.com/do13/owfs/actions/workflows/build.yml)
[![deb packages](https://github.com/do13/owfs/actions/workflows/deb.yml/badge.svg)](https://github.com/do13/owfs/actions/workflows/deb.yml)

# About this fork

This is [do13/owfs](https://github.com/do13/owfs), a fork of
[owfs/owfs](https://github.com/owfs/owfs) with these additions:

- **USB serial hotplug** (`--usbserial=scan`, Linux): known USB serial bus
  masters are detected when they are plugged in and removed with all their
  channels when they are unplugged. No device name in the configuration,
  no restart after a replug. Currently known: Power Bus Master
  (PBM01-USB).
  The kernel's uevents trigger a scan right away (an unplugged bus master is
  gone within about 0.3 s); a periodic scan covers systems without uevents,
  such as containers. The device node is found by its device number, so it
  may have another name (e.g. `/dev/ttyPBM0` in a container).
- **PBM low latency**: the FTDI chip of the PBM holds back short answers for
  16 ms by default. The driver sets 1 ms, which makes short accesses about
  1.5 to 2 times faster with firmware 0.154 and 4 to 8 times faster with
  older firmware.
- **Extended PBM protocol** for PBM firmware 0.154 and newer: reset, match
  ROM and data in one command, the whole directory in one request. Short
  accesses get 3 to 5 times faster. Older firmware keeps the old protocol.
  Detection also handles the PBM bootloader after a restart. The firmware
  version is read again when the PBM reconnects.
- **Faster DS18B20 on the PBM**: powered sensors are polled until the
  conversion is done instead of waiting the worst case (12 bit: about 700
  instead of 1065 ms), and the other channels stay usable meanwhile. The
  channel is only selected when it changes.
- **Simultaneous conversion** (`simultaneous/temperature`) recognizes
  parasite powered sensors and powers them with the strong pullup; before,
  they could report 85 °C afterwards. This affects all bus masters.
- **Fixes**: use-after-free when a bus master is removed at runtime, port
  leaks in the PBM driver, a request on the same channel could come between
  a strong pullup and the rest of a transaction, more robust hotplug scan.

owserver has no authentication: run it on `localhost` or in a trusted
network only (`server: port = localhost:4304`).

## Packages

Signed APT repository for Debian 12 (bookworm), 13 (trixie) and Ubuntu
22.04 (jammy), 24.04 (noble), 26.04 (resolute), amd64 and arm64. The packages
are the distributions' own owfs packages plus the changes of this fork, with a
higher version, so `apt upgrade` keeps them.

```sh
sudo curl -fsSL -o /usr/share/keyrings/owfs-do13-archive-keyring.gpg \
    https://do13.github.io/owfs/owfs-do13-archive-keyring.gpg
. /etc/os-release
sudo tee /etc/apt/sources.list.d/owfs-do13.sources <<EOF
Types: deb
URIs: https://do13.github.io/owfs
Suites: $VERSION_CODENAME
Components: main
Signed-By: /usr/share/keyrings/owfs-do13-archive-keyring.gpg
EOF
sudo apt update
sudo apt install owserver ow-shell
```

Signing key fingerprint: `F49C 8232 30F2 32C4 E5A2 163F 3772 D144 4355 AFC3`
(check with `gpg --show-keys /usr/share/keyrings/owfs-do13-archive-keyring.gpg`).
More at <https://do13.github.io/owfs/>. The packages are also attached to the
[releases](https://github.com/do13/owfs/releases).

## PBM firmware update

`pbm-update` writes a new firmware to the PBM on Linux. It checks the file and
the device first and compares the version afterwards. The firmware is in the
separate package `pbm-firmware`. The tool is free software (GPLv2), the firmware
is proprietary: it may be redistributed unmodified and used on PBM devices.
Therefore it is in the component `non-free`: change the line `Components: main`
in `/etc/apt/sources.list.d/owfs-do13.sources` to `Components: main non-free`.

```sh
sudo apt update
sudo apt install pbm-update pbm-firmware
sudo systemctl stop owserver.socket owserver.service
sudo pbm-update --latest /dev/ttyUSB0    # asks before writing, takes about 15 s
sudo systemctl start owserver.socket owserver.service
```

Installing the packages does not change the PBM. Do not disconnect it during the
update. All steps, and what to do after an interrupted update:
[pbm-update](https://github.com/do13/pbm-update).

## Options

| Option | Meaning |
|---|---|
| `--usbserial=scan` | detect known USB serial bus masters: right away on uevents, and every 5 seconds |
| `--usbserial=scan:<seconds>` | the same with another interval for the periodic scan |
| `--pbm=scan`, `--pbm=scan:<seconds>` | the same as `--usbserial=scan` |
| `--pbm=/dev/ttyUSB0` | as before: one PBM at a fixed device, no hotplug |
| `--pbm_lowlatency` | USB latency of the PBM 1 ms (default) |
| `--pbm_stdlatency` | keep the FTDI default of 16 ms |

Low latency costs about 1000 instead of about 60 USB interrupts per second
while owserver runs; on a Raspberry Pi 3 that is less than 0.2 % CPU. Use
`--pbm_stdlatency` on very weak or battery powered systems.

On the command line:

```sh
owserver --usbserial=scan -p 4304
owserver --usbserial=scan:10 -p 4304 --foreground --error_level=3   # watch it work
owdir -s 4304 /      # devices of all channels; bus.1, bus.2, ... per channel
```

With the packaged service, in `/etc/owfs.conf` (instead of the `FAKE` line):

```
server: usbserial = scan
server: port = localhost:4304
```

Then `sudo systemctl restart owserver`. The user that runs owserver needs
read and write access to `/dev/ttyUSB*`. The packaged service runs as root;
for another user use the group `dialout`.

With `--error_level=3` each event is logged, for example:

```
CONNECT: USB serial scan: PBM at /dev/ttyUSB0 added
CONNECT: USB serial scan: device ... disappeared, removing its bus master
```

### Containers

In an unprivileged container (e.g. LXC on Proxmox) the scan works with the
device passed in under any name, but there are no uevents: changes are seen
by the periodic scan. If the container gets a single device node from the
host, that node is stale after the PBM was unplugged and plugged in again
(`Permission denied`); restart the container, or let a udev rule on the host
pass the new node in.

---

# This is OWFS — the one-wire filesystem.

1-Wire is a data protocol stat allows simple connections to
clever chips. The chips are uniquely addressed, and have a
variety of types, including temperature and voltage sensors,
switches, memory and clocks.

The base functionality is in the owlib library. It includes adapter
interface, chip interface, caching, statistics, numeration and
command line processing.

## owfs
owfs is the filesystem portion of the package. It depends on fuse:
basically, fuse (<http://fuse.sourceforge.net>) exposes filesystem calls
in the appropriate directory to this program. This program then
calls owlib to query and modify the 1-wire bus.

Despite the project name, the _owfs_ package itself is **NOT** recommended
for any real use, it has well known issues with races etc.

## owserver
owserver is a generic backend. It can be remote, and shared by several
front ends.

This is the **recommended** way of accessing your 1-Wire bus.

## owhttpd
owhttpd is a simple webserver exposing owlib. It does not need a kernel
module and will probably run on a greater platform variety.

## Language bindings
owtcl, owphp, owperl, owpython are language bindings using the same
backend and naming scheme as owfs


# Contribution
This is an old, but stable and well used, project with few people working actively on it.
That said, there are a few people contributing and trying to maintain it.

If you have any bugfixes, new features or change requests, your contribution is welcome!

## Hosting
From mid April 2018 the source is available at <https://github.com/owfs/owfs>.
Any interaction with developers should preferably take place via PRs and Issues here,
alternatively for longer discussions the mailing list is still a good medium:

<https://sourceforge.net/p/owfs/mailman/owfs-developers/>

The old SourceForge GIT mirror and releases are no longer to be used.

The <https://owfs.org> page is still not updated to reflect the project move. This is work in progress.

# Building
If you checkout out the source
```
./bootstrap
./configure
make
make install
```

If you downloaded the source package:
```
./configure
make
make install
```

---

For more information: <http://www.owfs.org>
and <https://github.com/owfs/owfs-doc/wiki>
