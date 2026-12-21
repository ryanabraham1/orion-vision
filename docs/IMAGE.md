# Orion Vision SD-card image (Orange Pi 5 family)

A ready-to-flash SD-card image with Orion Vision already installed, in the same spirit as the
PhotonVision images: flash it, put the card in the Pi, power on, open the dashboard.

> **Not tested on hardware yet.** The images are built and checked in CI, which cannot boot an
> Orange Pi. The build checks that the files and settings are what we intend and runs Orion
> inside the image on a 64-bit ARM cloud machine (see [What CI checks](#what-ci-checks-and-what-it-cannot)).
> Nobody has booted one on a real Orange Pi 5 yet. Treat the first boot as a test, and tell us
> what happened.

## Quick start

1. **Download** `orion-vision-<version>-<board>.img.xz` and its `.sha256` file from the
   [releases page](https://github.com/ryanabraham1/orion-vision/releases) (your board:
   `orangepi5` for the Orange Pi 5, `orangepi5b` for the 5B; other boards are listed below).
2. **Check the download** (optional but quick):
   - Linux/macOS: `sha256sum -c orion-vision-<version>-<board>.img.xz.sha256`
     (macOS: `shasum -a 256 -c ...`)
   - Windows PowerShell: `Get-FileHash .\orion-vision-<version>-<board>.img.xz` and compare it with the
     text in the `.sha256` file.
3. **Flash** the `.img.xz` to an SD card (use a card of **8 GB or more**; the image itself is about
   2.6 GB and grows to fill the card on first boot). You do not need to unpack it first:
   - **balenaEtcher**: *Flash from file*, pick the `.img.xz`, pick the card, *Flash*.
   - **Raspberry Pi Imager**: *Choose OS* -> *Use custom*, pick the `.img.xz`, choose the card, write.
     (Skip its "OS customisation" prompts; they are for Raspberry Pi OS and do nothing on this image.)
   - **Linux command line** (double-check the device name, this erases it):
     `xzcat orion-vision-<version>-<board>.img.xz | sudo dd of=/dev/sdX bs=4M conv=fsync status=progress`
4. **Boot**: put the card in the Orange Pi, connect Ethernet (to the robot radio or your laptop), power on.
5. **Open the dashboard**: `http://orion.local:5800` (or the Pi's IP address, see
   [Finding the device](#finding-the-device)).
6. **Log in over SSH if you need to** with the default account below, and **change the password**.

## Default login (change it!)

| | |
|---|---|
| User | `orion` |
| Password | `orion` |
| SSH | enabled, port 22, password login allowed |
| `root` | locked (no password, no SSH). Use `sudo` from the `orion` account. |
| `sudo` | needs the password (no passwordless sudo) |

**Everyone who has read this page knows this password.** Change it the first time you log in:

```sh
ssh orion@orion.local
passwd
```

The Orion dashboard itself has no login. Anyone who can reach port 5800 can use it, so keep the
coprocessor on the robot network, not on a shared Wi-Fi.

## First boot

- The first boot takes longer than later ones. The root filesystem is expanded to fill the card, and
  new SSH host keys and a new machine ID are generated (they are deliberately **not** stored in the
  image, so two cards made from the same image do not share keys). We have not timed it on real
  hardware, so we will not promise a number. Give it a few minutes, and do not power it off
  during that time.
- Orion starts by itself; no keyboard, monitor or login is needed.
- Status LEDs: we do not know what the LEDs do on this image, so we are not going to guess.
- Boot does not wait for the network for more than about 5 seconds, so the Pi still comes up on
  a robot with no DHCP server.
- The base image's console is on the board's debug UART (the base boot script uses
  `ttyS2` at 1,500,000 baud) as well as HDMI. We have not tested either.

## Finding the device

By default the Pi asks for an address with DHCP (the robot radio normally answers) **and** also gives
itself a link-local `169.254.x.x` address, so it can always be reached even with no DHCP server, for
example with a laptop connected directly by an Ethernet cable.

| Method | How |
|---|---|
| mDNS name | `http://orion.local:5800` and `ssh orion@orion.local` |
| IP address | Look at the robot radio's DHCP client list, or `arp -a`, or your router page |
| Direct cable | Laptop to Pi with an Ethernet cable, then `http://orion.local:5800` |

If two Orion devices are on the same network, the second one gets a name like `orion-2.local` (that is
how mDNS resolves name clashes). Give each one its own name with
`sudo hostnamectl set-hostname orion-front` if you run several; `<name>.local` follows the hostname.

### Set the team address (10.TE.AM.11)

FRC teams usually give coprocessors a fixed address `10.TE.AM.11` with gateway `10.TE.AM.4`. The image
includes a helper that writes it for you:

```sh
sudo orion-set-ip 1234     # team 1234 -> 10.12.34.11/24, gateway 10.12.34.4
sudo orion-set-ip 254      # team 254  -> 10.2.54.11/24,  gateway 10.2.54.4
sudo orion-set-ip 1234 --host 12   # a second coprocessor: 10.12.34.12 (6 to 19)
sudo orion-set-ip dhcp     # back to DHCP
orion-set-ip show          # what is configured now
```

Applying the change ends an SSH session that is connected over Ethernet; reconnect at the new
address. `--no-apply` writes the setting without applying it (it then takes effect at the next boot),
`--dry-run` only prints what it would write. The setting is stored in `/etc/netplan/50-orion.yaml`,
which an Orion update never overwrites. The same setting is on the dashboard under Settings, Device,
"Network address".

Older versions of the helper wrote gateway `10.TE.AM.1`. An address set with it keeps that gateway until you
run `orion-set-ip` (or "Apply address" on the dashboard) again. It matters only for traffic that
leaves the robot network, not for the robot or the dashboard.

## Updating Orion without re-flashing

On the dashboard: Settings, Device, "Software update", then choose the
`orion-vision-<version>-linux-arm64.tar.gz` from the releases page. The robot has to be disabled and off
the field, with no recording running. Orion checks the file, installs it and watches the new version:
when it does not answer within a minute, or does not stay up for 10 seconds, the previous version is put
back and the dashboard says why. `sudo /opt/orion/share/orion-update rollback` goes back by hand to the
version before the last update.

A version without this page is updated by hand once. The image is just a normal
Orion install on top of Armbian/Debian:

```sh
# on the Pi (or copy the file over with scp first)
tar xzf orion-vision-<newversion>-linux-arm64.tar.gz
cd orion-vision-<newversion>
sudo ./install.sh
```

That is the same installer the image was built with. It replaces the programs in `/opt/orion`, the
service files and the USB rules, and restarts Orion.

**What is kept across an update:** everything in `/var/lib/orion` (settings, camera calibrations, recordings),
your password, hostname, network settings and SSH keys. **What a re-flash loses:** everything on the
card, including `/var/lib/orion`; copy it off first if you need it.

You can also run the image customisation by hand on another Debian-based Orange Pi install:
`sudo packaging/image/customize.sh --tarball orion-vision-<version>-linux-arm64.tar.gz`
(it changes the hostname, creates the `orion` user, turns off Wi-Fi/Bluetooth and rewrites the network
config, so read it first).

## What is in the image

- **Base:** Armbian (Debian 13 "trixie", command line only, vendor Linux kernel 6.1.172), taken
  unmodified from PhotonVision's `opi-image-generator` release (see
  [Base images and licences](#base-images-and-licences)).
- **Orion** in `/opt/orion/bin`, data in `/var/lib/orion`, services `orion.service` (the daemon) and
  `orion-performance.service` (CPU governor `performance`), USB rules for cameras (no autosuspend,
  readable without root). Exactly what `install.sh` from the release does.
- **Extra packages:** `v4l-utils` (`v4l2-ctl` for camera debugging), `avahi-daemon` + `libnss-mdns`
  (for `orion.local`), `ffmpeg` (Debian's, run as a separate program for *Convert to MP4* on the
  Recordings page). Everything else is what the base image already had.
- **Hostname** `orion`, DHCP + link-local on Ethernet, mDNS via avahi (also announces an `_http._tcp`
  service on port 5800).
- **Wi-Fi and Bluetooth off** (FRC rules and radio interference): the common Wi-Fi/Bluetooth kernel
  drivers are blacklisted, the radios are blocked at boot with `rfkill`, and `wpa_supplicant` and the
  Bluetooth services are masked. To turn them back on, remove `/etc/modprobe.d/orion-no-radio.conf`,
  disable `orion-radio-off.service` and unmask the services. We could not test this on a board with a Wi-Fi chip.
- **Quieter system:** apt's automatic update timers, man-db, fstrim, e2scrub timers and Armbian's
  periodic apt-update job are off. `unattended-upgrades`, `snapd` and `cloud-init` are removed if the base image has them (the
  Orange Pi 5 base had none of them in the build we checked). The image does not update itself; nothing talks to the
  internet unless you tell it to.
- **SD-card friendly storage:** root mounted `noatime` with a 60 s commit interval; `fsck` runs at every boot
  and repairs automatically (`fsck.repair=yes`) after a power cut; journald keeps its log in RAM (40 MB
  cap) and the base image keeps `/var/log` in RAM as well (`armbian-ramlog`, 50 MB), so **the system's logs from
  before a power cut are lost**. Orion's own log is on the card, at most 10 MB in `/var/lib/orion/logs`, and
  loses only the last seconds. The only swap is Armbian's RAM-based zram, nothing is swapped to the card.
  `/var/lib/orion` is on the card and survives reboots.
- **Brown-outs:** ext4's journal plus the automatic `fsck` are the whole protection; nothing more
  was added. A sagging 5 V supply can still corrupt a card, so use a proper regulated supply for
  the Pi and a good-quality card. An unclean shutdown is repaired on the next boot, but we have not
  tested that on hardware.
- `/etc/orion-image-release` records the image version, board, base image (and its checksum), build date
  and the git commit of the build scripts.

## Boards

All images are built from the same recipe; only the base image differs.

| Board id | Board | Built by default | Base image (PhotonVision `opi-image-generator` v2027.0.1) |
|---|---|---|---|
| `orangepi5` | Orange Pi 5 | yes | `Armbian-unofficial_26.8.8_Orangepi5_trixie_vendor_6.1.172_minimal.img.xz` |
| `orangepi5b` | Orange Pi 5B | yes | `..._Orangepi5b_...` |
| `orangepi5plus` | Orange Pi 5 Plus | no (on request) | `..._Orangepi5-plus_...` |
| `orangepi5pro` | Orange Pi 5 Pro | no (on request) | `..._Orangepi5pro_...` |
| `orangepi5max` | Orange Pi 5 Max | no (on request) | `..._Orangepi5-max_...` |

The exact URLs and SHA-256 checksums are pinned in
[`packaging/image/boards.json`](../packaging/image/boards.json). The non-default boards build and pass
the same CI checks, but Orion is designed and was sized for the Orange Pi 5 (RK3588S); the others have
not been run at all, so do not rely on them without testing.

## Troubleshooting

- **`orion.local` does not open.** Windows without Bonjour or iTunes installed may not resolve `.local`
  names (recent Windows 10/11 usually can, older setups cannot). Use the Pi's IP address instead (radio
  DHCP list, or `arp -a`), or install Apple's Bonjour. Some managed or school networks block mDNS.
  Direct laptop-to-Pi cables are meant to work through the `169.254.x.x` addresses (not tested).
- **Nothing happens at all / it never appears on the network.** Re-flash the card. SD cards fail more
  often than anything else here; try a second, good-quality card before suspecting the image. Check that the
  image was written completely (re-run the checksum on the downloaded file, and let Etcher finish its
  verify step). Make sure you chose the image for your board (5 vs 5B vs others).
- **Can reach it but the dashboard does not load.** `ssh orion@orion.local`, then
  `systemctl status orion` and `journalctl -u orion -b`. That journal is only kept in RAM and is gone after a reboot; Orion's own log survives it: dashboard, Settings, Diagnostics, "Download logs", or `/var/lib/orion/logs`.
- **Dashboard works but SSH says "connection refused".** Images built before the SSH host-key fix
  could boot without host keys, and sshd will not start without them. Newer images generate missing
  keys every time sshd starts. To fix a card in place without a monitor, plug a USB keyboard into
  the Pi and type blind at the console: `orion`, Enter, `orion` (or your password), Enter, then
  `sudo ssh-keygen -A && sudo systemctl restart ssh`, Enter, and the password again when sudo asks.
  Or re-flash with a current image.
- **Flashed, but the card seems too small.** Use 8 GB or larger. On cards of 8 GiB or less the base image's expansion script leaves
  a small part of the card unused on purpose (2-5 %).
- **Locked out.** Re-flash. The `root` account is locked and there is no recovery key. If you set a static IP
  that does not fit your network, you can mount the card on another computer and delete
  `/etc/netplan/50-orion.yaml` from its root partition (the Pi then uses DHCP and the link-local address).
- **Camera not found.** `v4l2-ctl --list-devices` shows what the kernel sees. Cameras on USB 3 ports are expected
  to work, but that has not been tested on this image.

## What CI checks, and what it cannot

Every build ([`image.yml`](../.github/workflows/image.yml), run on a native 64-bit ARM GitHub runner, so no
emulation) fails unless all of this holds, on the **final** image, mounted again read-only:

- `oriond --version` and `orion-bench --help` run and print the expected version; the installed programs
  are byte-for-byte those in the release tarball.
- `oriond` is started inside the image on a spare port with a temporary data directory; `/api/v1/status`
  returns JSON and `/` returns the dashboard page; it then stops cleanly on `SIGTERM`.
- Orion, performance-governor, radio-off, avahi, ssh and the base image's root-expansion units are enabled
  (symlinks checked), Bluetooth/wpa_supplicant/apt timers are masked, `systemd-analyze verify` passes on Orion's units.
- Hostname, `orion` user, locked root, no passwordless sudo, effective `sshd` settings.
- No SSH host keys, machine-id, random seed, history or authorised keys baked in.
- The netplan files validate (`netplan generate`) for DHCP and for the team-1234 static example.
- Kernel, initrd, boot script and device tree are present; kernel arguments, `fstab`, journald settings.
- Free space left on the image, final size.
- `sfdisk --verify`, `sgdisk -v` and `e2fsck -fn` are clean; the partition start, type and GUIDs are unchanged;
  the region before the first partition (where the Rockchip bootloader lives) is **byte-identical** to the
  base image (compared by SHA-256).
- **The base image's own first-boot expansion script is run** (the real `armbian-resize-filesystem`, in a
  chroot of a copy of the image stretched to 16 GiB): it must grow the partition and the filesystem to
  about the whole card, leave a valid partition table and a clean `fsck`, and keep the filesystem UUID.
- `customize.sh` is run twice on every build and the second run must change nothing (idempotence).

The job prints this as a table and also puts it in the run's summary page.

**What this cannot show** (nobody has checked these on a real Orange Pi): that the board boots this image
(U-Boot/kernel/device-tree start-up), that the first-boot expansion works as it does in the simulation, that
Ethernet, DHCP, mDNS, SSH and the Wi-Fi/Bluetooth shut-off behave as intended, that a camera works, how
long boot takes, that the CPU governor sticks, and how the card holds up to power cuts.

One honest limit of the build: ext4 cannot be shrunk below its own estimated minimum without moving data, and
for these base images that minimum is the whole filesystem, so the "shrink to minimum" step in the build is
effectively a no-op. The image is the base image plus 640 MiB (about 2.4 GiB raw, about 460 MB compressed);
about 470 MiB is free inside it before first-boot expansion. The build needs that room: `ffmpeg` and its
libraries take about 400 MB, and the packages are downloaded into the image before they are installed.

## Building images yourself

On GitHub: **Actions -> image -> Run workflow**. Inputs: the release tag whose
`orion-vision-<tag>-linux-arm64.tar.gz` to install (empty = newest release, pre-releases included), which
boards (`orangepi5,orangepi5b`, a list, or `all`), and whether to also attach the images to that release.
By default the images are only kept as workflow artifacts for 14 days. When a release is
**published**, the workflow runs automatically and attaches the images to that release (it fails
rather than upload a file of 2 GiB or more, which GitHub does not allow for a release asset).
Note that GitHub runs the `release`-triggered workflow from the tagged commit, so the tag has to contain
`.github/workflows/image.yml`; for older releases use *Run workflow* with the tag instead.

By hand, on any 64-bit ARM Linux machine with root (the chroot runs natively):

```sh
sudo packaging/image/build-image.sh --board orangepi5 --tag v0.1.0 \
     --tarball orion-vision-v0.1.0-linux-arm64.tar.gz --out out/
```

Needs `curl xz jq gdisk fdisk e2fsprogs util-linux`. Files:

| File | Job |
|---|---|
| `packaging/image/boards.json` | pinned base images (URL, SHA-256) per board |
| `packaging/image/build-image.sh` | download + verify base, grow, chroot, shrink, verify, compress, checksum |
| `packaging/image/customize.sh` | everything that is done *inside* the image (also usable by hand) |
| `packaging/image/verify-image.sh` | the checks above |
| `packaging/image/files/` | files copied into the image (`orion-set-ip`, login banner) |

The base image is cached between CI runs. To move to a newer base, change `url`/`file` and `sha256` in
`boards.json` together; the build refuses a base image whose checksum does not match.

## Base images and licences

**How other projects do it (for context).** PhotonVision's
[`photon-image-modifier`](https://github.com/PhotonVision/photon-image-modifier) (GPL-3.0) takes a vendor
base image, mounts it with a loop device on an ARM runner, grows it, chroots in, runs an install script
and shrinks and compresses the result, one matrix entry per board. It uses the
[`photon-image-runner`](https://github.com/PhotonVision/photon-image-runner) action (MIT) for the
mounting. We used it only to learn that approach; the scripts here are written from scratch and none of
their code is copied.

**Why this base.** The Orange Pi 5 family needs a Rockchip vendor kernel for working USB 3, GPU and
hardware blocks. The images PhotonVision ships for the same boards are built on
[`PhotonVision/opi-image-generator`](https://github.com/PhotonVision/opi-image-generator) releases (Armbian
build framework, Debian 13, vendor kernel 6.1.x, "minimal" = no desktop). Using the same base means the
problems FRC teams already hit on it are known, and it is a pinned, tagged release (the generator's README
says Armbian builds are not reproducible, so a tagged release is the fixed starting point). We considered
Joshua Riek's `ubuntu-rockchip` (its latest tagged release, v2.4.0 from October 2024, is Ubuntu 22.04) and the official Armbian
downloads (rolling, harder to pin); neither is better supported for this board today.
Open questions about this base are listed at the end of this file.

**What gets redistributed.** An image is the unmodified base system plus Orion plus our configuration. It
contains Debian packages and the Armbian/Rockchip vendor kernel, U-Boot and firmware (all under their own
licences, mostly GPL-2.0 and other free licences; the Armbian framework is GPL-2.0), the `orion` programs, and
a few small files from this repository.

- Armbian and Debian software are redistributable under their licences. The corresponding source is
  available from the sources named in the base release (Armbian build `1f1ea65`, Debian archives,
  the Rockchip kernel tree). We do not provide our own written source offer.
- The `opi-image-generator` repository has **no licence file** (GitHub shows none). It only contains build
  configuration; the images it produces are made of the components above.
- Orion's own code, including everything in `packaging/image/**`, is under the MIT licence (see `LICENSE`).

## Open questions for the project owner

- Default password: decided, `orion`/`orion` stays with no forced change.
- Base distribution: PhotonVision's Armbian builds (current choice) vs official Armbian or Ubuntu-Rockchip.
- Which boards to build by default (now 5 and 5B) and whether to publish the others at all before they
  have been run on hardware.
- A licence for Orion before its binaries go into public images.
