#!/bin/bash
set -x
B=https://github.com/PhotonVision/opi-image-generator/releases/download/v2027.0.1
N=Armbian-unofficial_26.8.8_Orangepi5_trixie_vendor_6.1.172_minimal.img.xz
curl -fsSL -o base.xz $B/$N
xz -dc base.xz > base.img
L=$(losetup -P --find --show base.img)
mkdir -p /mnt/r; mount ${L}p1 /mnt/r
R=/mnt/r
set +e
set +x
echo "--- netplan"; cat $R/etc/netplan/*; ls -la $R/etc/netplan
echo "--- root"; ls -la $R/root
echo "--- firstrun default"; cat $R/etc/default/armbian-firstrun; ls $R/etc/default
echo "--- passwd"; tail -5 $R/etc/passwd; ls $R/home; grep -v "^#" $R/etc/ssh/sshd_config | grep -v "^$"
echo "--- sshd-keygen"; cat $R/lib/systemd/system/sshd-keygen.service
echo "--- packages"; chroot $R dpkg-query -W -f '${Package} ${Installed-Size}\n' | sort -k2 -n -r | head -40
chroot $R dpkg-query -W -f '${Package} ' ; echo
echo "--- journald"; ls $R/etc/systemd/journald.conf.d/; cat $R/etc/systemd/journald.conf.d/* 2>&1 | head
echo "--- ramlog/zram"; cat $R/etc/default/armbian-ramlog $R/etc/default/armbian-zram-config 2>&1 | grep -v "^#" | head -30
echo "--- apt"; cat $R/etc/apt/sources.list $R/etc/apt/sources.list.d/* 2>&1 | head -20; ls $R/etc/apt/apt.conf.d $R/etc/cron.d $R/etc/cron.daily
echo "--- modprobe/udev/sysctl"; ls $R/etc/modprobe.d $R/etc/udev/rules.d $R/etc/sysctl.d; cat $R/etc/sysctl.d/* 2>/dev/null | head -30
echo "--- usb2 unit"; cat $R/etc/systemd/system/default.target.wants/orangepi5-usb2-init.service | head -20
echo "--- cpufreq"; cat $R/etc/armbian-release; cat $R/etc/default/cpufrequtils
echo "--- ver"; chroot $R systemctl --version | head -2; chroot $R dpkg -l | grep -E "openssh-server|systemd |netplan|avahi|chrony|v4l|network-manager|iw |rfkill"
echo "--- armbian-hardware-optimize"; grep -n -i -E "governor|cpufreq|ondemand" $R/usr/lib/armbian/armbian-hardware-optimize | head -20
echo "--- boot.cmd"; cat $R/boot/boot.cmd
echo "--- dtb"; ls $R/boot/dtb/rockchip | grep -i -E "orangepi-5|rk3588s-orangepi"
echo "--- bootloader region (first 16MiB)"; dd if=base.img bs=1M count=16 2>/dev/null | sha256sum; dd if=base.img bs=512 skip=64 count=64 2>/dev/null | hexdump -C | head -3
echo "--- ls usr/lib/armbian"; ls $R/usr/lib/armbian
echo "--- bluetooth / wifi units"; ls $R/lib/systemd/system | grep -i -E "bluetooth|hciattach|ap6"
umount $R; losetup -d $L
