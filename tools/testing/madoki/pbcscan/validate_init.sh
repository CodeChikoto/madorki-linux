#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# pbcscan validation guest /init: load the scanner module built for this
# kernel, run pbc_validate, and power off.  No Madoki controls are touched.
export PATH=/bin
mount -t proc proc /proc
mount -t sysfs sys /sys
mount -t debugfs debugfs /sys/kernel/debug
mount -t devtmpfs dev /dev 2>/dev/null
mkdir -p /tmp && mount -t tmpfs tmp /tmp
exec >/dev/ttyS0 2>&1

echo "=== BEGIN identity"
uname -a; cat /proc/cmdline; cat /proc/sys/kernel/random/boot_id
echo "taint=$(cat /proc/sys/kernel/tainted)"
echo "=== END"
echo "=== BEGIN insmod"
insmod /lib/pbcscan.ko; echo "insmod_rc=$?"
echo "taint_after_insmod=$(cat /proc/sys/kernel/tainted)"
echo "=== END"
echo "=== BEGIN zoneinfo"
grep -E '^Node|start_pfn|present|managed|^ +count:' /proc/zoneinfo
echo "=== END"
/bin/pbc_validate
echo "=== BEGIN dmesg"
dmesg
echo "=== END"
echo "=== BEGIN final"
echo "taint=$(cat /proc/sys/kernel/tainted)"
echo "=== END"
echo "=== GUEST COMPLETE"
sync
poweroff -f
