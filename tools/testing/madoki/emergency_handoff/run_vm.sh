#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Boot one kernel image in a disposable KVM guest and run the GOAL52
# emergency-handoff regression.  Nothing is installed on the host and the
# host kernel is not touched; guest memory is bounded by -m.
#
# usage: run_vm.sh <bzImage> <outdir> [madoki_arm=on|off] [teh_args] [shape_args]
# env:   QEMU, QEMU_BIOS, LD_LIBRARY_PATH (see qemu.env), BUSYBOX,
#        VM_MEM (default 3G), VM_CPUS (default 2), VM_TIMEOUT_S (default 1200)
set -euo pipefail

image=$1 out=$2 arm=${3:-on} teh_args=${4:-131072+32+8+400} shape_args=${5:-}
here=$(cd "$(dirname "$0")" && pwd)
: "${QEMU:?source qemu.env first}" "${BUSYBOX:?path to a static busybox}"
mem=${VM_MEM:-3G} cpus=${VM_CPUS:-2} limit=${VM_TIMEOUT_S:-1200}

mkdir -p "$out"
test -z "$(ls -A "$out")" || { echo "refusing non-empty $out" >&2; exit 2; }
root=$(mktemp -d)
trap 'rm -rf "$root"' EXIT

mkdir -p "$root"/{bin,proc,sys,dev,tmp}
cp "$BUSYBOX" "$root/bin/busybox"
for a in $("$BUSYBOX" --list); do test "$a" = busybox || ln -sf busybox "$root/bin/$a"; done
gcc -static -O2 -Wall -Wextra -o "$root/bin/thp_emergency_handoff" \
	"$here/thp_emergency_handoff.c"
install -m 0755 "$here/guest_init.sh" "$root/init"
(cd "$root" && find . | cpio -o -H newc --quiet) | gzip -9 > "$out/initramfs.cpio.gz"

{
	echo "image=$image"
	echo "image_sha256=$(sha256sum "$image" | cut -d' ' -f1)"
	echo "initramfs_sha256=$(sha256sum "$out/initramfs.cpio.gz" | cut -d' ' -f1)"
	echo "test_c_sha256=$(sha256sum "$here/thp_emergency_handoff.c" | cut -d' ' -f1)"
	echo "guest_init_sha256=$(sha256sum "$here/guest_init.sh" | cut -d' ' -f1)"
	echo "qemu=$("$QEMU" --version | head -1)"
	echo "mem=$mem cpus=$cpus timeout_s=$limit arm=$arm teh_args=$teh_args shape_args=$shape_args"
	echo "host_boot_id=$(cat /proc/sys/kernel/random/boot_id)"
	echo "start=$(date -Iseconds)"
} > "$out/RUN.txt"

append="console=ttyS0 panic=-1 loglevel=6 nokaslr madoki_arm=$arm teh_args=$teh_args"
test -z "$shape_args" || append="$append shape_args=$shape_args"
set +e
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" \
	timeout --kill-after=10 "$limit" nice -n 10 "$QEMU" \
	-machine q35,accel=kvm -cpu host -smp "$cpus" -m "$mem" \
	-L "$QEMU_BIOS" -L "$(dirname "$QEMU")/../share/qemu" \
	-kernel "$image" -initrd "$out/initramfs.cpio.gz" -append "$append" \
	-display none -monitor none -serial "file:$out/serial.log" \
	-no-reboot -nodefaults
rc=$?
set -e
echo "qemu_rc=$rc" >> "$out/RUN.txt"
echo "end=$(date -Iseconds)" >> "$out/RUN.txt"
sudo chown "$(id -u):$(id -g)" "$out/serial.log" 2>/dev/null || true
python3 "$here/analyze.py" "$out" > "$out/VERDICT.json" || true
cat "$out/VERDICT.json"
