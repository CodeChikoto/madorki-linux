#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Boot one kernel image in a disposable KVM guest and run a Madoki #54 test.
# Nothing is installed on the host; guest memory is bounded by VM_MEM.
#
# usage: run_vm.sh <bzImage> <outdir> [extra kernel args...]
#   e.g. run_vm.sh bzImage out v54=on v54_test=t1
# env:   QEMU, QEMU_BIOS, LD_LIBRARY_PATH (source qemu.env), BUSYBOX,
#        VM_MEM (default 6G), VM_CPUS (default 4), VM_TIMEOUT_S (default 900),
#        VM_MACHINE (default q35; e.g. q35,max-ram-below-4g=1G moves all
#        but 1 GiB of guest RAM above 4 GiB, into ZONE_NORMAL),
#        VM_EXTRA_APPEND (replaces the default "page_owner=on"),
#        VM_EXTRA_FILES ("host_path:/guest/path ..." copied into the initramfs)
set -euo pipefail

image=$1 out=$2
shift 2
here=$(cd "$(dirname "$0")" && pwd)
: "${QEMU:?source qemu.env first}" "${BUSYBOX:?path to a static busybox}"
mem=${VM_MEM:-6G} cpus=${VM_CPUS:-4} limit=${VM_TIMEOUT_S:-900}
machine=${VM_MACHINE:-q35}

mkdir -p "$out"
test -z "$(ls -A "$out")" || { echo "refusing non-empty $out" >&2; exit 2; }
root=$(mktemp -d)
trap 'rm -rf "$root"' EXIT

mkdir -p "$root"/{bin,proc,sys,dev,tmp}
cp "$BUSYBOX" "$root/bin/busybox"
for a in $("$BUSYBOX" --list); do test "$a" = busybox || ln -sf busybox "$root/bin/$a"; done
gcc -static -O2 -Wall -Wextra -o "$root/bin/v54_stress" "$here/v54_stress.c"
install -m 0755 "$here/guest_init.sh" "$root/init"
for spec in ${VM_EXTRA_FILES:-}; do
	mkdir -p "$root$(dirname "${spec#*:}")"
	cp "${spec%%:*}" "$root${spec#*:}"
done
(cd "$root" && find . | cpio -o -H newc --quiet) | gzip -9 > "$out/initramfs.cpio.gz"

append="console=ttyS0 panic=-1 loglevel=6 nokaslr ${VM_EXTRA_APPEND-page_owner=on} $*"
{
	echo "image=$image"
	echo "image_sha256=$(sha256sum "$image" | cut -d' ' -f1)"
	echo "initramfs_sha256=$(sha256sum "$out/initramfs.cpio.gz" | cut -d' ' -f1)"
	echo "stress_c_sha256=$(sha256sum "$here/v54_stress.c" | cut -d' ' -f1)"
	echo "guest_init_sha256=$(sha256sum "$here/guest_init.sh" | cut -d' ' -f1)"
	for spec in ${VM_EXTRA_FILES:-}; do
		echo "extra_file=${spec#*:} sha256=$(sha256sum "${spec%%:*}" | cut -d' ' -f1) src=${spec%%:*}"
	done
	echo "qemu=$("$QEMU" --version | head -1)"
	echo "mem=$mem cpus=$cpus timeout_s=$limit machine=$machine"
	echo "append=$append"
	echo "host_boot_id=$(cat /proc/sys/kernel/random/boot_id)"
	echo "start=$(date -Iseconds)"
} > "$out/RUN.txt"

set +e
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" \
	timeout --kill-after=10 "$limit" nice -n 10 "$QEMU" \
	-machine "$machine",accel=kvm -cpu host -smp "$cpus" -m "$mem" \
	-L "$QEMU_BIOS" -L "$(dirname "$QEMU")/../share/qemu" \
	-kernel "$image" -initrd "$out/initramfs.cpio.gz" -append "$append" \
	-display none -monitor none -serial "file:$out/serial.log" \
	-pidfile "$out/qemu.pid" \
	-no-reboot -nodefaults
rc=$?
set -e
echo "qemu_rc=$rc" >> "$out/RUN.txt"
echo "end=$(date -Iseconds)" >> "$out/RUN.txt"
sudo chown "$(id -u):$(id -g)" "$out/serial.log" 2>/dev/null || true
python3 "$here/analyze.py" "$out" > "$out/VERDICT.json" || true
cat "$out/VERDICT.json"
