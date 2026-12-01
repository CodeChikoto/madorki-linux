#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Boot one kernel in a disposable KVM guest with its own pbcscan.ko and run
# the known-state validation.  usage: run_validate.sh <bzImage> <pbcscan.ko> <outdir>
# env: QEMU, QEMU_BIOS, LD_LIBRARY_PATH (qemu.env), BUSYBOX, VM_MEM, VM_CPUS
set -euo pipefail
image=$1 ko=$2 out=$3
here=$(cd "$(dirname "$0")" && pwd)
: "${QEMU:?source qemu.env first}" "${BUSYBOX:?path to a static busybox}"
mem=${VM_MEM:-3G} cpus=${VM_CPUS:-2}

mkdir -p "$out"
test -z "$(ls -A "$out")" || { echo "refusing non-empty $out" >&2; exit 2; }
root=$(mktemp -d); trap 'rm -rf "$root"' EXIT
mkdir -p "$root"/{bin,lib,proc,sys,dev,tmp}
cp "$BUSYBOX" "$root/bin/busybox"
for a in $("$BUSYBOX" --list); do test "$a" = busybox || ln -sf busybox "$root/bin/$a"; done
gcc -static -O2 -Wall -o "$root/bin/pbc_validate" "$here/pbc_validate.c"
cp "$ko" "$root/lib/pbcscan.ko"
install -m 0755 "$here/validate_init.sh" "$root/init"
(cd "$root" && find . | cpio -o -H newc --quiet) | gzip -9 > "$out/initramfs.cpio.gz"
{
	echo "image=$image"; echo "image_sha256=$(sha256sum "$image" | cut -d' ' -f1)"
	echo "ko=$ko"; echo "ko_sha256=$(sha256sum "$ko" | cut -d' ' -f1)"
	echo "pbcscan_c_sha256=$(modinfo -F srcversion "$ko" 2>/dev/null) (srcversion)"
	echo "validate_c_sha256=$(sha256sum "$here/pbc_validate.c" | cut -d' ' -f1)"
	echo "qemu=$("$QEMU" --version | head -1) mem=$mem cpus=$cpus"
	echo "start=$(date -Iseconds)"
} > "$out/RUN.txt"
set +e
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" timeout --kill-after=10 900 nice -n 10 "$QEMU" \
	-machine q35,accel=kvm -cpu host -smp "$cpus" -m "$mem" \
	-L "$QEMU_BIOS" -L "$(dirname "$QEMU")/../share/qemu" \
	-kernel "$image" -initrd "$out/initramfs.cpio.gz" \
	-append "console=ttyS0 panic=-1 loglevel=6 nokaslr" \
	-display none -monitor none -serial "file:$out/serial.log" -no-reboot -nodefaults
echo "qemu_rc=$?" >> "$out/RUN.txt"; set -e
echo "end=$(date -Iseconds)" >> "$out/RUN.txt"
sudo chown "$(id -u):$(id -g)" "$out/serial.log" 2>/dev/null || true
python3 "$here/validate_report.py" "$out" > "$out/VALIDATION.json" || true
cat "$out/VALIDATION.json"
