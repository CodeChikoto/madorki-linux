#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# Madoki GOAL52 regression guest /init (busybox, initramfs rootfs).
# Output goes to the serial console between "=== BEGIN <name>" and
# "=== END <name>" markers; the host analyzer parses those blocks.
# Kernel command line parameters:
#   madoki_arm=on|off     apply the GOAL51 activate_arm() controls (default on)
#   teh_args="..."        arguments for thp_emergency_handoff
#   shape_args="..."      if set, run "thp_emergency_handoff shape <args>"
#                         before activation to create spread hybrid blocks

export PATH=/bin
mount -t proc proc /proc
mount -t sysfs sys /sys
mount -t debugfs debugfs /sys/kernel/debug
mount -t devtmpfs dev /dev 2>/dev/null
exec >/dev/ttyS0 2>&1

dbg=/sys/kernel/debug/madoki
arg() { sed -n "s/.*[[:space:]]$1=\([^[:space:]]*\).*/\1/p" /proc/cmdline | tr '+' ' '; }
arm=$(arg madoki_arm); test -n "$arm" || arm=on
teh_args=$(arg teh_args)
shape_args=$(arg shape_args)

block() { echo "=== BEGIN $1"; shift; "$@" 2>&1; echo "=== END"; }
w() { test -e "$dbg/$1" && printf '%s\n' "$2" > "$dbg/$1"; }

block identity sh -c 'uname -a; cat /proc/cmdline; cat /proc/sys/kernel/random/boot_id; echo taint=$(cat /proc/sys/kernel/tainted)'
block zoneinfo sh -c "grep -E '^Node|start_pfn|present|managed' /proc/zoneinfo"

# GOAL51 THP profile (run_trial.sh set_thp)
t=/sys/kernel/mm/transparent_hugepage
printf 'madvise\n' > $t/enabled
printf 'never\n' > $t/defrag
printf '0\n' > $t/khugepaged/defrag
for p in $t/hugepages-*kB/enabled; do
	case $p in *hugepages-2048kB*) printf 'inherit\n' > $p ;; *) printf 'never\n' > $p ;; esac
done
block thp sh -c "cat $t/enabled $t/defrag $t/khugepaged/defrag"

if test -n "$shape_args"; then
	block shape /bin/thp_emergency_handoff shape $shape_args
fi
block state.preactivation grep -E 'anchor_73v' $dbg/state
block counters.pre cat $dbg/counters
if test "$arm" = on; then
	# GOAL51 run_trial.sh activate_arm(), same order and values
	w cache_coherent_enabled 1
	w window_movable_exclude_enabled 1
	w window_pageblock_guard_enabled 1
	w window_bounds_freeze_enabled 1
	w window_activation_max_pageblocks 1280
	w fallback_filter_enabled 1
	w fallback_filter_validate_first_enabled 1
	w window_unmovable_prefer_enabled 1
	w cache_validation_enable_once 1
	w window_bestfit_enabled 1
	w window_bestfit_pcp_refill_enabled 1
	w fix1_diag_enabled 1
	w fix1_request_summary_enabled 1
fi
i=0
while test $i -lt 60; do
	grep -q 'anchor_73v.*window_pb=\[[0-9]*,[0-9]*\]' $dbg/state 2>/dev/null &&
		! grep -q 'window_pb=\[4294967295' $dbg/state && break
	sleep 1; i=$((i+1))
done
echo "window_wait_s=$i"
block controls sh -c "for f in $dbg/*_enabled $dbg/window_activation_max_pageblocks $dbg/window_movable_evict_dryrun; do echo \$(basename \$f)=\$(cat \$f); done"
block state.base grep -E 'anchor_73v|^Madoki:' $dbg/state
block check.base cat $dbg/check
block counters.base cat $dbg/counters

echo "=== BEGIN workload"
/bin/thp_emergency_handoff $teh_args
echo "workload_rc=$?"
echo "=== END"

block counters.post cat $dbg/counters
block state.post grep -E 'anchor_73v|^Madoki:' $dbg/state
block check.post cat $dbg/check
block summaries cat $dbg/fix1_request_summaries
block vmstat grep -E '^(thp_|compact_|oom_kill|allocstall|pgalloc_)' /proc/vmstat
block meminfo cat /proc/meminfo
block dmesg dmesg
block final sh -c 'echo taint=$(cat /proc/sys/kernel/tainted)'
echo "=== GUEST COMPLETE"
sync
poweroff -f
